import Foundation
import simd

typealias Point = SIMD3<Float>
typealias Matrix = simd_float3x3

extension Engine {
    /// Recover the inspector bounds if a bad selection or lattice prevents a preview.
    @concurrent public static func importedJointCount(_ data: Data, matching project: Project? = nil) async throws -> Int {
        try Task.checkCancellation()
        let useDefaultScene = project?.input != data || project?.defaultSceneSkin == true
        let rig = try Body.skinAndMesh(GLTF(data), useDefaultScene:useDefaultScene)
        try Task.checkCancellation()
        return rig.skin.joints.count
    }

    /// Validate the incoming skin before replacing any work in a document.
    /// Importing an identical file again keeps the rig's authored settings.
    public static func importCharacter(_ data: Data, from url: URL, replacing original: Project) throws
        -> (project: Project, vertices: Int) {
        try Task.checkCancellation()
        let replacingRig = original.input != data
        let scene: GLTF
        do { scene = try GLTF(data) }
        catch is DecodingError { throw StudioError("Invalid or unsupported glTF 2.0 scene.") }
        let rig = try Body.decode(scene,selected:replacingRig ? nil : Int(original["joint"]),axis:Int(original["axis"]),
                                  useDefaultScene:replacingRig || original.defaultSceneSkin == true,
                                  allPrimitives:replacingRig || original.allSkinPrimitives == true)
        try Task.checkCancellation()
        var next = original
        if replacingRig {
            next.trainingHistory = nil
            next.materialMarks = []
            next.clearColliders()
            next["joint"] = Double(rig.joint)
            next.input = data
            next.defaultSceneSkin = rig.scoped ? true : nil
            next.allSkinPrimitives = rig.parts > 1 ? true : nil
        }
        if replacingRig || next.inputName != url.lastPathComponent {
            next.inputName = url.lastPathComponent
            next.name = url.deletingPathExtension().lastPathComponent
        }
        return (next,rig.body.points.count)
    }
}

/// A single driven joint and its subtree. All other bones stay in their bind pose.
/// Rotating an entire subtree around one pivot reduces all its weights to one scalar.
struct Body: Sendable {
    var points: [Point]
    var weights: [Float]
    var triangles: [SIMD3<Int>]
    let pivot: Point
    let joint: String
    let axis: Point
    var jointCount = 1

    static func load(_ p: Project) throws -> Body {
        guard let data = p.input else { return demo() }
        return try decode(GLTF(data),selected:Int(p["joint"]),axis:Int(p["axis"]),
                          useDefaultScene:p.defaultSceneSkin == true,
                          allPrimitives:p.allSkinPrimitives == true).body
    }

    fileprivate static func skinAndMesh(_ g: GLTF, useDefaultScene: Bool) throws
        -> (skin: GLTF.Skin, primitives: [GLTF.Shape.Primitive], scoped: Bool) {
        let members = useDefaultScene ? try g.defaultSceneNodes() : nil
        func hasSkin(_ i: Int) -> Bool { g.nodes[i].skin != nil && g.nodes[i].mesh != nil }
        guard let index = g.nodes.indices.first(where: { (members?.contains($0) ?? true) && hasSkin($0) }),
              let s = g.nodes[index].skin, let m = g.nodes[index].mesh,
              g.skins.indices.contains(s), g.shapes.indices.contains(m),
              let primitive = g.shapes[m].primitives.first, primitive.isTriangleSurface,
              primitive.attributes["POSITION"] != nil, primitive.attributes["JOINTS_0"] != nil,
              primitive.attributes["WEIGHTS_0"] != nil else {
            throw StudioError("Expected a triangle mesh with a skin, POSITION, JOINTS_0 and WEIGHTS_0.")
        }
        let skin = g.skins[s]
        guard !skin.joints.isEmpty, Set(skin.joints).count == skin.joints.count,
              skin.joints.allSatisfy({ members?.contains($0) ?? g.nodes.indices.contains($0) }) else {
            throw StudioError("Invalid joint list.")
        }
        let scoped = members != nil && index != g.nodes.indices.first(where:hasSkin)
        return (skin,g.shapes[m].primitives,scoped)
    }

    fileprivate static func decode(_ g: GLTF, selected requested: Int?, axis axisIndex: Int,
                                   useDefaultScene: Bool, allPrimitives: Bool) throws
        -> (body: Body, joint: Int, parts: Int, scoped: Bool) {
        let (skin,primitives,scoped) = try skinAndMesh(g,useDefaultScene:useDefaultScene)
        let partCount = allPrimitives ? primitives.count : 1
        let selected = requested ?? min(1,skin.joints.count-1)
        guard skin.joints.indices.contains(selected) else { throw StudioError("Choose a joint between 0 and \(skin.joints.count-1).") }
        let root = skin.joints[selected]
        var moving = Set([root])
        for i in g.order where moving.contains(g.parents[i]) { moving.insert(i) }
        let pivot: Point
        if let ibm = skin.inverseBindMatrices {
            let matrices = try g.read(ibm, "MAT4", sparseLimit: GLTF.maximumNodeCount)
            guard matrices.count >= skin.joints.count * 16 else { throw StudioError("Missing inverse bind matrix.") }
            let start = selected*16
            func column(_ i: Int) -> SIMD4<Float> {
                let k = start+i*4
                return SIMD4(matrices[k],matrices[k+1],matrices[k+2],matrices[k+3])
            }
            let translation = simd_float4x4(columns:(column(0),column(1),column(2),column(3))).inverse.columns.3
            pivot = Point(translation.x,translation.y,translation.z)
        } else {
            pivot = .zero
        }
        guard simd_length(pivot) < 1000 else { throw StudioError("Invalid bind pivot.") }

        // Material boundaries often share the same positions and influences.
        // Reuse those vertices but keep separate streams for different skin weights.
        struct Streams: Hashable {
            let positions: Int
            let influences: [String:Int]
        }
        let triangleLimit = 150_000
        guard partCount <= triangleLimit else { throw StudioError("Too many triangles.") }
        var groupIndex = [Streams: Int]()
        var groups = [(streams: Streams, parts: [Int])]()
        for (index, part) in primitives.prefix(partCount).enumerated() {
            try Task.checkCancellation()
            guard part.isTriangleSurface, let positions = part.attributes["POSITION"] else {
                throw StudioError("Every part of the skinned mesh must contain triangles with positions.")
            }
            let key = Streams(positions: positions, influences: part.attributes.filter {
                $0.key.hasPrefix("JOINTS_") || $0.key.hasPrefix("WEIGHTS_")
            })
            let slot = groupIndex[key] ?? groups.count
            if slot == groups.count {
                groupIndex[key] = slot
                groups.append((key, []))
            }
            groups[slot].parts.append(index)
        }

        // Each skin stream may reference a different subset of a large shared POSITION
        // accessor. Count only the union of its referenced rows against the mesh limit.
        // Keep the raw accessor and influence budgets independent of that compaction.
        var points = [Point](), weights = [Float]()
        var indicesByPart = [[Int]](repeating: [], count: partCount)
        var remainingTriangles = triangleLimit, remainingSlots = 16_000_000
        let selectedJoints = skin.joints.map(moving.contains)
        let invalidMesh = StudioError("Use a finite, metre-scale mesh with at most 50,000 vertices.")
        // Legacy single triangle lists retain their vertex IDs. A strip or fan
        // may reference a vertex only in discarded connectors. Those vertices
        // must not seed lattice cells or skin weights.
        let preserveIDs = partCount == 1 && (primitives[0].mode ?? 4) == 4
        for (key, parts) in groups {
            try Task.checkCancellation()
            let xyz = try g.read(key.positions, "VEC3", maximumCount: 50_000)
            let count = xyz.count / 3
            guard count >= 3, xyz.allSatisfy({ abs($0) <= 1000 }) else { throw invalidMesh }
            var remap = [Int](repeating: preserveIDs ? 0 : -1, count: count)
            var used = preserveIDs ? count : 0
            for index in parts {
                try Task.checkCancellation()
                let indices = try g.triangleIndices(primitives[index],vertexCount:count,
                                                    remainingTriangles:&remainingTriangles)
                for row in indices {
                    if remap[row] < 0 { remap[row] = 0; used += 1 }
                }
                indicesByPart[index] = indices
            }
            guard used <= 50_000 - points.count else { throw invalidMesh }
            let values = try subtreeWeights(g, attributes:key.influences, count:count,
                                            selected:selectedJoints, remainingSlots:&remainingSlots)
            for row in remap.indices where remap[row] == 0 {
                remap[row] = points.count
                points.append(Point(xyz[3*row],xyz[3*row+1],xyz[3*row+2]))
                weights.append(values[row])
            }
            if !preserveIDs {
                for index in parts {
                    for i in indicesByPart[index].indices {
                        let row = indicesByPart[index][i]
                        indicesByPart[index][i] = remap[row]
                    }
                }
            }
        }
        // Material parts can interleave streams. Reconstruct triangles in source order.
        var triangles = [SIMD3<Int>]()
        triangles.reserveCapacity(triangleLimit - remainingTriangles)
        for indices in indicesByPart {
            try Task.checkCancellation()
            for i in stride(from: 0, to: indices.count, by: 3) {
                triangles.append(SIMD3(indices[i], indices[i+1], indices[i+2]))
            }
        }
        var axis = Point.zero; axis[min(2,max(0,axisIndex))] = 1
        return (Body(points:points,weights:weights,triangles:triangles,pivot:pivot,
                     joint:g.nodes[root].name ?? "Joint \(selected)",axis:axis,jointCount:skin.joints.count),selected,partCount,scoped)
    }

    private static func subtreeWeights(_ g: GLTF, attributes: [String:Int], count: Int,
                                       selected: [Bool], remainingSlots: inout Int) throws -> [Float] {
        // Each glTF pair adds four more slots per vertex. Decode one pair at a time,
        // then normalize once so a later set can carry part or all of the weight.
        let channels = attributes.count
        let pairs = channels / 2
        let unpaired = StudioError("Use consecutive JOINTS_n and WEIGHTS_n pairs starting at 0.")
        guard channels.isMultiple(of:2), pairs > 0 else { throw unpaired }
        // Bound repeated reads even when many attributes point to the same accessor.
        guard pairs <= 1024, pairs * 4 * count <= remainingSlots else {
            throw StudioError("Use at most 1,024 skin attribute pairs and 16 million influence slots across the mesh.")
        }
        remainingSlots -= pairs * 4 * count
        // A split vertex can store the same influences in a different order.
        // Don't round away small descendants before the final normalized Float:
        // even a one-ulp difference keeps an otherwise closed seam apart.
        var sums = [Double](repeating:0,count:count)
        var moving = [Double](repeating:0,count:count)
        for set in 0..<pairs {
            try Task.checkCancellation()
            guard let ids = attributes["JOINTS_\(set)"], let values = attributes["WEIGHTS_\(set)"] else { throw unpaired }
            let indices = try g.read(ids,"VEC4",allowed:[5121,5123],expectedCount:count)
            let influence = try g.read(values,"VEC4",allowed:[5121,5123,5126],expectedCount:count,normalizedIntegers:true)
            for i in indices.indices {
                let joint = Int(indices[i]), weight = Double(influence[i])
                guard selected.indices.contains(joint), (0...1).contains(weight) else { throw StudioError("Invalid skin influence.") }
                sums[i/4] += weight
                if selected[joint] { moving[i/4] += weight }
            }
        }
        var weights = [Float]()
        weights.reserveCapacity(count)
        for vertex in sums.indices {
            guard sums[vertex] > 0 else { throw StudioError("Vertex \(vertex) has no bone weight.") }
            weights.append(Float(moving[vertex] / sums[vertex]))
        }
        return weights
    }

    static func demo() -> Body {
        var points: [Point] = [], weights: [Float] = [], indices: [SIMD3<Int>] = []
        let sections = 32, sides = 20
        for r in 0...sections {
            let x = (Float(r) / Float(sections) - 0.5) * 0.46
            let a = abs(x)
            let radius: Float = 0.046 + 0.008 * cos((a - 0.10)*27) - 0.025 * pow(a/0.23,18)
            let w = min(1,max(0,0.5 + x/0.16))
            for j in 0..<sides {
                let angle = Float(j) / Float(sides) * 2 * .pi
                points.append(Point(x,radius * sin(angle),radius * cos(angle)*0.95))
                weights.append(w*w*(3 - 2*w))
                if r > 0 {
                    let l = (r-1)*sides + j, h = (r-1)*sides + (j+1)%sides
                    indices.append(SIMD3(l,l+sides,h+sides))
                    indices.append(SIMD3(l,h+sides,h))
                }
            }
        }
        let top = sections * sides
        for i in 1..<(sides-1) {
            indices.append(SIMD3(0,i,i+1))
            indices.append(SIMD3(top,top+i+1,top+i))
        }
        return Body(points:points,weights:weights,triangles:indices,pivot:.zero,joint:"Elbow",axis:Point(0,0,1))
    }

    /// A nonzero signed tetrahedron sum alone does not prove enclosure.
    /// Weld exact UV/normal seams only when both sides bend together.
    func hasClosedSurface() throws -> Bool {
        var weld = [SIMD4<Float>: Int]()
        var vertex = [Int]()
        vertex.reserveCapacity(points.count)
        for i in points.indices {
            let key = SIMD4<Float>(points[i], weights[i])
            if let existing = weld[key] { vertex.append(existing) }
            else { weld[key] = i; vertex.append(i) }
        }

        // Each directed edge must occur once, paired with its reverse.
        var edges = Set<UInt64>()
        edges.reserveCapacity(3 * triangles.count)
        func edge(_ a: Int, _ b: Int) -> UInt64 { UInt64(a) << 32 | UInt64(b) }
        for (i, t) in triangles.enumerated() {
            if i.isMultiple(of: 4096) { try Task.checkCancellation() }
            let a = vertex[t.x], b = vertex[t.y], c = vertex[t.z]
            if a == b || b == c || c == a { continue }
            guard edges.insert(edge(a,b)).inserted, edges.insert(edge(b,c)).inserted,
                  edges.insert(edge(c,a)).inserted else { return false }
        }
        return !edges.isEmpty && edges.allSatisfy { edges.contains(($0 << 32) | ($0 >> 32)) }
    }

    func volume(_ posed: [Point]) -> Float {
        var sum: Double = 0
        for t in triangles {
            // a · ((b − a) × (c − a)) equals a · (b × c). Form the edges
            // in Double first so small faces survive a large world offset.
            let a = SIMD3<Double>(posed[t.x])
            let ab = SIMD3<Double>(posed[t.y]) - a
            let ac = SIMD3<Double>(posed[t.z]) - a
            sum += simd_dot(a, simd_cross(ab, ac))
        }
        return Float(abs(sum)/6)
    }

    func pose(angle: Float, dq: Bool, correction: [Point]? = nil) -> [Point] {
        let bend = Bend(angle:angle,axis:axis,pivot:pivot)
        return points.indices.map { i in bend.apply(points[i] + (correction?[i] ?? .zero),weight:weights[i],dq:dq) }
    }
}

struct Bend {
    let rotation: simd_quatf
    let pivot: Point
    init(angle: Float, axis: Point, pivot: Point) {
        rotation = simd_quatf(angle:angle,axis:axis)
        self.pivot = pivot
    }
    func blended(_ weight: Float) -> simd_quatf {
        // For a shared pivot, the translation part of the normalized dual quaternion
        // is exactly pivot minus the blended rotation acting on that pivot.
        var v = rotation.vector * weight
        v.w += 1-weight
        return simd_quatf(vector:simd_normalize(v))
    }
    func apply(_ point: Point, weight: Float, dq: Bool) -> Point {
        let x = point - pivot
        if dq { return pivot + blended(weight).act(x) }
        return point + weight * (rotation.act(x) - x)
    }
}

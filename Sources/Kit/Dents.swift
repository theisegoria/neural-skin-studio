import Foundation
import simd

public struct DentContact: Sendable {
    public let position, normal: SIMD3<Float>
    public let depth: Float

    public init(position: SIMD3<Float>,normal: SIMD3<Float>,depth: Float) {
        self.position = position
        self.normal = normal
        self.depth = depth
    }
}

struct DentField: Sendable {
    struct Handle: Sendable { let vertex: Int, normal: Point }
    struct Sample: Sendable { let vertex: Int, displacement: Point }
    struct Result {
        var displacement: [Point]
        var active = 0, merged = 0, rejected = 0
        var accepted = [Int]()
        var patchPairs = 0
    }
    let body: Body
    let elasticPatch: ElasticPatch?
    let bindings: [[(Int,Float)]]
    let nodeCount: Int
    let spacing: Float
    let radius: Float
    let handles: [Handle]
    let responses: [[Sample]]
    let matrix: [Float]
    /// Effective metres per newton along the unit-load mode at calibration depth.
    let compliance: [Float]

    static func surfaceNormals(_ model:Body) -> [Point] {
        var normals = Array(repeating:Point.zero,count:model.points.count)
        var orientation: Float = 0
        for t in model.triangles {
            let a = model.points[t.x], b = model.points[t.y], c = model.points[t.z]
            let n = simd_cross(b-a,c-a)
            orientation += simd_dot(a,n)
            normals[t.x] += n; normals[t.y] += n; normals[t.z] += n
        }
        return normals.map { simd_length_squared($0) > 1e-16
            ? simd_normalize($0)*(orientation < 0 ? -1:1) : .zero }
    }

    init(_ grid: Lattice,_ p: Project,reactions: Bool = false) throws {
        let model = grid.body
        body = model
        elasticPatch = p["elasticDents"] > 0.5 ? ElasticPatch(grid,p) : nil
        bindings = grid.bindings
        nodeCount = grid.nodes.count
        spacing = grid.spacing
        let separation: Float = p["dentDetail"] > 0.5 ? 0.02 : 0.03
        radius = separation
        let region = Int(p["dentRegion"])
        let normals = Self.surfaceNormals(model)
        // A deterministic dart order prevents the vertex ordering from favouring one end.
        var seed: UInt32 = 761
        var order = Array(model.points.indices)
        for i in order.indices.reversed() {
            seed = seed &* 1664525 &+ 1013904223
            order.swapAt(i,Int(seed)%Int(i+1))
        }
        var selected = [Handle]()
        for i in order {
            if (region == 1 && model.weights[i] >= 0.5) || (region == 2 && model.weights[i] < 0.5) { continue }
            let point = model.points[i]
            guard simd_distance(point,model.pivot) >= 0.05, simd_length_squared(normals[i]) > 1e-16,
                  selected.allSatisfy({simd_distance(model.points[$0.vertex],point) >= separation}) else { continue }
            selected.append(Handle(vertex:i,normal:normals[i]))
            if selected.count == 256 { break }
        }
        guard !selected.isEmpty else { throw StudioError("No dent handles outside the joint exclusion zone.") }
        guard model.points.count*selected.count <= 4_000_000 else {
            throw StudioError("Use a smaller region for contact responses.")
        }
        handles = selected
        var fields = [[Sample]]()
        var scales = [Float]()
        var m = Array(repeating:Float.zero,count:selected.count*selected.count)
        for (column,handle) in selected.enumerated() {
            try Task.checkCancellation()
            let field = try grid.linearResponse(handle,p)
            let peak = field.reduce(Float.zero) { max($0,simd_length($1)) }
            let threshold = 0.01*peak
            let scale = -simd_dot(field[handle.vertex],handle.normal)
            guard scale > 1e-12 && peak.isFinite && scale >= threshold else {
                throw StudioError("Unstable rest response. Check material and rig scale.")
            }
            let kept = field.indices.filter { simd_length(field[$0]) >= threshold }
            if reactions { scales.append(try grid.pointCompliance(handle,p)) }
            fields.append(kept.map { Sample(vertex:$0,displacement:field[$0]/scale) })
            for (row,other) in selected.enumerated() where simd_length(field[other.vertex]) >= threshold {
                m[row*selected.count+column] = -simd_dot(field[other.vertex]/scale,other.normal)
            }
        }
        matrix = m
        compliance = scales
        responses = fields
    }

    /// A broad sphere can straddle the joint exclusion zone. In that case find
    /// the deepest eligible sample instead of discarding the entire footprint.
    func contacts(_ colliders: [ExternalCollider],angle: Float,posed: [Point],supported: Bool) -> [(DentContact,ExternalCollider)] {
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        var contacts = [(DentContact,ExternalCollider)]()
        for collider in colliders {
            var depth: Float = 0, index = 0, normal = Point.zero
            for (i,v) in posed.enumerated() {
                let sample = collider.sample(v)
                if -sample.distance > depth && simd_length_squared(sample.gradient) > 1e-12 {
                    depth = -sample.distance; index = i; normal = -simd_normalize(sample.gradient)
                }
            }
            guard depth > 0 else { continue }
            let n = bend.blended(body.weights[index]).inverse.act(normal)
            var contact = DentContact(position:body.points[index],normal:n,depth:min(0.02,depth))
            if supported && handle(for:contact) == nil {
                var best: Float = 0
                for (i,v) in posed.enumerated() {
                    let sample = collider.sample(v)
                    guard -sample.distance > best, simd_length_squared(sample.gradient) > 1e-12 else { continue }
                    let local = bend.blended(body.weights[i]).inverse.act(-simd_normalize(sample.gradient))
                    let candidate = DentContact(position:body.points[i],normal:local,depth:min(0.02,-sample.distance))
                    if handle(for:candidate) != nil { contact = candidate; best = -sample.distance }
                }
            }
            contacts.append((contact,collider))
        }
        return contacts
    }

    /// Pivoted elimination on at most eight constraints. A singular system is rejected.
    static func coefficients(_ matrix: [Float],_ depths: [Float]) throws -> [Float] {
        var a = matrix, d = depths
        let n = d.count
        for i in 0..<n {
            var pivot = i
            for j in (i+1)..<n where abs(a[j*n+i]) > abs(a[pivot*n+i]) { pivot = j }
            guard abs(a[pivot*n+i]) >= 1e-6 else { throw StudioError("Dependent dent constraints.") }
            if pivot != i {
                for k in i..<n { a.swapAt(pivot*n+k,i*n+k) }
                d.swapAt(pivot,i)
            }
            let scale = a[i*n+i]
            for k in i..<n { a[i*n+k] /= scale }
            d[i] /= scale
            for j in 0..<n where i != j {
                let factor = a[j*n+i]
                for k in i..<n { a[j*n+k] -= factor*a[i*n+k] }
                d[j] -= factor*d[i]
            }
        }
        return d
    }

    func handle(for c: DentContact) -> Int? {
        var best = radius*radius, id: Int?
        if c.depth > 0 && c.depth <= 0.02 && simd_distance(c.position,body.pivot) >= 0.05 {
            for (i,h) in handles.enumerated() where simd_dot(h.normal,c.normal) >= 0.5 {
                let d = simd_distance_squared(body.points[h.vertex],c.position)
                if d < best { id = i; best = d }
            }
        }
        return id
    }

    func apply(_ contacts: [DentContact]) throws -> Result {
        var result = Result(displacement:Array(repeating:.zero,count:body.points.count))
        var ids = [Int](), depths = [Float]()
        for (index,c) in contacts.enumerated() {
            guard let id = handle(for:c) else { result.rejected += 1; continue }
            if let j = ids.firstIndex(of:id) {
                depths[j] = max(depths[j],c.depth)
                result.merged += 1
            } else if ids.count < 8 {
                ids.append(id); depths.append(c.depth)
            } else { result.rejected += 1; continue }
            result.accepted.append(index)
        }
        let system = ids.flatMap { i in ids.map { j in matrix[i*handles.count+j] } }
        let weights = try Self.coefficients(system,depths)
        for (i,w) in zip(ids,weights) {
            for sample in responses[i] { result.displacement[sample.vertex] += w*sample.displacement }
        }
        result.active = ids.count
        return result
    }

    func pack(_ model: Correctives) -> Data {
        let base = model.pack(body:body)
        let g = model.dynamics == nil ? 0 : 7876
        var data = Data("NSKN".utf8)
        data.integer(3)
        data.append(base[8..<(base.count-g)])
        data.append(contentsOf:"DENT".utf8)
        data.integer(g); data.integer(handles.count)
        data.integer(responses.reduce(0){$0+$1.count})
        data.floats([radius])
        data.append(base.suffix(g))
        for h in handles {
            data.integer(h.vertex); data.floats([h.normal.x,h.normal.y,h.normal.z])
        }
        var offset = 0
        data.integer(0)
        for row in responses { offset += row.count; data.integer(offset) }
        for row in responses {
            for sample in row {
                data.integer(sample.vertex)
                let d = sample.displacement
                data.floats([d.x,d.y,d.z])
            }
        }
        data.floats(matrix)
        return data
    }
}

extension Lattice {
    /// First-order tangent of the rest-state energy under a unit inward load.
    func linearResponse(_ handle: DentField.Handle,_ p: Project) throws -> [Point] {
        let u = try linearResponseNodes(handle,p)
        return bindings.map { row in row.reduce(Point.zero) { $0+u[$1.0]*$1.1 } }
    }

    func addTangent(_ u: [Point], mu: Float, lambda: Float, gradient: inout [Point]) {
        for tet in tets {
            let v = tet.indices, root = u[v.x]
            let du = Matrix(columns:(u[v.y]-root,u[v.z]-root,u[v.w]-root))*tet.inv
            let tr = du.columns.0.x+du.columns.1.y+du.columns.2.z
            var stress = (du+du.transpose)*mu
            stress.columns.0.x += lambda*tr
            stress.columns.1.y += lambda*tr
            stress.columns.2.z += lambda*tr
            let (a,b,c) = ((stress*tet.inv.transpose)*(tet.volume*tet.gain)).columns
            gradient[v.x] -= a+b+c; gradient[v.y] += a
            gradient[v.z] += b; gradient[v.w] += c
        }
    }

    func linearResponseNodes(_ handle: DentField.Handle,_ p: Project) throws -> [Point] {
        let young = Float(p["stiffness"])*1000, nu = Float(p["poisson"])
        let mu = young/(2*(1+nu)), lambda = young*nu/((1+nu)*(1-2*nu))
        let gain = Float(p.values["gradient"] ?? 0.75)
        var u = [Point](repeating:.zero,count:nodes.count)
        let scale = spacing*spacing/(lambda+mu)
        for iteration in 0..<24 {
            if iteration.isMultiple(of:8) { try Task.checkCancellation() }
            var gradient = [Point](repeating:.zero,count:nodes.count)
            for (v,w) in bindings[handle.vertex] { gradient[v] += handle.normal*w }
            addTangent(u,mu:mu,lambda:lambda,gradient:&gradient)
            for i in u.indices {
                let tether = 0.08 + gain*abs(2*weights[i]-1)
                u[i] -= (gradient[i]*(scale/mass[i])+u[i]*tether)*(0.046/max(1,gains[i]))
            }
        }
        return u
    }
}

extension DentField {
    func pose(_ angle: Float,_ delta: [Point],_ colliders: [ExternalCollider],
              refine: Bool = true, useElastic: Bool = true) throws -> ([Point],Result) {
        let base = body.pose(angle:angle,dq:true,correction:delta)
        let patch = refine && colliders.count <= 8 && colliders.allSatisfy { $0.kind == .sphere || $0.kind == .capsule }
        let pairs = contacts(colliders,angle:angle,posed:base,supported:patch)
        var result = try apply(pairs.map(\.0))
        guard result.active > 0 else { return (base,result) }
        if patch {
            let probes = result.accepted.map { pairs[$0].1 }
            if useElastic, let elasticPatch {
                try elasticPatch.refine(probes,base,angle,&result)
            } else {
                refinePatches(probes,base,angle,&result)
            }
        }
        let combined = zip(delta,result.displacement).map { $0+$1 }
        return (body.pose(angle:angle,dq:true,correction:combined),result)
    }

    /// Local regularized projection on the precomputed surface embedding. No
    /// tetrahedra, material solve or calls to the nonlinear reference at runtime.
    /// A capsule is treated as a sphere centred on the nearest point of its axis, found
    /// again at every update. `axis` is zero for a sphere and `span` is |axis|².
    private func refinePatches(_ probes: [ExternalCollider],_ base: [Point],_ angle: Float,_ result: inout Result) {
        var pairs = [(vertex: Int, offset: Point, radius: Float, axis: Point, span: Float)]()
        var nodes = [Int]()
        var touched = [Bool](repeating:false,count:nodeCount)
        for probe in probes {
            guard let r = probe.radius else { continue }
            var axis = Point.zero, span: Float = 0
            if probe.kind == .capsule, let end = probe.end {
                axis = end-probe.center
                span = simd_length_squared(axis)
            }
            for (i,p) in base.enumerated() {
                if span > 0 {
                    var q = p-probe.center
                    q -= axis*min(1,max(0,simd_dot(q,axis)/span))
                    guard simd_length(q) < r else { continue }
                } else {
                    guard simd_distance_squared(p,probe.center) < r*r else { continue }
                }
                pairs.append((i,p-probe.center,r,axis,span))
                for (j,w) in bindings[i] where w > 0 && !touched[j] {
                    touched[j] = true
                    nodes.append(j)
                }
            }
        }
        result.patchPairs = pairs.count
        var offset = [Point](repeating:.zero,count:nodeCount)
        var sums = [SIMD4<Float>](repeating:.zero,count:nodeCount)
        let limit = spacing*0.12
        for _ in 0..<10 {
            for j in nodes { sums[j] = .zero }
            for pair in pairs {
                let row = bindings[pair.vertex]
                var q = pair.offset
                for (j,w) in row { q += offset[j]*w }
                if pair.span > 0 { q -= pair.axis*min(1,max(0,simd_dot(q,pair.axis)/pair.span)) }
                let distance = simd_length(q)
                guard distance < pair.radius else { continue }
                let normal = distance > 1e-8 ? q/distance : Point(0,1,0)
                let push = SIMD4<Float>(normal*min(pair.radius-distance,0.02),1)
                for (j,w) in row { sums[j] += push*w }
            }
            for j in nodes {
                let s = sums[j]
                var step = (Point(s.x,s.y,s.z)-offset[j]*0.042)/(s.w+0.30)
                let magnitude = simd_length(step)
                if magnitude > limit { step *= limit/magnitude }
                offset[j] += step
                let length = simd_length(offset[j])
                if length > 0.02 { offset[j] *= 0.02/length }
            }
        }
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        for (i,row) in bindings.enumerated() {
            var shift = Point.zero, coverage: Float = 0
            for (j,w) in row where touched[j] {
                shift += offset[j]*w
                coverage += w
            }
            guard coverage > 0 else { continue }
            // The point field carries deformation beyond the patch and through
            // the uncovered fraction of each boundary vertex's stencil.
            result.displacement[i] *= max(0,1-coverage)
            result.displacement[i] += bend.blended(body.weights[i]).inverse.act(shift)
        }
    }
}

extension Engine {
    /// One hundred seeded poses of one to four capsules, 30 mm in radius with 50 mm between
    /// end centres, lying along the limb at 1 to 20 mm. Written for `Runtime/check_dents.c`:
    /// "CDP1", the vertex count and cell size, then per pose the angle, the capsule count,
    /// centre, radius and end of each capsule, the posed vertices and the displacement.
    static func capsuleVectors(_ p: Project,_ lattice: Lattice,_ model: Correctives,to url: URL,
                               seed initialSeed: UInt32) throws -> [String:Double] {
        let field = try cache.dents(lattice,p)
        let body = lattice.body
        var data = Data("CDP1".utf8)
        data.integer(body.points.count)
        data.floats([lattice.spacing])
        var seed = initialSeed
        var active = 0, rejected = 0, pairs = 0
        for i in 0..<100 {
            try Task.checkCancellation()
            seed = seed &* 1664525 &+ 1013904223
            let angle = Float(seed%136)*Float.pi/180
            let correction = model.predict(angle:angle)
            let base = body.pose(angle:angle,dq:true,correction:correction)
            let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
            let depth = Float(1 + (i*7)%20)*0.001
            var colliders = [ExternalCollider]()
            for j in 0...((i/5)%4) {
                seed = seed &* 1664525 &+ 1013904223
                let h = field.handles[Int(seed)%field.handles.count]
                let turn = bend.blended(body.weights[h.vertex])
                let along = turn.act(Point(1,0,0))*0.025
                let centre = base[h.vertex]+turn.act(h.normal)*(0.030-depth)
                colliders.append(ExternalCollider(name:"Probe \(j)",kind:.capsule,center:centre-along,
                                                  radius:0.030,end:centre+along))
            }
            let (_,response) = try field.pose(angle,correction,colliders)
            data.floats([angle])
            data.integer(colliders.count)
            for c in colliders {
                guard let radius = c.radius, let end = c.end else { continue }
                data.floats([c.center.x,c.center.y,c.center.z,radius,end.x,end.y,end.z])
            }
            for v in base { data.floats([v.x,v.y,v.z]) }
            for v in response.displacement { data.floats([v.x,v.y,v.z]) }
            active += response.active; rejected += response.rejected; pairs += response.patchPairs
        }
        try data.write(to:url,options:.atomic)
        return ["capsuleActive":Double(active),"capsuleRejected":Double(rejected),"capsulePairs":Double(pairs)]
    }

    static func checkDents(_ p: Project,_ lattice: Lattice,_ model: Correctives,vectors: URL?,
                           patches: URL? = nil,capsules: URL? = nil,seed initialSeed: UInt32 = 761) throws -> String {
        let field = try cache.dents(lattice,p)
        let body = lattice.body
        let inputs = field.handles.prefix(8).enumerated().map { i,h in
            DentContact(position:body.points[h.vertex],normal:h.normal,depth:Float(i+1)*0.001)
        }
        let witness = try field.apply(inputs)
        if let vectors {
            var data = Data()
            for v in witness.displacement { data.floats([v.x,v.y,v.z]) }
            try data.write(to:vectors,options:.atomic)
        }
        let start = Date()
        var checksum: Float = 0
        for i in 0..<500 {
            let response = try field.apply(inputs)
            checksum += response.displacement[i%body.points.count].x
        }
        let latency = -start.timeIntervalSinceNow*2000
        var result = [String:Double]()
        let extra = field.pack(model).count-model.pack(body:body).count
        result["addedBytes"] = Double(extra)
        result["bytesPerHandle"] = Double(extra)/Double(field.handles.count)
        result["handles"] = Double(field.handles.count)
        result["timedContacts"] = Double(inputs.count)
        result["cpuMicroseconds"] = latency
        result["checksum"] = Double(checksum)
        let neutral = model.predict(angle:0)
        let probes = field.handles.prefix(8).enumerated().map { i,h in
            ExternalCollider(name:"Timing \(i)",kind:.sphere,
                             center:body.points[h.vertex]+neutral[h.vertex]+h.normal*0.025,radius:0.035)
        }
        let timed = try field.pose(0,neutral,probes)
        let patchStart = Date()
        var patchChecksum: Float = 0
        for i in 0..<100 {
            let pose = try field.pose(0,neutral,probes)
            patchChecksum += pose.0[i%body.points.count].x
        }
        result["spherePoseMicroseconds"] = -patchStart.timeIntervalSinceNow*10_000
        result["spherePoseChecksum"] = Double(patchChecksum)
        result["timedSpherePairs"] = Double(timed.1.patchPairs)
        result["timedSphereHandles"] = Double(timed.1.active)
        result["seed"] = Double(initialSeed)
        var vectorsData = Data("SDP1".utf8)
        vectorsData.integer(body.points.count)
        vectorsData.floats([lattice.spacing])
        var samples = [String:[Float]](), seed = initialSeed
        var active = 0, rejected = 0
        for i in 0..<100 {
            try Task.checkCancellation()
            seed = seed &* 1664525 &+ 1013904223
            let angle = Float(seed%136)*Float.pi/180
            let correction = model.predict(angle:angle)
            let base = body.pose(angle:angle,dq:true,correction:correction)
            let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
            let depth = Float(1 + (i*7)%20)*0.001
            var colliders = [ExternalCollider]()
            for j in 0...((i/5)%4) {
                seed = seed &* 1664525 &+ 1013904223
                let h = field.handles[Int(seed)%field.handles.count]
                let n = bend.blended(body.weights[h.vertex]).act(h.normal)
                let center = base[h.vertex]+n*(0.035-depth)
                colliders.append(ExternalCollider(name:"Probe \(j)",kind:.sphere,center:center,radius:0.035))
            }
            var test = p
            test.clearColliders()
            test.contactCases = colliders
            let reference = try solve(lattice,test,angle,external:true)
            let (pointOnly,_) = try field.pose(angle,correction,colliders,refine:false)
            let (predicted,response) = try field.pose(angle,correction,colliders)
            if patches != nil {
                vectorsData.floats([angle])
                vectorsData.integer(colliders.count)
                for c in colliders { vectorsData.floats([c.center.x,c.center.y,c.center.z,c.radius!]) }
                for v in base { vectorsData.floats([v.x,v.y,v.z]) }
                for v in response.displacement { vectorsData.floats([v.x,v.y,v.z]) }
            }
            active += response.active; rejected += response.rejected
            for v in predicted.indices {
                let error = simd_distance(reference.vertices[v],predicted[v])
                let old = simd_distance(reference.vertices[v],pointOnly[v])
                samples["pointAll",default:[]].append(old)
                samples["all",default:[]].append(error)
                samples[depth <= 0.01001 ? "shallow":"deep",default:[]].append(error)
                samples[simd_distance(body.points[v],body.pivot) < 0.08 ? "nearJoint":"away",default:[]].append(error)
                if colliders.contains(where: { $0.sample(base[v]).distance < 0 }) {
                    samples["pointContact",default:[]].append(old)
                    samples["contact",default:[]].append(error)
                    samples[depth <= 0.01001 ? "shallowContact":"deepContact",default:[]].append(error)
                }
            }
        }
        if let patches { try vectorsData.write(to:patches,options:.atomic) }
        if let capsules {
            result.merge(try capsuleVectors(p,lattice,model,to:capsules,seed:initialSeed)) { _,new in new }
        }
        result["contactSamples"] = Double(samples["contact"]?.count ?? 0)
        result["active"] = Double(active); result["rejected"] = Double(rejected)
        for (key,values) in samples {
            result[key+"MeanMeters"] = values.reduce(0.0) { $0 + Double($1) }/Double(values.count)
            result[key+"P95Meters"] = Double(values.sorted()[values.count*95/100])
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(result),as:UTF8.self)
    }
}

/// A short, rest-space elasticity solve around the current footprint. The
/// undented pose stays fixed. This is independent of the offline minimizer.
struct ElasticPatch: Sendable {
    let grid: Lattice
    let shear, attachment: Float

    init(_ grid: Lattice,_ project: Project) {
        self.grid = grid
        // Divide the stable Neo-Hookean stress by K = lambda + mu.
        shear = 1 - 2*Float(project["poisson"])
        attachment = Float(project.values["gradient"] ?? 0.75)
    }

    private struct Pair {
        let vertex: Int, offset: Point, axis: Point, span: Float, radius: Float
        var multiplier: Float = 0
    }

    private func bounded(_ x: Point,_ radius: Float) -> Point {
        let length = simd_length(x)
        return length > radius ? x*(radius/length) : x
    }

    func refine(_ probes: [ExternalCollider],_ base: [Point],_ angle: Float,
                _ result: inout DentField.Result) throws {
        let body = grid.body, h = grid.spacing
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        var pairs = [Pair]()
        var active = Array(repeating:false,count:grid.nodes.count)
        for probe in probes {
            guard let radius = probe.radius else { continue }
            let axis = (probe.end ?? probe.center)-probe.center
            let span = simd_length_squared(axis)
            for (i,p) in base.enumerated() {
                let q = p-probe.center
                let t = span > 0 ? min(1,max(0,simd_dot(q,axis)/span)) : 0
                guard simd_length_squared(q-t*axis) < radius*radius else { continue }
                // Freeze only the skinning rotation. The nearest point along
                // the capsule and the contact normal change at each step.
                let inverse = bend.blended(body.weights[i]).inverse
                pairs.append(Pair(vertex:i,offset:inverse.act(q),axis:inverse.act(axis),span:span,radius:radius))
                for (j,w) in grid.bindings[i] where w > 0 { active[j] = true }
            }
        }
        result.patchPairs = pairs.count
        guard !pairs.isEmpty else { return }

        // The first ring supports the embedded samples. A second ring allows
        // lateral expansion instead of clamping the tissue right at the pad.
        var elements = [Tet]()
        for ring in 1...2 {
            var next = active
            for tet in grid.tets {
                let v = tet.indices
                guard active[v.x] || active[v.y] || active[v.z] || active[v.w] else { continue }
                if ring == 2 { elements.append(tet) }
                for k in 0..<4 { next[v[k]] = true }
            }
            active = next
        }
        let ids = active.indices.filter { active[$0] }
        var mass = [Float](repeating:0,count:active.count)
        var stiffness = mass
        for tet in elements {
            for k in 0..<4 {
                let j = tet.indices[k]
                mass[j] += 1/24
                stiffness[j] += max(1,tet.gain)/24
            }
        }
        var shift = [Point](repeating:.zero,count:active.count)
        var velocity = shift, force = shift, diagonal = mass
        let stepLimit = 0.12*h
        for iteration in 0..<40 {
            if iteration.isMultiple(of:8) { try Task.checkCancellation() }
            for j in ids {
                let tether = 0.08 + attachment*abs(2*grid.weights[j]-1)
                force[j] = -shift[j]*(mass[j]*tether)
                diagonal[j] = 16*stiffness[j]
            }
            for tet in elements {
                let v = tet.indices, root = shift[v.x]
                let f = matrix_identity_float3x3 + Matrix(columns:(shift[v.y]-root,shift[v.z]-root,shift[v.w]-root))*tet.inv
                let (a,b,c) = f.columns, bc = simd_cross(b,c)
                let pressure = simd_dot(a,bc)-1-shear
                let stress = f*shear + Matrix(columns:(bc,simd_cross(c,a),simd_cross(a,b)))*pressure
                let (x,y,z) = ((stress*tet.inv.transpose)*(tet.gain*h*h/6)).columns
                force[v.x] += x+y+z
                force[v.y] -= x
                force[v.z] -= y
                force[v.w] -= z
            }
            for i in pairs.indices {
                let pair = pairs[i], row = grid.bindings[pair.vertex]
                var q = pair.offset
                for (j,w) in row { q += shift[j]*w }
                if pair.span > 0 { q -= pair.axis*min(1,max(0,simd_dot(q,pair.axis)/pair.span)) }
                let distance = simd_length(q), gap = pair.radius-distance
                let depth = min(0.02,gap+pair.multiplier)
                // Warm up the nonlinear solve before accumulating pressure.
                if iteration >= 11 && iteration%4 == 3 {
                    pairs[i].multiplier = max(0,pair.multiplier+0.45*gap)
                }
                guard depth > 0 else { continue }
                let push = (distance > 1e-8 ? q/distance : Point(0,1,0))*depth
                for (j,w) in row {
                    force[j] += push*(16*w)
                    diagonal[j] += 16*w
                }
            }
            for j in ids {
                velocity[j] = bounded(force[j]/diagonal[j]+0.65*velocity[j],stepLimit)
                shift[j] = bounded(shift[j]+velocity[j],0.027)
            }
        }
        for (i,row) in grid.bindings.enumerated() {
            var u = Point.zero, coverage: Float = 0
            for (j,w) in row where active[j] {
                u += shift[j]*w
                coverage += w
            }
            if coverage > 0 {
                result.displacement[i] = bounded(u+result.displacement[i]*max(0,1-coverage),0.02)
            }
        }
    }
}

import Foundation
import simd

private typealias Cell = SIMD3<Int32>
struct Tet: Sendable {
    let indices: SIMD4<Int>
    let inv: Matrix
    let volume: Float
    var gain: Float = 1
    init(_ indices: SIMD4<Int>, _ x: [Point]) {
        self.indices = indices
        let a = x[indices.x]
        let rest = Matrix(columns:(x[indices.y]-a,x[indices.z]-a,x[indices.w]-a))
        inv = rest.inverse
        volume = abs(rest.determinant) / 6
    }
}

struct Solution: Sendable {
    let vertices: [Point]
    let positions: [Point]
    let energy: Float
    let volume: Float
    let correction: [Point]
    let contact: ContactReport?
}

struct Lattice: Sendable {
    let body: Body
    let nodes: [Point]
    let weights: [Float]
    let tets: [Tet]
    let bindings: [[(Int,Float)]]
    let mass: [Float]
    let gains: [Float]
    let spacing: Float
    var count: Int { tets.count }

    init(_ body: Body, spacing: Float, project: Project? = nil) throws {
        guard (0.005...0.25).contains(spacing) else { throw StudioError("Invalid lattice spacing.") }
        self.body = body
        self.spacing = spacing
        func cell(_ p: Point) -> Cell {
            let q = p / spacing
            return Cell(Int32(floor(q.x)),Int32(floor(q.y)),Int32(floor(q.z)))
        }
        let corners = (0..<8).map { Cell(Int32($0 & 1), Int32(($0>>1)&1), Int32(($0>>2)&1)) }
        var occupied = Set(body.points.map(cell))
        // Fill vertical spans of the sampled shell. This keeps memory proportional
        // to occupied columns instead of allocating the complete world grid.
        var columns: [SIMD2<Int32>: (Int32,Int32)] = [:]
        for c in occupied {
            let key = SIMD2(c.x,c.y)
            let z = columns[key] ?? (c.z,c.z)
            columns[key] = (min(z.0,c.z),max(z.1,c.z))
        }
        for (key,span) in columns {
            guard span.1-span.0 <= 256 else { throw StudioError("Increase cell size or crop to one body region.") }
            for z in span.0...span.1 { occupied.insert(Cell(key.x,key.y,z)) }
            if occupied.count > 10_000 { throw StudioError("More than 10,000 cells. Increase cell size or isolate a joint.") }
        }
        var indices = [Cell:Int](), nodes = [Point](), tets = [Tet]()
        var mass = [Float]()
        let ordered = occupied.sorted { ($0.x,$0.y,$0.z) < ($1.x,$1.y,$1.z) }
        for c in ordered {
            var v = [Int]()
            for d in corners {
                let q = c &+ d
                if indices[q] == nil { indices[q] = nodes.count; nodes.append(Point(q)*spacing); mass.append(0) }
                v.append(indices[q]!)
            }
            for (b,c) in [(1,3),(3,2),(2,6),(6,4),(4,5),(5,1)] {
                let tet = Tet(SIMD4(v[0],v[b],v[c],v[7]), nodes)
                tets.append(tet)
                for k in 0..<4 { mass[tet.indices[k]] += tet.volume / 4 }
            }
        }
        var bindings = [[(Int,Float)]]()
        var weights = [Float](repeating:0,count:nodes.count)
        var weightSum = weights
        for (i,p) in body.points.enumerated() {
            let c = cell(p)
            let t = p / spacing - Point(c)
            var entries = [(Int,Float)]()
            for q in corners {
                let j = indices[c &+ q]!
                let wx = q.x == 0 ? 1-t.x : t.x
                let wy = q.y == 0 ? 1-t.y : t.y
                let wz = q.z == 0 ? 1-t.z : t.z
                let w = max(0,wx*wy*wz)
                entries.append((j,w))
                weights[j] += w*body.weights[i]
                weightSum[j] += w
            }
            bindings.append(entries)
        }
        for i in nodes.indices where weightSum[i] > 0 { weights[i] /= weightSum[i] }
        try Self.fillInteriorWeights(indices, weights:&weights, support:&weightSum)
        let painted = nodes.indices.map { project?.stiffness(at:nodes[$0],weight:weights[$0]) ?? 1 }
        for i in tets.indices {
            let v = tets[i].indices
            tets[i].gain = (painted[v.x]+painted[v.y]+painted[v.z]+painted[v.w])*0.25
        }
        self.gains = painted
        self.nodes = nodes; self.weights = weights; self.mass = mass
        self.tets = tets; self.bindings = bindings
    }

    /// A filled column can span 257 cells. Visit each missing node once,
    /// publishing a complete layer before using its values in the next one.
    private static func fillInteriorWeights(_ indices: [Cell:Int], weights: inout [Float],
                                            support: inout [Float]) throws {
        guard support.contains(0) else { return }
        let offsets: [Cell] = [Cell(1,0,0),Cell(-1,0,0),Cell(0,1,0),Cell(0,-1,0),Cell(0,0,1),Cell(0,0,-1)]
        // Positive support is a known value (including a stationary weight of
        // zero). Mark queued nodes with -1 so neighbours cannot add them twice.
        var layer = [(Cell,Int)](), next = [(Cell,Int)]()
        for (cell,i) in indices where support[i] == 0 {
            for offset in offsets {
                if let j = indices[cell &+ offset], support[j] > 0 {
                    support[i] = -1
                    layer.append((cell,i))
                    break
                }
            }
        }
        while !layer.isEmpty {
            try Task.checkCancellation()
            next.removeAll(keepingCapacity:true)
            for (cell,i) in layer {
                var sum: Float = 0, count = 0
                // Always sum in the same axis order, including ties between
                // two fronts. Queued neighbours cannot affect the result.
                for offset in offsets {
                    let neighbour = cell &+ offset
                    guard let j = indices[neighbour] else { continue }
                    if support[j] > 0 {
                        sum += weights[j]
                        count += 1
                    } else if support[j] == 0 {
                        support[j] = -1
                        next.append((neighbour,j))
                    }
                }
                weights[i] = sum / Float(count)
            }
            for (_,i) in layer { support[i] = 1 }
            swap(&layer,&next)
        }
    }

    enum Support { case skeleton, fixedBlockBase }

    func solve(angle: Float, young: Float, poisson: Float, gravity: Float, iterations: Int,
               selfContact: Bool = false, gradientStrength: Float = 0.75,
               colliders: [ExternalCollider] = [], support: Support = .skeleton) throws -> Solution {
        // An independent indentation benchmark has no skeleton. Clamp its lowest nodal
        // plane and leave the interior free. All character solves retain their attachment.
        let baseZ = support == .fixedBlockBase ? nodes.map(\.z).min() : nil
        let mu = young / (2*(1+poisson))
        let lambda = young*poisson / ((1+poisson)*(1-2*poisson))
        let k = lambda + mu
        let bend = Bend(angle: angle,axis: body.axis,pivot:body.pivot)
        let target = nodes.indices.map { bend.apply(nodes[$0],weight:weights[$0],dq:true) }
        let base = body.pose(angle:angle,dq:true)
        try ExternalCollider.validate(colliders)
        for collider in colliders { try collider.checkPlacement(base,body.triangles) }
        let areas = colliders.isEmpty ? [] : vertexAreas()
        var diagonal = [Float](repeating:0,count:nodes.count)
        var contact: ContactReport?
        var x = target
        var energy: Float = 0, volume: Float = 0
        var gradient = [Point](repeating:.zero,count:nodes.count)
        for iteration in 0...iterations {
            try Task.checkCancellation()
            for i in nodes.indices { gradient[i] = .zero }
            energy = 0; volume = 0
            for tet in tets {
                let v = tet.indices, a = x[v.x]
                let f = Matrix(columns:(x[v.y]-a,x[v.z]-a,x[v.w]-a)) * tet.inv
                let (u,b,c) = f.columns
                let crossBC = simd_cross(b,c)
                let j = simd_dot(u,crossBC)
                let d = j-1
                // Stable compressible Neo-Hookean. No log(J) or inverse of deformed F.
                let i1 = simd_length_squared(u)+simd_length_squared(b)+simd_length_squared(c)
                energy += tet.volume * tet.gain * (0.5*mu*(i1-3) - mu*d + 0.5*k*d*d)
                volume += tet.volume*j
                if iteration == iterations { continue }
                let cof = Matrix(columns:(crossBC,simd_cross(c,u),simd_cross(u,b)))
                let stress = f * mu + cof * (k*d-mu)
                let df = (stress * tet.inv.transpose) * (tet.volume*tet.gain)
                let (aa,bb,cc) = df.columns
                gradient[v.y] += aa; gradient[v.z] += bb; gradient[v.w] += cc
                gradient[v.x] -= aa+bb+cc
            }
            if !colliders.isEmpty {
                for i in nodes.indices { diagonal[i] = 0 }
                let surface = bindings.enumerated().map { i,entries in
                    var delta = Point.zero
                    for (j,w) in entries { delta += (x[j]-target[j])*w }
                    return base[i]+delta
                }
                let loads = externalContact(colliders,areas,young:young,surface:surface,gradient:&gradient,diagonal:&diagonal)
                energy += loads.energyJoules
                contact = loads
            }
            if iteration == iterations { break }
            for i in nodes.indices {
                let w = weights[i]
                if let baseZ, nodes[i].z == baseZ { continue }
                let tether = baseZ == nil ? 0.08 + gradientStrength * abs(2*w-1) : 0
                let weight = Point(0,gravity*1000,0)
                let force = (gradient[i] / mass[i] + weight) * (spacing*spacing/k)
                var divisor = max(1,gains[i])
                if diagonal[i] > 0 { divisor += 0.046*diagonal[i]*spacing*spacing/(k*mass[i]) }
                var step = (force + (x[i]-target[i])*tether) * (0.046 / divisor)
                let distance = simd_length(step)
                if distance > spacing*0.12 { step *= spacing*0.12/distance }
                x[i] -= step
            }
            if selfContact && angle > 0.9 && iteration.isMultiple(of: 2) {
                let corrections = contactCorrections(x)
                for i in x.indices { x[i] += corrections[i] }
            }
        }
        var correction = [Point](), surface = [Point]()
        for (i,entries) in bindings.enumerated() {
            var delta = Point.zero
            for (j,w) in entries { delta += (x[j]-target[j])*w }
            surface.append(base[i]+delta)
            correction.append(bend.blended(body.weights[i]).inverse.act(delta))
        }
        guard energy.isFinite && volume.isFinite else { throw StudioError("Solver did not converge. Reduce the bend or change the lattice spacing.") }
        let rest = mass.reduce(0,+)
        return Solution(vertices:surface,positions:x,energy:energy/rest,volume:volume/rest,correction:correction,contact:contact)
    }
}

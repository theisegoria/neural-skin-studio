import Foundation
import simd

/// A short, rest-space elasticity solve around the current footprint. The
/// undented pose stays fixed. This is independent of the offline minimizer.
struct ElasticPatch: Sendable {
    let grid: Lattice
    let shear, attachment: Float

    init(_ grid: Lattice,_ project: Project) {
        self.grid = grid
        // Divide the stable Neo-Hookean stress by K = lambda + mu.
        shear = 1 - 2*Float(project["poisson"])
        attachment = Float(max(0,min(2,project.values["gradient"] ?? 0.75)))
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
            let axis = probe.kind == .capsule ? (probe.end ?? probe.center)-probe.center : .zero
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

extension ElasticPatch {
    /// FNV-1a guards against accidental swaps and damaged tables. The host
    /// should still validate all dimensions and fields before using a table.
    private static func hash(_ bytes: Data, initial: UInt64 = 14695981039346656037) -> UInt64 {
        bytes.reduce(initial) { ($0 ^ UInt64($1)) &* 1099511628211 }
    }

    func packed(for model: Data) throws -> Data {
        var header = Data("NSKP".utf8), payload = Data()
        header.integer(1)
        header.integer(grid.body.points.count)
        header.integer(grid.nodes.count)
        header.integer(grid.tets.count)
        header.floats([grid.spacing,shear])
        header.integer(model.count)
        func appendDigest(_ x: UInt64) {
            header.integer(Int(x & 0xffffffff))
            header.integer(Int(x >> 32))
        }
        appendDigest(Self.hash(model))
        payload.reserveCapacity(64*grid.bindings.count+4*grid.nodes.count+56*grid.tets.count)
        for row in grid.bindings {
            for (index,weight) in row {
                payload.integer(index)
                payload.floats([weight])
            }
        }
        payload.floats(grid.weights.map { 0.08 + attachment*abs(2*$0-1) })
        for (i,tet) in grid.tets.enumerated() {
            if i.isMultiple(of:1024) { try Task.checkCancellation() }
            for k in 0..<4 { payload.integer(tet.indices[k]) }
            for k in 0..<3 {
                let v = tet.inv[k]
                payload.floats([v.x,v.y,v.z])
            }
            payload.floats([tet.gain])
        }
        appendDigest(Self.hash(payload,initial:Self.hash(header)))
        header.append(payload)
        return header
    }
}

extension Engine {
    /// Publish the model and its table together. Never replace an existing output.
    static func exportElastic(_ project: Project, to url: URL, reactions: Bool = false) throws {
        let fm = FileManager.default
        guard !fm.fileExists(atPath:url.path) else { throw StudioError("Choose a new directory for the elastic model.") }
        var p = project
        p["dents"] = 1
        p["elasticDents"] = 1
        let (grid,trained) = try cache.read(p,train:true)
        guard let trained else { throw StudioError("Training did not produce a model.") }
        let model = try reactions ? DentCoupling(grid:grid,project:p).pack(trained) : cache.dents(grid,p).pack(trained)
        let companion = try ElasticPatch(grid,p).packed(for:model)
        let stage = url.deletingLastPathComponent().appendingPathComponent(".elastic-\(UUID().uuidString)",isDirectory:true)
        try fm.createDirectory(at:stage,withIntermediateDirectories:false)
        do {
            try model.write(to:stage.appendingPathComponent("Skin.nskinmodel"))
            try companion.write(to:stage.appendingPathComponent("Skin.nskinpatch"))
            try Task.checkCancellation()
            try fm.moveItem(at:stage,to:url)
        } catch {
            try? fm.removeItem(at:stage)
            throw error
        }
    }
}

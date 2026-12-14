import Foundation
import simd

extension Project {
    mutating func enablePosedDents() {
        self["guardedTraining"] = 1
        self["elasticDents"] = 1
        self["posedDents"] = 1
        self["guardFolds"] = 0
    }

    mutating func enableFoldCheck() {
        enablePosedDents()
        self["guardFolds"] = 1
    }

    func elasticPoses(_ model: Correctives) -> LatticePoses? {
        guard self["posedDents"] > 0.5, self["elasticDents"] > 0.5, var poses = model.latticePoses else { return nil }
        poses.guardFolds = self["guardFolds"] > 0.5
        return poses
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
    /// A single accepted probe covers both sides of the hinge, beyond the
    /// study's 80 mm remote-cover radius, and exceeds the surface budget.
    func foldedProbes(_ probes: [ExternalCollider],_ base: [Point]) -> [ExternalCollider] {
        let body = grid.body
        return probes.filter { probe in
            var deepest: Float = 0, anchor = 0
            for i in base.indices {
                let depth = -probe.sample(base[i]).distance
                if depth > deepest { deepest = depth; anchor = i }
            }
            guard deepest > 0.02 else { return false }
            return base.indices.contains { i in
                (body.weights[i]-0.5)*(body.weights[anchor]-0.5) < 0 &&
                simd_distance(body.points[i],body.points[anchor]) > 0.08 &&
                probe.sample(base[i]).distance < 0
            }
        }
    }

    /// Compare directions in rest space. The same rotation takes both
    /// displacements into the current pose, preserving dot products.
    func compareDirections(_ folded: [ExternalCollider],_ base: [Point],
                           _ posed: [Point],_ rest: [Point]) -> (opposed: Bool, peak: Float) {
        var opposed = false, peak: Float = 0
        for i in base.indices where folded.contains(where:{ $0.sample(base[i]).distance < 0 }) {
            peak = max(peak,simd_distance(posed[i],rest[i]))
            if simd_dot(posed[i],rest[i]) < 0 && simd_length(posed[i]) > 0.003 && simd_length(rest[i]) > 0.003 {
                opposed = true
            }
        }
        return (opposed,peak)
    }

    /// Evaluate incremental stress in the current world-space pose. The
    /// unloaded equilibrium includes gravity and skeletal attachment. Their
    /// constant terms cancel when subtracting the unloaded nodal forces.
    func refinePosed(_ probes: [ExternalCollider],_ base: [Point],_ angle: Float,
                     _ poses: LatticePoses,_ result: inout DentField.Result) throws {
        let body = grid.body, h = grid.spacing
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        let rest = poses.sample(angle)
        guard rest.count == grid.nodes.count else { throw StudioError("Lattice topology mismatch.") }
        var pairs = [Pair]()
        var active = Array(repeating:false,count:grid.nodes.count)
        for probe in probes {
            guard let radius = probe.radius else { continue }
            let axis = probe.kind == .capsule ? (probe.end ?? probe.center)-probe.center : .zero
            let span = simd_length_squared(axis)
            for (i,p) in base.enumerated() {
                let q = p-probe.center
                let t = span > 0 ? min(1,max(0,simd_dot(q,axis)/span)) : 0
                let gap = simd_length(q-t*axis)-radius
                guard gap < 0.02 else { continue }
                // Keep nearby samples as unilateral constraints. The surface
                // may slide into them as the attached tissue spreads.
                pairs.append(Pair(vertex:i,offset:q,axis:axis,span:span,radius:radius))
                if gap < 0 {
                    result.patchPairs += 1
                    for (j,w) in grid.bindings[i] where w > 0 { active[j] = true }
                }
            }
        }
        guard result.patchPairs > 0 else { return }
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
        var stiffness = mass, diagonal = mass
        for tet in elements {
            for k in 0..<4 {
                let j = tet.indices[k]
                mass[j] += 1/24
                stiffness[j] += max(1,tet.gain)/24
            }
        }
        var shift = [Point](repeating:.zero,count:active.count)
        var velocity = shift, force = shift, preload = shift
        let stepLimit = 0.12*h
        for iteration in -1..<96 {
            if iteration.isMultiple(of:8) { try Task.checkCancellation() }
            for j in ids {
                let tether = 0.08 + attachment*abs(2*grid.weights[j]-1)
                force[j] = preload[j]-shift[j]*(mass[j]*tether)
                diagonal[j] = 16*stiffness[j]
            }
            for tet in elements {
                let v = tet.indices
                let root = rest[v.x]+shift[v.x]
                let f = Matrix(columns:(rest[v.y]+shift[v.y]-root,rest[v.z]+shift[v.z]-root,
                                        rest[v.w]+shift[v.w]-root))*tet.inv
                let (a,b,c) = f.columns
                let cof = Matrix(columns:(simd_cross(b,c),simd_cross(c,a),simd_cross(a,b)))
                let ratio = simd_dot(a,cof.columns.0)
                let compression = max(0,0.2-ratio)
                let pressure = ratio-1-shear-compression*min(8,125*compression)
                let stress = f*shear + cof*pressure
                let scale = tet.gain*h*h/6
                let (x,y,z) = ((stress*tet.inv.transpose)*scale).columns
                force[v.x] += x+y+z
                force[v.y] -= x
                force[v.z] -= y
                force[v.w] -= z
                if compression > 0 {
                    let (u,vv,w) = (cof*tet.inv.transpose).columns
                    let weight = scale*min(16,250*compression)
                    diagonal[v.x] += weight*simd_length_squared(u+vv+w)
                    diagonal[v.y] += weight*simd_length_squared(u)
                    diagonal[v.z] += weight*simd_length_squared(vv)
                    diagonal[v.w] += weight*simd_length_squared(w)
                }
            }
            if iteration == -1 {
                for j in ids { preload[j] = -force[j] }
                continue
            }
            // Ramp up pressure so a deeply covered sample can slide
            // around the probe before the normal constraint becomes stiff.
            let penalty = (0.2+0.8*min(1,Float(iteration)/48))*6
            for i in pairs.indices {
                let pair = pairs[i], row = grid.bindings[pair.vertex]
                var q = pair.offset
                for (j,w) in row { q += shift[j]*w }
                if pair.span > 0 { q -= pair.axis*min(1,max(0,simd_dot(q,pair.axis)/pair.span)) }
                let distance = simd_length(q), gap = pair.radius-distance
                let depth = min(0.02,gap+pair.multiplier)
                if iteration >= 23 && iteration%12 == 11 {
                    pairs[i].multiplier = max(0,pair.multiplier+0.8*gap)
                }
                guard depth > 0 else { continue }
                let push = (distance > 1e-8 ? q/distance : Point(0,1,0))*depth
                for (j,w) in row {
                    force[j] += push*(penalty*w)
                    diagonal[j] += penalty*w
                }
            }
            for j in ids {
                velocity[j] = bounded(force[j]/diagonal[j]+0.65*velocity[j],stepLimit)
                shift[j] = bounded(shift[j]+velocity[j],0.035)
            }
        }
        for (i,row) in grid.bindings.enumerated() {
            var u = Point.zero, coverage: Float = 0
            for (j,w) in row where active[j] {
                u += shift[j]*w
                coverage += w
            }
            let local = bend.blended(body.weights[i]).inverse.act(u)
            result.displacement[i] = bounded(local+result.displacement[i]*max(0,1-coverage),0.02)
        }
    }
}

extension ElasticPatch {
    /// FNV-1a guards against accidental swaps and damaged tables. The host
    /// should still validate all dimensions and fields before using a table.
    private static func hash(_ bytes: Data, initial: UInt64 = 14695981039346656037) -> UInt64 {
        bytes.reduce(initial) { ($0 ^ UInt64($1)) &* 1099511628211 }
    }

    func packed(for model: Data, poses: LatticePoses? = nil) throws -> Data {
        var header = Data("NSKP".utf8), payload = Data()
        header.integer(poses.map { $0.guardFolds ? 3 : 2 } ?? 1)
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
        let nodeStride = poses == nil ? 4 : 208
        payload.reserveCapacity(64*grid.bindings.count+nodeStride*grid.nodes.count+56*grid.tets.count)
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
        if let poses {
            for frame in poses.frames {
                try Task.checkCancellation()
                guard frame.count == grid.nodes.count else { throw StudioError("Lattice topology mismatch.") }
                for v in frame { payload.floats([v.x,v.y,v.z]) }
            }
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
        let companion = try ElasticPatch(grid,p).packed(for:model,poses:p.elasticPoses(trained))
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

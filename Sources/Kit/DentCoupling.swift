import Foundation
import simd

/// One entry per supplied normal constraint, in input order. Nil means rejected.
/// An accepted constraint may be unloaded due to another, deeper indentation.
public struct DentReaction: Sendable {
    public let handle: Int?
    public let amplitudeMeters, newtons: Float
    public let posedNewtons: SIMD3<Float>
}

public struct DentSolution: Sendable {
    public let reactions: [DentReaction]
    public let displacement: [SIMD3<Float>]
    public let active, merged, rejected: Int
}

extension DentField {
    /// Solve unilateral constraints. Removing a negative coefficient alone can
    /// leave another row violated, so re-check *all* rows for every candidate.
    static func unilateral(_ matrix: [Float],_ depth: [Float]) throws -> [Float] {
        let n = depth.count
        guard n <= 8, matrix.count == n*n else { throw StudioError("Invalid contact system.") }
        if n == 0 { return [] }
        for mask in stride(from:(1<<n)-1,through:1,by:-1) {
            let rows = depth.indices.filter { mask & (1 << $0) != 0 }
            let reduced = rows.flatMap { i in rows.map { j in matrix[i*n+j] } }
            guard let values = try? coefficients(reduced,rows.map { depth[$0] }),
                  values.allSatisfy({ $0 >= 0 && $0.isFinite }) else { continue }
            var w = [Float](repeating:0,count:n)
            for (i,v) in zip(rows,values) { w[i] = v }
            let valid = depth.indices.allSatisfy { i in
                var residual = -depth[i]
                for j in depth.indices { residual += matrix[i*n+j]*w[j] }
                return residual.isFinite && residual >= -1e-7 && (w[i] == 0 || residual <= 1e-7)
            }
            if valid { return w }
        }
        throw StudioError("No compressive contact equilibrium.")
    }

    func reactions(_ contacts: [DentContact],angle: Float,mesh: Bool = true) throws -> DentSolution {
        guard compliance.count == handles.count else { throw StudioError("Missing calibrated contact data.") }
        guard contacts.count <= 8, (0...2.356195).contains(angle) else {
            throw StudioError("Use up to eight contacts and a bend of 0–135 degrees.")
        }
        var ids = [Int](), depths = [Float](), slots = [Int?]()
        for c in contacts {
            guard abs(simd_length_squared(c.normal)-1) < 0.001,let h = handle(for:c) else {
                slots.append(nil)
                continue
            }
            if let j = ids.firstIndex(of:h) {
                depths[j] = max(depths[j],c.depth)
                slots.append(j)
            } else {
                slots.append(ids.count)
                ids.append(h)
                depths.append(c.depth)
            }
        }
        let system = ids.flatMap { i in ids.map { j in matrix[i*handles.count+j] } }
        let weights = try Self.unilateral(system,depths)
        var copies = [Int](repeating:0,count:ids.count)
        for (slot,c) in zip(slots,contacts) {
            if let j = slot,depths[j] == c.depth { copies[j] += 1 }
        }
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        var output = [DentReaction]()
        for (slot,c) in zip(slots,contacts) {
            guard let j = slot else {
                output.append(DentReaction(handle:nil,amplitudeMeters:0,newtons:0,posedNewtons:.zero))
                continue
            }
            let h = ids[j]
            let amplitude = depths[j] == c.depth ? weights[j]/Float(copies[j]) : 0
            let load = amplitude/compliance[h]
            let normal = bend.blended(body.weights[handles[h].vertex]).act(simd_normalize(c.normal))
            guard load.isFinite else { throw StudioError("Nonfinite contact force.") }
            output.append(DentReaction(handle:h,amplitudeMeters:amplitude,newtons:load,posedNewtons:normal*load))
        }
        var displacement = [Point]()
        if mesh {
            displacement = Array(repeating:.zero,count:body.points.count)
            for (id,w) in zip(ids,weights) where w > 0 {
                for s in responses[id] { displacement[s.vertex] += w*s.displacement }
            }
        }
        let rejected = slots.filter { $0 == nil }.count
        return DentSolution(reactions:output,displacement:displacement,active:ids.count,
                            merged:slots.count-rejected-ids.count,rejected:rejected)
    }
}

/// Prepare once per immutable rig on a worker. Contacts are supplied in rest
/// coordinates. Forces are in posed model axes. Neither API advances a host body.
public struct DentCoupling: Sendable {
    let field: DentField
    public let modes: [DentRelease]
    public let dragPerSecond: Float

    public init(project: Project,dragPerSecond: Float = 120) throws {
        let (grid,_) = try Engine.cache.read(project,train:false)
        try self.init(grid:grid,project:project,drag:dragPerSecond)
    }

    init(grid: Lattice,project: Project,drag: Float = 120) throws {
        guard (10...2000).contains(drag) else { throw StudioError("Invalid contact drag.") }
        let field = try DentField(grid,project,reactions:true)
        self.field = field
        dragPerSecond = drag
        modes = try field.handles.map { handle in
            try Task.checkCancellation()
            let sample = try ReleaseReference(grid:grid,project:project,handle:handle,
                                              depth:0.003,drag:Double(drag),ticks:ReleaseReference.rate/20)
            let fit = try sample.fit()
            // Round once to the exact portable parameters.
            return try DentRelease(frequencyHz:Double(Float(fit.frequencyHz)),
                                   dampingRatio:Double(Float(fit.dampingRatio)))
        }
    }

    public func apply(_ contacts: [DentContact],angle: Float) throws -> DentSolution {
        try field.reactions(contacts,angle:angle)
    }

    /// Use this same rig's captured reactions and absolute times since lift-off.
    /// This is only a visual tail. Never apply the old force after separation.
    public func release(_ capture: [DentReaction],seconds: [Double]) throws -> [SIMD3<Float>] {
        guard capture.count <= 8,capture.count == seconds.count else {
            throw StudioError("Supply a release time per contact.")
        }
        var output = [Point](repeating:.zero,count:field.body.points.count)
        for (c,t) in zip(capture,seconds) {
            guard (0...3600).contains(t) else { throw StudioError("Invalid release time.") }
            guard let h = c.handle else { continue }
            guard modes.indices.contains(h) else { throw StudioError("Handle belongs to a different rig.") }
            let scale = c.amplitudeMeters * Float(try modes[h].sample(at:t).gain)
            for s in field.responses[h] { output[s.vertex] += scale*s.displacement }
        }
        return output
    }

    func pack(_ model: Correctives) -> Data {
        var data = field.pack(model)
        data[4] = 4
        data.append(contentsOf:"FRC1".utf8)
        data.integer(12)
        data.floats([dragPerSecond,0.003])
        for (i,mode) in modes.enumerated() {
            data.floats([field.compliance[i],Float(mode.frequencyHz),Float(mode.dampingRatio)])
        }
        return data
    }
}

extension Lattice {
    /// Solve K u = b for a one-newton inward normal b by matrix-free
    /// preconditioned conjugate gradients. Keep the original sparse visual
    /// basis intact. Its 24 relaxation iterations underestimate compliance.
    func pointCompliance(_ handle: DentField.Handle,_ p: Project,calibrationDepth: Float = 0.003) throws -> Float {
        let young = Float(p["stiffness"])*1000, nu = Float(p["poisson"])
        let mu = young/(2*(1+nu)), lambda = young*nu/((1+nu)*(1-2*nu))
        let gain = Float(p.values["gradient"] ?? 0.75)
        guard (0...8).contains(gain) else { throw StudioError("Invalid skeleton attachment.") }
        let k = mass.indices.map { i in
            (lambda+mu)*mass[i]*(0.08+gain*abs(2*weights[i]-1))/(spacing*spacing)
        }
        let inverse = mass.indices.map { 1/(mass[$0]*max(1,gains[$0])) }
        let row = bindings[handle.vertex]
        var u = [Point](repeating:.zero,count:nodes.count)
        var r = u, d = u, product = u
        var target = 0.0, rr = 0.0
        for (i,w) in row {
            r[i] -= handle.normal*w
            d[i] = inverse[i]*r[i]
            rr += Double(simd_dot(r[i],d[i]))
            target += Double(simd_length_squared(r[i]))
        }
        for iteration in 0..<256 {
            if iteration.isMultiple(of:8) { try Task.checkCancellation() }
            for i in d.indices { product[i] = k[i]*d[i] }
            addTangent(d,mu:mu,lambda:lambda,gradient:&product)
            var denom = 0.0
            for i in d.indices { denom += Double(simd_dot(d[i],product[i])) }
            guard denom > 0,denom.isFinite else { break }
            let alpha = Float(rr/denom)
            var next = 0.0, residual = 0.0
            for i in d.indices {
                u[i] += alpha*d[i]
                r[i] -= alpha*product[i]
                let magnitude = Double(simd_length_squared(r[i]))
                residual += magnitude
                next += magnitude*Double(inverse[i])
            }
            if residual <= 1e-8*target {
                let value = row.reduce(Float.zero) { $0-$1.1*simd_dot(u[$1.0],handle.normal) }
                guard value > 0,value.isFinite else { break }
                if calibrationDepth == 0 { return value }
                // Use the virtual work of the undeformed unit-load mode at
                // the same small amplitude as the release calibration. This
                // needs one stress evaluation, not a nonlinear equilibrium.
                for i in u.indices {
                    u[i] *= calibrationDepth/value
                    product[i] = k[i]*u[i]
                }
                _ = releaseStress(u,mu:mu,bulk:lambda+mu,gradient:&product,measure:false)
                var work = 0.0
                for i in u.indices { work += Double(simd_dot(product[i],u[i])) }
                guard work > 0,work.isFinite else { break }
                return Float(Double(calibrationDepth*calibrationDepth)/work)
            }
            let beta = Float(next/rr)
            for i in d.indices { d[i] = r[i]*inverse[i]+d[i]*beta }
            rr = next
        }
        throw StudioError("Unit force solve did not converge.")
    }
}

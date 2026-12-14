import Foundation
import simd

/// Differentiate the static readout through inverse surface embedding, the
/// joint pose and a tetrahedral Neo-Hookean potential. No skin labels enter this loss.
struct ElasticLoss {
    let lattice: Lattice
    let axes: [Float]
    let mu, k, gravity, stiffnessGradient: Float
    let support: [Float]
    let volumePenalty: VolumePenalty?

    init(_ grid: Lattice,_ basis: [Float],_ p: Project) {
        lattice = grid
        axes = basis
        volumePenalty = p.guardedTraining ? VolumePenalty() : nil
        let young = Float(p["stiffness"])*1000
        let nu = Float(p["poisson"])
        mu = young/(2*(1+nu))
        k = mu + young*nu / ((1+nu)*(1-2*nu))
        gravity = Float(p["gravity"])*1000
        stiffnessGradient = Float(p.values["gradient"] ?? 0.75)
        var sum = [Float](repeating:0,count:grid.nodes.count)
        for weights in grid.bindings { for (j,w) in weights { sum[j] += w } }
        support = sum.map { $0 > 1e-6 ? 1/$0 : 0 }
    }

    func value(_ angle: Float, _ coefficients: [Float], computeGradient: Bool) -> (Float,[Float]) {
        let body = lattice.body
        let n = body.points.count
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        let values = multiply(coefficients,axes,rows:1,inner:Correctives.rank,columns:3*n)
        var delta = [Point](repeating:.zero,count:lattice.nodes.count)
        for (i,weights) in lattice.bindings.enumerated() {
            let d = Point(values[3*i],values[3*i+1],values[3*i+2])
            let offset = bend.blended(body.weights[i]).act(d)
            for (j,w) in weights { delta[j] += offset * w }
        }
        var x = lattice.nodes
        var gradient = [Point](repeating:.zero,count:x.count)
        var loss: Float = 0
        for i in x.indices {
            delta[i] *= support[i]
            let t = lattice.weights[i]
            x[i] = bend.apply(x[i],weight:t,dq:true)+delta[i]
            let stiffness = (0.08 + stiffnessGradient*abs(2*t-1)) * k / (lattice.spacing*lattice.spacing)
            let m = lattice.mass[i]
            loss += m * (0.5*stiffness*simd_length_squared(delta[i]) + gravity*delta[i].y)
            gradient[i] = m*(stiffness*delta[i]+Point(0,gravity,0))
        }
        for tet in lattice.tets {
            let v = tet.indices, a = x[v.x]
            let f = Matrix(columns:(x[v.y]-a,x[v.z]-a,x[v.w]-a)) * tet.inv
            let (u,b,c) = f.columns
            let crossBC = simd_cross(b,c)
            let j = simd_dot(u,crossBC)
            let d = j-1
            let i1 = simd_length_squared(u)+simd_length_squared(b)+simd_length_squared(c)
            loss += tet.volume*tet.gain*(0.5*mu*(i1-3)-mu*d+0.5*k*d*d)
            var pressure = k*d-mu
            if let volumePenalty, j < Float(volumePenalty.threshold) {
                let extra = volumePenalty.response(Double(j),modulus:Double(k))
                loss += tet.volume*tet.gain*Float(extra.density)
                pressure += Float(extra.derivative)
            }
            if !computeGradient { continue }
            let cof = Matrix(columns:(crossBC,simd_cross(c,u),simd_cross(u,b)))
            let stress = f * mu + cof * pressure
            let (aa,bb,cc) = ((stress * tet.inv.transpose) * (tet.volume*tet.gain)).columns
            gradient[v.x] -= aa+bb+cc; gradient[v.y] += aa
            gradient[v.z] += bb; gradient[v.w] += cc
        }
        if !computeGradient { return (loss,[]) }
        var vertexGradient = [Float]()
        vertexGradient.reserveCapacity(n*3)
        for (i,weights) in lattice.bindings.enumerated() {
            var d = Point.zero
            for (j,w) in weights { d += gradient[j] * (w*support[j]) }
            let g = bend.blended(body.weights[i]).inverse.act(d)
            vertexGradient.append(g.x); vertexGradient.append(g.y); vertexGradient.append(g.z)
        }
        return (loss,multiply(axes,vertexGradient,rows:Correctives.rank,inner:3*n,columns:1))
    }

    func refine(_ model: Regressor) throws -> (Regressor,Float,Float) {
        var net = model
        let angles = (0..<9).map { Float($0) * Float.pi * 0.75 / 8 }
        let last = net.layers.count-1
        let rank = Correctives.rank
        let features = angles.map { angle -> [Float] in
            var x = Correctives.features(angle)
            for layer in 0..<last {
                x = multiply(x+[1],model.layers[layer],rows:1,inner:x.count+1,columns:model.widths[layer+1]).map { tanh($0) }
            }
            return x + [1]
        }
        var initial: Float = 0, final: Float = 0
        for epoch in 0..<3 {
            var grad = [Float](repeating:0,count:net.layers[last].count)
            var current: Float = 0
            for (i,a) in angles.enumerated() {
                try Task.checkCancellation()
                let q = net(Correctives.features(a))
                let (energy,dq) = value(a,q,computeGradient:true)
                current += energy
                for j in features[i].indices {
                    for k in 0..<rank { grad[j*rank+k] += features[i][j]*dq[k] }
                }
            }
            if epoch == 0 { initial = current }
            final = current
            let norm = sqrt(grad.reduce(Float.zero) { $0 + $1*$1 })
            if !(norm > 1e-8 && norm.isFinite) { break }
            let base = net.layers[last]
            var step: Float = 0.001 / norm
            for _ in 0..<10 {
                try Task.checkCancellation()
                net.layers[last] = zip(base,grad).map { $0 - step*$1 }
                var next: Float = 0
                for a in angles { next += value(a,net(Correctives.features(a)),computeGradient:false).0 }
                if next.isFinite && next < current { final = next; break }
                net.layers[last] = base
                step *= 0.5
            }
            if final >= current { break }
        }
        return (net,initial/Float(angles.count),final/Float(angles.count))
    }
}

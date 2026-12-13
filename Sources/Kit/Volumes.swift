import simd

/// Compare methods on the same material regions. Transfer the surface displacement
/// relative to DQS into the grid by a normalized transpose of the embedding.
extension Lattice {
    func regions(_ angle: Float,_ surface: [Point]) -> [String:Double] {
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        let neutral = body.pose(angle:angle,dq:true)
        var x = [Point](repeating:.zero,count:nodes.count)
        var support = [Float](repeating:0,count:nodes.count)
        for (i,links) in bindings.enumerated() {
            let d = surface[i]-neutral[i]
            for (j,w) in links { x[j] += w*d; support[j] += w }
        }
        for i in x.indices {
            let delta = support[i] > 1e-6 ? x[i]/support[i] : .zero
            x[i] = bend.apply(nodes[i],weight:weights[i],dq:true)+delta
        }
        var rest = SIMD3<Double>.zero, posed = SIMD3<Double>.zero
        for tet in tets {
            let v = tet.indices
            let w = (weights[v.x]+weights[v.y]+weights[v.z]+weights[v.w])*0.25
            let region = w < 0.1 ? 0 : (w > 0.9 ? 2 : 1)
            let a = x[v.x]
            let f = Matrix(columns:(x[v.y]-a,x[v.z]-a,x[v.w]-a)) * tet.inv
            rest[region] += Double(tet.volume)
            posed[region] += Double(tet.volume*f.determinant)
        }
        var values = [String:Double]()
        for (i,name) in ["Stationary","Hinge","Moving"].enumerated() where rest[i] > 0 {
            values[name + "VolumeRatio"] = posed[i]/rest[i]
        }
        return values
    }
}

import Foundation
import simd
import Accelerate

struct Correctives: Sendable {
    let basis: [Float]
    let predictor: Regressor
    let vertices: Int
    static let rank = 48

    static func features(_ angle: Float) -> [Float] {
        [sin(angle),cos(angle),angle / .pi,sin(2*angle),cos(2*angle)]
    }

    /// Use the smaller sample covariance matrix to compute the principal axes of the deformation field.
    private static func principalAxes(_ samples: [Float], rows m: Int, columns n: Int) -> [Float] {
        // The leading and trailing eigenvalues can differ by many orders of magnitude.
        // Form the covariance in double precision before projecting into Float32.
        let rows = samples.map(Double.init)
        var cols = [Double](repeating:0,count:m*n)
        vDSP_mtransD(rows,1,&cols,1,vDSP_Length(n),vDSP_Length(m))
        var gram = [Double](repeating:0,count:m*m)
        vDSP_mmulD(rows,1,cols,1,&gram,1,vDSP_Length(m),vDSP_Length(m),vDSP_Length(n))
        var axes = [Double](repeating:0,count:m*m)
        for i in 0..<m { axes[i*m+i] = 1 }
        for _ in 0..<18 {
            var changed = false
            for i in 0..<m {
                for j in (i+1)..<m {
                    let a = gram[i*m+i], b = gram[i*m+j], c = gram[j*m+j]
                    if abs(b) <= 1e-15 { continue }
                    changed = true
                    let t = 0.5 * atan2(2*b,c-a)
                    let sine = sin(t), cosine = cos(t)
                    for k in 0..<m {
                        let u = axes[k*m+i], v = axes[k*m+j]
                        axes[k*m+i] = cosine*u - sine*v
                        axes[k*m+j] = sine*u + cosine*v
                        if k == i || k == j { continue }
                        let x = gram[k*m+i], y = gram[k*m+j]
                        gram[k*m+i] = cosine*x - sine*y; gram[i*m+k] = gram[k*m+i]
                        gram[k*m+j] = sine*x + cosine*y; gram[j*m+k] = gram[k*m+j]
                    }
                    gram[i*m+i] = a*cosine*cosine - 2*b*sine*cosine + c*sine*sine
                    gram[j*m+j] = a*sine*sine + 2*b*sine*cosine + c*cosine*cosine
                    gram[i*m+j] = 0; gram[j*m+i] = 0
                }
            }
            if !changed { break }
        }
        let order = (0..<m).sorted { gram[$0*m+$0] > gram[$1*m+$1] }
        var projection = [Float]()
        for j in order.prefix(rank) {
            let scale: Double = gram[j*m+j] > 1e-12 ? 1 / sqrt(gram[j*m+j]) : 0
            for k in 0..<m { projection.append(Float(axes[k*m+j]*scale)) }
        }
        return multiply(projection,samples,rows:rank,inner:m,columns:n)
    }

    init(lattice: Lattice, project p: Project) throws {
        let n = lattice.body.points.count * 3
        let m = Self.rank + 1
        let angles = (0..<m).map { Float($0) * 135 / Float(m-1) * .pi / 180 }
        var samples = [Float]()
        samples.reserveCapacity(m*n)
        for angle in angles {
            let solution = try Engine.solve(lattice,p,angle)
            for d in solution.correction { samples += [d.x,d.y,d.z] }
        }
        try Task.checkCancellation()
        let axes = Self.principalAxes(samples,rows:m,columns:n)
        let weights = multiply(axes,(0..<(m*n)).map { samples[($0 % m)*n + ($0 / m)] },rows:Self.rank,inner:n,columns:m)
        var targets = [[Float]]()
        for i in 0..<m { targets.append((0..<Self.rank).map { weights[$0*m+i] }) }
        basis = axes; vertices = n/3
        predictor = Regressor(x:angles.map(Self.features),y:targets,hidden:[128,128,128],seed:761,ridge:0.001)
    }

    func predict(angle: Float) -> [Point] {
        let weights = predictor(Self.features(angle))
        let deltas = multiply(weights,basis,rows:1,inner:Self.rank,columns:vertices*3)
        return (0..<vertices).map { Point(deltas[3*$0],deltas[3*$0+1],deltas[3*$0+2]) }
    }

    func pack(body: Body) -> Data {
        var data = Data("NSKN".utf8)
        for value in [1,vertices,Self.rank,body.triangles.count] { data.integer(value) }
        let a = body.axis, p = body.pivot
        data.floats([p.x,p.y,p.z,a.x,a.y,a.z])
        for (p,w) in zip(body.points,body.weights) { data.floats([p.x,p.y,p.z,w]) }
        for t in body.triangles { data.integer(t.x);data.integer(t.y);data.integer(t.z) }
        data.floats(basis)
        data.network(predictor)
        return data
    }
}

import Foundation
import simd
import Accelerate

/// A sparse sampling of the *unloaded* lattice states already solved during
/// guarded training. No probe, contact reference or evaluation pose enters it.
struct LatticePoses: Sendable {
    static let count = 17
    let frames: [[Point]]
    var guardFolds = false

    init(frames: [[Point]],nodes: Int) throws {
        guard frames.count == Self.count, frames.allSatisfy({ frame in
            frame.count == nodes && frame.allSatisfy {
                abs($0.x) <= 4096 && abs($0.y) <= 4096 && abs($0.z) <= 4096
            }
        }) else { throw StudioError("Invalid unloaded lattice samples.") }
        self.frames = frames
    }

    func sample(_ angle: Float) -> [Point] {
        let u = max(0,min(16,angle*(16/(0.75*Float.pi))))
        let i = min(15,Int(u))
        let t = u-Float(i)
        return zip(frames[i],frames[i+1]).map { $0+($1-$0)*t }
    }
}

struct Correctives: Sendable {
    let basis: [Float]
    let predictor: Regressor
    let dynamics: Dynamics?
    let energyTraining: (initial:Float, final:Float)?
    let referenceQuality: (minimumRatio:Double, maximumResidual:Double)?
    let latticePoses: LatticePoses?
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

    init(lattice: Lattice, project p: Project, progress: TrainingProgress? = nil) throws {
        let n = lattice.body.points.count * 3
        let m = Self.rank + 1
        let angles = (0..<m).map { Float($0) * 135 / Float(m-1) * .pi / 180 }
        var samples = [Float]()
        var poses = [[Point]]()
        var minimumRatio = Double.infinity, maximumResidual = 0.0
        samples.reserveCapacity(m*n)
        for (i,angle) in angles.enumerated() {
            let (solution,report) = try Engine.trainingTarget(lattice,p,angle)
            let fraction = 0.65*Double(i+1)/Double(m)
            if let report {
                if i.isMultiple(of:3) { poses.append(solution.positions) }
                minimumRatio = min(minimumRatio,report.minimumVolumeRatio)
                maximumResidual = max(maximumResidual,report.relativeResidual)
                try progress?(fraction,"Solving reference poses",Measurement(name:"Minimum volume ratio",step:i+1,
                                                                              value:report.minimumVolumeRatio))
            }
            try progress?(fraction,"Solving reference poses",Measurement(name:"Energy density",step:i+1,value:Double(solution.energy)))
            try progress?(fraction,"Solving reference poses",Measurement(name:"Volume ratio",step:i+1,value:Double(solution.volume)))
            for d in solution.correction { samples += [d.x,d.y,d.z] }
        }
        referenceQuality = p.guardedTraining ? (minimumRatio,maximumResidual) : nil
        latticePoses = p.guardedTraining ? try LatticePoses(frames:poses,nodes:lattice.nodes.count) : nil
        try Task.checkCancellation()
        try progress?(0.67,"Computing principal basis",nil)
        let axes = Self.principalAxes(samples,rows:m,columns:n)
        let weights = multiply(axes,(0..<(m*n)).map { samples[($0 % m)*n + ($0 / m)] },rows:Self.rank,inner:n,columns:m)
        var targets = [[Float]]()
        for i in 0..<m { targets.append((0..<Self.rank).map { weights[$0*m+i] }) }
        basis = axes; vertices = n/3
        dynamics = p["dynamics"] > 0.5 ? try Dynamics(targets:targets) : nil
        try progress?(0.74,"Fitting corrective weights",nil)
        let initial = Regressor(x:angles.map(Self.features),y:targets,hidden:[128,128,128],seed:761,ridge:0.001)
        if p["energy"] > 0.5 {
            try progress?(0.80,"Minimizing elastic potential",nil)
            let (refined,before,after) = try ElasticLoss(lattice,axes,p).refine(initial)
            predictor = refined
            energyTraining = (before,after)
        } else {
            predictor = initial
            energyTraining = nil
        }
        if let progress {
            for (i,a) in angles.enumerated() {
                let output = predictor(Self.features(a))
                let error = zip(output,targets[i]).reduce(0.0) { $0 + Double(($1.0-$1.1)*($1.0-$1.1)) } / Double(Self.rank)
                try progress(0.83+0.06*Double(i+1)/Double(m),"Checking correctives",Measurement(name:"Coefficient MSE",step:i+1,value:error))
            }
        }
    }

    func predict(angle: Float, offset: [Float]? = nil) -> [Point] {
        var weights = predictor(Self.features(angle))
        if let offset { for i in weights.indices { weights[i] += offset[i] } }
        let deltas = multiply(weights,basis,rows:1,inner:Self.rank,columns:vertices*3)
        return (0..<vertices).map { Point(deltas[3*$0],deltas[3*$0+1],deltas[3*$0+2]) }
    }

    func pack(body: Body) -> Data {
        var data = Data("NSKN".utf8)
        for value in [dynamics == nil ? 1 : 2,vertices,Self.rank,body.triangles.count] { data.integer(value) }
        let a = body.axis, p = body.pivot
        data.floats([p.x,p.y,p.z,a.x,a.y,a.z])
        for (p,w) in zip(body.points,body.weights) { data.floats([p.x,p.y,p.z,w]) }
        for t in body.triangles { data.integer(t.x);data.integer(t.y);data.integer(t.z) }
        data.floats(basis)
        data.network(predictor)
        if let dynamics {
            data.append(contentsOf:"GRU1".utf8)
            data.floats(dynamics.gates)
            data.floats(dynamics.readout.layers[0])
        }
        return data
    }
}

import Foundation
import simd

/// How far `Lattice.solveConverged` got. Every length is in metres.
public struct ContactConvergence: Encodable, Sendable, Equatable {
    /// Multiplier updates of the augmented Lagrangian. Zero for a pure penalty solve.
    public internal(set) var multiplierUpdates = 0
    /// Energy and gradient evaluations over all inner minimisations.
    public internal(set) var evaluations = 0
    /// Euclidean norm of the nodal force residual over the norm of the larger of the
    /// elastic and the contact nodal forces.
    public internal(set) var relativeResidual = 0.0
    public internal(set) var maximumPenetrationMeters = 0.0
    /// Present only for the optional tissue contact study. External collider
    /// reactions remain separate in the surface contact report.
    public internal(set) var selfContactPairs: Int?
    public internal(set) var maximumSelfPenetrationMeters: Double?
    /// Smallest deformed-to-rest volume ratio of any tetrahedron. Zero or less is an inverted cell.
    public internal(set) var minimumVolumeRatio = 0.0
    /// Tetrahedra whose volume ratio is zero or less.
    public internal(set) var invertedTetrahedra = 0
    /// True when the residual and the penetration both met their limits.
    public internal(set) var converged = false
    /// Omitted on the original unconstrained study.
    var volumePenalty: VolumePenalty?
}

/// A C2 compression energy. Continue the logarithm with its local quadratic
/// below 8% to permit recovery from a folded initial pose. The final volume
/// must still be checked before training.
struct VolumePenalty: Encodable, Sendable, Equatable {
    let kind = "continued-logarithm"
    let threshold = 0.2
    let continuation = 0.08
    let stiffnessMultiple = 10.0
    let initialRelaxationSteps = 80

    func response(_ j: Double, modulus: Double) -> (density:Double, derivative:Double, curvature:Double) {
        guard j < threshold else { return (0,0,0) }
        let x = max(j,continuation), delta = j-x
        let u = x-threshold, ratio = u/x, logRatio = log(x/threshold)
        let k = modulus*stiffnessMultiple
        let density = -k*u*u*logRatio
        let derivative = -k*u*(2*logRatio+ratio)
        let curvature = -k*(2*logRatio+4*ratio-ratio*ratio)
        let slope = derivative + curvature*delta
        return (density+0.5*delta*(slope+derivative),slope,curvature)
    }
}

struct ConvergedContactOptions: Sendable, Equatable {
    /// Limit on `ContactConvergence.relativeResidual`.
    var residual = 1e-4
    /// Limit on the deepest sampled penetration, in metres.
    var penetration = 5e-5
    /// False keeps the plain surface penalty of the default solver and only removes
    /// its iteration limit. The penetration limit is then reported, not enforced.
    var multipliers = true
    var maximumUpdates = 60
    var maximumEvaluations = 400_000
    var volumePenalty: VolumePenalty?
}

extension ExternalCollider {
    /// `sample` in double precision, so a line search can resolve energy changes
    /// far below the Float rounding of a gap between nearly equal lengths.
    func sample(precise p: SIMD3<Double>) -> (distance: Double, gradient: SIMD3<Double>) {
        typealias V = SIMD3<Double>
        let q = p-V(center)
        switch kind {
        case .sphere, .capsule:
            var v = q
            if kind == .capsule, let end {
                let axis = V(end)-V(center)
                v -= axis*min(1,max(0,simd_dot(q,axis)/simd_length_squared(axis)))
            }
            let length = simd_length(v)
            return (length-Double(radius ?? 0),length > 1e-12 ? v/length : V(0,1,0))
        case .box:
            let offset = V(abs(q.x),abs(q.y),abs(q.z))-V(halfSize ?? .zero)
            let d = simd_max(offset,.zero)
            let sign = V(q.x >= 0 ? 1:-1,q.y >= 0 ? 1:-1,q.z >= 0 ? 1:-1)
            if d.max() > 0 { return (simd_length(d),simd_normalize(d)*sign) }
            var normal = V.zero
            let i = offset.x == offset.max() ? 0 : (offset.y == offset.max() ? 1:2)
            normal[i] = sign[i]
            return (offset[i],normal)
        case .grid:
            guard let n = dimensions, let spacing, let samples = distances else { return (.infinity,.zero) }
            let h = Double(spacing)
            let uvw = q/h + V(Double(n[0]-1),Double(n[1]-1),Double(n[2]-1))*0.5
            guard uvw.min() >= 0, uvw.x < Double(n[0]-1), uvw.y < Double(n[1]-1),
                  uvw.z < Double(n[2]-1) else { return (.infinity,.zero) }
            let x = Int(uvw.x), y = Int(uvw.y), z = Int(uvw.z)
            let frac = uvw-V(Double(x),Double(y),Double(z))
            var value = 0.0, direction = V.zero
            for k in 0..<8 {
                let a = k&1, b = (k>>1)&1, c = k>>2
                let v = Double(samples[x+a+n[0]*(y+b+n[1]*(z+c))])
                let i = a == 0 ? 1-frac.x : frac.x
                let j = b == 0 ? 1-frac.y : frac.y
                let l = c == 0 ? 1-frac.z : frac.z
                value += i*j*l*v
                direction.x += (a == 0 ? -1:1)*j*l*v
                direction.y += (b == 0 ? -1:1)*i*l*v
                direction.z += (c == 0 ? -1:1)*i*j*v
            }
            return (value,direction/h)
        }
    }
}

extension Lattice {
    /// The equilibrium that `solve` relaxes towards, found to a stated tolerance.
    ///
    /// `solve` takes a fixed number of damped Jacobi steps. Its fixed point minimises
    /// the Neo-Hookean lattice energy, a quadratic skeleton attachment of stiffness
    /// `(λ+μ)·mass/spacing²·(0.08 + gradientStrength·|2w−1|)` per node, the weight of the
    /// tissue at 1,000 kg/m³ and the surface penalty `½·k·min(d,0)²`. This routine
    /// minimises that same energy in double precision with preconditioned nonlinear
    /// conjugate gradients and a backtracking line search, until the force residual is
    /// below `options.residual`.
    ///
    /// A penalty alone leaves a penetration of contact pressure over penalty stiffness.
    /// With `options.multipliers` each vertex–collider pair also carries a multiplier
    /// (an augmented Lagrangian), updated between minimisations until the deepest
    /// sampled penetration is below `options.penetration`. The penalty stiffness is unchanged.
    ///
    /// Optional tissue contact uses a symmetric nodal energy. The default
    /// relaxation solver retains its existing displacement projection.
    func solveConverged(angle: Float, young: Float, poisson: Float, gravity: Float,
                        gradientStrength: Float = 0.75, colliders: [ExternalCollider] = [],
                        selfContact: Bool = false,
                        options: ConvergedContactOptions = .init()) throws -> (Solution,ContactConvergence) {
        typealias V = SIMD3<Double>
        typealias M = simd_double3x3
        guard options.residual > 0, options.penetration > 0, options.maximumUpdates >= 0,
              options.maximumEvaluations > 0 else { throw StudioError("Invalid convergence limits.") }
        let count = nodes.count, h = Double(spacing)
        let mu = Double(young)/(2*(1+Double(poisson)))
        let lambda = Double(young)*Double(poisson)/((1+Double(poisson))*(1-2*Double(poisson)))
        let k = lambda+mu
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        let target = nodes.indices.map { V(bend.apply(nodes[$0],weight:weights[$0],dq:true)) }
        let basePose = body.pose(angle:angle,dq:true)
        try ExternalCollider.validate(colliders)
        for collider in colliders { try collider.checkPlacement(basePose,body.triangles) }
        let base = basePose.map { V($0) }
        let penalty = colliders.isEmpty ? [] : vertexAreas().map { 180*Double(young)*Double($0)/h }
        let tether = nodes.indices.map {
            k*Double(mass[$0])/(h*h)*(0.08+Double(gradientStrength)*abs(2*Double(weights[$0])-1))
        }
        let weight = mass.map { Double($0)*1000*Double(gravity) }
        let inverse = tets.map { t in M(columns:(V(t.inv.columns.0),V(t.inv.columns.1),V(t.inv.columns.2))) }
        let scale = tets.map { Double($0.volume)*Double($0.gain) }
        var elasticDiagonal = tether
        for (t,tet) in tets.enumerated() {
            let rows = inverse[t].transpose.columns
            let factor = scale[t]*(mu+k)
            elasticDiagonal[tet.indices.x] += factor*simd_length_squared(rows.0+rows.1+rows.2)
            elasticDiagonal[tet.indices.y] += factor*simd_length_squared(rows.0)
            elasticDiagonal[tet.indices.z] += factor*simd_length_squared(rows.1)
            elasticDiagonal[tet.indices.w] += factor*simd_length_squared(rows.2)
        }
        let vertices = body.points.count
        var multiplier = [Double](repeating:0,count:colliders.count*vertices)
        var tissue = selfContact ? TissueContact(nodes:nodes,spacing:h,young:Double(young)) : nil
        let constrained = selfContact || !colliders.isEmpty
        var gap = multiplier
        // Reduce foldovers in the initial guess without imposing any external probes.
        var x = target
        if let penalty = options.volumePenalty {
            let relaxed = try solve(angle:angle,young:young,poisson:poisson,gravity:gravity,
                                    iterations:penalty.initialRelaxationSteps,gradientStrength:gradientStrength)
            x = relaxed.positions.map { V($0) }
        }
        var trial = x
        var g = [V](repeating:.zero,count:count), contactForce = g, last = g, direction = g, z = g
        var diagonal = elasticDiagonal
        var report = ContactReport()
        var elasticNorm = 0.0, contactNorm = 0.0, deepest = 0.0, lowest = 0.0
        var inverted = 0
        var evaluations = 0
        var tissueEnergy = 0.0, volume = 0.0

        // Total energy at `p`. Leaves the gradient in `g`, the preconditioner in `diagonal`
        // and the contact state in `gap`, `report`, `deepest` and the two force norms.
        func evaluate(_ p: [V]) -> Double {
            evaluations += 1
            for i in 0..<count { g[i] = .zero; contactForce[i] = .zero; diagonal[i] = elasticDiagonal[i] }
            var elastic = 0.0
            volume = 0; lowest = .infinity; inverted = 0
            for (t,tet) in tets.enumerated() {
                let v = tet.indices, a = p[v.x]
                let f = M(columns:(p[v.y]-a,p[v.z]-a,p[v.w]-a))*inverse[t]
                let (u,b,c) = f.columns
                let crossBC = simd_cross(b,c)
                let j = simd_dot(u,crossBC), d = j-1
                let i1 = simd_length_squared(u)+simd_length_squared(b)+simd_length_squared(c)
                elastic += scale[t]*(0.5*mu*(i1-3)-mu*d+0.5*k*d*d)
                volume += Double(tet.volume)*j
                lowest = min(lowest,j)
                if j <= 0 { inverted += 1 }
                let cof = M(columns:(crossBC,simd_cross(c,u),simd_cross(u,b)))
                var pressure = k*d-mu
                if let penalty = options.volumePenalty, j < penalty.threshold {
                    let extra = penalty.response(j,modulus:k)
                    elastic += scale[t]*extra.density
                    pressure += extra.derivative
                    let columns = (cof*inverse[t].transpose).columns
                    let stiffness = scale[t]*extra.curvature
                    diagonal[v.x] += stiffness*simd_length_squared(columns.0+columns.1+columns.2)
                    diagonal[v.y] += stiffness*simd_length_squared(columns.0)
                    diagonal[v.z] += stiffness*simd_length_squared(columns.1)
                    diagonal[v.w] += stiffness*simd_length_squared(columns.2)
                }
                let df = ((f*mu+cof*pressure)*inverse[t].transpose)*scale[t]
                let (aa,bb,cc) = df.columns
                g[v.y] += aa; g[v.z] += bb; g[v.w] += cc
                g[v.x] -= aa+bb+cc
            }
            elasticNorm = 0
            for i in 0..<count { elasticNorm += simd_length_squared(g[i]) }
            var energy = elastic
            for i in 0..<count {
                let offset = p[i]-target[i]
                energy += 0.5*tether[i]*simd_length_squared(offset)+weight[i]*p[i].y
                g[i] += tether[i]*offset
                g[i].y += weight[i]
            }
            report = ContactReport()
            deepest = 0
            var contactEnergy = 0.0
            for (c,collider) in colliders.enumerated() {
                var reaction = V.zero
                for i in 0..<vertices {
                    var point = base[i]
                    for (node,w) in bindings[i] { point += (p[node]-target[node])*Double(w) }
                    let (distance,normal) = collider.sample(precise:point)
                    let slot = c*vertices+i
                    gap[slot] = distance
                    guard distance.isFinite else { continue }
                    deepest = max(deepest,-distance)
                    let s = penalty[i], held = multiplier[slot]
                    let push = held-s*distance
                    guard push > 0 else {
                        contactEnergy -= held*held/(2*s)
                        continue
                    }
                    contactEnergy += (push*push-held*held)/(2*s)
                    report.activePairs += 1
                    let force = -push*normal
                    reaction += force
                    for (node,w) in bindings[i] {
                        contactForce[node] += force*Double(w)
                        diagonal[node] += s*Double(w)*Double(w)
                    }
                }
                report.reactionNewtons[collider.name] = Point(reaction)
            }
            report.maximumPenetrationMeters = Float(deepest)
            report.energyJoules = Float(contactEnergy)
            if let stored = tissue?.evaluate(p,gradient:&contactForce,diagonal:&diagonal) {
                contactEnergy += stored
                deepest = max(deepest,tissue?.deepest ?? 0)
            }
            contactNorm = 0
            for i in 0..<count {
                contactNorm += simd_length_squared(contactForce[i])
                g[i] += contactForce[i]
            }
            tissueEnergy = elastic+contactEnergy
            return energy+contactEnergy
        }

        let floor = 1e-9*Double(young)*h*h
        func residual() -> Double {
            var sum = 0.0
            for i in 0..<count { sum += simd_length_squared(g[i]) }
            return sqrt(sum)/max(floor,sqrt(max(elasticNorm,contactNorm)))
        }

        var energy = evaluate(x)
        guard energy.isFinite else { throw StudioError("Converged solve started from a nonfinite energy.") }
        var result = ContactConvergence()
        var relative = residual()
        // Minimise the current energy from `x`. Returns false when the line search can
        // make no further progress or the evaluation budget is spent.
        func minimise(_ limit: Double) throws -> Bool {
            var prior = 0.0, step = 1.0
            var plain = true
            while true {
                relative = residual()
                if relative <= limit { return true }
                if evaluations >= options.maximumEvaluations { return false }
                try Task.checkCancellation()
                var squared = 0.0, difference = 0.0
                for i in 0..<count {
                    z[i] = g[i]/diagonal[i]
                    squared += simd_dot(z[i],g[i])
                    difference += simd_dot(z[i],g[i]-last[i])
                }
                let beta = plain || prior <= 0 ? 0 : max(0,difference/prior)
                var slope = 0.0
                for i in 0..<count {
                    direction[i] = beta*direction[i]-z[i]
                    slope += simd_dot(g[i],direction[i])
                    last[i] = g[i]
                }
                // `steepest` marks a step along the preconditioned gradient alone.
                var steepest = beta == 0
                if slope >= -0.01*squared {
                    for i in 0..<count { direction[i] = -z[i] }
                    slope = -squared
                    steepest = true
                }
                prior = squared
                step = min(1,step*2)
                var next = Double.infinity, accepted = false
                for _ in 0..<40 {
                    for i in 0..<count { trial[i] = x[i]+step*direction[i] }
                    next = evaluate(trial)
                    if next.isFinite, next <= energy+1e-4*step*slope { accepted = true; break }
                    step *= 0.5
                }
                guard accepted else {
                    // Put the gradient of `x` back. Retry once without the conjugate term.
                    energy = evaluate(x)
                    if steepest { return false }
                    plain = true
                    continue
                }
                plain = false
                swap(&x,&trial)
                energy = next
            }
        }

        var tight = !options.multipliers || !constrained
        while true {
            let settled = try minimise(tight ? options.residual : max(options.residual,1e-3))
            guard settled else { break }
            if !options.multipliers || !constrained {
                result.converged = !constrained || deepest <= options.penetration
                break
            }
            if deepest <= options.penetration {
                if tight { result.converged = true; break }
                tight = true
                continue
            }
            guard result.multiplierUpdates < options.maximumUpdates else { break }
            tissue?.update(x)
            for (c,_) in colliders.enumerated() {
                for i in 0..<vertices where gap[c*vertices+i].isFinite {
                    let slot = c*vertices+i
                    multiplier[slot] = max(0,multiplier[slot]-penalty[i]*gap[slot])
                }
            }
            result.multiplierUpdates += 1
            energy = evaluate(x)
        }
        // The last evaluation may have been a rejected trial. Report the state of `x`.
        energy = evaluate(x)
        relative = residual()
        guard energy.isFinite, volume.isFinite else {
            throw StudioError("Converged solve produced a nonfinite energy.")
        }
        result.evaluations = evaluations
        result.relativeResidual = relative
        result.maximumPenetrationMeters = deepest
        result.selfContactPairs = tissue?.active
        result.maximumSelfPenetrationMeters = tissue?.deepest
        result.minimumVolumeRatio = lowest
        result.invertedTetrahedra = inverted
        result.volumePenalty = options.volumePenalty

        var correction = [Point](), surface = [Point]()
        for (i,entries) in bindings.enumerated() {
            var delta = V.zero
            for (j,w) in entries { delta += (x[j]-target[j])*Double(w) }
            surface.append(Point(base[i]+delta))
            correction.append(bend.blended(body.weights[i]).inverse.act(Point(delta)))
        }
        let rest = Double(mass.reduce(0,+))
        let solution = Solution(vertices:surface,positions:x.map { Point($0) },energy:Float(tissueEnergy/rest),
                                volume:Float(volume/rest),correction:correction,
                                contact:colliders.isEmpty ? nil : report)
        return (solution,result)
    }
}

extension Engine {
    /// Training and held-out evaluation use the same law. External probes
    /// belong to the separate dent response and must never enter either fit.
    static func trainingTarget(_ lattice: Lattice,_ project: Project,_ angle: Float) throws
        -> (solution: Solution, report: ContactConvergence?) {
        guard project.guardedTraining else { return (try solve(lattice,project,angle),nil) }
        guard project["selfContact"] < 0.5 else {
            throw StudioError("Turn off Self-contact to train on converged poses.")
        }
        var free = project
        free.clearColliders()
        let (solution,report) = try solveConverged(lattice,free,angle,options:.init(volumePenalty:VolumePenalty()))
        guard report.converged, report.invertedTetrahedra == 0, report.minimumVolumeRatio > 0 else {
            let format = String(localized:"Training stopped at %.2f°. Minimum volume ratio %.4f, relative residual %.3g. Check the rig and lattice.")
            throw StudioError(String(format:format,Double(angle)*180 / .pi,report.minimumVolumeRatio,report.relativeResidual))
        }
        return (solution,report)
    }

    static func solveConverged(_ lattice: Lattice, _ p: Project, _ angle: Float,
                               options: ConvergedContactOptions = .init()) throws -> (Solution,ContactConvergence) {
        return try lattice.solveConverged(angle:angle,young:Float(p["stiffness"])*1000,poisson:Float(p["poisson"]),
                                          gravity:Float(p["gravity"]),
                                          gradientStrength:Float(p.values["gradient"] ?? 0.75),
                                          colliders:p.colliders,selfContact:p["selfContact"] >= 0.5,options:options)
    }
}

extension Project {
    public var guardedTraining: Bool { self["guardedTraining"] > 0.5 }
}

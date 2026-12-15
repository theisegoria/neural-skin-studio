import Foundation
import simd

/// Free motion after the last contact disappears. Capture the pre-skin
/// displacement once and sample at absolute seconds since release.
public struct DentRelease: Sendable, Equatable {
    public let frequencyHz, dampingRatio: Double

    public init(frequencyHz: Double, dampingRatio: Double) throws {
        guard (0.25...2000).contains(frequencyHz), (0.001...8).contains(dampingRatio) else {
            throw StudioError("Use a frequency of 0.25–2,000 Hz and a damping ratio of 0.001–8.")
        }
        self.frequencyHz = frequencyHz
        self.dampingRatio = dampingRatio
    }

    /// Unit initial displacement, zero initial speed. Negative gain is rebound.
    public func sample(at seconds: Double) throws -> (gain: Double, velocity: Double) {
        guard (0...3600).contains(seconds) else { throw StudioError("Invalid release time.") }
        if seconds == 0 { return (1,0) }
        let w = 2 * Double.pi * frequencyHz, a = dampingRatio*w
        if dampingRatio <= 1 {
            let b = w*sqrt((1-dampingRatio)*(1+dampingRatio))
            let phase = b*seconds
            let sinc = phase == 0 ? 1 : sin(phase)/phase
            let envelope = exp(-a*seconds)
            let s = envelope*seconds*sinc
            return (envelope*cos(phase)+a*s,-w*w*s)
        }
        // Two decaying exponentials avoid cosh overflow. expm1 preserves
        // the limit for nearly equal roots just above critical damping.
        let offset = w*sqrt((dampingRatio-1)*(dampingRatio+1))
        let slow = -w*w/(a+offset)
        let e = exp(slow*seconds)
        let s = e * (-expm1(-2*offset*seconds))/(2*offset)
        return (e-slow*s,-w*w*s)
    }

    public func displacement(_ held: [SIMD3<Float>], at seconds: Double) throws -> [SIMD3<Float>] {
        let gain = Float(try sample(at:seconds).gain)
        return try held.map { value in
            guard value.x.isFinite, value.y.isFinite, value.z.isFinite else {
                throw StudioError("Invalid captured displacement.")
            }
            return value*gain
        }
    }
}

/// Full spatial degrees of freedom of the rest lattice. The reference advances
/// velocity and displacement independently at every node. Only the initial
/// loading shape and Rayleigh estimate use the first-order elastic tangent.
struct ReleaseReference {
    static let rate = 2400
    static let ticks = rate/2
    static let density: Float = 1000
    let projection: DentRelease
    let indentation: [Double]
    let substeps: Int
    let peakEnergyRatio: Double

    init(grid: Lattice, project p: Project, handle: DentField.Handle, depth: Float,
         drag: Double, refinement: Int = 1, ticks: Int = Self.ticks,
         capture: ((Int,[Point]) throws -> Void)? = nil) throws {
        guard (0.001...0.02).contains(depth), (10...2000).contains(drag),
              (1...4).contains(refinement), (1...Self.ticks).contains(ticks) else {
            throw StudioError("Invalid release reference settings.")
        }
        let young = Float(p["stiffness"])*1000, nu = Float(p["poisson"])
        let mu = young/(2*(1+nu)), lambda = young*nu/((1+nu)*(1-2*nu))
        let attachment = Float(p.values["gradient"] ?? 0.75)
        guard (0...8).contains(attachment) else { throw StudioError("Invalid skeleton attachment.") }
        let h = grid.spacing
        let stiffness = grid.weights.indices.map { i in
            let tether = 0.08 + attachment*abs(2*grid.weights[i]-1)
            return grid.mass[i]*(lambda+mu)*tether/(h*h)
        }
        let mass = grid.mass.map { $0*Self.density }
        let wave = sqrt((lambda+2*mu)*max(1,grid.gains.max() ?? 1,attachment)/Self.density)
        let n = max(1,Int(ceil(10*wave/(Float(Self.rate)*h))))*refinement
        guard n <= 128, grid.tets.count*n*ticks <= 120_000_000 else {
            throw StudioError("Release reference exceeds the integration budget. Increase cell size.")
        }
        substeps = n
        let dt = 1/Float(Self.rate*n)
        let damping = 1/(1+Float(drag)*dt)
        let row = grid.bindings[handle.vertex]
        func measure(_ x: [Point]) -> Float {
            -simd_dot(row.reduce(Point.zero) { $0+x[$1.0]*$1.1 },handle.normal)
        }
        var u = try grid.linearResponseNodes(handle,p)
        let scale = measure(u)
        guard scale.isFinite, scale > 1e-12 else { throw StudioError("Degenerate contact response.") }
        for i in u.indices { u[i] *= depth/scale }
        var velocity = [Point](repeating:.zero,count:u.count)
        var gradient = velocity
        var trace = [Double]()
        trace.reserveCapacity(ticks+1)
        grid.addTangent(u,mu:mu,lambda:lambda,gradient:&gradient)
        var shapeStiffness = 0.0, massNorm = 0.0
        for i in u.indices {
            shapeStiffness += Double(simd_dot(gradient[i]+u[i]*stiffness[i],u[i]))
            massNorm += Double(mass[i]*simd_length_squared(u[i]))
        }
        let frequency = sqrt(shapeStiffness/massNorm)/(2*Double.pi)
        var initialEnergy = 0.0, peak = 0.0
        for step in 0...ticks*n {
            if step.isMultiple(of:32) { try Task.checkCancellation() }
            for i in u.indices { gradient[i] = u[i]*stiffness[i] }
            let measureEnergy = step.isMultiple(of:n)
            let elastic = grid.releaseStress(u,mu:mu,bulk:lambda+mu,gradient:&gradient,measure:measureEnergy)
            if measureEnergy {
                var energy = elastic
                for i in u.indices {
                    energy += 0.5*Double(stiffness[i]*simd_length_squared(u[i])+mass[i]*simd_length_squared(velocity[i]))
                }
                if step == 0 { initialEnergy = energy }
                guard energy.isFinite, energy >= 0, initialEnergy > 0, energy <= initialEnergy*1.05 else {
                    throw StudioError("Unstable release reference. Increase cell size or lower stiffness.")
                }
                peak = max(peak,energy/initialEnergy)
                trace.append(Double(measure(u)))
                try capture?(step/n,u)
            }
            if step == ticks*n { break }
            for i in u.indices {
                velocity[i] = (velocity[i]-gradient[i]*(dt/mass[i]))*damping
                u[i] += velocity[i]*dt
            }
        }
        peakEnergyRatio = peak
        indentation = trace
        projection = try DentRelease(frequencyHz:frequency,dampingRatio:drag/(4*Double.pi*frequency))
    }

    /// Identify one mode using only the small calibration release. Fit the
    /// time series, phase and residual ringing across a range of amplitudes.
    func fit() throws -> DentRelease {
        let normalized = indentation.map { $0/indentation[0] }
        let energy = normalized.reduce(0.0) { $0+$1*$1 }
        let period = ReleaseTiming(indentation).periodSeconds
        let levels = (1...20).compactMap { i -> (Double,Int)? in
            let level = Double(i)/100
            guard let last = normalized.lastIndex(where:{ abs($0) >= level }),
                  last+1 < normalized.count else { return nil }
            return (level,last+1)
        }
        var waveform = [Double](repeating:0,count:normalized.count)
        func loss(_ mode: DentRelease) throws -> Double {
            var sum = 0.0
            for i in normalized.indices {
                let value = try mode.sample(at:Double(i)/Double(Self.rate)).gain
                waveform[i] = abs(value)
                let e = value-normalized[i]
                sum += e*e
            }
            var score = sum/energy
            if let period {
                guard mode.dampingRatio < 1 else { return .infinity }
                let damped = mode.frequencyHz*sqrt(1-mode.dampingRatio*mode.dampingRatio)
                let phase = 1/(damped*period)-1
                score += 4*phase*phase
            }
            // A long, low-amplitude tail has very little influence on squared
            // displacement. Compare its last excursion at every observed level.
            var tail = 0.0
            for (level,observed) in levels {
                let last = (waveform.lastIndex(where:{ $0 >= level }) ?? 0)+1
                let excess = Double(max(0,last-observed))/Double(observed)
                tail += excess*excess
            }
            return score+8*tail/Double(max(1,levels.count))
        }
        var best = projection
        var lowest = try loss(best)
        var increment = 0.20
        for _ in 0..<7 {
            try Task.checkCancellation()
            let center = best
            for a in -4...4 {
                for b in -4...4 {
                    let f = center.frequencyHz*exp(Double(a)*increment)
                    let z = center.dampingRatio*exp(Double(b)*increment)
                    guard let trial = try? DentRelease(frequencyHz:f,dampingRatio:z) else { continue }
                    let error = try loss(trial)
                    if error < lowest { best = trial; lowest = error }
                }
            }
            increment *= 0.4
        }
        return best
    }
}

extension Lattice {
    /// Stable Neo-Hookean energy in displacement coordinates. Evaluating the
    /// determinant increment directly avoids subtracting nearly equal rest energies.
    func releaseStress(_ u: [Point], mu: Float, bulk: Float,
                       gradient: inout [Point], measure: Bool, preserveOrientation: Bool = false) -> Double {
        var energy = 0.0
        for tet in tets {
            let v = tet.indices, root = u[v.x]
            let du = Matrix(columns:(u[v.y]-root,u[v.z]-root,u[v.w]-root))*tet.inv
            guard let (stress,density) = Self.elasticResponse(du,mu:mu,bulk:bulk,measure:measure,
                                                            preserveOrientation:preserveOrientation) else { return .infinity }
            let volume = tet.volume*tet.gain
            let (x,y,z) = ((stress*tet.inv.transpose)*volume).columns
            gradient[v.x] -= x+y+z
            gradient[v.y] += x
            gradient[v.z] += y
            gradient[v.w] += z
            if measure { energy += Double(volume*density) }
        }
        return energy
    }

    /// Shared stress and optional energy per unit rest volume at one integration point.
    @inline(__always)
    static func elasticResponse(_ du: Matrix, mu: Float, bulk: Float, measure: Bool,
                                preserveOrientation: Bool) -> (Matrix,Float)? {
        let (a,b,c) = du.columns
        let quadratic = simd_cross(b,c).x + simd_cross(c,a).y + simd_cross(a,b).z
        let remainder = quadratic + simd_dot(a,simd_cross(b,c))
        let change = a.x+b.y+c.z+remainder
        let f = matrix_identity_float3x3 + du
        let (i,j,k) = f.columns
        let cofactor = Matrix(columns:(simd_cross(j,k),simd_cross(k,i),simd_cross(i,j)))
        var pressure = bulk*change
        var barrier: Float = 0
        if preserveOrientation && change < -0.5 {
            // C² compression barrier. The reference approaches infinite
            // energy before any tetrahedron can reverse orientation.
            let jacobian = 1+change
            guard jacobian > 0 else { return nil }
            let gap = 0.5-jacobian
            barrier = 0.5*bulk*gap*gap*gap/jacobian
            pressure -= 0.5*bulk*gap*gap*(0.5+2*jacobian)/(jacobian*jacobian)
        }
        let stress = (f-cofactor)*mu + cofactor*pressure
        guard measure else { return (stress,0) }
        let norm = simd_length_squared(a)+simd_length_squared(b)+simd_length_squared(c)
        let density = mu*(0.5*norm-remainder)+0.5*bulk*change*change
        return (stress,density+barrier)
    }
}

public struct ReleaseTiming: Encodable, Sendable {
    public let periodSeconds, settledSeconds: Double?
    public let peakOutwardMeters: Double

    init(_ trace: [Double], rate: Int = ReleaseReference.rate) {
        var crossings = [Double]()
        for i in 1..<trace.count where trace[i-1] > 0 && trace[i] <= 0 {
            let fraction = trace[i-1]/(trace[i-1]-trace[i])
            crossings.append((Double(i-1)+fraction)/Double(rate))
        }
        periodSeconds = crossings.count >= 2 ? crossings[1]-crossings[0] : nil
        let last = trace.lastIndex { abs($0) >= 0.0005 } ?? -1
        // Require an observed quiet tail rather than mistaking a zero crossing for settling.
        settledSeconds = last + rate/20 < trace.count ? Double(last+1)/Double(rate) : nil
        peakOutwardMeters = max(0,-(trace.min() ?? 0))
    }
}

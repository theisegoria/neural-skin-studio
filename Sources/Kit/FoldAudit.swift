import simd

/// Experimental check-rigs comparison. The choice receives only the two
/// predictions, the unloaded surface and the probes. Reference displacements,
/// rig identity and random seeds have no role in the decision.
struct FoldComparison: Encodable {
    struct Geometry: Encodable {
        let reversedFaces: Int
        let sumSquaredPenetrationM2: Double

        init(_ loaded: [Point], unloaded: [Point], triangles: [SIMD3<Int>], probes: [ExternalCollider]) {
            typealias Vector = SIMD3<Double>
            func normal(_ points: [Point],_ t: SIMD3<Int>) -> Vector {
                let p = Vector(points[t.x])
                return simd_cross(Vector(points[t.y])-p,Vector(points[t.z])-p)
            }
            var reversed = 0
            for t in triangles {
                let initial = normal(unloaded,t)
                guard simd_length_squared(initial) > 0 else { continue }
                // A projected reversal can also be a turn through 90 degrees.
                // It does not by itself establish an inverted volume element.
                if simd_dot(initial,normal(loaded,t)) <= 0 { reversed += 1 }
            }
            var sum = 0.0
            for v in loaded {
                for probe in probes {
                    let gap = probe.sample(precise:Vector(v)).distance
                    if gap < 0 { sum += gap*gap }
                }
            }
            reversedFaces = reversed
            sumSquaredPenetrationM2 = sum
        }
    }

    let posed, alternate: Geometry
    let choosesAlternate: Bool

    init(unloaded: [Point], posed: [Point], alternate: [Point],
         triangles: [SIMD3<Int>], probes: [ExternalCollider]) {
        self.posed = Geometry(posed,unloaded:unloaded,triangles:triangles,probes:probes)
        self.alternate = Geometry(alternate,unloaded:unloaded,triangles:triangles,probes:probes)
        choosesAlternate = self.alternate.reversedFaces < self.posed.reversedFaces &&
            self.alternate.sumSquaredPenetrationM2 <= self.posed.sumSquaredPenetrationM2
    }
}

struct FoldAudit: Encodable {
    struct Decision: Encodable {
        let seed: UInt32
        let poseIndex, nominalDepthMM: Int
        let comparison: FoldComparison
    }

    var decisions = [Decision]()
    var alternateCount = 0
    var samples = 0
    var footprintMeanMM, footprintP95MM, dentP95MM, meanVolumeChangeError: Double?
    var withinLimit = false

    mutating func record(_ choice: FoldComparison, seed: UInt32, pose: Int, depth: Int) {
        decisions.append(Decision(seed:seed,poseIndex:pose,nominalDepthMM:depth,comparison:choice))
        if choice.choosesAlternate { alternateCount += 1 }
    }
}

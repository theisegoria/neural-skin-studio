import simd

/// Normal contact between non-neighbouring nodes in an equilibrium solve.
/// Keep active multipliers even if a trial step separates a pair. A rejected
/// trial must not change either the multipliers or the energy being minimised.
struct TissueContact {
    typealias V = SIMD3<Double>
    private typealias Pair = SIMD2<Int>
    private let rest: [Point]
    private let radius, spacing, stiffness: Double
    private var reference: [V] = []
    private var pairs: [Pair] = []
    private var held: [Pair:Double] = [:]
    private(set) var active = 0
    private(set) var deepest = 0.0

    init(nodes: [Point], spacing: Double, young: Double) {
        rest = nodes
        self.spacing = spacing
        radius = 0.82*spacing
        // A local spring scales with Young's modulus times area over length.
        stiffness = 12*young*spacing
    }

    private mutating func neighbours(_ p: [V]) -> Bool {
        // Pad by half a cell. Two nodes can close by at most that much before
        // either has moved a quarter-cell and the candidate list is rebuilt.
        let limit = spacing*spacing/16
        if reference.count == p.count &&
            !p.indices.contains(where: { !(simd_distance_squared(p[$0],reference[$0]) <= limit) }) {
            return true
        }
        typealias Key = SIMD3<Int32>
        let width = radius+0.5*spacing
        var cells = [Key:[Int]]()
        pairs = held.keys.sorted { ($0.x,$0.y) < ($1.x,$1.y) }
        for i in p.indices {
            let q = p[i]/width
            guard simd_length(q) < 1e8 else { reference = []; return false }
            let key = Key(Int32(floor(q.x)),Int32(floor(q.y)),Int32(floor(q.z)))
            for dx: Int32 in -1...1 {
                for dy: Int32 in -1...1 {
                    for dz: Int32 in -1...1 {
                        guard let indices = cells[key &+ Key(dx,dy,dz)] else { continue }
                        for j in indices where simd_distance_squared(p[i],p[j]) < width*width {
                            let pair = Pair(i,j)
                            if Double(simd_distance_squared(rest[i],rest[j])) >= 4.1*spacing*spacing,
                               held[pair] == nil { pairs.append(pair) }
                        }
                    }
                }
            }
            cells[key,default:[]].append(i)
        }
        reference = p
        return true
    }

    mutating func evaluate(_ p: [V], gradient: inout [V], diagonal: inout [Double]) -> Double {
        active = 0
        deepest = 0
        guard neighbours(p) else { return .infinity }
        var energy = 0.0
        for pair in pairs {
            let i = pair.x, j = pair.y, d = p[i]-p[j]
            let length = simd_length(d), overlap = radius-length
            let prior = held[pair] ?? 0
            let push = max(0,prior+stiffness*overlap)
            energy += (push*push-prior*prior)/(2*stiffness)
            guard push > 0 else { continue }
            active += 1
            deepest = max(deepest,overlap)
            let normal = length > 1e-12 ? d/length : simd_normalize(V(rest[i]-rest[j]))
            gradient[i] -= push*normal
            gradient[j] += push*normal
            diagonal[i] += stiffness
            diagonal[j] += stiffness
        }
        return energy
    }

    /// Commit only the accepted pose at the end of an inner minimisation.
    mutating func update(_ p: [V]) {
        for pair in pairs {
            let overlap = radius-simd_distance(p[pair.x],p[pair.y])
            let next = (held[pair] ?? 0)+stiffness*overlap
            held[pair] = next > 0 ? next : nil
        }
        reference = []
    }
}

extension Lattice {
    /// Point contact between non-neighbouring tissue nodes. Each unordered pair
    /// contributes equal and opposite displacement inside a local support radius.
    func contactCorrections(_ x: [Point]) -> [Point] {
        typealias Key = SIMD3<Int32>
        let radius = spacing * 0.82
        let radiusSquared = radius*radius
        var corrections = [Point](repeating:.zero,count:x.count)
        var cells = [Key:[Int]]()
        for i in x.indices {
            let p = x[i] / radius
            guard simd_length(p) < 1e8 else { continue }
            let key = Key(Int32(floor(p.x)), Int32(floor(p.y)), Int32(floor(p.z)))
            for dx: Int32 in -1...1 {
                for dy: Int32 in -1...1 {
                    for dz: Int32 in -1...1 {
                        guard let candidates = cells[key &+ Key(dx,dy,dz)] else { continue }
                        for j in candidates {
                            let d = x[i]-x[j]
                            let r2 = simd_length_squared(d)
                            if r2 >= radiusSquared || simd_distance_squared(nodes[i],nodes[j]) < 4.1*spacing*spacing { continue }
                            let n = r2 > 1e-14 ? d / sqrt(r2) : simd_normalize(nodes[i]-nodes[j])
                            let push = 0.12 * (radius - sqrt(r2)) * n
                            corrections[i] += push; corrections[j] -= push
                        }
                    }
                }
            }
            cells[key, default:[]].append(i)
        }
        return corrections
    }
}

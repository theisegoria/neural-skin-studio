import simd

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

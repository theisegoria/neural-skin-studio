import Foundation
import simd

/// All distances use metres in the posed mesh frame. Grid samples are X-fastest.
struct ExternalCollider: Codable, Equatable, Sendable {
    enum Kind: String, Codable, Sendable { case sphere, capsule, box, grid }
    let name: String
    let kind: Kind
    let center: Point
    var radius: Float?
    var end: Point?
    var halfSize: Point?
    var dimensions: [Int]?
    var spacing: Float?
    var distances: [Float]?

    func validate() throws {
        guard !name.isEmpty, name.utf8.count <= 128, simd_length(center) <= 2000 else {
            throw StudioError("Invalid collider name or location.")
        }
        switch kind {
        case .sphere, .capsule:
            guard let radius, (0.00001...100).contains(radius),
                  kind == .sphere || (end.map { simd_length($0) <= 2000 && simd_distance(center,$0) > 1e-6 } ?? false)
            else { throw StudioError("Invalid radius or endpoints for \(name).") }
        case .box:
            guard let halfSize, halfSize.min() > 0, halfSize.max() <= 100 else {
                throw StudioError("Invalid box half-size for \(name).")
            }
        case .grid:
            guard let d = dimensions, d.count == 3, d.allSatisfy({ (2...96).contains($0) }),
                  let spacing, (0.00001...10).contains(spacing), let values = distances,
                  values.count == d[0]*d[1]*d[2], values.allSatisfy({ abs($0) <= 1000 }) else {
                throw StudioError("Invalid signed distance grid for \(name).")
            }
            for i in values.indices where values[i] < 0 {
                let x = i%d[0], y = i/d[0]%d[1], z = i/(d[0]*d[1])
                guard x > 0, y > 0, z > 0, x < d[0]-1, y < d[1]-1, z < d[2]-1 else {
                    throw StudioError("Negative boundary sample in \(name).")
                }
            }
        }
    }

    static func validate(_ items: [Self]) throws {
        guard items.count <= 16, Set(items.map(\.name)).count == items.count,
              items.reduce(0,{ $0+($1.distances?.count ?? 0) }) <= 1_000_000 else {
            throw StudioError("Use at most 16 named colliders and one million grid values.")
        }
        for item in items { try item.validate() }
    }

    /// The caller validates the collider list once, before entering the nonlinear solve.
    func sample(_ p: Point) -> (distance: Float, gradient: Point) {
        let q = p-center
        switch kind {
        case .sphere, .capsule:
            var v = q
            if kind == .capsule {
                let axis = end!-center
                v -= axis*min(1,max(0,simd_dot(q,axis)/simd_length_squared(axis)))
            }
            let length = simd_length(v)
            return (length-radius!,length > 1e-8 ? v/length : Point(0,1,0))
        case .box:
            let offset = Point(abs(q.x),abs(q.y),abs(q.z))-halfSize!
            let d = simd_max(offset,.zero)
            let sign = Point(q.x >= 0 ? 1:-1,q.y >= 0 ? 1:-1,q.z >= 0 ? 1:-1)
            if d.max() > 0 { return (simd_length(d),simd_normalize(d)*sign) }
            var normal = Point.zero
            let i = offset.x == offset.max() ? 0 : (offset.y == offset.max() ? 1:2)
            normal[i] = sign[i]
            return (offset[i],normal)
        case .grid:
            let n = dimensions!, h = spacing!, samples = distances!
            let uvw = q/h + Point(Float(n[0]-1),Float(n[1]-1),Float(n[2]-1))*0.5
            guard uvw.min() >= 0, uvw.x < Float(n[0]-1), uvw.y < Float(n[1]-1),
                  uvw.z < Float(n[2]-1) else { return (.infinity,.zero) }
            let x = Int(uvw.x), y = Int(uvw.y), z = Int(uvw.z)
            let frac = uvw-Point(Float(x),Float(y),Float(z))
            var value: Float = 0, direction = Point.zero
            for k in 0..<8 {
                let a = k&1, b = (k>>1)&1, c = k>>2
                let v = samples[x+a+n[0]*(y+b+n[1]*(z+c))]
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

    /// Reject colliders hidden inside a closed body with no surface sample to push on.
    func checkPlacement(_ surface: [Point],_ triangles: [SIMD3<Int>]) throws {
        if surface.contains(where:{sample($0).distance < 0}) { return }
        let origin = kind == .capsule ? (center+end!)*0.5 : center
        let ray = simd_normalize(Point(1,0.2671,0.5193))
        var hits = 0
        for t in triangles {
            let a = surface[t.x], u = surface[t.y]-a, v = surface[t.z]-a
            let p = simd_cross(ray,v), determinant = simd_dot(u,p)
            if abs(determinant) < 1e-12 { continue }
            let r = origin-a
            let s = simd_dot(r,p)/determinant
            if s < 0 || s > 1 { continue }
            let cross = simd_cross(r,u)
            let w = simd_dot(ray,cross)/determinant
            if w >= 0 && s+w <= 1 && simd_dot(v,cross)/determinant > 0 { hits += 1 }
        }
        guard hits.isMultiple(of:2) else {
            throw StudioError("Collider \(name) is inside the body without surface contact. Move it outward.")
        }
    }
}

struct ContactReport: Encodable, Sendable {
    let forceModel = "uncalibrated-surface-penalty"
    var activePairs = 0
    var maximumPenetrationMeters: Float = 0
    var energyJoules: Float = 0
    var reactionNewtons = [String:Point]()
}

extension Project {
    var colliders: [ExternalCollider] {
        var list = contactCases ?? []
        if self["probe"] > 0.5 {
            let c = Point(Float(values["probeX"] ?? -11.5),Float(values["probeY"] ?? 8.4),Float(values["probeZ"] ?? 0))*0.01
            list.append(ExternalCollider(name:"Probe",kind:.sphere,center:c,radius:Float(values["probeRadius"] ?? 4)*0.01))
        }
        return list
    }
    public mutating func importColliders(_ data: Data) throws {
        guard data.count <= 32*1024*1024 else { throw StudioError("Contact file exceeds 32 MiB.") }
        let cases = try JSONDecoder().decode([ExternalCollider].self,from:data)
        try ExternalCollider.validate(cases)
        clearColliders()
        contactCases = cases.isEmpty ? nil : cases
    }

    public var importedColliderCount: Int { contactCases?.count ?? 0 }
    public mutating func clearColliders() { contactCases = nil; values["probe"] = nil }
}

extension Lattice {
    func vertexAreas() -> [Float] {
        var result = [Float](repeating:0,count:body.points.count)
        for t in body.triangles {
            let a = body.points[t.x], b = body.points[t.y], c = body.points[t.z]
            let share = simd_length(simd_cross(b-a,c-a))/6
            result[t.x] += share; result[t.y] += share; result[t.z] += share
        }
        return result
    }

    /// Apply the transpose of the trilinear surface embedding to contact gradients.
    /// The positive row sums precondition the stiff normal penalty in the relaxation.
    func externalContact(_ colliders: [ExternalCollider], _ areas: [Float], young: Float,
                         surface: [Point], gradient: inout [Point], diagonal: inout [Float],
                         preciseSpheres: Bool = false) -> ContactReport {
        var report = ContactReport()
        for collider in colliders {
            var reaction = Point.zero
            for i in surface.indices {
                let (distance,normal) = collider.sample(surface[i])
                var gap = distance
                if preciseSpheres,collider.kind == .sphere,let radius = collider.radius {
                    // Resolve sub-micrometre penalty gaps without losing bits
                    // from the subtraction of nearly equal surface radii.
                    let q = SIMD3<Double>(surface[i])-SIMD3<Double>(collider.center)
                    gap = Float(simd_length(q)-Double(radius))
                }
                guard gap < 0 else { continue }
                let stiffness = 180*young*areas[i]/spacing
                let force = (stiffness*gap)*normal
                report.activePairs += 1
                report.maximumPenetrationMeters = max(report.maximumPenetrationMeters,-gap)
                report.energyJoules += 0.5*stiffness*gap*gap
                reaction += force
                for (node,weight) in bindings[i] {
                    gradient[node] += force*weight
                    diagonal[node] += stiffness*weight*simd_length_squared(normal)
                }
            }
            report.reactionNewtons[collider.name] = reaction
        }
        return report
    }
}

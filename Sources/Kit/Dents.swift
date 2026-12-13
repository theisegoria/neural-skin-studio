import Foundation
import simd

struct DentContact: Sendable {
    let position, normal: Point
    let depth: Float
}

struct DentField: Sendable {
    struct Handle: Sendable { let vertex: Int, normal: Point }
    struct Sample: Sendable { let vertex: Int, displacement: Point }
    struct Result {
        var displacement: [Point]
        var active = 0, merged = 0, rejected = 0
    }
    let body: Body
    let radius: Float
    let handles: [Handle]
    let responses: [[Sample]]
    let matrix: [Float]

    init(_ grid: Lattice,_ p: Project) throws {
        let model = grid.body
        body = model
        let separation: Float = p["dentDetail"] > 0.5 ? 0.02 : 0.03
        radius = separation
        let region = Int(p["dentRegion"])
        var normals = Array(repeating:Point.zero,count:model.points.count)
        var orientation: Float = 0
        for t in model.triangles {
            let a = model.points[t.x], b = model.points[t.y], c = model.points[t.z]
            let n = simd_cross(b-a,c-a)
            orientation += simd_dot(a,n)
            normals[t.x] += n; normals[t.y] += n; normals[t.z] += n
        }
        // A deterministic dart order prevents the vertex ordering from favouring one end.
        var seed: UInt32 = 761
        var order = Array(model.points.indices)
        for i in order.indices.reversed() {
            seed = seed &* 1664525 &+ 1013904223
            order.swapAt(i,Int(seed)%Int(i+1))
        }
        var selected = [Handle]()
        for i in order {
            if (region == 1 && model.weights[i] >= 0.5) || (region == 2 && model.weights[i] < 0.5) { continue }
            let point = model.points[i]
            guard simd_distance(point,model.pivot) >= 0.05, simd_length_squared(normals[i]) > 1e-16,
                  selected.allSatisfy({simd_distance(model.points[$0.vertex],point) >= separation}) else { continue }
            selected.append(Handle(vertex:i,normal:simd_normalize(normals[i])*(orientation < 0 ? -1:1)))
            if selected.count == 256 { break }
        }
        guard !selected.isEmpty else { throw StudioError("No dent handles outside the joint exclusion zone.") }
        guard model.points.count*selected.count <= 4_000_000 else {
            throw StudioError("Use a smaller region for contact responses.")
        }
        handles = selected
        var fields = [[Sample]]()
        var m = Array(repeating:Float.zero,count:selected.count*selected.count)
        for (column,handle) in selected.enumerated() {
            try Task.checkCancellation()
            let field = try grid.linearResponse(handle,p)
            let peak = field.reduce(Float.zero) { max($0,simd_length($1)) }
            let threshold = 0.01*peak
            let scale = -simd_dot(field[handle.vertex],handle.normal)
            guard scale > 1e-12 && peak.isFinite && scale >= threshold else {
                throw StudioError("Unstable rest response. Check material and rig scale.")
            }
            let kept = field.indices.filter { simd_length(field[$0]) >= threshold }
            fields.append(kept.map { Sample(vertex:$0,displacement:field[$0]/scale) })
            for (row,other) in selected.enumerated() where simd_length(field[other.vertex]) >= threshold {
                m[row*selected.count+column] = -simd_dot(field[other.vertex]/scale,other.normal)
            }
        }
        matrix = m
        responses = fields
    }

    /// Convert one deepest point per collider from a posed mesh into rest space.
    func contacts(_ colliders: [ExternalCollider],angle: Float,posed: [Point]) -> [DentContact] {
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        var contacts = [DentContact]()
        for collider in colliders {
            var depth: Float = 0, index = 0, normal = Point.zero
            for (i,v) in posed.enumerated() {
                let sample = collider.sample(v)
                if -sample.distance > depth && simd_length_squared(sample.gradient) > 1e-12 {
                    depth = -sample.distance; index = i; normal = -simd_normalize(sample.gradient)
                }
            }
            guard depth > 0 else { continue }
            let n = bend.blended(body.weights[index]).inverse.act(normal)
            contacts.append(DentContact(position:body.points[index],normal:n,depth:min(0.02,depth)))
        }
        return contacts
    }

    /// Pivoted elimination on at most eight constraints. A singular system is rejected.
    static func coefficients(_ matrix: [Float],_ depths: [Float]) throws -> [Float] {
        var a = matrix, d = depths
        let n = d.count
        for i in 0..<n {
            var pivot = i
            for j in (i+1)..<n where abs(a[j*n+i]) > abs(a[pivot*n+i]) { pivot = j }
            guard abs(a[pivot*n+i]) >= 1e-6 else { throw StudioError("Dependent dent constraints.") }
            if pivot != i {
                for k in i..<n { a.swapAt(pivot*n+k,i*n+k) }
                d.swapAt(pivot,i)
            }
            let scale = a[i*n+i]
            for k in i..<n { a[i*n+k] /= scale }
            d[i] /= scale
            for j in 0..<n where i != j {
                let factor = a[j*n+i]
                for k in i..<n { a[j*n+k] -= factor*a[i*n+k] }
                d[j] -= factor*d[i]
            }
        }
        return d
    }

    func apply(_ contacts: [DentContact]) throws -> Result {
        var result = Result(displacement:Array(repeating:.zero,count:body.points.count))
        var ids = [Int](), depths = [Float]()
        for c in contacts {
            var best = radius*radius, id: Int?
            if c.depth > 0 && c.depth <= 0.02 && simd_distance(c.position,body.pivot) >= 0.05 {
                for (i,h) in handles.enumerated() where simd_dot(h.normal,c.normal) >= 0.5 {
                    let d = simd_distance_squared(body.points[h.vertex],c.position)
                    if d < best { id = i; best = d }
                }
            }
            guard let id else { result.rejected += 1; continue }
            if let j = ids.firstIndex(of:id) {
                depths[j] = max(depths[j],c.depth)
                result.merged += 1
            } else if ids.count < 8 {
                ids.append(id); depths.append(c.depth)
            } else { result.rejected += 1 }
        }
        let system = ids.flatMap { i in ids.map { j in matrix[i*handles.count+j] } }
        let weights = try Self.coefficients(system,depths)
        for (i,w) in zip(ids,weights) {
            for sample in responses[i] { result.displacement[sample.vertex] += w*sample.displacement }
        }
        result.active = ids.count
        return result
    }

    func pack(_ model: Correctives) -> Data {
        let base = model.pack(body:body)
        let g = model.dynamics == nil ? 0 : 7876
        var data = Data("NSKN".utf8)
        data.integer(3)
        data.append(base[8..<(base.count-g)])
        data.append(contentsOf:"DENT".utf8)
        data.integer(g); data.integer(handles.count)
        data.integer(responses.reduce(0){$0+$1.count})
        data.floats([radius])
        data.append(base.suffix(g))
        for h in handles {
            data.integer(h.vertex); data.floats([h.normal.x,h.normal.y,h.normal.z])
        }
        var offset = 0
        data.integer(0)
        for row in responses { offset += row.count; data.integer(offset) }
        for row in responses {
            for sample in row {
                data.integer(sample.vertex)
                let d = sample.displacement
                data.floats([d.x,d.y,d.z])
            }
        }
        data.floats(matrix)
        return data
    }
}

extension Lattice {
    /// First-order tangent of the rest-state energy under a unit inward load.
    func linearResponse(_ handle: DentField.Handle,_ p: Project) throws -> [Point] {
        let young = Float(p["stiffness"])*1000, nu = Float(p["poisson"])
        let mu = young/(2*(1+nu)), lambda = young*nu/((1+nu)*(1-2*nu))
        let gain = Float(p.values["gradient"] ?? 0.75)
        var u = [Point](repeating:.zero,count:nodes.count)
        let scale = spacing*spacing/(lambda+mu)
        for iteration in 0..<24 {
            if iteration.isMultiple(of:8) { try Task.checkCancellation() }
            var gradient = [Point](repeating:.zero,count:nodes.count)
            for (v,w) in bindings[handle.vertex] { gradient[v] += handle.normal*w }
            for tet in tets {
                let v = tet.indices, root = u[v.x]
                let du = Matrix(columns:(u[v.y]-root,u[v.z]-root,u[v.w]-root))*tet.inv
                let tr = du.columns.0.x+du.columns.1.y+du.columns.2.z
                var stress = (du+du.transpose)*mu
                stress.columns.0.x += lambda*tr
                stress.columns.1.y += lambda*tr
                stress.columns.2.z += lambda*tr
                let (a,b,c) = ((stress*tet.inv.transpose)*(tet.volume*tet.gain)).columns
                gradient[v.x] -= a+b+c; gradient[v.y] += a
                gradient[v.z] += b; gradient[v.w] += c
            }
            for i in u.indices {
                let tether = 0.08 + gain*abs(2*weights[i]-1)
                u[i] -= (gradient[i]*(scale/mass[i])+u[i]*tether)*(0.046/max(1,gains[i]))
            }
        }
        return bindings.map { row in row.reduce(Point.zero) { $0+u[$1.0]*$1.1 } }
    }
}

extension DentField {
    func pose(_ angle: Float,_ delta: [Point],_ colliders: [ExternalCollider]) throws -> ([Point],Result) {
        let base = body.pose(angle:angle,dq:true,correction:delta)
        let result = try apply(contacts(colliders,angle:angle,posed:base))
        guard result.active > 0 else { return (base,result) }
        let combined = zip(delta,result.displacement).map { $0+$1 }
        return (body.pose(angle:angle,dq:true,correction:combined),result)
    }
}

extension Engine {
    static func checkDents(_ p: Project,_ lattice: Lattice,_ model: Correctives,vectors: URL?) throws -> String {
        let field = try cache.dents(lattice,p)
        let body = lattice.body
        let inputs = field.handles.prefix(8).enumerated().map { i,h in
            DentContact(position:body.points[h.vertex],normal:h.normal,depth:Float(i+1)*0.001)
        }
        let witness = try field.apply(inputs)
        if let vectors {
            var data = Data()
            for v in witness.displacement { data.floats([v.x,v.y,v.z]) }
            try data.write(to:vectors,options:.atomic)
        }
        let start = Date()
        var checksum: Float = 0
        for i in 0..<500 {
            let response = try field.apply(inputs)
            checksum += response.displacement[i%body.points.count].x
        }
        let latency = -start.timeIntervalSinceNow*2000
        var result = [String:Double]()
        let extra = field.pack(model).count-model.pack(body:body).count
        result["addedBytes"] = Double(extra)
        result["bytesPerHandle"] = Double(extra)/Double(field.handles.count)
        result["handles"] = Double(field.handles.count)
        result["timedContacts"] = Double(inputs.count)
        result["cpuMicroseconds"] = latency
        result["checksum"] = Double(checksum)
        var samples = [String:[Float]](), seed: UInt32 = 761
        var active = 0, rejected = 0
        for i in 0..<100 {
            try Task.checkCancellation()
            seed = seed &* 1664525 &+ 1013904223
            let angle = Float(seed%136)*Float.pi/180
            let correction = model.predict(angle:angle)
            let base = body.pose(angle:angle,dq:true,correction:correction)
            let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
            let depth = Float(1 + (i*7)%20)*0.001
            var colliders = [ExternalCollider]()
            for j in 0...((i/5)%4) {
                seed = seed &* 1664525 &+ 1013904223
                let h = field.handles[Int(seed)%field.handles.count]
                let n = bend.blended(body.weights[h.vertex]).act(h.normal)
                let center = base[h.vertex]+n*(0.035-depth)
                colliders.append(ExternalCollider(name:"Probe \(j)",kind:.sphere,center:center,radius:0.035))
            }
            var test = p
            test.clearColliders()
            test.contactCases = colliders
            let reference = try solve(lattice,test,angle,external:true)
            let (predicted,response) = try field.pose(angle,correction,colliders)
            active += response.active; rejected += response.rejected
            for v in predicted.indices {
                let error = simd_distance(reference.vertices[v],predicted[v])
                samples["all",default:[]].append(error)
                samples[depth <= 0.01001 ? "shallow":"deep",default:[]].append(error)
                samples[simd_distance(body.points[v],body.pivot) < 0.08 ? "nearJoint":"away",default:[]].append(error)
                if colliders.contains(where: { $0.sample(base[v]).distance < 0 }) {
                    samples["contact",default:[]].append(error)
                }
            }
        }
        result["active"] = Double(active); result["rejected"] = Double(rejected)
        for (key,values) in samples {
            result[key+"MeanMeters"] = values.reduce(0.0) { $0 + Double($1) }/Double(values.count)
            result[key+"P95Meters"] = Double(values.sorted()[values.count*95/100])
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(result),as:UTF8.self)
    }
}

import Foundation
import simd

extension Engine {
    /// Bake sixteen morph targets plus a closing key. The target meshes already
    /// include the skeletal bend, so this export needs no external rig.
    static func exportMorph(_ p: Project, _ body: Body, _ model: Correctives, to url: URL) throws {
        try Task.checkCancellation()
        guard !body.points.isEmpty, !body.triangles.isEmpty, body.weights.count == body.points.count,
              model.vertices == body.points.count else {
            throw StudioError(verbatim:"The corrected body and morph model must have matching vertices and a triangle surface.")
        }
        guard let period = controls.first(where: { $0.key == "period" }), period.range.contains(p["period"]) else {
            throw StudioError(verbatim:"Choose a valid cycle duration before exporting the animation.")
        }
        let n = 16
        var bytes = Data(), views = [[String:Any]](), accessors = [[String:Any]]()
        bytes.reserveCapacity(12 * ((n+1)*body.points.count + body.triangles.count) + (n+1)*(n+1)*4)
        func accessor(_ stream: Data, _ type: String, _ count: Int, integer: Bool = false,
                      min: [Float]? = nil, max: [Float]? = nil) -> Int {
            let i = accessors.count
            views.append(["buffer":0,"byteOffset":bytes.count,"byteLength":stream.count])
            var entry: [String:Any] = ["bufferView":i,"count":count,"componentType":integer ? 5125:5126,"type":type]
            entry["min"] = min; entry["max"] = max
            accessors.append(entry)
            bytes.append(stream)
            return i
        }
        // Reuse one tightly packed stream. The bounds describe the exact deltas
        // written to the target, including negative values on a bent joint.
        var blob = Data(count:body.points.count * 12)
        func vectors(_ points: [Point], relative: Bool) throws -> Int {
            var lo = Point(repeating: .infinity), hi = Point(repeating: -.infinity)
            try blob.withUnsafeMutableBytes { (out: UnsafeMutableRawBufferPointer) in
                for i in points.indices {
                    if i.isMultiple(of:4096) { try Task.checkCancellation() }
                    let v = relative ? points[i] - body.points[i] : points[i]
                    guard v.x.isFinite, v.y.isFinite, v.z.isFinite else {
                        throw StudioError(verbatim:"The morph animation contains a non-finite position.")
                    }
                    lo = simd_min(lo,v)
                    hi = simd_max(hi,v)
                    out.storeBytes(of:v.x.bitPattern.littleEndian,toByteOffset:i*12,as:UInt32.self)
                    out.storeBytes(of:v.y.bitPattern.littleEndian,toByteOffset:i*12+4,as:UInt32.self)
                    out.storeBytes(of:v.z.bitPattern.littleEndian,toByteOffset:i*12+8,as:UInt32.self)
                }
            }
            return accessor(blob,"VEC3",points.count,min:[lo.x,lo.y,lo.z],max:[hi.x,hi.y,hi.z])
        }
        let base = try vectors(body.points,relative:false)
        let index = accessor(try body.packedTriangleIndices(),"SCALAR",body.triangles.count*3,integer:true)
        var targets = [[String:Int]]()
        let offsets = try cache.offsets(p,model)
        let cycle = FlexionCycle(p)
        for i in 0..<n {
            try Task.checkCancellation()
            let time = Double(i)/Double(n)
            let angle = cycle.angle(at:time)
            let extra = FlexionCycle.offset(offsets,at:time)
            let posed = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle,offset:extra))
            targets.append(["POSITION":try vectors(posed,relative:true)])
        }
        var times = Data(), weights = Data()
        for i in 0...n {
            times.floats([Float(i)*Float(p["period"])/Float(n)])
            weights.floats((0..<n).map { $0 == i%n ? Float(1) : 0 })
        }
        let key = accessor(times,"SCALAR",n+1,min:[0],max:[Float(p["period"])])
        let weight = accessor(weights,"SCALAR",(n+1)*n)
        let primitive: [String:Any] = ["attributes":["POSITION":base],"indices":index,"targets":targets]
        let animation: [String:Any] = ["samplers":[["input":key,"output":weight,"interpolation":"LINEAR"]],
                                          "channels":[["sampler":0,"target":["node":0,"path":"weights"]]]]
        let binary = url.pathExtension.lowercased() == "glb"
        var buffer: [String:Any] = ["byteLength":bytes.count]
        if !binary { buffer["uri"] = "data:application/octet-stream;base64," + bytes.base64EncodedString() }
        let scene: [String:Any] = ["asset":["version":"2.0","generator":Studio.name],"scene":0,
                                   "scenes":[["nodes":[0]]],"nodes":[["mesh":0]],"meshes":[["primitives":[primitive]]],
                                   "animations":[animation],"buffers":[buffer],"bufferViews":views,"accessors":accessors]
        try Task.checkCancellation()
        var data = try JSONSerialization.data(withJSONObject:scene,options:[.sortedKeys,.withoutEscapingSlashes])
        if binary {
            // GLB 2.0 embeds buffer zero after the JSON chunk. Pad chunks,
            // leaving the unpadded buffer length in the glTF descriptor.
            while !data.count.isMultiple(of: 4) { data.append(0x20) }
            while !bytes.count.isMultiple(of: 4) { bytes.append(0) }
            let length = 12 + 8 + data.count + 8 + bytes.count
            guard UInt32(exactly: length) != nil else {
                throw StudioError(verbatim:"The morph animation exceeds the GLB size limit.")
            }
            var container = Data(capacity: length)
            container.append(contentsOf: "glTF".utf8)
            container.integer(2)
            container.integer(length)
            container.integer(data.count)
            container.integer(0x4E4F534A) // JSON
            container.append(data)
            container.integer(bytes.count)
            container.integer(0x004E4942) // BIN
            container.append(bytes)
            data = container
        }
        try Task.checkCancellation()
        try data.write(to:url,options:.atomic)
    }
}

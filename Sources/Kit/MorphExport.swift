import Foundation
import simd

extension Engine {
    /// Bake sixteen morph targets plus a closing key. The target meshes already
    /// include the skeletal bend, so this export needs no external rig.
    static func exportMorph(_ p: Project, _ body: Body, _ model: Correctives, to url: URL) throws {
        let n = 16
        var bytes = Data(), views = [[String:Any]](), accessors = [[String:Any]]()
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
        func vectors(_ points: [Point]) -> Int {
            let lo = points.reduce(points[0],simd_min), hi = points.reduce(points[0],simd_max)
            var blob = Data()
            for v in points { blob.floats([v.x,v.y,v.z]) }
            return accessor(blob,"VEC3",points.count,min:[lo.x,lo.y,lo.z],max:[hi.x,hi.y,hi.z])
        }
        let base = vectors(body.points)
        var indices = Data()
        for t in body.triangles { indices.integer(t.x); indices.integer(t.y); indices.integer(t.z) }
        let index = accessor(indices,"SCALAR",body.triangles.count*3,integer:true)
        var targets = [[String:Int]]()
        let offsets = try cache.offsets(p,model)
        let cycle = FlexionCycle(p)
        for i in 0..<n {
            try Task.checkCancellation()
            let time = Double(i)/Double(n)
            let angle = cycle.angle(at:time)
            let extra = FlexionCycle.offset(offsets,at:time)
            let posed = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle,offset:extra))
            let delta = zip(posed,body.points).map { $0-$1 }
            targets.append(["POSITION":vectors(delta)])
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
        let buffer: [String:Any] = ["byteLength":bytes.count,"uri":"data:application/octet-stream;base64,"+bytes.base64EncodedString()]
        let scene: [String:Any] = ["asset":["version":"2.0","generator":Studio.name],"scene":0,
                                   "scenes":[["nodes":[0]]],"nodes":[["mesh":0]],"meshes":[["primitives":[primitive]]],
                                   "animations":[animation],"buffers":[buffer],"bufferViews":views,"accessors":accessors]
        try JSONSerialization.data(withJSONObject:scene,options:[.sortedKeys,.withoutEscapingSlashes]).write(to:url,options:.atomic)
    }
}

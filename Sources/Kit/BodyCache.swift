import Foundation

enum BodyCache {
    static func save(model: Correctives, body: Body, project: Project, offsets: [[Float]], to dir: URL) throws -> Int {
        let frames = max(2,Int((project["period"]*60).rounded()))
        try FileManager.default.createDirectory(at:dir,withIntermediateDirectories:false)
        let output = dir.appendingPathComponent("body.vertices.f32")
        try Data().write(to:output)
        let writer = try FileHandle(forWritingTo:output)
        defer { try? writer.close() }
        var triangles = Data()
        for t in body.triangles { triangles.integer(t.x); triangles.integer(t.y); triangles.integer(t.z) }
        try triangles.write(to:dir.appendingPathComponent("body.triangles.u32"),options:.atomic)
        for i in 0..<frames {
            try Task.checkCancellation()
            let angle = Engine.radians(project)*(0.5 + 0.5*cos(2 * Float.pi * Float(i)/Float(frames)))
            let delta = model.predict(angle:angle,offset:offsets.isEmpty ? nil:offsets[i])
            let posed = body.pose(angle:angle,dq:true,correction:delta)
            var block = Data()
            block.reserveCapacity(posed.count*12)
            for p in posed { block.floats([p.x,p.y,p.z]) }
            try writer.write(contentsOf:block)
        }
        let metadata: [String:Any] = ["format":"nskin.surface","version":1,"units":"m","up":"+Y","frames":frames,
                                     "fps":60,"vertices":body.points.count,"triangles":body.triangles.count,"dynamic":!offsets.isEmpty]
        let data = try JSONSerialization.data(withJSONObject:metadata,options:[.sortedKeys,.prettyPrinted])
        try data.write(to:dir.appendingPathComponent("manifest.json"),options:.atomic)
        return frames
    }
}

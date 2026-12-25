import Foundation

enum BodyCache {
    static func save(model: Correctives, body: Body, project: Project, offsets: [[Float]], to dir: URL) throws -> Int {
        let frames = FlexionCycle.frameCount(project)
        let cycle = FlexionCycle(project)
        return try write(body:body,frames:frames,dynamic:!offsets.isEmpty,to:dir) { i in
            let angle = cycle.angle(at:Double(i)/Double(frames))
            let delta = model.predict(angle:angle,offset:offsets.isEmpty ? nil:offsets[i])
            return body.pose(angle:angle,dq:true,correction:delta)
        }
    }

    /// A cancelled or failed frame must leave the requested name free for retry.
    static func write(body: Body, frames: Int, dynamic: Bool, to destination: URL,
                      positions: (Int) throws -> [Point]) throws -> Int {
        let fm = FileManager.default
        guard !fm.fileExists(atPath:destination.path) else {
            throw StudioError(verbatim:"Choose a new folder for the corrected body cache.")
        }
        try Task.checkCancellation()
        let dir = destination.deletingLastPathComponent().appendingPathComponent(".cloth-" + UUID().uuidString,isDirectory:true)
        try fm.createDirectory(at:dir,withIntermediateDirectories:false)
        defer { try? fm.removeItem(at:dir) }
        let output = dir.appendingPathComponent("body.vertices.f32")
        try Data().write(to:output)
        var triangles = Data()
        for t in body.triangles { triangles.integer(t.x); triangles.integer(t.y); triangles.integer(t.z) }
        try triangles.write(to:dir.appendingPathComponent("body.triangles.u32"),options:.atomic)
        let writer = try FileHandle(forWritingTo:output)
        do {
            for i in 0..<frames {
                try Task.checkCancellation()
                let posed = try positions(i)
                var block = Data()
                block.reserveCapacity(posed.count*12)
                for p in posed { block.floats([p.x,p.y,p.z]) }
                try writer.write(contentsOf:block)
            }
            try writer.close()
        } catch {
            try? writer.close()
            throw error
        }
        let metadata: [String:Any] = ["format":"nskin.surface","version":1,"units":"m","up":"+Y","frames":frames,
                                     "fps":60,"vertices":body.points.count,"triangles":body.triangles.count,"dynamic":dynamic]
        let data = try JSONSerialization.data(withJSONObject:metadata,options:[.sortedKeys,.prettyPrinted])
        try data.write(to:dir.appendingPathComponent("manifest.json"),options:.atomic)
        try Task.checkCancellation()
        try fm.moveItem(at:dir,to:destination)
        return frames
    }
}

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
        let triangles = try body.packedTriangleIndices()
        try triangles.write(to:dir.appendingPathComponent("body.triangles.u32"),options:.atomic)
        let writer = try FileHandle(forWritingTo:output)
        do {
            var block = Data(count:body.points.count * 12)
            for i in 0..<frames {
                try Task.checkCancellation()
                let posed = try positions(i)
                try Task.checkCancellation()
                guard posed.count == body.points.count else {
                    throw StudioError(verbatim:"The corrected body changed vertex count during export.")
                }
                try block.withUnsafeMutableBytes { (bytes: UnsafeMutableRawBufferPointer) in
                    for (j,p) in posed.enumerated() {
                        guard p.x.isFinite, p.y.isFinite, p.z.isFinite else {
                            throw StudioError(verbatim:"The corrected body contains a non-finite position.")
                        }
                        bytes.storeBytes(of:p.x.bitPattern.littleEndian,toByteOffset:j*12,as:UInt32.self)
                        bytes.storeBytes(of:p.y.bitPattern.littleEndian,toByteOffset:j*12+4,as:UInt32.self)
                        bytes.storeBytes(of:p.z.bitPattern.littleEndian,toByteOffset:j*12+8,as:UInt32.self)
                    }
                }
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

extension Body {
    /// Both the cloth cache and glTF use three little-endian indices without SIMD padding.
    func packedTriangleIndices() throws -> Data {
        var triangles = Data(count:self.triangles.count * 12)
        try triangles.withUnsafeMutableBytes { (bytes: UnsafeMutableRawBufferPointer) in
            for (i,t) in self.triangles.enumerated() {
                if i.isMultiple(of:4096) { try Task.checkCancellation() }
                guard points.indices.contains(t.x), points.indices.contains(t.y),
                      points.indices.contains(t.z) else { throw StudioError("Invalid triangle array.") }
                bytes.storeBytes(of:UInt32(t.x).littleEndian,toByteOffset:i*12,as:UInt32.self)
                bytes.storeBytes(of:UInt32(t.y).littleEndian,toByteOffset:i*12+4,as:UInt32.self)
                bytes.storeBytes(of:UInt32(t.z).littleEndian,toByteOffset:i*12+8,as:UInt32.self)
            }
        }
        return triangles
    }
}

import CryptoKit
import Darwin
import Foundation
import simd

/// A persistent folder of reference contact solves, one per pose and contact case.
///
///     manifest.json                  format, key, pose angles and one entry per stored solve
///     contacts/<n>.json              collider list of case n, in the `contacts` import format
///     solve.<i>.contact.<n>.d.f32    rest-space XYZ displacement per vertex for pose i, case n
///     solve.<i>.contact.<n>.x.f32    optional posed XYZ position per lattice node, same solve
///
/// A displacement is the solver's correction in metres. Add it to the bind mesh before
/// dual-quaternion skinning at the pose angle. Values are little-endian Float32.
/// An entry is reused only when the solver settings, mesh, pose angle and colliders all
/// match and its bytes still have the recorded SHA-256. Anything else is solved again.
struct ContactCache {
    static let format = "nskin.contact-cache"
    /// Raise this when the reference solver's arithmetic changes.
    static let solverRevision = 1

    struct Entry: Codable, Equatable {
        let pose: Int
        let contact: Int
        let key: String
        let sha256: String
        let activePairs: Int
        let maximumPenetrationMeters: Float
        let energyJoules: Float
        let reactionNewtons: [String:[Float]]
        /// Present only when the lattice node positions were stored with the solve. With
        /// them the whole solution is rebuilt bit for bit, not only its surface displacement.
        var nodesSha256: String?
        var energyDensity: Float?
        var volumeRatio: Float?
    }

    struct Manifest: Codable {
        var format = ContactCache.format
        var version = 1
        var units = "m"
        var frame = "rest"
        var vertices = 0
        var key = ""
        var poseRadians = [Float]()
        var cases = 0
        var entries = [Entry]()
    }

    struct Summary: Encodable, Equatable {
        var poses = 0, cases = 0
        var solved = 0, reused = 0, repaired = 0
        var bytes = 0
        var maximumPenetrationMeters: Float = 0
    }

    struct Solve {
        let correction: [Point]
        let entry: Entry
        let reused: Bool
    }

    let directory: URL
    let lattice: Lattice
    let project: Project
    let key: String
    private(set) var manifest: Manifest
    private(set) var summary = Summary()

    static func hex(_ bytes: Data) -> String {
        SHA256.hash(data:bytes).map { String(format:"%02x",$0) }.joined()
    }

    static func name(pose: Int, contact: Int) -> String { "solve.\(pose).contact.\(contact).d.f32" }
    static func nodesName(pose: Int, contact: Int) -> String { "solve.\(pose).contact.\(contact).x.f32" }

    private struct FileID: Hashable {
        let device: dev_t
        let inode: ino_t
        init(_ info: stat) { device = info.st_dev; inode = info.st_ino }
    }

    /// Inspect the entry itself. Neither a linked folder nor a directory in a
    /// binary slot belongs to the cache, even when its manifest is valid.
    private static func checkPath(_ url: URL, folder: Bool = false, inputs: Set<FileID> = []) throws {
        var info = stat()
        guard lstat(url.path,&info) == 0 else {
            if errno == ENOENT { return }
            throw StudioError(verbatim:"Could not check contact cache entry \(url.lastPathComponent).")
        }
        let type = info.st_mode & S_IFMT
        guard folder ? type == S_IFDIR : (type == S_IFREG && info.st_nlink == 1),
              !inputs.contains(FileID(info)) else {
            throw StudioError(verbatim:"Choose a different contact cache. \(url.lastPathComponent) is linked, in use as input or has the wrong type.")
        }
    }

    private func checkSlot(pose: Int, contact: Int, inputs: Set<FileID> = []) throws {
        try Self.checkPath(directory.appendingPathComponent("contacts/\(contact).json"),inputs:inputs)
        try Self.checkPath(directory.appendingPathComponent(Self.name(pose:pose,contact:contact)),inputs:inputs)
        try Self.checkPath(directory.appendingPathComponent(Self.nodesName(pose:pose,contact:contact)),inputs:inputs)
    }

    /// Everything that changes a reference solve, and nothing that only changes the view.
    static func key(_ p: Project,_ body: Body) throws -> String {
        var data = Data("\(format) \(solverRevision)\n".utf8)
        for name in ["stiffness","poisson","cell","iterations","gravity","selfContact","joint","axis"] {
            data.append(Data("\(name)=\(p[name].bitPattern)\n".utf8))
        }
        data.append(Data("gradient=\((p.values["gradient"] ?? 0.75).bitPattern)\n".utf8))
        // Include defaults too. An older key may have been saved with any
        // regional stiffness, even when this project now uses all ones.
        for region in ["stationaryGain","hingeGain","movingGain"] {
            data.append(Data("\(region)=\(p.regionGain(region).bitPattern)\n".utf8))
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        data.append(try encoder.encode(p.paint ?? []))
        data.integer(body.points.count); data.integer(body.triangles.count)
        for (point,weight) in zip(body.points,body.weights) { data.floats([point.x,point.y,point.z,weight]) }
        for t in body.triangles { data.integer(t.x); data.integer(t.y); data.integer(t.z) }
        data.floats([body.pivot.x,body.pivot.y,body.pivot.z,body.axis.x,body.axis.y,body.axis.z])
        return hex(data)
    }

    static func encode(_ colliders: [ExternalCollider]) throws -> Data {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys,.prettyPrinted]
        return try encoder.encode(colliders)
    }

    /// Open or start a cache. A folder that holds anything other than a contact cache is refused.
    init(directory: URL, lattice: Lattice, project: Project) throws {
        self.directory = directory
        self.lattice = lattice
        self.project = project
        key = try Self.key(project,lattice.body)
        let files = FileManager.default
        let manifestURL = directory.appendingPathComponent("manifest.json")
        try Self.checkPath(directory,folder:true)
        try Self.checkPath(manifestURL)
        try Self.checkPath(directory.appendingPathComponent("contacts"),folder:true)
        var isDirectory: ObjCBool = false
        var loaded: Manifest?
        if files.fileExists(atPath:directory.path,isDirectory:&isDirectory) {
            guard isDirectory.boolValue else { throw StudioError("The contact cache path is a file.") }
            if let data = try? Data(contentsOf:manifestURL) {
                guard data.count <= 16*1024*1024,
                      let found = try? JSONDecoder().decode(Manifest.self,from:data),
                      found.format == Self.format else {
                    throw StudioError("The folder has an unreadable contact cache manifest. Choose another folder.")
                }
                guard found.version == 1 else {
                    throw StudioError("This contact cache needs a newer version of \(Studio.name).")
                }
                loaded = found
            } else {
                let contents = try files.contentsOfDirectory(atPath:directory.path).filter { $0 != ".DS_Store" }
                guard contents.isEmpty else {
                    throw StudioError("The folder is not empty and is not a contact cache. Choose another folder.")
                }
            }
        } else {
            try files.createDirectory(at:directory,withIntermediateDirectories:true)
        }
        // Entries from other settings or another mesh stay on disk until a solve replaces them.
        var current = Manifest()
        if let loaded, loaded.key == key, loaded.vertices == lattice.body.points.count { current = loaded }
        current.key = key
        current.vertices = lattice.body.points.count
        manifest = current
    }

    func entryKey(_ angle: Float,_ colliders: Data) -> String {
        var data = Data(key.utf8)
        data.floats([angle])
        data.append(colliders)
        return Self.hex(data)
    }

    private func read(_ entry: Entry) -> [Point]? {
        let url = directory.appendingPathComponent(Self.name(pose:entry.pose,contact:entry.contact))
        let count = lattice.body.points.count
        guard let data = try? Data(contentsOf:url), data.count == 12*count,
              Self.hex(data) == entry.sha256 else { return nil }
        return Self.points(data,count)
    }

    private static func points(_ data: Data,_ count: Int) -> [Point] {
        data.withUnsafeBytes { raw in
            (0..<count).map { i in
                Point(raw.loadUnaligned(fromByteOffset:12*i,as:Float.self),
                      raw.loadUnaligned(fromByteOffset:12*i+4,as:Float.self),
                      raw.loadUnaligned(fromByteOffset:12*i+8,as:Float.self))
            }
        }
    }

    private static func check(pose: Int, angle: Float, contact: Int, colliders: [ExternalCollider]) throws {
        guard pose >= 0, pose < 4096, contact >= 0, contact < 4096, angle.isFinite else {
            throw StudioError("Invalid pose or contact case index.")
        }
        try ExternalCollider.validate(colliders)
    }

    /// The whole stored solution for one pose and case, or nil when the entry is missing,
    /// stale, damaged or was stored without lattice nodes. Never solves and never writes.
    /// The surface and its displacement are recomputed from the stored nodes with the
    /// arithmetic of `Lattice.solve`, so a hit equals the original solve bit for bit.
    func stored(pose: Int, angle: Float, contact: Int, colliders: [ExternalCollider]) throws -> Solution? {
        try Self.check(pose:pose,angle:angle,contact:contact,colliders:colliders)
        let wanted = entryKey(angle,try Self.encode(colliders))
        guard let entry = manifest.entries.first(where:{ $0.pose == pose && $0.contact == contact }),
              entry.key == wanted, let hash = entry.nodesSha256, let energy = entry.energyDensity,
              let volume = entry.volumeRatio else { return nil }
        let count = lattice.nodes.count
        let url = directory.appendingPathComponent(Self.nodesName(pose:pose,contact:contact))
        guard let data = try? Data(contentsOf:url), data.count == 12*count, Self.hex(data) == hash else { return nil }
        let x = Self.points(data,count)
        let body = lattice.body
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        let target = lattice.nodes.indices.map { bend.apply(lattice.nodes[$0],weight:lattice.weights[$0],dq:true) }
        let base = body.pose(angle:angle,dq:true)
        var correction = [Point](), surface = [Point]()
        for (i,entries) in lattice.bindings.enumerated() {
            var delta = Point.zero
            for (j,w) in entries { delta += (x[j]-target[j])*w }
            surface.append(base[i]+delta)
            correction.append(bend.blended(body.weights[i]).inverse.act(delta))
        }
        var report: ContactReport?
        if !colliders.isEmpty {
            var value = ContactReport()
            value.activePairs = entry.activePairs
            value.maximumPenetrationMeters = entry.maximumPenetrationMeters
            value.energyJoules = entry.energyJoules
            for (name,force) in entry.reactionNewtons where force.count == 3 {
                value.reactionNewtons[name] = Point(force[0],force[1],force[2])
            }
            report = value
        }
        return Solution(vertices:surface,positions:x,energy:energy,volume:volume,correction:correction,contact:report)
    }

    /// Store a finished solve in its slot, replacing whatever was there. With `nodes` the
    /// lattice positions are kept too, which `stored` needs. Call `finish` afterwards.
    @discardableResult
    mutating func record(_ solution: Solution, pose: Int, angle: Float, contact: Int,
                         colliders: [ExternalCollider], nodes: Bool) throws -> Entry {
        try Self.check(pose:pose,angle:angle,contact:contact,colliders:colliders)
        let bytes = try Self.encode(colliders)
        let count = lattice.body.points.count
        guard solution.correction.count == count, solution.positions.count == lattice.nodes.count else {
            throw StudioError("The solve does not belong to this contact cache.")
        }
        func pack(_ values: [Point]) throws -> Data {
            var payload = Data()
            payload.reserveCapacity(12*values.count)
            for v in values {
                guard v.x.isFinite, v.y.isFinite, v.z.isFinite else {
                    throw StudioError("The contact solve produced a displacement that is not finite.")
                }
                payload.floats([v.x,v.y,v.z])
            }
            return payload
        }
        let payload = try pack(solution.correction)
        let folder = directory.appendingPathComponent("contacts")
        try Self.checkPath(folder,folder:true)
        try checkSlot(pose:pose,contact:contact)
        try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
        try bytes.write(to:folder.appendingPathComponent("\(contact).json"),options:.atomic)
        try payload.write(to:directory.appendingPathComponent(Self.name(pose:pose,contact:contact)),options:.atomic)
        let report = solution.contact
        var entry = Entry(pose:pose,contact:contact,key:entryKey(angle,bytes),sha256:Self.hex(payload),
                          activePairs:report?.activePairs ?? 0,
                          maximumPenetrationMeters:report?.maximumPenetrationMeters ?? 0,
                          energyJoules:report?.energyJoules ?? 0,
                          reactionNewtons:(report?.reactionNewtons ?? [:]).mapValues { [$0.x,$0.y,$0.z] })
        let nodesURL = directory.appendingPathComponent(Self.nodesName(pose:pose,contact:contact))
        if nodes {
            let positions = try pack(solution.positions)
            try positions.write(to:nodesURL,options:.atomic)
            entry.nodesSha256 = Self.hex(positions)
            entry.energyDensity = solution.energy
            entry.volumeRatio = solution.volume
        } else {
            // A node file left by an earlier solve in this slot no longer matches.
            if unlink(nodesURL.path) != 0 && errno != ENOENT {
                throw StudioError(verbatim:"Could not remove stale contact cache positions.")
            }
        }
        if let slot = manifest.entries.firstIndex(where:{ $0.pose == pose && $0.contact == contact }) {
            manifest.entries[slot] = entry
        } else {
            manifest.entries.append(entry)
        }
        return entry
    }

    /// Return the stored displacement for one pose and case, solving and storing it when it is
    /// missing, stale or damaged. Call `finish` to record the new entries in the manifest.
    mutating func solve(pose: Int, angle: Float, contact: Int, colliders: [ExternalCollider]) throws -> Solve {
        try Self.check(pose:pose,angle:angle,contact:contact,colliders:colliders)
        let bytes = try Self.encode(colliders)
        let wanted = entryKey(angle,bytes)
        let slot = manifest.entries.firstIndex { $0.pose == pose && $0.contact == contact }
        let count = lattice.body.points.count
        if let slot, manifest.entries[slot].key == wanted {
            if let stored = read(manifest.entries[slot]) {
                summary.reused += 1
                summary.bytes += 12*count
                summary.maximumPenetrationMeters = max(summary.maximumPenetrationMeters,
                                                       manifest.entries[slot].maximumPenetrationMeters)
                return Solve(correction:stored,entry:manifest.entries[slot],reused:true)
            }
            summary.repaired += 1
        }
        var test = project
        test.clearColliders()
        test.contactCases = colliders.isEmpty ? nil : colliders
        let solution = try Engine.solve(lattice,test,angle,external:!colliders.isEmpty)
        let entry = try record(solution,pose:pose,angle:angle,contact:contact,colliders:colliders,nodes:false)
        summary.solved += 1
        summary.bytes += 12*count
        summary.maximumPenetrationMeters = max(summary.maximumPenetrationMeters,entry.maximumPenetrationMeters)
        return Solve(correction:solution.correction,entry:entry,reused:false)
    }

    /// The pose angle of every slot and the entries, for a caller that fills slots one at a time.
    var entries: [Entry] { manifest.entries }
    var poseRadians: [Float] { manifest.poseRadians }

    /// Write the manifest last, so an interrupted run leaves the previous manifest in place.
    mutating func finish(angles: [Float], cases: Int) throws -> Summary {
        manifest.poseRadians = angles
        manifest.cases = cases
        manifest.entries.sort { ($0.pose,$0.contact) < ($1.pose,$1.contact) }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys,.prettyPrinted]
        try encoder.encode(manifest).write(to:directory.appendingPathComponent("manifest.json"),options:.atomic)
        summary.poses = angles.count
        summary.cases = cases
        return summary
    }

    /// Evenly spaced flexion angles from rest to the project's flexion. One pose is the flexion itself.
    static func angles(_ p: Project, poses: Int) -> [Float] {
        let full = Engine.radians(p)
        return poses == 1 ? [full] : (0..<poses).map { full*Float($0)/Float(poses-1) }
    }

    /// Fill or refresh every pose and case in one pass.
    static func build(_ p: Project, lattice: Lattice, cases: [[ExternalCollider]], poses: Int,
                      directory: URL, protecting sources: [URL] = []) throws -> Summary {
        guard (1...64).contains(poses), (1...64).contains(cases.count) else {
            throw StudioError("Use 1 to 64 poses and 1 to 64 contact cases.")
        }
        var cache = try ContactCache(directory:directory,lattice:lattice,project:p)
        // Check the entire batch before its first solve. A later case file may
        // itself be the destination of an earlier case in the same refresh.
        let inputs = try Set(sources.map { url -> FileID in
            var info = stat()
            guard stat(url.path,&info) == 0 else {
                throw StudioError(verbatim:"Could not check contact cache input \(url.lastPathComponent).")
            }
            return FileID(info)
        })
        try checkPath(directory.appendingPathComponent("manifest.json"),inputs:inputs)
        for i in 0..<poses {
            try Task.checkCancellation()
            for n in cases.indices { try cache.checkSlot(pose:i,contact:n,inputs:inputs) }
        }
        let angles = angles(p,poses:poses)
        for (i,angle) in angles.enumerated() {
            for (n,colliders) in cases.enumerated() {
                try Task.checkCancellation()
                _ = try cache.solve(pose:i,angle:angle,contact:n,colliders:colliders)
            }
        }
        return try cache.finish(angles:angles,cases:cases.count)
    }

    /// `contact-cache project --out folder [--poses N] [--case cases.json]...`
    static func run(_ p: Project, lattice: Lattice, source: URL, options: [String]) throws -> String {
        var out: URL?, poses = 1, cases = [[ExternalCollider]]()
        var inputs = [source]
        var index = 0
        while index < options.count {
            guard index+1 < options.count else { throw StudioError(Engine.help) }
            let value = options[index+1]
            switch options[index] {
            case "--out" where out == nil: out = URL(fileURLWithPath:value)
            case "--poses":
                guard let n = Int(value), (1...64).contains(n) else { throw StudioError("Use 1 to 64 poses.") }
                poses = n
            case "--case":
                let file = URL(fileURLWithPath:value)
                inputs.append(file)
                let data = try Data(contentsOf:file)
                guard data.count <= 32*1024*1024 else { throw StudioError("Contact file exceeds 32 MiB.") }
                cases.append(try JSONDecoder().decode([ExternalCollider].self,from:data))
            default: throw StudioError(Engine.help)
            }
            index += 2
        }
        guard let out else { throw StudioError(Engine.help) }
        if FileManager.default.fileExists(atPath:out.path) {
            inputs += try Engine.linkedInputs(for:source,protecting:out)
        }
        if cases.isEmpty {
            guard !p.colliders.isEmpty else { throw StudioError("Add a probe, import contact cases or pass --case.") }
            cases = [p.colliders]
        }
        let summary = try build(p,lattice:lattice,cases:cases,poses:poses,directory:out,protecting:inputs)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys,.prettyPrinted]
        return String(decoding:try encoder.encode(summary),as:UTF8.self)
    }
}

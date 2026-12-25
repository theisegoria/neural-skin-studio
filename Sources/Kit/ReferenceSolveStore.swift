import Darwin
import Foundation

/// Reference solves for the document window, kept on disk so a preview of an unchanged
/// rig, pose and collider list reads its solve instead of running it again. Also kept
/// across launches.
///
/// Each rig and solver setting has its own folder, named by the start of its key. Every
/// such folder is an ordinary `nskin.contact-cache` whose pose i pairs with case i. A
/// solve goes to one of a few slots chosen by its key, so a folder never holds more
/// than `slots` solves. At most `rigs` folders are kept. The least recently written
/// one is removed when another is needed.
///
/// The store never makes a preview fail. A folder that cannot be read or written
/// only means the solve runs every time. Errors of the solve itself are passed on.
public final class ReferenceSolveStore: @unchecked Sendable {
    public struct Counts: Sendable, Equatable {
        /// Solves that ran, solves read back, and solves that ran but could not be stored.
        public var solved = 0, reused = 0, unsaved = 0
    }
    public let directory: URL
    public let slots: Int
    public let rigs: Int
    private let lock = NSLock()
    private var tally = Counts()

    /// `slots` is clamped to 1...256 and `rigs` to 1...64.
    public init(directory: URL, slots: Int = 32, rigs: Int = 8) {
        self.directory = directory
        self.slots = min(256,max(1,slots))
        self.rigs = min(64,max(1,rigs))
    }

    public var counts: Counts { lock.withLock { tally } }

    /// Up to four neighbouring slots for a hexadecimal entry key, the first being its own.
    private func candidates(_ key: String) -> [Int] {
        let home = Int(key.utf8.prefix(12).reduce(UInt64(0)) { ($0 &* 31) &+ UInt64($1) } % UInt64(slots))
        return (0..<min(4,slots)).map { (home+$0)%slots }
    }

    private static func isRigFolder(_ name: String) -> Bool {
        name.utf8.count == 16 && name.utf8.allSatisfy { ($0 >= 48 && $0 <= 57) || ($0 >= 97 && $0 <= 102) }
    }

    /// A hex name and a manifest alone do not establish ownership. Only prune
    /// complete, private preview caches with exactly the expected inventory.
    private struct SavedRig {
        let url: URL
        let date: Date
        let fingerprint: String
        let payloads: Set<String>
        let cases: Set<String>

        init?(_ url: URL) {
            let files = FileManager.default
            let manifest = url.appendingPathComponent("manifest.json")
            let contacts = url.appendingPathComponent("contacts")
            func isFolder(_ path: URL) -> Bool {
                var info = stat()
                return lstat(path.path,&info) == 0 && info.st_mode & S_IFMT == S_IFDIR
            }
            guard isFolder(url), isFolder(contacts),
                  let attributes = try? files.attributesOfItem(atPath:manifest.path),
                  attributes[.type] as? FileAttributeType == .typeRegular,
                  let size = attributes[.size] as? NSNumber, size.intValue <= 16*1024*1024,
                  let date = attributes[.modificationDate] as? Date,
                  let data = try? Data(contentsOf:manifest),
                  let index = try? JSONDecoder().decode(ContactCache.Manifest.self,from:data),
                  index.format == ContactCache.format, index.version == 1,
                  index.key.count == 64, index.key.hasPrefix(url.lastPathComponent),
                  (1...256).contains(index.entries.count) else { return nil }
            var payloads = Set<String>(), cases = Set<String>()
            for entry in index.entries {
                let slot = entry.pose
                guard entry.contact == slot, (0..<256).contains(slot),
                      entry.nodesSha256 != nil, cases.insert("\(slot).json").inserted else { return nil }
                payloads.insert(ContactCache.name(pose:slot,contact:slot))
                payloads.insert(ContactCache.nodesName(pose:slot,contact:slot))
            }
            guard let items = try? files.contentsOfDirectory(atPath:url.path),
                  Set(items) == payloads.union(["contacts","manifest.json"]),
                  let lists = try? files.contentsOfDirectory(atPath:contacts.path),
                  Set(lists) == cases else { return nil }
            func privateFile(_ path: URL) -> Bool {
                var info = stat()
                return lstat(path.path,&info) == 0 && info.st_mode & S_IFMT == S_IFREG && info.st_nlink == 1
            }
            guard privateFile(manifest), payloads.allSatisfy({ privateFile(url.appendingPathComponent($0)) }),
                  cases.allSatisfy({ privateFile(contacts.appendingPathComponent($0)) }) else { return nil }
            self.url = url
            self.date = date
            self.fingerprint = ContactCache.hex(data)
            self.payloads = payloads
            self.cases = cases
        }

        func evict() {
            // No recursive deletion. Leave unexpected directories and files
            // added during cleanup in place, even if a slot changed type.
            let folder = Darwin.open(url.path,O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)
            guard folder >= 0 else { return }
            defer { close(folder) }
            let contacts = openat(folder,"contacts",O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)
            guard contacts >= 0 else { return }
            defer { close(contacts) }
            guard SavedRig(url)?.fingerprint == fingerprint else { return }
            for name in cases { guard unlinkat(contacts,name,0) == 0 else { return } }
            for name in payloads { guard unlinkat(folder,name,0) == 0 else { return } }
            guard unlinkat(folder,"contacts",AT_REMOVEDIR) == 0,
                  unlinkat(folder,"manifest.json",0) == 0 else { return }
            _ = rmdir(url.path)
        }
    }

    /// Open the folder of this rig. Before a new one is made, the oldest folders this
    /// store made are removed. Nothing else in `directory` is touched.
    private func open(_ lattice: Lattice,_ p: Project) throws -> ContactCache {
        let files = FileManager.default
        var root = stat()
        if lstat(directory.path,&root) == 0 {
            guard root.st_mode & S_IFMT == S_IFDIR else {
                throw StudioError(verbatim:"The preview cache must be a local folder, not a link.")
            }
        } else if errno != ENOENT {
            throw StudioError(verbatim:"Could not inspect the preview cache.")
        }
        let name = String(try ContactCache.key(p,lattice.body).prefix(16))
        let folder = directory.appendingPathComponent(name,isDirectory:true)
        if !files.fileExists(atPath:folder.path) {
            let names = ((try? files.contentsOfDirectory(atPath:directory.path)) ?? []).filter(Self.isRigFolder)
            if names.count >= rigs {
                let owned = names.compactMap { SavedRig(directory.appendingPathComponent($0,isDirectory:true)) }
                    .sorted { $0.date < $1.date }
                for rig in owned.prefix(max(0,owned.count - rigs + 1)) { rig.evict() }
            }
            try files.createDirectory(at:directory,withIntermediateDirectories:true)
        }
        return try ContactCache(directory:folder,lattice:lattice,project:p)
    }

    /// The reference solve of `p` at `angle`, with its colliders when `external` is set.
    /// Equal bit for bit to `Engine.solve` whether it was read or run.
    func solution(_ lattice: Lattice,_ p: Project,_ angle: Float,external: Bool) throws -> Solution {
        let colliders = external ? p.colliders : []
        return try lock.withLock {
            var cache = try? open(lattice,p)
            var index = 0
            if let opened = cache, let bytes = try? ContactCache.encode(colliders) {
                let wanted = opened.entryKey(angle,bytes)
                let places = candidates(wanted)
                let taken = Dictionary(opened.entries.map { ($0.pose,$0.key) }) { first,_ in first }
                if let place = places.first(where:{ taken[$0] == wanted }),
                   let hit = try? opened.stored(pose:place,angle:angle,contact:place,colliders:colliders) {
                    tally.reused += 1
                    return hit
                }
                // Repair a damaged entry in place, else take a free neighbour, else the home slot.
                index = places.first { taken[$0] == wanted } ?? places.first { taken[$0] == nil } ?? places[0]
            } else {
                cache = nil
            }
            let solution = try Engine.solve(lattice,p,angle,external:external)
            tally.solved += 1
            do {
                guard var opened = cache else { throw StudioError("No contact cache.") }
                try opened.record(solution,pose:index,angle:angle,contact:index,colliders:colliders,nodes:true)
                var angles = opened.poseRadians
                if angles.count != slots { angles = [Float](repeating:0,count:slots) }
                angles[index] = angle
                _ = try opened.finish(angles:angles,cases:slots)
            } catch {
                tally.unsaved += 1
            }
            return solution
        }
    }
}

extension Engine {
    private static let referenceLock = NSLock()
    nonisolated(unsafe) private static var referenceStore: ReferenceSolveStore?

    /// Keep the reference solves of `stage` and `preview` in this folder. Pass nil to
    /// solve every time, which is the default and what the command-line tool does.
    public static func useReferenceCache(at directory: URL?) {
        let store = directory.map { ReferenceSolveStore(directory:$0) }
        referenceLock.withLock { referenceStore = store }
    }

    /// Solves run and read back since `useReferenceCache`, or nil without a cache.
    public static var referenceCacheCounts: ReferenceSolveStore.Counts? {
        referenceLock.withLock { referenceStore }?.counts
    }

    /// The reference solve behind the document window: stored when a cache is set.
    static func reference(_ lattice: Lattice,_ p: Project,_ angle: Float,external: Bool = false) throws -> Solution {
        guard let store = referenceLock.withLock({ referenceStore }) else {
            return try solve(lattice,p,angle,external:external)
        }
        return try store.solution(lattice,p,angle,external:external)
    }
}

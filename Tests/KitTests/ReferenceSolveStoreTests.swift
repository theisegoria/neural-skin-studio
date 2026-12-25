import Foundation
import Testing
import simd
@testable import StudioKit

private func scratch() throws -> URL {
    let url = FileManager.default.temporaryDirectory.appendingPathComponent("reference-solves-"+UUID().uuidString)
    try FileManager.default.createDirectory(at:url,withIntermediateDirectories:true)
    return url
}

private func bits(_ points: [Point]) -> [UInt32] {
    points.flatMap { [$0.x.bitPattern,$0.y.bitPattern,$0.z.bitPattern] }
}

/// Every field of the two solutions has the same bits.
private func same(_ a: Solution,_ b: Solution) -> Bool {
    bits(a.vertices) == bits(b.vertices) && bits(a.positions) == bits(b.positions) &&
        bits(a.correction) == bits(b.correction) && a.energy.bitPattern == b.energy.bitPattern &&
        a.volume.bitPattern == b.volume.bitPattern && a.contact?.activePairs == b.contact?.activePairs &&
        a.contact?.maximumPenetrationMeters.bitPattern == b.contact?.maximumPenetrationMeters.bitPattern &&
        a.contact?.energyJoules.bitPattern == b.contact?.energyJoules.bitPattern &&
        a.contact?.reactionNewtons.mapValues { bits([$0]) } == b.contact?.reactionNewtons.mapValues { bits([$0]) }
}

@Test func regionStiffnessInvalidatesPersistedReferenceAndContactSolves() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let body = Body.demo()
    var p = Project()
    p["iterations"] = 4
    p["cell"] = 4
    let initial = try Lattice(body,spacing:0.04,project:p)
    let angle = Engine.radians(p)
    let store = ReferenceSolveStore(directory:root)
    let original = try store.solution(initial,p,angle,external:false)
    let key = try ContactCache.key(p,body)
    for region in ["stationaryGain","hingeGain","movingGain"] {
        var next = p
        next[region] = 1
        #expect(try ContactCache.key(next,body) == key)
        next[region] = 3
        #expect(try ContactCache.key(next,body) != key)
        let lattice = try Lattice(body,spacing:0.04,project:next)
        #expect(lattice.gains != initial.gains)
        let reference = try Engine.solve(lattice,next,angle)
        if region == "hingeGain" { #expect(!same(reference,original)) }
        let reopened = ReferenceSolveStore(directory:root)
        #expect(try same(reopened.solution(lattice,next,angle,external:false),reference))
        #expect(reopened.counts.solved == 1 && reopened.counts.reused == 0)
        #expect(try same(reopened.solution(lattice,next,angle,external:false),reference))
        #expect(reopened.counts.solved == 1 && reopened.counts.reused == 1)
    }
}

@Test func referenceSolveStoreReadsBackExactSolves() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let folder = root.appendingPathComponent("solves")
    var p = Project()
    p["bend"] = 40
    p["probe"] = 1
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    let angle = Engine.radians(p)
    let direct = try Engine.solve(lattice,p,angle,external:true)
    #expect(direct.contact != nil && direct.contact!.activePairs > 0)

    let store = ReferenceSolveStore(directory:folder)
    let first = try store.solution(lattice,p,angle,external:true)
    #expect(store.counts == .init(solved:1,reused:0,unsaved:0) && same(first,direct))
    let second = try store.solution(lattice,p,angle,external:true)
    #expect(store.counts == .init(solved:1,reused:1,unsaved:0) && same(second,direct))
    // A new store on the same folder, as after a relaunch, reads the solve from disk.
    let later = ReferenceSolveStore(directory:folder)
    #expect(try same(later.solution(lattice,p,angle,external:true),direct))
    #expect(later.counts == .init(solved:0,reused:1,unsaved:0))

    // View settings and training history do not change the solve. Solver inputs do.
    var viewed = p
    viewed.values["overlay"] = 1
    viewed.values["shoulder"] = 30
    viewed["period"] = 2
    #expect(try same(later.solution(lattice,viewed,angle,external:true),direct))
    #expect(later.counts.reused == 2 && later.counts.solved == 0)
    // The collider-free solve of the same pose is a different entry.
    let bare = try later.solution(lattice,p,angle,external:false)
    #expect(try bare.contact == nil && same(bare,Engine.solve(lattice,p,angle)) && later.counts.solved == 1)
    #expect(try same(later.solution(lattice,p,angle,external:false),bare) && later.counts.reused == 3)
    var moved = p
    moved.values["probeY"] = 8.0
    let other = try later.solution(lattice,moved,angle,external:true)
    #expect(try later.counts.solved == 2 && same(other,Engine.solve(lattice,moved,angle,external:true)))
    #expect(!same(other,direct))
    #expect(try same(later.solution(lattice,moved,angle,external:true),other) && later.counts.reused == 4)
    let turned = try later.solution(lattice,p,angle*0.5,external:true)
    #expect(try later.counts.solved == 3 && same(turned,Engine.solve(lattice,p,angle*0.5,external:true)))
    var stiff = p
    stiff["stiffness"] = 60
    let firm = try later.solution(lattice,stiff,angle,external:true)
    #expect(try later.counts.solved == 4 && same(firm,Engine.solve(lattice,stiff,angle,external:true)))
    #expect(try same(later.solution(lattice,stiff,angle,external:true),firm) && later.counts.reused == 5)
    #expect(later.counts.unsaved == 0)
    // The first rig's solves are still there after the other stiffness was stored.
    #expect(try same(later.solution(lattice,p,angle,external:true),direct) && later.counts.reused == 6)

    // One folder per rig and solver setting, each an ordinary contact cache the existing reader opens.
    let rigs = try FileManager.default.contentsOfDirectory(atPath:folder.path).filter { $0 != ".DS_Store" }.sorted()
    let own = String(try ContactCache.key(p,lattice.body).prefix(16))
    let firmer = String(try ContactCache.key(stiff,lattice.body).prefix(16))
    #expect(rigs == [own,firmer].sorted() && own != firmer)
    struct Header: Decodable { let format: String; let version: Int; let cases: Int; let poseRadians: [Float] }
    let header = try JSONDecoder().decode(Header.self,from:Data(contentsOf:folder.appendingPathComponent(firmer)
        .appendingPathComponent("manifest.json")))
    #expect(header.format == "nskin.contact-cache" && header.version == 1 && header.cases == 32)
    #expect(header.poseRadians.count == 32)
    let reopened = try ContactCache(directory:folder.appendingPathComponent(firmer),lattice:lattice,project:stiff)
    #expect(reopened.entries.count == 1 && reopened.entries[0].nodesSha256 != nil)
    #expect(reopened.entries[0].pose == reopened.entries[0].contact)
    #expect(try ContactCache(directory:folder.appendingPathComponent(own),lattice:lattice,project:p).entries.count == 4)

    // Two rig folders at most: a third setting removes the least recently written one and
    // leaves anything else in the folder alone.
    try Data("keep".utf8).write(to:folder.appendingPathComponent("notes.txt"))
    let small = ReferenceSolveStore(directory:folder,rigs:2)
    var soft = p
    soft["stiffness"] = 15
    _ = try small.solution(lattice,soft,angle,external:true)
    let softer = String(try ContactCache.key(soft,lattice.body).prefix(16))
    let kept = try FileManager.default.contentsOfDirectory(atPath:folder.path).filter { $0 != ".DS_Store" }.sorted()
    #expect(kept == [firmer,softer,"notes.txt"].sorted())
}

@Test func referenceSolveStoreEvictsOnlyItsOwnFiles() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let files = FileManager.default
    let top = root.appendingPathComponent("solves")
    let store = ReferenceSolveStore(directory:top,slots:1,rigs:1)
    var p = Project()
    p["bend"] = 25
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    let angle = Engine.radians(p)
    let first = top.appendingPathComponent(String(try ContactCache.key(p,lattice.body).prefix(16)))
    _ = try store.solution(lattice,p,angle,external:false)
    // Reject the root link before looking for candidates. The fallback still
    // computes the preview, without evicting the original store's only rig.
    let link = root.appendingPathComponent("alias")
    try files.createSymbolicLink(at:link,withDestinationURL:top)
    let linked = ReferenceSolveStore(directory:link,slots:1,rigs:1)
    var second = p
    second["stiffness"] = 15
    _ = try linked.solution(lattice,second,angle,external:false)
    #expect(linked.counts == .init(solved:1,reused:0,unsaved:1))
    #expect(try files.contentsOfDirectory(atPath:top.path) == [first.lastPathComponent])
    let keep = first.appendingPathComponent("contacts/my-notes.txt")
    let userBytes = Data("user-authored".utf8)
    try userBytes.write(to:keep)
    let foreign = top.appendingPathComponent("1234567890abcdef")
    try files.createDirectory(at:foreign,withIntermediateDirectories:false)
    let other = foreign.appendingPathComponent("manifest.json")
    try userBytes.write(to:other)
    let clone = top.appendingPathComponent("abcdef0123456789")
    try files.copyItem(at:first,to:clone)
    let copy = clone.appendingPathComponent("manifest.json")
    let index = try Data(contentsOf:copy)
    try files.removeItem(at:clone.appendingPathComponent("contacts/my-notes.txt"))
    _ = try store.solution(lattice,second,angle,external:false)
    #expect(files.contents(atPath:keep.path) == userBytes)
    #expect(files.contents(atPath:other.path) == userBytes)
    #expect(files.contents(atPath:copy.path) == index)
    #expect(store.counts.unsaved == 0)
}

@Test func referenceSolveStoreRepairsDamageAndStaysBounded() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let top = root.appendingPathComponent("solves")
    var p = Project()
    p["bend"] = 25
    p["probe"] = 1
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    let folder = top.appendingPathComponent(String(try ContactCache.key(p,lattice.body).prefix(16)))
    let angle = Engine.radians(p)
    let direct = try Engine.solve(lattice,p,angle,external:true)
    // One slot: every solve lands in pose 0, case 0.
    let store = ReferenceSolveStore(directory:top,slots:1)
    #expect(try same(store.solution(lattice,p,angle,external:true),direct))
    let nodes = folder.appendingPathComponent(ContactCache.nodesName(pose:0,contact:0))
    let original = try Data(contentsOf:nodes)
    #expect(original.count == 12*lattice.nodes.count)
    for damage in 0..<3 {
        switch damage {
        case 0:
            var bytes = original
            bytes[bytes.count/2] ^= 0x10
            try bytes.write(to:nodes)
        case 1: try original.prefix(original.count-12).write(to:nodes)
        default: try FileManager.default.removeItem(at:nodes)
        }
        #expect(try same(store.solution(lattice,p,angle,external:true),direct))
        #expect(store.counts.solved == 2+damage && store.counts.reused == damage)
        #expect(try Data(contentsOf:nodes) == original)
        #expect(try same(store.solution(lattice,p,angle,external:true),direct))
    }
    // Other poses replace the single slot. The folder does not grow.
    for step in 1...5 {
        let other = angle*Float(step)/6
        #expect(try same(store.solution(lattice,p,other,external:true),Engine.solve(lattice,p,other,external:true)))
    }
    let names = try FileManager.default.contentsOfDirectory(atPath:folder.path).filter { $0 != ".DS_Store" }.sorted()
    #expect(names == ["contacts","manifest.json","solve.0.contact.0.d.f32","solve.0.contact.0.x.f32"])
    #expect(try FileManager.default.contentsOfDirectory(atPath:folder.appendingPathComponent("contacts").path) == ["0.json"])
    #expect(store.counts.unsaved == 0)

    // An entry stored without nodes, as the command-line cache writes it, is solved again.
    var cache = try ContactCache(directory:folder,lattice:lattice,project:p)
    _ = try cache.solve(pose:0,angle:angle,contact:0,colliders:p.colliders)
    _ = try cache.finish(angles:[angle],cases:1)
    #expect(!FileManager.default.fileExists(atPath:nodes.path))
    #expect(try cache.stored(pose:0,angle:angle,contact:0,colliders:p.colliders) == nil)
    let before = store.counts
    #expect(try same(store.solution(lattice,p,angle,external:true),direct))
    #expect(store.counts.solved == before.solved+1 && store.counts.reused == before.reused)

    // A place the store cannot use is left alone and the solve still comes back.
    let foreign = root.appendingPathComponent("notes.txt")
    try Data("keep".utf8).write(to:foreign)
    let blocked = ReferenceSolveStore(directory:foreign)
    #expect(try same(blocked.solution(lattice,p,angle,external:true),direct))
    #expect(try same(blocked.solution(lattice,p,angle,external:true),direct))
    #expect(blocked.counts == .init(solved:2,reused:0,unsaved:2))
    #expect(try Data(contentsOf:foreign) == Data("keep".utf8))
    // Errors of the solve itself still reach the caller.
    var buried = p
    buried.clearColliders()
    buried.contactCases = [ExternalCollider(name:"Inside",kind:.sphere,center:Point(-0.12,0,0),radius:0.004)]
    #expect(throws: StudioError.self) { try store.solution(lattice,buried,angle,external:true) }
}

@Test func documentPreviewsReuseStoredReferenceSolves() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    var p = Project()
    p["bend"] = 35
    p["probe"] = 1
    // Without a cache, which is the default, every preview solves.
    #expect(Engine.referenceCacheCounts == nil)
    let plain = try Engine.stage(p,page:2,mode:0,time:0)
    let thumbnail = try Engine.preview(p,mode:0,time:0.25)
    Engine.useReferenceCache(at:root.appendingPathComponent("solves"))
    defer { Engine.useReferenceCache(at:nil) }
    func positions(_ frame: StageFrame) -> [[UInt32]] { frame.panes.map { bits($0.vertices.map(\.position)) } }
    func labels(_ frame: StageFrame) -> [String] { frame.metrics.map { $0.0+"="+$0.1 } }
    for _ in 0..<3 {
        let frame = try Engine.stage(p,page:2,mode:0,time:0)
        #expect(positions(frame) == positions(plain) && labels(frame) == labels(plain))
        #expect(frame.titles == plain.titles && frame.ratios == plain.ratios)
        let small = try Engine.preview(p,mode:0,time:0.25)
        #expect(bits(small.mesh.vertices.map(\.position)) == bits(thumbnail.mesh.vertices.map(\.position)))
        #expect(small.metrics.map { $0.0+"="+$0.1 } == thumbnail.metrics.map { $0.0+"="+$0.1 })
    }
    // Other tests may preview through the same process-wide cache while it is set.
    let counts = try #require(Engine.referenceCacheCounts)
    #expect(counts.solved >= 2 && counts.reused >= 4 && counts.unsaved == 0,"\(counts)")
    #expect(labels(plain).contains { $0.hasPrefix("Penetration=") })
    Engine.useReferenceCache(at:nil)
    #expect(Engine.referenceCacheCounts == nil)
}

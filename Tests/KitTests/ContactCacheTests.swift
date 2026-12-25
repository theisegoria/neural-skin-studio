import Foundation
import Testing
import simd
@testable import StudioKit

private func scratch() throws -> URL {
    let url = FileManager.default.temporaryDirectory.appendingPathComponent("contact-cache-"+UUID().uuidString)
    try FileManager.default.createDirectory(at:url,withIntermediateDirectories:true)
    return url
}

private let press = ExternalCollider(name:"Press",kind:.sphere,center:Point(-0.115,0.084,0),radius:0.04)
private let pads = [Float(-1),Float(1)].map { sign in
    ExternalCollider(name:sign > 0 ? "Above":"Below",kind:.capsule,
                     center:Point(-0.145,sign*0.079,0),radius:0.03,end:Point(-0.09,sign*0.079,0))
}

@Test func contactCacheReusesExactSolves() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let folder = root.appendingPathComponent("cache")
    var p = Project()
    p["bend"] = 20
    let lattice = try Lattice(Body.demo(),spacing:0.02)
    let cases = [[press],pads,[]]
    let first = try ContactCache.build(p,lattice:lattice,cases:cases,poses:3,directory:folder)
    #expect(first.solved == 9 && first.reused == 0 && first.repaired == 0)
    #expect(first.poses == 3 && first.cases == 3)
    #expect(first.bytes == 9*12*lattice.body.points.count)
    #expect(first.maximumPenetrationMeters > 0 && first.maximumPenetrationMeters <= 0.001)
    let names = try FileManager.default.contentsOfDirectory(atPath:folder.path).sorted()
    #expect(names.count == 11 && names.contains("manifest.json") && names.contains("contacts"))
    #expect(names.contains("solve.2.contact.1.d.f32"))
    // Each stored case is a list the existing import command accepts.
    var imported = Project()
    try imported.importColliders(Data(contentsOf:folder.appendingPathComponent("contacts/1.json")))
    #expect(imported.colliders == pads)

    let second = try ContactCache.build(p,lattice:lattice,cases:cases,poses:3,directory:folder)
    #expect(second.solved == 0 && second.reused == 9 && second.repaired == 0)
    #expect(second.bytes == first.bytes)
    #expect(second.maximumPenetrationMeters.bitPattern == first.maximumPenetrationMeters.bitPattern)

    // A stored entry returns the bits of a fresh solve, and so does the collider-free case.
    var cache = try ContactCache(directory:folder,lattice:lattice,project:p)
    let angles = ContactCache.angles(p,poses:3)
    #expect(angles == [0,Engine.radians(p)/2,Engine.radians(p)])
    for (n,colliders) in cases.enumerated() {
        let stored = try cache.solve(pose:1,angle:angles[1],contact:n,colliders:colliders)
        #expect(stored.reused)
        var test = p
        test.contactCases = colliders.isEmpty ? nil : colliders
        let fresh = try Engine.solve(lattice,test,angles[1],external:true)
        #expect(stored.correction.count == fresh.correction.count)
        #expect(zip(stored.correction,fresh.correction).allSatisfy { a,b in
            a.x.bitPattern == b.x.bitPattern && a.y.bitPattern == b.y.bitPattern && a.z.bitPattern == b.z.bitPattern
        })
        #expect(stored.entry.activePairs == (fresh.contact?.activePairs ?? 0))
        let posed = lattice.body.pose(angle:angles[1],dq:true,correction:stored.correction)
        #expect(zip(posed,fresh.vertices).allSatisfy { simd_distance($0,$1) < 1e-5 })
    }
    let free = try cache.solve(pose:1,angle:angles[1],contact:2,colliders:[])
    let plain = try Engine.solve(lattice,p,angles[1])
    #expect(free.correction == plain.correction && free.entry.activePairs == 0)
    let pressed = try cache.solve(pose:1,angle:angles[1],contact:0,colliders:[press])
    #expect(pressed.correction != plain.correction && pressed.entry.activePairs > 0)
    #expect((pressed.entry.reactionNewtons["Press"]?[1] ?? 0) > 0)
}

@Test func contactCacheDetectsStaleAndDamagedEntries() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let folder = root.appendingPathComponent("cache")
    var p = Project()
    p["bend"] = 20
    let lattice = try Lattice(Body.demo(),spacing:0.02)
    #expect(try ContactCache.build(p,lattice:lattice,cases:[[press]],poses:2,directory:folder).solved == 2)
    let payload = folder.appendingPathComponent(ContactCache.name(pose:1,contact:0))
    let original = try Data(contentsOf:payload)

    // One flipped bit, a short file and a missing file are each solved again with the same bytes.
    var damaged = original
    damaged[17] ^= 0x10
    for broken in [damaged,original.prefix(original.count-4),nil] {
        if let broken { try broken.write(to:payload) } else { try FileManager.default.removeItem(at:payload) }
        let repaired = try ContactCache.build(p,lattice:lattice,cases:[[press]],poses:2,directory:folder)
        #expect(repaired.reused == 1 && repaired.solved == 1 && repaired.repaired == 1)
        #expect(try Data(contentsOf:payload) == original)
    }

    // View-only settings keep the entries. A moved collider, another pose or a material change do not.
    var view = p
    view["showLattice"] = 1; view["overlay"] = 1; view["period"] = 2
    #expect(try ContactCache.build(view,lattice:lattice,cases:[[press]],poses:2,directory:folder).reused == 2)
    var moved = press
    moved.radius = 0.041
    let changed = try ContactCache.build(p,lattice:lattice,cases:[[moved]],poses:2,directory:folder)
    #expect(changed.solved == 2 && changed.reused == 0)
    #expect(try Data(contentsOf:payload) != original)
    var bent = p
    bent["bend"] = 30
    let other = try ContactCache.build(bent,lattice:lattice,cases:[[moved]],poses:2,directory:folder)
    #expect(other.reused == 1 && other.solved == 1)
    var stiff = bent
    stiff["stiffness"] = 60
    let material = try ContactCache.build(stiff,lattice:lattice,cases:[[moved]],poses:2,directory:folder)
    #expect(material.solved == 2 && material.reused == 0)
    #expect(try ContactCache.build(stiff,lattice:lattice,cases:[[moved]],poses:2,directory:folder).reused == 2)

    // Refuse folders and manifests that belong to something else, and leave them untouched.
    let foreign = root.appendingPathComponent("foreign")
    try FileManager.default.createDirectory(at:foreign,withIntermediateDirectories:true)
    try Data("keep".utf8).write(to:foreign.appendingPathComponent("notes.txt"))
    #expect(throws: StudioError.self) {
        try ContactCache.build(p,lattice:lattice,cases:[[press]],poses:1,directory:foreign)
    }
    #expect(try FileManager.default.contentsOfDirectory(atPath:foreign.path) == ["notes.txt"])
    let manifest = folder.appendingPathComponent("manifest.json")
    let text = try String(contentsOf:manifest,encoding:.utf8)
    try Data(text.replacingOccurrences(of:"\"version\" : 1",with:"\"version\" : 2").utf8).write(to:manifest)
    #expect(throws: StudioError.self) {
        try ContactCache.build(p,lattice:lattice,cases:[[press]],poses:1,directory:folder)
    }
    try Data("{".utf8).write(to:manifest)
    #expect(throws: StudioError.self) {
        try ContactCache.build(p,lattice:lattice,cases:[[press]],poses:1,directory:folder)
    }
    #expect(throws: StudioError.self) {
        try ContactCache.build(p,lattice:lattice,cases:[],poses:1,directory:root.appendingPathComponent("none"))
    }
    let buried = ExternalCollider(name:"Inside",kind:.sphere,center:Point(-0.115,0,0),radius:0.005)
    do {
        _ = try ContactCache.build(p,lattice:lattice,cases:[[buried]],poses:1,directory:root.appendingPathComponent("buried"))
        Issue.record("Stored a buried collider.")
    } catch { #expect(error.localizedDescription.contains("Inside")) }
    #expect(!FileManager.default.fileExists(atPath:root.appendingPathComponent("buried/manifest.json").path))
}

@Test func contactCacheRefusesUnsafeRefreshBeforeWritingAnySlot() throws {
    let files = FileManager.default
    let root = try scratch()
    defer { try? files.removeItem(at:root) }
    let folder = root.appendingPathComponent("cache")
    let project = root.appendingPathComponent("arm.nskinproject")
    let first = root.appendingPathComponent("press.json")
    let next = root.appendingPathComponent("pads.json")
    var p = Project()
    p["bend"] = 20
    try p.encoded().write(to:project)
    try JSONEncoder().encode([press]).write(to:first)
    try JSONEncoder().encode(pads).write(to:next)
    let base = ["contact-cache",project.path,"--out",folder.path,"--case"]
    _ = try Engine.run(base+[first.path])
    let contacts = folder.appendingPathComponent("contacts")
    let saved = contacts.appendingPathComponent("0.json")
    let manifest = folder.appendingPathComponent("manifest.json")
    let original = try Data(contentsOf:saved), index = try Data(contentsOf:manifest)
    let alias = root.appendingPathComponent("case-alias.json")
    try files.createSymbolicLink(at:alias,withDestinationURL:saved)
    for input in [saved,alias] {
        #expect(throws: StudioError.self) { try Engine.run(base+[next.path,"--case",input.path]) }
        #expect(try Data(contentsOf:saved) == original)
    }
    // Even a conflict in the last slot must leave the first one untouched.
    let node = folder.appendingPathComponent(ContactCache.nodesName(pose:1,contact:0))
    try files.createDirectory(at:node,withIntermediateDirectories:false)
    let keep = node.appendingPathComponent("keep")
    try original.write(to:keep)
    #expect(throws: StudioError.self) { try Engine.run(base+[next.path,"--poses","2"]) }
    #expect(try Data(contentsOf:keep) == original)
    #expect(try Data(contentsOf:saved) == original)
    let elsewhere = root.appendingPathComponent("outside")
    try files.moveItem(at:contacts,to:elsewhere)
    try files.createSymbolicLink(at:contacts,withDestinationURL:elsewhere)
    #expect(throws: StudioError.self) { try Engine.run(base+[next.path]) }
    #expect(try Data(contentsOf:elsewhere.appendingPathComponent("0.json")) == original)
    #expect(try Data(contentsOf:manifest) == index)
}

@Test func contactCacheCommand() throws {
    let root = try scratch()
    defer { try? FileManager.default.removeItem(at:root) }
    let project = root.appendingPathComponent("arm.nskinproject")
    let cases = root.appendingPathComponent("pads.json")
    let folder = root.appendingPathComponent("cache")
    var p = Project()
    p["bend"] = 20; p["probe"] = 1
    try p.encoded().write(to:project)
    try JSONEncoder().encode(pads).write(to:cases)
    func summary(_ arguments: [String]) throws -> [String:Double] {
        try JSONDecoder().decode([String:Double].self,from:Data(Engine.run(arguments).utf8))
    }
    let first = try summary(["contact-cache",project.path,"--out",folder.path,"--poses","2"])
    #expect(first["solved"] == 2 && first["reused"] == 0 && first["cases"] == 1 && first["poses"] == 2)
    let again = try summary(["contact-cache",project.path,"--out",folder.path,"--poses","2"])
    #expect(again["solved"] == 0 && again["reused"] == 2)
    let extended = try summary(["contact-cache",project.path,"--poses","2","--case",cases.path,
                                "--case",cases.path,"--out",folder.path])
    #expect(extended["cases"] == 2 && extended["solved"] == 4 && extended["reused"] == 0)
    for bad in [["contact-cache",project.path],["contact-cache",project.path,"--out",folder.path,"--poses","0"],
                ["contact-cache",project.path,"--out",folder.path,"--poses"],
                ["contact-cache",project.path,"--out",folder.path,"--out",folder.path],
                ["contact-cache",project.path,"--out",project.path]] {
        #expect(throws: StudioError.self) { try Engine.run(bad) }
    }
    var bare = Project()
    bare["bend"] = 20
    try bare.encoded().write(to:project)
    #expect(throws: StudioError.self) { try Engine.run(["contact-cache",project.path,"--out",folder.path]) }
    #expect(Engine.help.contains("contact-cache"))
}

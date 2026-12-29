import Testing
import Foundation
import simd
@testable import StudioKit

@Test func skinPreservesContentsOfLinkedFoldersThroughAliasesAndRedo() async throws {
    let fm = FileManager.default
    let root = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    let folder = root.appendingPathComponent("Bundle")
    let meshes = folder.appendingPathComponent("Meshes")
    let project = root.appendingPathComponent("Skin.nskinproject")
    let shortcut = root.appendingPathComponent("Shortcuts")
    try fm.createDirectory(at:meshes,withIntermediateDirectories:true)
    defer { try? fm.removeItem(at:root) }
    try fm.createDirectory(at:shortcut,withIntermediateDirectories:false)
    let via = shortcut.appendingPathComponent("model")
    let alias = shortcut.appendingPathComponent("Alias.nskinproject")
    try fm.createSymbolicLink(at:via,withDestinationURL:meshes)
    try fm.createSymbolicLink(at:alias,withDestinationURL:project)
    let mesh = meshes.appendingPathComponent("pose.obj")
    let bytes = Data("v 1 2 3".utf8)
    try bytes.write(to:mesh)
    try Data("{}".utf8).write(to:folder.appendingPathComponent("manifest.json"))
    var timeline = try HistoryTimeline(data:Project().encoded(),tool:Studio.cli)
    timeline.enable()
    try timeline.link(HistoryReference.make(file:folder,relativeTo:project,kind:"mesh",role:"input"))
    try timeline.undo()
    try timeline.encoded().write(to:project)
    for source in [project,alias] {
        for output in [mesh,via.appendingPathComponent("pose.obj")] {
            await #expect(throws:StudioError.self) {
                try await Engine.writeEditorExport(to:output,document:{ (source,nil) }) { target in
                    try Data("replacement".utf8).write(to:target)
                }
            }
            #expect(try Data(contentsOf:mesh) == bytes)
        }
    }
    let sibling = root.appendingPathComponent("Bundle2")
    try fm.createDirectory(at:sibling,withIntermediateDirectories:false)
    let fresh = sibling.appendingPathComponent("pose.obj")
    try Data().write(to:fresh)
    try await Engine.writeEditorExport(to:fresh,document:{ (project,nil) }) { try bytes.write(to:$0) }
    #expect(try Data(contentsOf:fresh) == bytes)
}

@Test func editorExportsProtectProjectsAndSavedAndUnsavedLinks() async throws {
    let fm = FileManager.default
    let root = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString,isDirectory:true)
    try fm.createDirectory(at:root,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:root) }
    let project = root.appendingPathComponent("Character.\(Studio.projectExtension)")
    let other = root.appendingPathComponent("Other.NSKINPROJECT")
    let saved = root.appendingPathComponent("Source.gltf")
    let pending = root.appendingPathComponent("Pending.obj")
    let alias = root.appendingPathComponent("Alias.obj")
    let via = root.appendingPathComponent("via")
    let bytes = Data("preserve".utf8)
    for url in [saved,pending,other] { try bytes.write(to:url) }
    var timeline = try HistoryTimeline(data:Project().encoded(),tool:Studio.cli)
    timeline.enable()
    try timeline.encoded().write(to:project)
    try timeline.link(HistoryReference.make(file:saved,relativeTo:project,kind:"mesh",role:"saved"))
    let archive = try timeline.encoded()
    try archive.write(to:project)
    try timeline.undo()
    try timeline.link(HistoryReference.make(file:pending,relativeTo:project,kind:"mesh",role:"new"))
    let linked = timeline
    try timeline.undo()
    let live = timeline
    // The disk-only link was discarded by branching. The new link exists only in redo.
    #expect(live.references.isEmpty && live.redoName != nil)
    try fm.createSymbolicLink(at:alias,withDestinationURL:pending)
    try fm.createSymbolicLink(at:via,withDestinationURL:root)
    let body = Body.demo()
    let pose = ReferenceSurface(body.points,body:body,angle:0)
    for url in [saved,pending,alias,via.appendingPathComponent("Pending.obj"),other,project] {
        await #expect(throws: StudioError.self) {
            try await Engine.writeEditorExport(to:url,document:{ (project,live) }) { target in
                try pose.writeOBJ(to:target)
            }
        }
    }
    for url in [saved,pending,other] { #expect(try Data(contentsOf:url) == bytes) }
    #expect(try Data(contentsOf:project) == archive)
    #expect(try fm.destinationOfSymbolicLink(atPath:alias.path) == pending.path)

    // A previously unlinked output becomes an input while the worker is busy.
    let fresh = root.appendingPathComponent("Fresh.\(Studio.projectExtension)")
    try Project().encoded().write(to:fresh)
    let marker = root.appendingPathComponent("added")
    await #expect(throws: StudioError.self) {
        try await Engine.writeEditorExport(to:pending,document:{
            (fresh,FileManager.default.fileExists(atPath:marker.path) ? linked : nil)
        }) { target in
            try pose.writeOBJ(to:target)
            try Data().write(to:marker)
        }
    }
    #expect(try Data(contentsOf:pending) == bytes)
}

@Test func editorExportsPublishOnlyTheConfirmedDestination() async throws {
    let fm = FileManager.default
    let root = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString,isDirectory:true)
    try fm.createDirectory(at:root,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:root) }
    let output = root.appendingPathComponent("Preview.obj")
    let first = Data("first".utf8), second = Data("second".utf8), arrived = Data("new edit".utf8)
    for bytes in [first,second] {
        try await Engine.writeEditorExport(to:output,document:{ (nil,nil) }) { target in
            try bytes.write(to:target)
        }
        #expect(try Data(contentsOf:output) == bytes)
    }
    await #expect(throws: StudioError.self) {
        try await Engine.writeEditorExport(to:output,document:{ (nil,nil) }) { target in
            try first.write(to:target)
            try arrived.write(to:output,options:.atomic)
        }
    }
    #expect(try Data(contentsOf:output) == arrived)
    let alias = root.appendingPathComponent("Hard.obj")
    try fm.linkItem(at:output,to:alias)
    await #expect(throws: StudioError.self) {
        try await Engine.writeEditorExport(to:alias,document:{ (nil,nil) }) { target in
            try first.write(to:target,options:.atomic)
        }
    }
    #expect(try Data(contentsOf:alias) == arrived)
    #expect(try fm.contentsOfDirectory(atPath:root.path).sorted() == ["Hard.obj","Preview.obj"])
}

@Test func cancelledBodyCacheLeavesNoFilesAndCanBeRetried() async throws {
    let fm = FileManager.default
    let root = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString,isDirectory:true)
    try fm.createDirectory(at:root,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:root) }
    let body = Body.demo()
    let output = root.appendingPathComponent("Body",isDirectory:true)
    for frame in [1,2] {
        let task = Task {
            try BodyCache.write(body:body,frames:3,dynamic:false,to:output) { index in
                if index == frame { withUnsafeCurrentTask { $0?.cancel() } }
                return body.points
            }
        }
        await #expect(throws: CancellationError.self) { try await task.value }
        #expect(try fm.contentsOfDirectory(atPath:root.path).isEmpty)
        guard !fm.fileExists(atPath:output.path) else { return }
    }
    #expect(throws: CocoaError.self) {
        try BodyCache.write(body:body,frames:3,dynamic:false,to:output) { index in
            if index == 1 { throw CocoaError(.fileWriteOutOfSpace) }
            return body.points
        }
    }
    #expect(try fm.contentsOfDirectory(atPath:root.path).isEmpty)
    let frames = try BodyCache.write(body:body,frames:3,dynamic:false,to:output) { _ in body.points }
    #expect(frames == 3)
    let file = output.appendingPathComponent("body.vertices.f32")
    let saved = try Data(contentsOf:file)
    #expect(saved.count == 3 * body.points.count * 12)
    #expect(try fm.contentsOfDirectory(atPath:output.path).sorted() == ["body.triangles.u32","body.vertices.f32","manifest.json"])
    #expect(throws: StudioError.self) {
        try BodyCache.write(body:body,frames:2,dynamic:false,to:output) { _ in body.points }
    }
    #expect(try Data(contentsOf:file) == saved)
}

@Test func clothCachePacksThreeLittleEndianWordsAndReusesFramesWithoutResidue() throws {
    let fm = FileManager.default
    let output = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString,isDirectory:true)
    defer { try? fm.removeItem(at:output) }
    let body = offsetTetrahedron(at:Point(-1.5,2,0.25))
    var changed = Array(body.points.reversed())
    changed[0] = Point(-0.0,Float.leastNormalMagnitude,-7.75)
    let poses = [body.points,changed,Array(repeating:Point.zero,count:body.points.count)]
    _ = try BodyCache.write(body:body,frames:poses.count,dynamic:true,to:output) { poses[$0] }
    let xyz = try Data(contentsOf:output.appendingPathComponent("body.vertices.f32"))
    let indices = try Data(contentsOf:output.appendingPathComponent("body.triangles.u32"))
    var expected = Data()
    for pose in poses {
        for point in pose { expected.floats([point.x,point.y,point.z]) }
    }
    #expect(xyz == expected)
    var topology = Data()
    for face in body.triangles {
        topology.integer(face.x); topology.integer(face.y); topology.integer(face.z)
    }
    #expect(indices == topology)
}

@Test func clothCacheRejectsInvalidTopologyAndDamagedFramesBeforePublishing() throws {
    let fm = FileManager.default
    let parent = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString,isDirectory:true)
    try fm.createDirectory(at:parent,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:parent) }
    let output = parent.appendingPathComponent("Body",isDirectory:true)
    let body = offsetTetrahedron(at:.zero)
    for bad in [-1,body.points.count] {
        var mesh = body
        mesh.triangles[0].y = bad
        #expect(throws:StudioError.self) {
            try BodyCache.write(body:mesh,frames:2,dynamic:false,to:output) { _ in body.points }
        }
        #expect(try fm.contentsOfDirectory(atPath:parent.path).isEmpty)
    }
    var broken = body.points
    broken[2].z = .nan
    for damaged in [broken,Array(body.points.dropLast()),body.points + [.zero]] {
        #expect(throws:StudioError.self) {
            try BodyCache.write(body:body,frames:2,dynamic:false,to:output) { $0 == 0 ? body.points : damaged }
        }
        #expect(try fm.contentsOfDirectory(atPath:parent.path).isEmpty)
    }
    #expect(try BodyCache.write(body:body,frames:1,dynamic:false,to:output) { _ in body.points } == 1)
}

/// One closed column with every corner driven by a single joint. The two
/// end caps bind the first and last two node layers, 50 cm apart.
private func deepColumnRig() -> Data {
    var bytes = Data()
    for z: Float in [0.0025,0.5025] {
        bytes.floats([0.0025,0.0025,z, 0.0075,0.0025,z, 0.0075,0.0075,z, 0.0025,0.0075,z])
    }
    bytes.append(Data(repeating:0,count:32))
    for _ in 0..<8 { bytes.append(contentsOf:[255,0,0,0]) }
    bytes.append(contentsOf:[0,2,1, 0,3,2, 4,5,6, 4,6,7, 0,1,5, 0,5,4,
                             1,2,6, 1,6,5, 2,3,7, 2,7,6, 3,0,4, 3,4,7])
    return Data("""
    {"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0,1]}],
     "nodes":[{"name":"Hinge"},{"mesh":0,"skin":0}],"skins":[{"joints":[0]}],
     "buffers":[{"byteLength":196,"uri":"data:application/octet-stream;base64,\(bytes.base64EncodedString())"}],
     "bufferViews":[{"buffer":0,"byteLength":96},{"buffer":0,"byteOffset":96,"byteLength":32},
                    {"buffer":0,"byteOffset":128,"byteLength":32},{"buffer":0,"byteOffset":160,"byteLength":36}],
     "accessors":[{"bufferView":0,"type":"VEC3","count":8,"componentType":5126,
                   "min":[0.0025,0.0025,0.0025],"max":[0.0075,0.0075,0.5025]},
                  {"bufferView":1,"type":"VEC4","count":8,"componentType":5121},
                  {"bufferView":2,"type":"VEC4","count":8,"componentType":5121,"normalized":true},
                  {"bufferView":3,"type":"SCALAR","count":36,"componentType":5121}],
     "meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":3}]}]}
    """.utf8)
}

@Test func gltfRigidColumnRotatesThroughItsEntireInterior() throws {
    let url = URL(fileURLWithPath:"Tall.gltf")
    var p = try Engine.importCharacter(deepColumnRig(),from:url,replacing:Project()).project
    p["axis"] = 0
    p["cell"] = 1
    p.values["movingGain"] = 2.5
    p.values["stationaryGain"] = 0.5
    let (grid,_) = try SkinCache().read(Project.read(p.encoded()),train:false)
    try #require(grid.nodes.count == 208 && grid.body.points.count == 8)
    #expect(try grid.body.hasClosedSurface())
    #expect(grid.weights.allSatisfy { $0 == 1 })
    #expect(grid.gains.allSatisfy { $0 == 2.5 } && grid.tets.allSatisfy { $0.gain == 2.5 })
    let angle: Float = .pi / 3
    let turn = simd_quatf(angle:angle,axis:Point(1,0,0))
    let pose = try grid.solve(angle:angle,young:30000,poisson:0.45,gravity:0,iterations:0)
    let error = zip(grid.nodes,pose.positions).map { simd_distance(turn.act($0),$1) }.max() ?? .infinity
    #expect(error < 0.000001)
    #expect(abs(pose.volume - 1) < 0.0001)
}

@Test func latticeInteriorMeetsBothFrontsTogetherAndKeepsDisconnectedColumnsSeparate() throws {
    var p = Project()
    p.input = deepColumnRig()
    p["joint"] = 0
    var body = try Body.load(p)
    for i in 0..<4 {
        body.weights[i] = 0
        body.points[i+4].z = 0.5125
    }
    let grid = try Lattice(body,spacing:0.01)
    // Node 26 is equally far from the stationary and moving caps.
    let expected: [Float] = grid.nodes.map { node in
        let level = Int((node.z / grid.spacing).rounded())
        return level == 26 ? 0.5 : (level < 26 ? 0 : 1)
    }
    #expect(grid.weights == expected)
    body.points.reverse()
    body.weights.reverse()
    #expect(try Lattice(body,spacing:0.01).weights == expected)

    // Two separated columns at the maximum accepted depth of 257 cells.
    for i in 0..<4 { body.points[i].z = 2.5625 }
    body.points += body.points.map { $0 + Point(0.04,0,0) }
    body.weights = Array(repeating:1,count:8) + Array(repeating:0,count:8)
    body.triangles += body.triangles.map { $0 &+ SIMD3<Int>(repeating:8) }
    let separate = try Lattice(body,spacing:0.01)
    #expect(separate.nodes.count == 2 * 4 * 258)
    let separateWeights: [Float] = separate.nodes.map { $0.x < 0.02 ? 1 : 0 }
    #expect(separate.weights == separateWeights)
}

@Test func latticeRestIsStressFree() throws {
    let body = Body.demo()
    let grid = try Lattice(body,spacing: 0.02)
    #expect(grid.count.isMultiple(of: 6))
    #expect(grid.count > 1000)
    let rest = try grid.solve(angle:0,young:30000,poisson:0.45,gravity:0,iterations:8)
    #expect(abs(rest.energy) < 0.1)
    #expect(abs(rest.volume-1) < 0.0001)
    #expect(zip(body.points,rest.vertices).allSatisfy { simd_distance($0,$1) < 1e-5 })
}

@Test func correctiveAppliedBeforeSkinning() throws {
    let body = Body.demo()
    let grid = try Lattice(body,spacing:0.02)
    let angle: Float = .pi/2
    let solution = try Engine.solve(grid,Project(),angle)
    let applied = body.pose(angle:angle,dq:true,correction:solution.correction)
    #expect(zip(applied,solution.vertices).allSatisfy { simd_distance($0,$1) < 1e-5 })
    #expect(body.volume(body.pose(angle:angle,dq:false)) < body.volume(body.pose(angle:angle,dq:true)))
    #expect(solution.energy > 0)
    #expect(solution.correction.contains { simd_length($0) > 1e-5 })
}

@Test func trainingProducesFiniteCorrectives() throws {
    var p = Project(); p["iterations"] = 3; p["cell"] = 4
    let grid = try Lattice(Body.demo(),spacing:0.04)
    let model = try Correctives(lattice:grid,project:p)
    #expect(model.predictor.widths == [5,128,128,128,48])
    #expect(model.basis.count == 48 * model.vertices * 3)
    let output = model.predict(angle:1.45)
    #expect(output.allSatisfy { simd_length($0) < 0.1 })
    #expect(model.pack(body:grid.body).starts(with:"NSKN".utf8))
}

private func triangleRig(singleJoint: Bool = false, height: Float = 0, offset: Float = 0) -> Data {
    var b = Data()
    b.floats([0,0,offset,0.1,0,offset,0,height == 0 ? 0.1 : 0,height+offset])
    let hinge: UInt8 = singleJoint ? 0 : 1
    b.append(contentsOf: [0,hinge,0,0, 0,hinge,0,0, 0,hinge,0,0])
    b.floats([1,0,0,0,0,1,0,0,0.5,0.5,0,0])
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":96,"uri":"data:application/octet-stream;base64,\(b.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":96}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":3,"componentType":5126},
    {"bufferView":0,"byteOffset":36,"type":"VEC4","count":3,"componentType":5121},
    {"bufferView":0,"byteOffset":48,"type":"VEC4","count":3,"componentType":5126}],
    "skins":[{"joints":\(singleJoint ? "[0]" : "[0,1]")}],"meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2}}]}]}
    """
    return Data(file.utf8)
}

// A tetrahedron in two indexed parts. The second part can also have a
// separate set of weights for a seam or a different material assignment.
private func partitionedRig(independent: Bool = false, invalidIndex: Bool = false) -> Data {
    var b = Data()
    b.floats([0,0,0, 0.1,0,0, 0,0.1,0, 0,0,0.1])
    for _ in 0..<4 { b.append(contentsOf: [0,1,0,0]) }
    b.floats([1,0,0,0, 1,0,0,0, 0,1,0,0, 0,1,0,0])
    b.floats([0,1,0,0, 0,1,0,0, 1,0,0,0, 1,0,0,0])
    b.append(contentsOf:[0,2,1, 0,1,3, 1,2,3, 2,0,invalidIndex ? 4 : 3])
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":\(b.count),"uri":"data:application/octet-stream;base64,\(b.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":16},
    {"buffer":0,"byteOffset":64,"byteLength":64},{"buffer":0,"byteOffset":128,"byteLength":64},
    {"buffer":0,"byteOffset":192,"byteLength":12}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":4,"componentType":5126},
    {"bufferView":1,"type":"VEC4","count":4,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":4,"componentType":5126},
    {"bufferView":3,"type":"VEC4","count":4,"componentType":5126},
    {"bufferView":4,"type":"SCALAR","count":6,"componentType":5121},
    {"bufferView":4,"byteOffset":6,"type":"SCALAR","count":6,"componentType":5121}],
    "skins":[{"joints":[0,1]}],"meshes":[{"primitives":[
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":4},
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":\(independent ? 3 : 2)},"indices":5}]}]}
    """
    return Data(file.utf8)
}

// Both rigs use the same positions. The hidden rig has a closed surface,
// while the visible rig splits the seam and has one additional joint.
private func multiSceneRig() throws -> [String: Any] {
    var file = try #require(JSONSerialization.jsonObject(with:partitionedRig()) as? [String:Any])
    let visible = try #require(JSONSerialization.jsonObject(with:partitionedRig(independent:true)) as? [String:Any])
    let first = try #require(file["meshes"] as? [[String:Any]])
    let second = try #require(visible["meshes"] as? [[String:Any]])
    file["meshes"] = first + second
    file["skins"] = [["joints":[0,1]],["joints":[4,5,6]]]
    file["nodes"] = [
        ["children":[1]],["name":"Hinge"],["mesh":0,"skin":0],
        ["mesh":1,"skin":1],["name":"Shoulder","children":[5]],["name":"Elbow","children":[6]],
        ["name":"Tip"],["children":[3,4]]
    ] as [[String:Any]]
    file["scenes"] = [["nodes":[0,2]],["nodes":[7]]]
    file["scene"] = 1
    return file
}

@Test func gltfDefaultSceneSelectsVisibleRigAcrossImportAndReopen() async throws {
    let data = try JSONSerialization.data(withJSONObject:multiSceneRig())
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:folder) }
    let url = folder.appendingPathComponent("Rigs.gltf"), dest = folder.appendingPathComponent("Rigs.nskinproject")
    try data.write(to:url)
    let imported = try Engine.importCharacter(data,from:url,replacing:Project())
    _ = try Engine.run(["import",url.path,"--out",dest.path])
    let project = try Project.read(Data(contentsOf:dest))
    #expect(project == imported.project && imported.vertices == 8)
    let body = try Body.load(project)
    #expect(body.joint == "Elbow" && body.jointCount == 3)
    #expect(body.weights == [0,0,1,1, 1,1,0,0])
    let count = try await Engine.importedJointCount(data)
    #expect(count == 3)
    #expect(try Engine.importCharacter(data,from:url,replacing:project).project == project)

    // A GLB with an embedded data URI and only a JSON chunk shares the same selection.
    var json = data
    while !json.count.isMultiple(of:4) { json.append(0x20) }
    var glb = Data("glTF".utf8)
    for word in [2,20 + json.count,json.count,0x4E4F534A] { glb.integer(word) }
    glb.append(json)
    let binary = try Engine.importCharacter(glb,from:folder.appendingPathComponent("Rigs.glb"),replacing:Project())
    #expect(try Body.load(binary.project).weights == body.weights)

    // The original importer chose the earlier node even in a multi-scene file.
    var old = project
    old.defaultSceneSkin = nil
    let legacy = try Project.read(old.encoded())
    let original = try Body.load(legacy)
    #expect(original.joint == "Hinge" && original.points.count == 4)
    let oldCount = try await Engine.importedJointCount(data,matching:legacy)
    #expect(oldCount == 2)
    #expect(try Engine.importCharacter(data,from:url,replacing:legacy).project == legacy)
    let restored = try project.restoring(TrainingRecord(project:legacy))
    #expect(try Body.load(restored).joint == "Elbow")
    #expect(!legacy.sharesPaintTargets(with:project))
    let cache = SkinCache()
    let first = try cache.volumeSignals(legacy,original,original.volume(original.points))
    let second = try cache.volumeSignals(project,body,body.volume(body.points))
    #expect(first.rest != nil && second.rest == nil)
}

@Test func gltfDefaultSceneNeverFallsBackToAnInactiveRig() throws {
    let url = URL(fileURLWithPath:"Rigs.gltf")
    var file = try multiSceneRig()
    func read() throws -> Project {
        try Engine.importCharacter(JSONSerialization.data(withJSONObject:file),from:url,replacing:Project()).project
    }
    file["scene"] = nil
    #expect(try Body.load(read()).joint == "Hinge")
    file["scene"] = 2
    #expect(throws:StudioError.self) { try read() }
    file["scene"] = 0
    file["scenes"] = [["nodes":[7,0,2]]]
    #expect(try Body.load(read()).joint == "Hinge")
    for roots in [[0], [2], [3], [7,7], [-1], [8], []] {
        // No mesh, missing joints, a non-root, duplicate roots, bad indices or no roots.
        file["scenes"] = [["nodes":roots]]
        #expect(throws:StudioError.self) { try read() }
    }
    file["scenes"] = nil
    #expect(throws:StudioError.self) { try read() }
}

// Default to two sides of a tetrahedron in an indexed strip, closed by an unindexed fan.
private func surfaceRig(_ indices: [UInt8], mode: Int = 5, closeWithFan: Bool = true, firstZ: Float = 0) -> Data {
    var b = Data()
    b.floats([0,0,firstZ, 0.1,0,0, 0,0.1,0, 0,0,0.1])
    for _ in 0..<4 { b.append(contentsOf:[0,1,0,0]) }
    b.floats([1,0,0,0, 1,0,0,0, 0,1,0,0, 0,1,0,0])
    b.append(contentsOf:indices)
    let fan = closeWithFan ? #",{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"mode":6}"# : ""
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":\(b.count),"uri":"data:application/octet-stream;base64,\(b.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":16},
    {"buffer":0,"byteOffset":64,"byteLength":64},{"buffer":0,"byteOffset":128,"byteLength":\(indices.count)}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":4,"componentType":5126,"min":[0,0,0],"max":[0.1,0.1,\(max(firstZ,0.1))]},
    {"bufferView":1,"type":"VEC4","count":4,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":4,"componentType":5126},
    {"bufferView":3,"type":"SCALAR","count":\(indices.count),"componentType":5121}],
    "skins":[{"joints":[0,1]}],"meshes":[{"primitives":[
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":3,"mode":\(mode)}\(fan)]}]}
    """
    return Data(file.utf8)
}

@Test func gltfStripAndFanKeepClosedWindingAndExportOrder() async throws {
    let url = URL(fileURLWithPath:"Folded.gltf")
    var expected = Data()
    for i in [0,3,1, 1,3,2, 0,1,2, 0,2,3] { expected.integer(i) }
    // Three connector faces shift parity, but must not change the exported surface.
    let strips: [[UInt8]] = [[0,3,1,2], [0,3,1,1,1,3,2]]
    for strip in strips {
        let data = surfaceRig(strip)
        let joints = try await Engine.importedJointCount(data)
        #expect(joints == 2)
        let imported = try Engine.importCharacter(data,from:url,replacing:Project())
        let project = try Project.read(imported.project.encoded())
        let body = try Body.load(project)
        #expect(imported.vertices == 4 && body.weights == [0,0,1,1])
        #expect(try body.hasClosedSurface())
        #expect(abs(body.volume(body.points) - 0.001 / 6) < 1e-8)
        #expect(try body.packedTriangleIndices() == expected)
    }
}

@Test func gltfSingleStripAndFanDiscardConnectorOnlyLatticePoints() throws {
    let url = URL(fileURLWithPath:"Connector.gltf")
    // Row 0 sits 100 metres above row 3. Keeping it would exceed the lattice's
    // column limit. Both primitives emit just the triangle (2,1,3).
    let cases: [(Int,[UInt8])] = [(5,[0,0,1,1,2,3]), (6,[2,0,2,1,3])]
    for (mode, indices) in cases {
        let data = surfaceRig(indices, mode:mode, closeWithFan:false, firstZ:100)
        let imported = try Engine.importCharacter(data,from:url,replacing:Project())
        let body = try Body.load(Project.read(imported.project.encoded()))
        #expect(imported.vertices == 3)
        #expect(body.points == [Point(0.1,0,0),Point(0,0.1,0),Point(0,0,0.1)])
        #expect(body.weights == [0,1,1])
        #expect(body.triangles == [SIMD3(1,0,2)])
        let lattice = try Lattice(body,spacing:0.0625)
        #expect(lattice.count > 0 && lattice.bindings.count == 3)
    }
    // Legacy triangle-list projects retain the original vertex IDs.
    let list = surfaceRig([2,1,3], mode:4, closeWithFan:false)
    let legacy = try Engine.importCharacter(list,from:url,replacing:Project())
    let body = try Body.load(legacy.project)
    #expect(legacy.vertices == 4 && body.triangles == [SIMD3(2,1,3)])
}

@Test func gltfStripAndFanRejectInvalidRowsAndLimitExpansion() throws {
    let url = URL(fileURLWithPath:"BadStrip.gltf")
    // An out-of-range index must be rejected even inside a skipped connector.
    let invalid: [[UInt8]] = [[0,1], [0,0,1], [0,3,1,1,4,1,1,3,2]]
    for strip in invalid {
        let data = surfaceRig(strip)
        #expect(throws:StudioError.self) { try Engine.importCharacter(data,from:url,replacing:Project()) }
    }
    let scene = try GLTF(surfaceRig([0,3,1,1,1,3,2]))
    let parts = scene.shapes[0].primitives
    var budget = 6
    _ = try scene.triangleIndices(parts[0],vertexCount:4,remainingTriangles:&budget)
    #expect(budget == 1)
    #expect(throws:StudioError.self) {
        try scene.triangleIndices(parts[1],vertexCount:4,remainingTriangles:&budget)
    }
}

@Test func gltfMaterialPartsShareStreamsAndReopenWithTheirOriginalTopology() throws {
    let data = partitionedRig()
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at: folder,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:folder) }
    let url = folder.appendingPathComponent("Split.gltf"), dest = folder.appendingPathComponent("Split.nskinproject")
    try data.write(to:url)
    let imported = try Engine.importCharacter(data,from:url,replacing:Project())
    #expect(imported.vertices == 4)
    _ = try Engine.run(["import",url.path,"--out",dest.path])
    let project = try Project.read(Data(contentsOf:dest))
    #expect(project == imported.project)
    let body = try Body.load(project)
    #expect(body.points.count == 4 && body.triangles.count == 4)
    #expect(try body.hasClosedSurface())
    #expect(abs(body.volume(body.points) - 0.001 / 6) < 1e-8)
    let bytes = try body.packedTriangleIndices()
    #expect(bytes.count == 4 * 3 * MemoryLayout<UInt32>.size)
    var old = project
    old.allSkinPrimitives = nil
    let legacy = try Project.read(old.encoded())
    let original = try Body.load(legacy)
    #expect(original.triangles.count == 2)
    #expect(try !original.hasClosedSurface())
    #expect(try Engine.importCharacter(data,from:url,replacing:legacy).project == old)
    let cache = SkinCache()
    let first = try cache.volumeSignals(legacy,original,original.volume(original.points))
    let second = try cache.volumeSignals(project,body,body.volume(body.points))
    #expect(first.rest == nil && second.rest != nil)
    #expect(!legacy.sharesPaintTargets(with:project))
}

@Test func gltfDistinctSkinStreamsRebaseIndicesAndRejectInvalidLaterParts() throws {
    let url = URL(fileURLWithPath:"Seam.gltf")
    let merged = try Engine.importCharacter(partitionedRig(independent:true),from:url,replacing:Project())
    let body = try Body.load(merged.project)
    #expect(body.points.count == 8 && body.weights == [0,0,1,1, 1,1,0,0])
    #expect(body.triangles == [SIMD3(0,2,1),SIMD3(0,1,3),SIMD3(5,6,7),SIMD3(6,4,7)])
    #expect(try !body.hasClosedSurface())
    #expect(throws:StudioError.self) {
        try Engine.importCharacter(partitionedRig(independent:true,invalidIndex:true),from:url,replacing:merged.project)
    }
    let bad = String(decoding:partitionedRig(),as:UTF8.self)
    for edit in [bad.replacingOccurrences(of:"\"indices\":5",with:"\"indices\":5,\"mode\":1"),
                 bad.replacingOccurrences(of:"\"WEIGHTS_0\":2},\"indices\":5",with:"\"OTHER\":2},\"indices\":5")] {
        #expect(throws:StudioError.self) { try Engine.importCharacter(Data(edit.utf8),from:url,replacing:merged.project) }
    }
}

@Test func gltfDisjointSkinStreamsDoNotSeedUnusedLatticeWeights() throws {
    // Each part addresses half of the same six positions, with opposite skin
    // weights. Sampling the unused half of either stream would average both to 0.5.
    var b = Data()
    b.floats([0,0,0, 0.125,0,0, 0,0.125,0, 0.5,0,0, 0.625,0,0, 0.5,0.125,0])
    for _ in 0..<6 { b.append(contentsOf: [0,1,0,0]) }
    for _ in 0..<6 { b.floats([1,0,0,0]) }
    for _ in 0..<6 { b.floats([0,1,0,0]) }
    b.append(contentsOf:[2,0,1, 5,3,4])
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":\(b.count),"uri":"data:application/octet-stream;base64,\(b.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":72},{"buffer":0,"byteOffset":72,"byteLength":24},
    {"buffer":0,"byteOffset":96,"byteLength":96},{"buffer":0,"byteOffset":192,"byteLength":96},
    {"buffer":0,"byteOffset":288,"byteLength":6}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":6,"componentType":5126},
    {"bufferView":1,"type":"VEC4","count":6,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":6,"componentType":5126},
    {"bufferView":3,"type":"VEC4","count":6,"componentType":5126},
    {"bufferView":4,"type":"SCALAR","count":3,"componentType":5121},
    {"bufferView":4,"byteOffset":3,"type":"SCALAR","count":3,"componentType":5121}],
    "skins":[{"joints":[0,1]}],"meshes":[{"primitives":[
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":4},
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":3},"indices":5}]}]}
    """
    let url = URL(fileURLWithPath:"Disjoint.gltf")
    let imported = try Engine.importCharacter(Data(file.utf8),from:url,replacing:Project())
    let body = try Body.load(imported.project)
    #expect(imported.vertices == 6)
    #expect(body.weights == [0,0,0,1,1,1])
    #expect(body.triangles == [SIMD3(2,0,1),SIMD3(5,3,4)])
    let lattice = try Lattice(body,spacing:0.0625)
    for i in lattice.nodes.indices {
        let expected: Float = lattice.nodes[i].x < 0.25 ? 0 : 1
        #expect(lattice.weights[i] == expected)
    }
    var legacy = imported.project
    legacy.allSkinPrimitives = nil
    let first = try Body.load(legacy)
    #expect(first.points == body.points)
    #expect(first.weights == [0,0,0,0,0,0])
    #expect(first.triangles == [SIMD3(2,0,1)])
}

@Test func gltfSharedPositionsCountOnlyReferencedVerticesAcrossInterleavedParts() throws {
    // Two 30,000-row skin streams share one POSITION accessor. Parts A, B, A
    // index the last quarter, the first half, then the third quarter.
    let n = 30_000
    var b = Data()
    for i in 0..<(n / 3) {
        let x = Float(i % 100) * 0.002, y = Float(i / 100) * 0.002
        b.floats([x,y,0, x + 0.001,y,0, x,y + 0.001,0])
    }
    for _ in 0..<n { b.append(contentsOf: [0,1,0,0]) }
    for _ in 0..<n { b.append(contentsOf: [255,0,0,0]) }
    for _ in 0..<n { b.append(contentsOf: [0,255,0,0]) }
    for i in 0..<n { b.integer(i) }
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":\(b.count),"uri":"data:application/octet-stream;base64,\(b.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":360000},{"buffer":0,"byteOffset":360000,"byteLength":120000},
    {"buffer":0,"byteOffset":480000,"byteLength":120000},{"buffer":0,"byteOffset":600000,"byteLength":120000},
    {"buffer":0,"byteOffset":720000,"byteLength":120000}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":30000,"componentType":5126},
    {"bufferView":1,"type":"VEC4","count":30000,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":30000,"componentType":5121,"normalized":true},
    {"bufferView":3,"type":"VEC4","count":30000,"componentType":5121,"normalized":true},
    {"bufferView":4,"byteOffset":90000,"type":"SCALAR","count":7500,"componentType":5125},
    {"bufferView":4,"type":"SCALAR","count":15000,"componentType":5125},
    {"bufferView":4,"byteOffset":60000,"type":"SCALAR","count":7500,"componentType":5125},
    {"bufferView":4,"type":"SCALAR","count":30000,"componentType":5125}],
    "skins":[{"joints":[0,1]}],"meshes":[{"primitives":[
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":4},
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":3},"indices":5},
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":6}]}]}
    """
    let url = URL(fileURLWithPath: "Interleaved.gltf")
    let imported = try Engine.importCharacter(Data(file.utf8),from:url,replacing:Project())
    #expect(imported.vertices == n)
    var project = try Project.read(imported.project.encoded())
    project["axis"] = 2
    let body = try Body.load(project)
    try #require(body.triangles.count == 10_000 && body.points.count == n)
    #expect(body.triangles[0] == SIMD3(7500,7501,7502))
    #expect(body.triangles[2500] == SIMD3(15000,15001,15002))
    #expect(body.triangles[7500] == SIMD3(0,1,2))
    #expect(body.weights.prefix(n/2).allSatisfy { $0 == 0 })
    #expect(body.weights.suffix(n/2).allSatisfy { $0 == 1 })
    let posed = body.pose(angle: .pi/2, dq: true)
    #expect(posed[0] == body.points[0])
    #expect(simd_distance(posed[15001], Point(0,0.001,0)) < 1e-6)

    // Referencing every row with both weight sets really does require 60,000 vertices.
    let over = file.replacingOccurrences(of: #""indices":4"#, with: #""indices":7"#)
                   .replacingOccurrences(of: #""indices":5"#, with: #""indices":7"#)
    #expect(throws: StudioError.self) {
        try Engine.importCharacter(Data(over.utf8),from:url,replacing:project)
    }
}

@Test func gltfJointRangeSurvivesPreviewFailure() async throws {
    let url = URL(fileURLWithPath:"Tall.gltf")
    let data = triangleRig(height:6)
    var p = try Engine.importCharacter(data,from:url,replacing:Project()).project
    // The 6 m column exceeds the preview lattice's 256-cell span at 2 cm.
    p["cell"] = 2
    #expect(throws:StudioError.self) { try Engine.stage(p,page:0,mode:0,time:0) }
    let count = try await Engine.importedJointCount(data)
    #expect(count == 2)
    p["joint"] = 256
    #expect(throws:StudioError.self) { try Body.load(p) }
    p["joint"] = Double(count - 1)
    #expect(try Engine.importCharacter(data,from:url,replacing:p).project == p)
    let one = try await Engine.importedJointCount(triangleRig(singleJoint:true))
    #expect(one == 1)
}

@Test func gltfRigImport() throws {
    var p = Project()
    let file = String(decoding:triangleRig(),as:UTF8.self)
    p.input = Data(file.utf8)
    let body = try Body.load(p)
    #expect(body.weights == [0,1,0.5])
    #expect(body.joint == "Hinge")
    p.input = Data(file.replacingOccurrences(of:"\"byteOffset\":48",with:"\"byteOffset\":49").utf8)
    #expect(throws: StudioError.self) { try Body.load(p) }
}

// Hinge (1) drives Tip (5). The first two vertices each have five equal
// influences. Only the second set binds the first vertex to the moving subtree.
private func fiveInfluenceRig(onlyTip: Bool = false) -> String {
    var bytes = Data()
    bytes.floats([0.1,0,0, 0.1,0.1,0, 0,0.1,0])
    bytes.append(contentsOf:[0,2,3,4, 0,1,2,3, 0,0,0,0])
    bytes.append(contentsOf:[51,51,51,51, 51,51,51,51, onlyTip ? 0 : 255,0,0,0])
    bytes.append(contentsOf:[5,0,0,0, 5,0,0,0, onlyTip ? 5 : 0,0,0,0])
    bytes.append(contentsOf:[51,0,0,0, 51,0,0,0, onlyTip ? 255 : 0,0,0,0])
    return """
    {"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0,6]}],
    "nodes":[{"children":[1,2,3,4]},{"name":"Hinge","children":[5]},{},{},{},{"name":"Tip"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":84,"uri":"data:application/octet-stream;base64,\(bytes.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":12},
    {"buffer":0,"byteOffset":48,"byteLength":12},{"buffer":0,"byteOffset":60,"byteLength":12},
    {"buffer":0,"byteOffset":72,"byteLength":12}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":3,"componentType":5126,"min":[0,0,0],"max":[0.1,0.1,0]},
    {"bufferView":1,"type":"VEC4","count":3,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":3,"componentType":5121,"normalized":true},
    {"bufferView":3,"type":"VEC4","count":3,"componentType":5121},
    {"bufferView":4,"type":"VEC4","count":3,"componentType":5121,"normalized":true}],
    "skins":[{"joints":[0,1,2,3,4,5]}],
    "meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2,"JOINTS_1":3,"WEIGHTS_1":4}}]}]}
    """
}

@Test func gltfAllInfluenceSetsDriveThePose() throws {
    let data = Data(fiveInfluenceRig().utf8)
    let url = URL(fileURLWithPath:"Hinge.gltf")
    var p = try Engine.importCharacter(data,from:url,replacing:Project()).project
    let body = try Body.load(p)
    #expect(body.joint == "Hinge")
    #expect(abs(body.weights[0]-0.2) < 1e-6)
    #expect(abs(body.weights[1]-0.4) < 1e-6)
    #expect(body.weights[2] == 0)
    let linear = body.pose(angle:.pi/2,dq:false)
    #expect(simd_distance(linear[0],Point(0.08,0.02,0)) < 1e-6)
    #expect(simd_distance(linear[1],Point(0.02,0.1,0)) < 1e-6)
    #expect(linear[2] == body.points[2])
    let dual = body.pose(angle:.pi/2,dq:true)
    let halfTurnComponent = 0.2 * sin(Float.pi / 4)
    let angle = 2 * atan2(halfTurnComponent,0.8 + halfTurnComponent)
    #expect(simd_distance(dual[0],Point(0.1*cos(angle),0.1*sin(angle),0)) < 1e-6)
    p["joint"] = 5
    let tip = try Body.load(p)
    #expect(abs(tip.weights[0]-0.2) < 1e-6 && abs(tip.weights[1]-0.2) < 1e-6)
    p["joint"] = 0
    #expect(try Body.load(p).weights == [1,1,1])
}

@Test func gltfReorderedSeamWeightsKeepClosedVolumeCurvesAfterReopening() throws {
    // A tetrahedron split at (1,0,0). Each descendant contributes half a
    // Float step above 0.5. Both rows sum to exactly 1 in real arithmetic.
    let tiny: Float = 1 / 33_554_432
    let fixed: Float = 0.5 - 2 * tiny
    var bytes = Data()
    bytes.floats([0,0,0, 1,0,0, 0,1,0, 0,0,1, 1,0,0])
    for _ in 0..<4 { bytes.append(contentsOf:[0,1,2,3]) }
    bytes.append(contentsOf:[0,2,3,1])
    for _ in 0..<4 { bytes.floats([fixed,0.5,tiny,tiny]) }
    bytes.floats([fixed,tiny,tiny,0.5])
    bytes.append(contentsOf:[4,2,3, 0,3,2, 0,1,3, 0,2,1])
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"children":[2,3]},{},{},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":172,"uri":"data:application/octet-stream;base64,\(bytes.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":60},{"buffer":0,"byteOffset":60,"byteLength":20},
    {"buffer":0,"byteOffset":80,"byteLength":80},{"buffer":0,"byteOffset":160,"byteLength":12}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":5,"componentType":5126,"min":[0,0,0],"max":[1,1,1]},
    {"bufferView":1,"type":"VEC4","count":5,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":5,"componentType":5126},
    {"bufferView":3,"type":"SCALAR","count":12,"componentType":5121}],
    "skins":[{"joints":[0,1,2,3]}],"meshes":[{"primitives":[
    {"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":3}]}]}
    """
    let url = URL(fileURLWithPath:"Seam.gltf")
    var project = try Engine.importCharacter(Data(file.utf8),from:url,replacing:Project()).project
    project["bend"] = 90
    let saved = try Project.read(project.encoded())
    var body = try Body.load(saved)
    let expected = Float(0.5).nextUp
    #expect(body.weights == Array(repeating:expected,count:5))
    #expect(try body.hasClosedSurface())
    for dq in [false,true] {
        let posed = body.pose(angle:.pi/2,dq:dq)
        #expect(posed[1] == posed[4])
    }
    let signals = try SkinCache().volumeSignals(saved,body,body.volume(body.points))
    try #require(signals.curves.count == 2)
    // A uniform 90° linear blend scales volume by (1-w)² + w².
    // The corresponding dual-quaternion transform is a rigid rotation.
    let ratio = (1-expected)*(1-expected) + expected*expected
    #expect(abs(signals.curves[0][0] - ratio) < 1e-6)
    #expect(abs(signals.curves[1][0] - 1) < 1e-6)
    body.weights[4] = expected.nextDown
    #expect(try !body.hasClosedSurface())
}

@Test func gltfLaterInfluencesCanCarryAllMotion() throws {
    var p = Project()
    p.input = Data(fiveInfluenceRig(onlyTip:true).utf8)
    let body = try Body.load(p)
    #expect(body.weights[2] == 1)
    #expect(simd_distance(body.pose(angle:.pi/2,dq:true)[2],Point(-0.1,0,0)) < 1e-6)
}

// Equivalent to fiveInfluenceRig(). The position stream is interleaved.
// The last two accessors have no base, so the third vertex gets zeroes.
private func sparseHinge(indexType: Int = 5123, first: UInt8 = 0, second: UInt8 = 1, x: Float = 0.1) -> String {
    var bytes = Data()
    bytes.floats([0,0,0,9, 0.1,0.1,0,9, 0,0.1,0,9])
    bytes.append(contentsOf:[0,2,3,4, 0,1,2,3, 0,0,0,0])
    bytes.append(contentsOf:[51,51,51,51, 51,51,51,51, 255,0,0,0])
    var rows = [UInt8](repeating:0,count:16)
    rows[4] = first
    rows[4 + (indexType == 5125 ? 4 : indexType == 5123 ? 2 : 1)] = second
    bytes.append(contentsOf:rows)
    bytes.floats([9,x,0,0])
    bytes.append(contentsOf:[5,0,0,0, 5,0,0,0, 51,0,0,0, 51,0,0,0])
    let indices = #"{"bufferView":3,"byteOffset":4,"componentType":\#(indexType)}"#
    return """
    {"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0,6]}],
    "nodes":[{"children":[1,2,3,4]},{"name":"Hinge","children":[5]},{},{},{},{"name":"Tip"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":120,"uri":"data:application/octet-stream;base64,\(bytes.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":48,"byteStride":16},{"buffer":0,"byteOffset":48,"byteLength":12},
    {"buffer":0,"byteOffset":60,"byteLength":12},{"buffer":0,"byteOffset":72,"byteLength":16},
    {"buffer":0,"byteOffset":88,"byteLength":16},{"buffer":0,"byteOffset":104,"byteLength":8},
    {"buffer":0,"byteOffset":112,"byteLength":8}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":3,"componentType":5126,"min":[0,0,0],"max":[0.1,0.1,0],
    "sparse":{"count":1,"indices":\(indices),"values":{"bufferView":4,"byteOffset":4}}},
    {"bufferView":1,"type":"VEC4","count":3,"componentType":5121},
    {"bufferView":2,"type":"VEC4","count":3,"componentType":5121,"normalized":true},
    {"type":"VEC4","count":3,"componentType":5121,"sparse":{"count":2,"indices":\(indices),"values":{"bufferView":5}}},
    {"type":"VEC4","count":3,"componentType":5121,"normalized":true,
    "sparse":{"count":2,"indices":\(indices),"values":{"bufferView":6}}}],
    "skins":[{"joints":[0,1,2,3,4,5]}],
    "meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2,"JOINTS_1":3,"WEIGHTS_1":4}}]}]}
    """
}

@Test func sparseRigMatchesDensePoseAndReopensWithAllInfluences() throws {
    let url = URL(fileURLWithPath:"Hinge.gltf")
    let dense = try Engine.importCharacter(Data(fiveInfluenceRig().utf8),from:url,replacing:Project()).project
    let expected = try Body.load(dense)
    for type in [5121,5123,5125] {
        let data = Data(sparseHinge(indexType:type).utf8)
        let imported = try Engine.importCharacter(data,from:url,replacing:Project())
        var p = try Project.read(imported.project.encoded())
        #expect(imported.vertices == 3 && p.input == data)
        let body = try Body.load(p)
        #expect(body.points == expected.points && body.weights == expected.weights)
        for dq in [false,true] {
            #expect(body.pose(angle:.pi/2,dq:dq) == expected.pose(angle:.pi/2,dq:dq))
        }
        p["joint"] = 5
        let tip = try Body.load(p)
        #expect(abs(tip.weights[0]-0.2) < 1e-6 && abs(tip.weights[1]-0.2) < 1e-6 && tip.weights[2] == 0)
    }
}

@Test func malformedSparseRigCannotReplaceTheCurrentCharacter() throws {
    let file = sparseHinge()
    let url = URL(fileURLWithPath:"Hinge.gltf")
    let prior = try Engine.importCharacter(triangleRig(),from:url,replacing:Project()).project
    var invalid = [sparseHinge(second:0),sparseHinge(first:1,second:0),sparseHinge(second:3),sparseHinge(x:.nan)]
    for (from,to) in [
        (#""byteOffset":72"#,#""byteOffset":72,"target":34962"#),
        (#""byteOffset":72"#,#""byteOffset":72,"byteStride":4"#),
        (#""byteOffset":88"#,#""byteOffset":88,"target":34963"#),
        (#""byteOffset":88"#,#""byteOffset":88,"byteStride":12"#),
        (#""bufferView":3,"byteOffset":4"#,#""bufferView":3,"byteOffset":3"#),
        (#""bufferView":4,"byteOffset":4"#,#""bufferView":4,"byteOffset":2"#),
        (#""bufferView":4,"byteOffset":4"#,#""bufferView":4,"byteOffset":9223372036854775807"#),
        (#""byteOffset":104,"byteLength":8"#,#""byteOffset":104,"byteLength":7"#),
        (#""componentType":5123"#,#""componentType":5126"#),
        (#""count":2,"indices""#,#""count":4,"indices""#),
        (#""count":2,"indices""#,#""count":0,"indices""#),
        (#""bufferView":0,"type":"VEC3""#,#""byteOffset":0,"type":"VEC3""#)
    ] {
        #expect(file.contains(from))
        invalid.append(file.replacingOccurrences(of:from,with:to))
    }
    for text in invalid {
        #expect(throws:StudioError.self) { try Engine.importCharacter(Data(text.utf8),from:url,replacing:prior) }
    }
    let oversized = file.replacingOccurrences(of:#""bufferView":0,"type":"VEC3","count":3"#,
                                              with:#""type":"VEC3","count":50001"#)
    let sparse = try GLTF(Data(oversized.utf8))
    #expect(throws:StudioError.self) { try sparse.read(0,"VEC3",sparseLimit:50_000) }
    #expect(try Body.load(prior).weights == [0,1,0.5])
}

@Test func gltfIncompleteInfluencesAreRejectedBeforeReplacingTheRig() throws {
    let url = URL(fileURLWithPath:"Hinge.gltf")
    let file = fiveInfluenceRig()
    for (source,replacement) in [
        ("\"WEIGHTS_1\":4","\"_OTHER\":4"),
        ("\"JOINTS_1\":3","\"_OTHER\":3"),
        ("\"JOINTS_1\":3,\"WEIGHTS_1\":4","\"JOINTS_2\":3,\"WEIGHTS_2\":4"),
        ("\"bufferView\":4,\"type\":\"VEC4\",\"count\":3","\"bufferView\":4,\"type\":\"VEC4\",\"count\":2"),
        ("\"bufferView\":3,","\"bufferView\":3,\"normalized\":true,"),
        ("\"normalized\":true","\"normalized\":false")
    ] {
        let damaged = Data(file.replacingOccurrences(of:source,with:replacement).utf8)
        #expect(throws:StudioError.self) { try Engine.importCharacter(damaged,from:url,replacing:Project()) }
    }
}

@Test func gltfHighJointIndexSurvivesProjectAndHistory() throws {
    var bytes = Data()
    bytes.floats([0,0,0, 0.1,0,0, 0,0.1,0])
    // Three UInt16 VEC4s. The last two vertices use joint 256 (00 01 little endian).
    bytes.append(contentsOf:[0,0,0,0,0,0,0,0, 0,1,0,0,0,0,0,0, 0,1,0,0,0,0,0,0])
    bytes.append(contentsOf:[255,0,0,0, 255,0,0,0, 128,127,0,0])
    let file = """
    {"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0,257]}],
    "nodes":[{"children":\(Array(1...256))},\(String(repeating:"{},",count:255)){"name":"High"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":72,"uri":"data:application/octet-stream;base64,\(bytes.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":24},
    {"buffer":0,"byteOffset":60,"byteLength":12}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":3,"componentType":5126,"min":[0,0,0],"max":[0.1,0.1,0]},
    {"bufferView":1,"type":"VEC4","count":3,"componentType":5123},
    {"bufferView":2,"type":"VEC4","count":3,"componentType":5121,"normalized":true}],
    "skins":[{"joints":\(Array(0...256))}],
    "meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2}}]}]}
    """
    let data = Data(file.utf8), url = URL(fileURLWithPath:"Large.gltf")
    var p = try Engine.importCharacter(data,from:url,replacing:Project()).project
    p["joint"] = 256
    let saved = try Project.read(p.encoded())
    let body = try Body.load(saved)
    #expect(body.joint == "High")
    #expect(body.weights == [0,1,Float(128)/255])
    #expect(simd_distance(body.pose(angle:.pi/2,dq:true)[1],Point(0,0.1,0)) < 1e-6)
    let record = try TrainingRecord(project:saved)
    p["joint"] = 0
    #expect(try p.restoring(record)["joint"] == 256)
    #expect(try Engine.importCharacter(data,from:url,replacing:saved).project == saved)
    p["joint"] = 257
    #expect(throws:StudioError.self) { try Body.load(p) }
    p["joint"] = 4096
    #expect(throws:StudioError.self) { try Project.read(p.encoded()) }
}

@Test func rigReplacementValidatesFirstAndKeepsWorkOnReimport() throws {
    let url = URL(fileURLWithPath:"Elbow.gltf")
    let data = triangleRig()
    var p = try Engine.importCharacter(data,from:url,replacing:Project()).project
    #expect(p.name == "Elbow" && p.inputName == "Elbow.gltf" && p["joint"] == 1)
    p.materialMarks = [MaterialMark(center:.zero,radius:0.02,multiplier:2)]
    p["probe"] = 1
    p["stiffness"] = 59
    p.record(try TrainingRecord(project:p))
    let original = p
    for damaged in [Data("not a rig".utf8),data.prefix(18),
                    Data(String(decoding:data,as:UTF8.self).replacingOccurrences(of:"WEIGHTS_0",with:"OTHER").utf8)] {
        #expect(throws:StudioError.self) { try Engine.importCharacter(damaged,from:url,replacing:p) }
    }
    #expect(try Engine.importCharacter(data,from:url,replacing:p).project == original)
    let next = try Engine.importCharacter(triangleRig(singleJoint:true),from:url,replacing:p)
    #expect(next.vertices == 3 && next.project["joint"] == 0)
    #expect(next.project.history.isEmpty && next.project.materialMarks.isEmpty && next.project.colliders.isEmpty)
    #expect(next.project["stiffness"] == 59)
    #expect(try Body.load(next.project).weights == [1,1,1])
    #expect(p == original)
}

@Test func cliOnlyReplacesDestinationAfterRigValidation() throws {
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:false)
    defer { try? FileManager.default.removeItem(at:folder) }
    let source = folder.appendingPathComponent("Arm.gltf")
    let output = folder.appendingPathComponent("Rig.nskinproject")
    let args = ["import",source.path,"--out",output.path]
    let data = triangleRig(singleJoint:true)
    try data.write(to:source)
    #expect(try Engine.run(args) == "Imported 3 vertices.")
    let saved = try Data(contentsOf:output)
    #expect(try Project.read(saved) == Engine.importCharacter(data,from:source,replacing:Project()).project)
    try Data("{}".utf8).write(to:source)
    #expect(throws:StudioError.self) { try Engine.run(args) }
    #expect(try Data(contentsOf:output) == saved)
}

@Test func selfContactIsPairwiseAndLocal() throws {
    let lattice = try Lattice(Body.demo(),spacing:0.04)
    let initial = lattice.contactCorrections(lattice.nodes)
    #expect(initial.allSatisfy { $0 == .zero })
    var bad = lattice.nodes
    bad[bad.count-1] = bad[0]
    let result = lattice.contactCorrections(bad)
    #expect(simd_length(result[0]) > 0)
    #expect(simd_length(result.reduce(Point.zero,+)) < 1e-6)
}

private func offsetTetrahedron(at origin: Point) -> Body {
    // The 31.25 mm edges are exactly representable at both zero and 512 metres.
    let d: Float = 1.0 / 32
    let points = [origin, origin + Point(d,0,0), origin + Point(0,d,0), origin + Point(0,0,d)]
    return Body(points: points, weights: [1,1,1,1],
                triangles: [[1,2,3], [0,3,2], [0,1,3], [0,2,1]],
                pivot: origin, joint: "Rigid", axis: Point(0,0,1))
}

@Test func offsetMeshVolumeMatchesClosedFormBeforeAndAfterStretching() {
    let expected: Float = 1.0 / (32 * 32 * 32 * 6)
    for origin in [Point.zero, Point(repeating: 512), Point(-320, 256, 128)] {
        var body = offsetTetrahedron(at: origin)
        var stretched = body.points
        stretched[3].z += 1.0 / 32
        for _ in 0..<2 {
            #expect(abs(body.volume(body.points) - expected) < 1e-11)
            #expect(abs(body.volume(stretched) - 2 * expected) < 1e-11)
            body.triangles = body.triangles.map { SIMD3($0.x, $0.z, $0.y) }
        }
    }
}

@Test func offsetMeshVolumeCurvesStayNearRestDuringRigidRotation() throws {
    let body = offsetTetrahedron(at: Point(repeating: 512))
    var project = Project()
    project["bend"] = 90
    let curves = try SkinCache().volumeSignals(project, body, body.volume(body.points)).curves
    try #require(curves.count == 2)
    for curve in curves {
        try #require(curve.count == 33)
        // Axis-aligned poses are exact. Intermediate poses store rounded Float vertices.
        #expect(curve[0] == 1 && curve[16] == 1 && curve[32] == 1)
        #expect(curve.allSatisfy { abs($0 - 1) < 0.005 })
    }
}

@Test func openRigPreviewOmitsVolumeAtAnyOriginWithoutHidingTheMesh() throws {
    let url = URL(fileURLWithPath:"Sheet.gltf")
    for z: Float in [0, 0.5, -0.5] {
        let p = try Engine.importCharacter(triangleRig(offset:z), from:url, replacing:Project()).project
        let body = try Body.load(p)
        // The signed sum here measures the tetrahedron to the origin, not
        // the volume of the open triangle. It changes under translation.
        if z != 0 { #expect(body.volume(body.points) > 0.0008) }
        for mode in [1, 2] {
            let preview = try Engine.preview(p,mode:mode,time:0.25)
            #expect(preview.metrics.first { $0.0 == "Volume" }?.1 == "Open mesh")
            #expect(preview.curves.isEmpty && preview.labels == ["Open mesh"])
            #expect(preview.mesh.vertices.count == 3)
        }
    }
}

@Test func volumeSignalsWeldMatchingSeamsAndRejectOpenOrReversedFaces() throws {
    var body = offsetTetrahedron(at:Point(repeating:0.5))
    body.points.append(body.points[0])
    body.weights.append(body.weights[0])
    body.triangles[1].x = 4
    let cache = SkinCache()
    var p = Project()
    let closed = try cache.volumeSignals(p,body,body.volume(body.points))
    #expect(closed.rest != nil && closed.curves.count == 2)
    // Selecting another joint can split coincident UV seam vertices.
    p["joint"] = 0
    body.weights[4] = 0
    let open = try cache.volumeSignals(p,body,body.volume(body.points))
    #expect(open.rest == nil && open.curves.isEmpty)
    body.weights[4] = 1
    let face = body.triangles.removeLast()
    #expect(try body.hasClosedSurface() == false)
    body.triangles.append(SIMD3(face.x,face.z,face.y))
    #expect(try body.hasClosedSurface() == false)
    body.triangles[3] = face
    #expect(try body.hasClosedSurface())
    body.triangles.append(face)
    #expect(try body.hasClosedSurface() == false)
}

@Test func volumeSignalsRespectJointLimitsAndReuseUnrelatedEdits() throws {
    var p = Project()
    p["minAngle"] = 25; p["maxAngle"] = 60
    let cache = SkinCache()
    let body = Body.demo()
    var volumeReads = 0
    func rest(_ rig: Body) -> Float { volumeReads += 1; return rig.volume(rig.points) }
    let signals = try cache.volumeSignals(p,body,rest(body)).curves
    for (line,dq) in [false,true].enumerated() {
        #expect(signals[line].count == 33 && signals[line].first == signals[line].last)
        for (index,degrees) in [(0,Float(60)),(16,Float(25))] {
            let expected = body.volume(body.pose(angle:degrees * .pi / 180,dq:dq)) / body.volume(body.points)
            #expect(abs(signals[line][index]-expected) < 1e-6)
        }
    }
    p["probeX"] = 0.28
    p["period"] = 1
    p["stiffness"] = 87
    p["bend"] = 125 // still capped at 60°
    #expect(try cache.volumeSignals(p,body,rest(body)).curves == signals)
    #expect(volumeReads == 1)
    p["minAngle"] = 40
    let lifted = try cache.volumeSignals(p,body,rest(body)).curves
    #expect(lifted != signals && volumeReads == 1)
    p["bend"] = 5 // A lower maximum cannot invert the cycle.
    let locked = try cache.volumeSignals(p,body,rest(body)).curves
    #expect(Set(locked[0]).count == 1 && volumeReads == 1)
    #expect(abs(Engine.radians(p) - 40 * Float.pi / 180) < 1e-6)
    let replacement = try Engine.importCharacter(triangleRig(),from:URL(fileURLWithPath:"New.gltf"),replacing:p).project
    let imported = try Body.load(replacement)
    let sheet = try cache.volumeSignals(replacement,imported,rest(imported))
    #expect(sheet.rest == nil && volumeReads == 2)
}

@Test func temporalResponseInterpolatesScrubsAndWrapsToFrameZero() {
    let offsets: [[Float]] = [[0,8],[4,0],[8,-8],[12,-16]]
    #expect(FlexionCycle.offset([],at:0.5) == nil)
    #expect(FlexionCycle.offset(offsets,at:0.0625) == [1,6])
    #expect(FlexionCycle.offset(offsets,at:0.875) == [6,-4])
    #expect(FlexionCycle.offset(offsets,at:-0.125) == [6,-4])
    #expect(FlexionCycle.offset(offsets,at:1) == offsets[0])
    // These quotients can multiply back to just below or above an integer.
    let samples = (0..<240).map { $0.isMultiple(of:2) ? [Float(0)] : [Float(1)] }
    for i in samples.indices {
        #expect(FlexionCycle.offset(samples,at:Double(i)/240) == samples[i])
    }
}

@Test func temporalResponseAndBodyCache() throws {
    var p = Project()
    p["period"] = 0.5; p["iterations"] = 2; p["cell"] = 5; p["dynamics"] = 1
    let lattice = try Lattice(Body.demo(),spacing:0.05)
    let model = try Correctives(lattice:lattice,project:p)
    let head = try #require(model.dynamics)
    var state = Dynamics.State()
    let a = head.offset(angle:1,state:&state)
    let b = head.offset(angle:1.2,state:&state)
    #expect(a != b)
    #expect(a.allSatisfy { $0.isFinite })
    let file = model.pack(body:lattice.body)
    #expect(file[4] == 2)
    let dir = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    defer { try? FileManager.default.removeItem(at:dir) }
    p["minAngle"] = 25; p["maxAngle"] = 60
    let cache = SkinCache()
    let offsets = try cache.offsets(p,model)
    #expect(offsets.count == 30)
    #expect(FlexionCycle.offset(offsets,at:1) == offsets.first)
    var reference = Dynamics.State()
    for tick in 0..<60 {
        let phase = 2 * Double.pi * Double(tick%30)/30
        let degrees = 25 + 35 * (0.5 + 0.5*cos(phase))
        let expected = head.offset(angle:Float(degrees) * .pi / 180,state:&reference)
        if tick >= 30 {
            #expect(zip(expected,offsets[tick-30]).allSatisfy { abs($0-$1) < 1e-4 })
        }
    }
    let frames = try BodyCache.save(model:model,body:lattice.body,project:p,offsets:offsets,to:dir)
    #expect(frames == 30)
    let data = try Data(contentsOf:dir.appendingPathComponent("body.vertices.f32"))
    try #require(data.count == lattice.body.points.count * frames * 12)
    let baked = data.withUnsafeBytes { Array($0.bindMemory(to:Float.self)) }
    let morphURL = dir.appendingPathComponent("Arm.gltf")
    try Engine.exportMorph(p,lattice.body,model,to:morphURL)
    let bytes = try Data(contentsOf:morphURL)
    let morph = try GLTF(bytes)
    let json = try #require(JSONSerialization.jsonObject(with:bytes) as? [String:Any])
    let meshes = try #require(json["meshes"] as? [[String:Any]])
    let primitives = try #require(meshes.first?["primitives"] as? [[String:Any]])
    let targets = try #require(primitives.first?["targets"] as? [[String:Int]])
    try #require(targets.count == 16)
    // The first moving glTF target lands at 1.875 ticks of this 30-frame cycle.
    let between = zip(offsets[1],offsets[2]).map { $0 * 0.125 + $1 * 0.875 }
    let keyAngle = FlexionCycle(p).angle(at:1.0/16)
    let corrected = model.predict(angle:keyAngle,offset:between)
    let expectedPose = lattice.body.pose(angle:keyAngle,dq:true,correction:corrected)
    let keyIndex = try #require(targets[1]["POSITION"])
    let keyValues = try morph.read(keyIndex,"VEC3")
    let expectedValues = zip(expectedPose,lattice.body.points).flatMap { pose, rest in
        let delta = pose - rest
        return [delta.x,delta.y,delta.z]
    }
    try #require(keyValues.count == expectedValues.count)
    let peakError = zip(keyValues,expectedValues).reduce(Float.zero) { max($0,abs($1.0 - $1.1)) }
    #expect(peakError < 1e-7)
    for (frame,key,degrees) in [(0,0,Float(60)),(15,8,Float(25))] {
        let angle = degrees * .pi / 180
        let delta = model.predict(angle:angle,offset:offsets[frame])
        let posed = lattice.body.pose(angle:angle,dq:true,correction:delta)
        let position = try #require(targets[key]["POSITION"])
        let target = try morph.read(position,"VEC3")
        try #require(target.count == posed.count * 3)
        let first = frame * posed.count * 3
        var peak: Float = 0
        for i in posed.indices {
            for axis in 0..<3 {
                let j = i*3 + axis
                peak = max(peak,abs(posed[i][axis]-baked[first+j]),
                           abs(posed[i][axis]-lattice.body.points[i][axis]-target[j]))
            }
        }
        #expect(peak < 1e-5)
    }
}

@Test func energyGradientAndRefinement() throws {
    var project = Project()
    project["iterations"] = 3; project["cell"] = 4; project["energy"] = 1
    let grid = try Lattice(Body.demo(),spacing:0.04)
    let model = try Correctives(lattice:grid,project:project)
    let report = try #require(model.energyTraining)
    #expect(report.final < report.initial)
    let loss = ElasticLoss(grid,model.basis,project)
    let q = model.predictor(Correctives.features(1.3))
    let (_,analytic) = loss.value(1.3,q,computeGradient:true)
    let i = try #require(analytic.indices.max { abs(analytic[$0]) < abs(analytic[$1]) })
    var plus = q, minus = q
    let epsilon: Float = 0.0001
    plus[i] += epsilon; minus[i] -= epsilon
    let upper = loss.value(1.3,plus,computeGradient:false).0
    let lower = loss.value(1.3,minus,computeGradient:false).0
    let finite = (upper-lower)/(2*epsilon)
    #expect(abs(finite-analytic[i]) < max(0.01,abs(analytic[i])*0.03))
}

@Test func regionalRestVolumes() throws {
    let body = Body.demo()
    let grid = try Lattice(body,spacing:0.02)
    let regions = grid.regions(0,body.points)
    #expect(regions.count == 3)
    #expect(regions.values.allSatisfy { abs($0-1) < 0.0001 })
}

@Test func morphExportPacksEveryPoseAndRejectsDamageBeforeReplacingAFile() throws {
    var p = Project()
    p["period"] = 1.5
    p["iterations"] = 2
    p["cell"] = 5
    let body = Body.demo()
    let model = try Correctives(lattice:Lattice(body,spacing:0.05),project:p)
    let file = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    defer { try? FileManager.default.removeItem(at:file) }
    try Engine.exportMorph(p,body,model,to:file)
    let original = try Data(contentsOf:file)
    let scene = try GLTF(original)
    let graph = try #require(JSONSerialization.jsonObject(with:original) as? [String:Any])
    let accessors = try #require(graph["accessors"] as? [[String:Any]])
    let meshes = try #require(graph["meshes"] as? [[String:Any]])
    let primitives = try #require(meshes.first?["primitives"] as? [[String:Any]])
    let targets = try #require(primitives.first?["targets"] as? [[String:Int]])
    let primitive = try #require(scene.shapes.first?.primitives.first)
    let base = try #require(primitive.attributes["POSITION"])
    let index = try #require(primitive.indices)
    let indices = try scene.read(index,"SCALAR",allowed:[5125])
    #expect(indices.map(Int.init) == body.triangles.flatMap { [$0.x,$0.y,$0.z] })
    try #require(targets.count == 16)
    let cycle = FlexionCycle(p)
    for frame in -1..<16 {
        let key: Int, points: [Point]
        if frame == -1 {
            key = base
            points = body.points
        } else {
            key = try #require(targets[frame]["POSITION"])
            let angle = cycle.angle(at:Double(frame)/16)
            let pose = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle))
            points = zip(pose,body.points).map { $0-$1 }
        }
        let values = try scene.read(key,"VEC3")
        #expect(values.map(\.bitPattern) == points.flatMap { [$0.x.bitPattern,$0.y.bitPattern,$0.z.bitPattern] })
        let lo = points.reduce(points[0],simd_min), hi = points.reduce(points[0],simd_max)
        let minimum = try #require(accessors[key]["min"] as? [NSNumber])
        let maximum = try #require(accessors[key]["max"] as? [NSNumber])
        #expect(minimum.map(\.floatValue) == [lo.x,lo.y,lo.z])
        #expect(maximum.map(\.floatValue) == [hi.x,hi.y,hi.z])
    }

    var vertex = body, topology = body, weights = body, incompatible = body
    vertex.points[10].z = .nan
    topology.triangles[0].y = body.points.count
    weights.weights[50] = .infinity
    incompatible.points.removeLast()
    incompatible.weights.removeLast()
    for invalid in [vertex,topology,weights,incompatible] {
        #expect(throws:StudioError.self) { try Engine.exportMorph(p,invalid,model,to:file) }
        #expect(try Data(contentsOf:file) == original)
    }
    p["period"] = 0
    #expect(throws:StudioError.self) { try Engine.exportMorph(p,body,model,to:file) }
    #expect(try Data(contentsOf:file) == original)
}

@Test func morphBinaryExportMatchesEmbeddedBuffersAndReopensInTheReader() throws {
    let fm = FileManager.default
    let root = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString, isDirectory:true)
    try fm.createDirectory(at:root,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:root) }
    var p = Project()
    p["iterations"] = 2
    p["cell"] = 5
    p["period"] = 1.5
    let source = root.appendingPathComponent("Arm.nskinproject")
    let text = root.appendingPathComponent("Arm.gltf")
    let binary = root.appendingPathComponent("Arm.glb")
    let editor = root.appendingPathComponent("Editor.GLB")
    try p.encoded().write(to:source)
    _ = try Engine.run(["morph",source.path,"--out",text.path])
    _ = try Engine.run(["morph",source.path,"--out",binary.path])
    try Engine.exportChoice(p,name:"GLB",to:editor)
    let bytes = try Data(contentsOf:binary)
    #expect(try Data(contentsOf:editor) == bytes)
    try #require(bytes.count >= 28 && bytes.starts(with:"glTF".utf8))
    func word(_ offset: Int) -> Int {
        bytes.withUnsafeBytes { Int(UInt32(littleEndian:$0.loadUnaligned(fromByteOffset:offset,as:UInt32.self))) }
    }
    #expect(word(4) == 2 && word(8) == bytes.count && word(16) == 0x4E4F534A)
    let end = 20 + word(12)
    try #require(end.isMultiple(of:4) && end + 8 <= bytes.count)
    #expect(word(end + 4) == 0x004E4942 && word(end) == bytes.count - end - 8)
    let graph = try #require(JSONSerialization.jsonObject(with:bytes.subdata(in:20..<end)) as? [String:Any])
    let buffers = try #require(graph["buffers"] as? [[String:Any]])
    #expect(buffers.count == 1 && buffers.first?["uri"] == nil)
    #expect(buffers.first?["byteLength"] as? Int == word(end))
    let json = try #require(JSONSerialization.jsonObject(with:Data(contentsOf:text)) as? [String:Any])
    let embedded = try #require(json["buffers"] as? [[String:Any]])
    let uri = try #require(embedded.first?["uri"] as? String)
    let base64 = try #require(uri.split(separator:",").last)
    #expect(Data(base64Encoded:String(base64)) == bytes.subdata(in:(end+8)..<bytes.count))
    let scene = try GLTF(bytes)
    let sampler = try #require(scene.animation?.samplers.first)
    let times = try scene.read(sampler.input,"SCALAR")
    let weights = try scene.read(sampler.output,"SCALAR")
    #expect(times.count == 17 && times.first == 0 && times.last == 1.5)
    #expect(weights.count == 17 * 16 && weights.prefix(16) == weights.suffix(16))
    let originalText = try Data(contentsOf:text)
    do {
        try Engine.exportChoice(p,name:"GLB",to:text)
        Issue.record("Animated GLB accepted a .gltf destination.")
    } catch let error as StudioError {
        #expect(error.message == "Choose a .glb file for Animated GLB.")
    }
    #expect(try Data(contentsOf:text) == originalText)
    let invalid = root.appendingPathComponent("Other.nskinmodel")
    try Data([7]).write(to:invalid)
    #expect(throws: StudioError.self) { try Engine.run(["morph",source.path,"--out",invalid.path]) }
    #expect(try Data(contentsOf:invalid) == Data([7]))
}

@Test func workspaceStagesAndMorphExport() throws {
    var p = Project()
    p["iterations"] = 2; p["cell"] = 4
    for page in [0,1,2,4] {
        let frame = try Engine.stage(p,page:page,mode:0,time:0.4)
        #expect(frame.panes.count == (page == 2 ? 3:1))
        #expect(frame.panes.allSatisfy { !$0.vertices.isEmpty })
        if page == 2 { #expect(frame.ratios.count == 3) }
    }
    p["overlay"] = 1
    let overlay = try Engine.stage(p,page:2,mode:0,time:0)
    #expect(overlay.panes.count == 1)
    let result = try Engine.train(p) {_,_,_ in try Task.checkCancellation() }
    #expect(result["learnedP95Meters"] != nil)
    let file = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try Engine.exportChoice(p,name:"Morph",to:file)
    let gltf = try GLTF(Data(contentsOf:file))
    #expect(gltf.shapes.count == 1)
    #expect(gltf.animation?.channels.first?.target.path == "weights")
    try FileManager.default.removeItem(at:file)
}

@Test func trainingRecordsSurviveReopenAndRestore() throws {
    var p = Project()
    let key = Engine.controls[0].key
    let initial = p[key]
    var record = try TrainingRecord(project:p)
    record.state = .cancelled
    record.fraction = 0.3
    record.samples = [Measurement(name:"Measured",step:1,value:0.125)]
    p.record(record)
    p[key] = Engine.controls[0].range.lowerBound
    let loaded = try Project.read(p.encoded())
    #expect(loaded.history == [record])
    let restored = try loaded.restoring(record)
    #expect(restored[key] == initial)
    #expect(restored.history == loaded.history)
    let metrics = try record.metricsJSONL()
    #expect(try JSONDecoder().decode(StudioKit.Measurement.self,from:metrics).value == 0.125)
    for _ in 0..<15 { p.record(try TrainingRecord(project:p)) }
    #expect(p.history.count == 12)
    #expect(p.history[0].number == 16)
    let gate = TrainingGate()
    gate.append(record.samples[0])
    #expect(gate.samples == record.samples)
    gate.pause(true); gate.cancel()
    #expect(throws: CancellationError.self) { try gate.check() }
}

@Test func interruptedRunRestoresFullResolutionGridAfterReopening() throws {
    let side = 96, count = side * side * side
    var distances = [Float](repeating: 0.12345679, count: count)
    distances[(side * side + side + 1) * 48] = -0.0125
    let grid = ExternalCollider(name:"Mould",kind:.grid,center:.zero,
                                dimensions:[side,side,side],spacing:0.005,distances:distances)
    var p = Project()
    p.input = triangleRig()
    p.inputName = "Arm.gltf"
    try p.importColliders(JSONEncoder().encode([grid]))
    p["stiffness"] = 51
    let run = try TrainingRecord(project:p)
    try #require(run.settings.count >= 8 << 20)
    #expect(run.settings.count < 12 << 20)
    p.record(run)
    let loaded = try Project.read(p.encoded())
    let interrupted = try #require(loaded.history.first)
    #expect(interrupted.state == .interrupted && interrupted.id == run.id)
    var edited = loaded
    edited.clearColliders()
    edited["stiffness"] = 30
    let restored = try edited.restoring(interrupted)
    #expect(restored["stiffness"] == 51 && restored.input == p.input && restored.inputName == p.inputName)
    let exact = restored.colliders == [grid]
    #expect(exact)

    // Reuse one buffer to exercise the byte budget without allocating twelve grids.
    let copies = Array(repeating:run,count:12)
    let expected = (96 << 20) / run.settings.count
    #expect(TrainingRecord.retained(copies).count == expected && expected < 12)
    print("Skin grid run: \(count) samples, \(run.settings.count) snapshot bytes, \(expected) runs within 96 MiB.")
}

@Test func trainingSnapshotsKeepOrdinaryLimitsAndRejectMalformedGrids() throws {
    var p = Project()
    p.name = ""
    #expect(try p.trainingSnapshot() == p.encoded())
    p.contactCases = [ExternalCollider(name:"Bad",kind:.grid,center:.zero,
                                       dimensions:[2,2,2],spacing:1,distances:[0])]
    #expect(throws:StudioError.self) { try TrainingRecord(project:p) }
    p.clearColliders()
    p.values[String(repeating:"x",count:8 << 20)] = 1
    #expect(throws:StudioError.self) { try TrainingRecord(project:p) }
}

@Test func materialPaintingReachesElasticity() throws {
    let body = Body.demo()
    var p = Project()
    let reference = try Lattice(body,spacing:0.02)
    let plain = try Engine.solve(reference,p,1.5)
    p.materialMarks = [MaterialMark(center:.zero,radius:0.085,multiplier:2.5)]
    let edited = try Project.read(p.encoded())
    let painted = try Lattice(body,spacing:0.02,project:edited)
    #expect(painted.gains.contains { $0 > 2 })
    #expect(painted.gains.contains { $0 == 1 })
    let response = try Engine.solve(painted,p,1.5)
    #expect(response.energy != plain.energy)
    let scene = try Engine.stage(p,page:1,mode:3,time:0)
    #expect(!scene.paintNodes.isEmpty)
    let changedGrid = try Lattice(body,spacing:0.03,project:edited)
    #expect(changedGrid.gains.contains { $0 > 2 })
}

@Test func materialBrushPicksFrontmostInStrokeOrder() {
    let nodes = [
        PaintNode(display:[0,0,-0.2],rest:[1,0,0]),
        PaintNode(display:[0,0,0.2],rest:[2,0,0]),
        PaintNode(display:[0,0,0.2],rest:[3,0,0]),
        PaintNode(display:[-1,0,0],rest:[4,0,0])
    ]
    let size = CGSize(width:200,height:100)
    func pick(_ points: [CGPoint]) -> [Point] {
        PaintNode.strokeCenters(nodes:nodes,samples:points,size:size,yaw:0,pitch:0,zoom:1)
    }
    #expect(pick([]).isEmpty)
    #expect(pick([CGPoint(x:115,y:50),CGPoint(x:100,y:35)]).isEmpty)
    #expect(pick([CGPoint(x:61,y:50),CGPoint(x:114.99,y:50),CGPoint(x:61,y:50)]) == [[4,0,0],[2,0,0]])
    #expect(pick([CGPoint(x:100,y:50),CGPoint(x:61,y:50)]) == [[2,0,0],[4,0,0]])
}

@Test func materialBrushMatchesFullLatticeScan() throws {
    var p = Project()
    let initial = p.latticePreviewInput
    p["painting"] = 1; p["brushGain"] = 2; p["brushSize"] = 12
    #expect(p.latticePreviewInput == initial)
    p.materialMarks = [MaterialMark(center:.zero,radius:0.05,multiplier:1.8)]
    #expect(p.latticePreviewInput != initial)
    #expect(initial.sharesPaintTargets(with:p))
    p["slice"] = 1
    #expect(!initial.sharesPaintTargets(with:p))
    let nodes = try Engine.stage(p.latticePreviewInput,page:1,mode:3,time:0).paintNodes
    try #require(!nodes.isEmpty)
    var seed: UInt64 = 781
    func next() -> Double {
        seed = seed &* 6364136223846793005 &+ 1
        return Double(seed >> 32) / Double(UInt32.max)
    }
    for step in 0..<8 {
        let size = CGSize(width:step.isMultiple(of:2) ? 600 : 340,height:480)
        let yaw = next()*8-4, pitch = next()*3-1.5, zoom = 0.35+next()*2.65
        let samples = (0..<128).map { _ in CGPoint(x:next()*(size.width+60)-30,y:next()*(size.height+60)-30) }
        let projected = nodes.map { node -> (Point,CGPoint,Float) in
            let n = node.display
            let a = Float(yaw), b = Float(pitch)
            let x = cos(a)*n.x+sin(a)*n.z, back = cos(a)*n.z-sin(a)*n.x
            let y = cos(b)*n.y-sin(b)*back, z = sin(b)*n.y+cos(b)*back
            let k = min(0.78*size.height,0.61*size.width)*zoom*0.5 / max(0.1,1-0.105*Double(z))
            return (node.rest,CGPoint(x:size.width*0.5+Double(x)*k,y:size.height*0.5-Double(y)*k),z)
        }
        var expected = [Point]()
        for s in samples {
            let hit = projected.filter { hypot($0.1.x-s.x,$0.1.y-s.y) < 15 }.max { $0.2 < $1.2 }
            if let hit, !expected.contains(hit.0) { expected.append(hit.0) }
        }
        let actual = PaintNode.strokeCenters(nodes:nodes,samples:samples,size:size,yaw:yaw,pitch:pitch,zoom:zoom)
        #expect(!expected.isEmpty)
        #expect(actual == expected)
    }
}

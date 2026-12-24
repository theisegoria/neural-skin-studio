import Testing
import Foundation
import simd
@testable import StudioKit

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

private func triangleRig(singleJoint: Bool = false) -> Data {
    var b = Data()
    b.floats([0,0,0,0.1,0,0,0,0.1,0])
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
    let frames = try BodyCache.save(model:model,body:lattice.body,project:p,offsets:[],to:dir)
    #expect(frames == 30)
    let data = try Data(contentsOf:dir.appendingPathComponent("body.vertices.f32"))
    #expect(data.count == lattice.body.points.count * frames * 12)
    try FileManager.default.removeItem(at:dir)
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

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

@Test func gltfRigImport() throws {
    var b = Data()
    b.floats([0,0,0,0.1,0,0,0,0.1,0])
    b.append(contentsOf: [0,1,0,0, 0,1,0,0, 0,1,0,0])
    b.floats([1,0,0,0,0,1,0,0,0.5,0.5,0,0])
    var p = Project()
    let file = """
    {"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
    "buffers":[{"byteLength":96,"uri":"data:application/octet-stream;base64,\(b.base64EncodedString())"}],
    "bufferViews":[{"buffer":0,"byteLength":96}],
    "accessors":[{"bufferView":0,"type":"VEC3","count":3,"componentType":5126},
    {"bufferView":0,"byteOffset":36,"type":"VEC4","count":3,"componentType":5121},
    {"bufferView":0,"byteOffset":48,"type":"VEC4","count":3,"componentType":5126}],
    "skins":[{"joints":[0,1]}],"meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2}}]}]}
    """
    p.input = Data(file.utf8)
    let body = try Body.load(p)
    #expect(body.weights == [0,1,0.5])
    #expect(body.joint == "Hinge")
    p.input = Data(file.replacingOccurrences(of:"\"byteOffset\":48",with:"\"byteOffset\":49").utf8)
    #expect(throws: StudioError.self) { try Body.load(p) }
}

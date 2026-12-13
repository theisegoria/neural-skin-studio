import Foundation
import simd
import Testing
@testable import StudioKit

@Test func anchorOptionsAreExclusive() throws {
    for options in [["--off-handle","--paired"],["--profile"],["--vertex","-1"],
                    ["--vertex","2","--paired"],["--off-handle","--vertex","1"],
                    ["--vertex","2","--handle","4"],["--off-handle","--depth-mm","21"],
                    ["--profile","--profile"],["--vertex","999999999"]] {
        #expect(throws:StudioError.self) { try DentForceStudy.run(Project(),options:options) }
    }
}

@Test func anchorProfileUsesIndependentSitesAndDepths() throws {
    let p = Project()
    let (grid,_) = try Engine.cache.read(p,train:false)
    let body = grid.body
    let vertex = 559
    let site = DentField.Handle(vertex:vertex,normal:DentField.surfaceNormals(body)[vertex])
    let c = try grid.pointCompliance(site,p)
    let profile = try AnchorStudy.Profile(grid:grid,project:p,site:site,compliance:c)
    #expect(profile.force16MM > profile.force8MM)
    #expect(profile.force8MM > 0.003/c)
    #expect(profile.force(depth:0,compliance:c) == 0)
    #expect(abs(profile.force(depth:0.008,compliance:c)-profile.force8MM) < 0.0001)
    #expect(abs(profile.force(depth:0.016,compliance:c)-profile.force16MM) < 0.0001)
    var before:Float = -1
    for i in 0...200 {
        let value = profile.force(depth:Float(i)/10000,compliance:c)
        #expect(value.isFinite && value > before)
        before = value
    }
    // Deliberately retain this negative control. The 3 mm calibration alone
    // failed on this valid contact, far from the first 5 cm of the joint.
    let reference = try HeldPointReference(grid,p,handle:site,depth:0.02)
    #expect(reference.residual <= 0.001 && reference.minimumDeterminant > 0)
    #expect(abs(Double(0.02/c)/reference.newtons-1) > 0.20)
    let fitted = profile.force(depth:0.02,compliance:c)
    #expect(abs(Double(fitted)/reference.newtons-1) <= 0.20)
}

@Test func offHandleSweepChecksAllEligibleRegions() throws {
    guard ProcessInfo.processInfo.environment["SKIN_FORCE_FULL"] == "1" else { return }
    let p = Project()
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:false)
    defer { try? FileManager.default.removeItem(at:folder) }
    let csv = folder.appendingPathComponent("anchor.csv")
    func study(_ flags:[String]) throws -> AnchorStudy.Report {
        let text = try DentForceStudy.run(p,options:flags)
        return try JSONDecoder().decode(AnchorStudy.Report.self,from:Data(text.utf8))
    }
    let deep = try study(["--off-handle","--depth-mm","20","--profile","--vectors",csv.path])
    #expect(deep.total == 77 && deep.handleCount == 77 && deep.uncoveredHandles.isEmpty)
    #expect(deep.trainingDepth == false && deep.calibratedPassed == 76 && deep.fittedPassed == 77)
    #expect(deep.nearestPassed < deep.calibratedPassed)
    #expect(Set(deep.results.map(\.vertex)).count == 77)
    #expect(try String(contentsOf:csv,encoding:.utf8).split(separator:"\n").count == 78)
    for row in deep.results {
        #expect(row.offsetMM > 0 && row.offsetMM < 30 && row.jointDistanceMM >= 50)
        #expect(row.validReference && row.residual <= 0.001 && row.minimumDeterminant > 0)
        #expect(try #require(row.fittedError) <= 0.2)
    }
    let direct = try study(["--vertex","559","--profile","--depth-mm","20"])
    let row = try #require(direct.results.first)
    #expect(row.handle == 63 && row.vertex == 559 && !row.calibratedPassed)
    #expect(try #require(deep.results.first { $0.vertex == 559 }).fittedN == row.fittedN)
    let knot = try study(["--off-handle","--handle","63","--depth-mm","8","--profile"])
    #expect(knot.trainingDepth == true && knot.results.first?.vertex == 559)
    let original = try Data(contentsOf:csv)
    #expect(throws:StudioError.self) { try study(["--vertex","559","--vectors",csv.path]) }
    #expect(try Data(contentsOf:csv) == original)
}

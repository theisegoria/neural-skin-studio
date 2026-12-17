import Foundation
import Testing
@testable import StudioKit

private let fullPointChecks = ProcessInfo.processInfo.environment["SKIN_POINT_FULL"] == "1"

@Test func pointLoadSelectionIsExplicit() throws {
    let p = Project()
    for args in [["--vertex","-1"],["--handle","-1"],["--vertex","559","--handle","63"],
                 ["--handle","1","--handle","2"],["--vertex","559","--vertex","3"],
                 ["--out"],["--out","--vertex"],["--not-a-option","7"],["--vertex","50000"]] {
        #expect(throws:StudioError.self) { try PointLoadStudy.run(p,options:args) }
    }
    let directory = FileManager.default.temporaryDirectory
    #expect(throws:StudioError.self) { try PointLoadStudy.run(p,options:["--out",directory.path]) }
    let missing = PointLoadStudy.Summary([],sites:2)
    #expect(missing.interpolation.total == 8 && missing.extrapolation.total == 4)
    #expect(missing.interpolation.profilePassed == 0 && missing.extrapolation.valid == 0)
}

@Test func pointLoadsSeparateCalibrationFromTransfer() throws {
    let study = try PointLoadStudy(project:Project(),vertex:559)
    let report = study.report
    #expect(report.exportable && report.rows.count == 1)
    let row = try #require(report.rows.first)
    #expect(row.vertex == 559 && row.handle == 63 && row.maxDepthMM == 20)
    #expect(row.holdoutVertex == 579 && (row.holdoutDistanceMM ?? 0) > 14)
    #expect(Set(report.fitDepthsMM).isDisjoint(with:report.checkDepthsMM))
    #expect(row.checks.map(\.depthMM) == [1,5,10,14,18,20])
    #expect(row.holdoutChecks.map(\.profileN) == row.checks.map(\.profileN))
    #expect(row.holdoutChecks.allSatisfy { $0.validReference && !$0.profilePassed && $0.nearestPassed })
    #expect(row.checks.allSatisfy { $0.validReference && $0.profilePassed && !$0.nearestPassed })
    let deep = try #require(row.checks.last)
    #expect(abs((deep.referenceN ?? 0)-148.99) < 0.1 && abs(deep.profileN-133.16) < 0.1)
    #expect(report.calibrated.interpolation.profilePassed == 4 && report.calibrated.extrapolation.profilePassed == 2)
    #expect(report.untrained.interpolation.profilePassed == 0 && report.untrained.extrapolation.profilePassed == 0)
    var checks = row.checks
    #expect(PointLoadStudy.limit(Array(checks.dropLast())) == 0)
    for index in [5,4,3,2,1,0] {
        let sample = checks[index]
        checks[index] = PointLoadStudy.Check(depthMM:sample.depthMM,nearest:sample.nearestN,profile:sample.profileN,
                                              reference:nil,issue:"Failed equilibrium.")
        #expect(PointLoadStudy.limit(checks) == (index >= 4 ? 16 : 0))
        checks[index] = sample
    }
    let json = try #require(JSONSerialization.jsonObject(with:study.json()) as? [String:Any])
    #expect(json["exportable"] as? Bool == true && json["format"] as? String == "nskin.point-loads")
}

@Test(.enabled(if:fullPointChecks)) func pointLoadsMatchV4AndBindTheirOwnSites() throws {
    let p = Project(), study = try PointLoadStudy(project:p)
    let report = study.report, primary = Set(report.rows.map(\.vertex)), other = Set(report.rows.compactMap(\.holdoutVertex))
    #expect(report.exportable && report.rows.count == 77 && report.unrepresentedHandles.isEmpty)
    #expect(primary.count == 77 && other.count == 77 && primary.isDisjoint(with:other))
    #expect(report.calibrated.interpolation.profilePassed == 308 && report.calibrated.extrapolation.profilePassed == 154)
    #expect(report.untrained.interpolation.profilePassed < 155 && report.untrained.extrapolation.profilePassed < 100)
    let fm = FileManager.default, folder = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try fm.createDirectory(at:folder,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:folder) }
    let destination = folder.appendingPathComponent("Point loads",isDirectory:true)
    try study.export(to:destination)
    let ordinary = folder.appendingPathComponent("Default.nskinmodel")
    try Engine.export(p,to:ordinary,reactions:true)
    func read(_ name: String) throws -> Data { try Data(contentsOf:destination.appendingPathComponent(name)) }
    let model = try read("Skin.nskinmodel"), anchors = try read("Skin.nskinanchors")
    #expect(try model == Data(contentsOf:ordinary))
    #expect(try read("PointLoads.json") == study.json())
    #expect(try String(decoding:read("PointLoads.csv"),as:UTF8.self).split(separator:"\n").count == 3081)
    let samples = try String(decoding:read("PointPoses.csv"),as:UTF8.self).split(separator:"\n")
    #expect(samples.count == 1+77*28)
    #expect(samples.first?.hasPrefix("tick,angleRad,vertex,") == true && samples.last?.hasPrefix("27,") == true)
    #expect(samples.dropFirst().allSatisfy { $0.split(separator:",").count == 17 })
    #expect(anchors.prefix(4) == Data("NSKA".utf8) && anchors.count == 32+36*77)
    func value(_ offset: Int) -> Int {
        anchors.withUnsafeBytes { Int(UInt32(littleEndian:$0.loadUnaligned(fromByteOffset:offset,as:UInt32.self))) }
    }
    #expect(value(4) == 1 && value(8) == model.count && value(12) == 77)
    for (index, vertex) in primary.sorted().enumerated() {
        #expect(value(32+index*36) == vertex && value(64+index*36) == 20)
    }
    #expect(throws:StudioError.self) { try study.export(to:destination) }
    #expect(try read("Skin.nskinanchors") == anchors)
}

@Test(.enabled(if:fullPointChecks)) func pointLoadsEnforceMeasuredDepthFailures() throws {
    // Finer cells increase the indentation relative to the cell width. Preserve
    // real misses, including the drop in the equilibrium load at the last step.
    var p = Project()
    p["cell"] = 1
    let restricted = try PointLoadStudy(project:p,vertex:3)
    #expect(restricted.report.exportable && restricted.report.restrictedVertices == [3])
    let row = try #require(restricted.report.rows.first)
    #expect(row.maxDepthMM == 16 && (row.checks.last?.profileError ?? 0) > 1.8)
    #expect(row.checks.allSatisfy { $0.validReference })
    p["poisson"] = 0.49
    let blocked = try PointLoadStudy(project:p,vertex:268)
    #expect(!blocked.report.exportable && blocked.report.blockedVertices == [268])
    let failed = try #require(blocked.report.rows.first?.checks.first)
    #expect(failed.depthMM == 1 && failed.validReference && (failed.profileError ?? 0) > 0.22)
    let target = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    #expect(throws:StudioError.self) { try blocked.export(to:target) }
    #expect(!FileManager.default.fileExists(atPath:target.path))
}

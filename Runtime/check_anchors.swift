// Validate the Swift host against the exporting solver's independent vectors.
import Foundation

@main
enum CheckAnchors {
    private struct Report: Decodable {
        struct Row: Decodable {
            let vertex, maxDepthMM: Int
            let holdoutVertex: Int?
        }
        struct Score: Decodable { let total, valid, nearestPassed, profilePassed: Int }
        struct Summary: Decodable { let interpolation, extrapolation: Score }
        let rows: [Row]
        let calibrated, untrained: Summary
        let exportable: Bool
    }

    static func main() throws {
        let fixtures = ["--dents":77,"--taper":55]
        let expectedSites = CommandLine.arguments.count == 3 ? fixtures[CommandLine.arguments[2]] : nil
        guard CommandLine.arguments.count == 2 || expectedSites != nil else { fatalError("Expected a point-load folder.") }
        let directory = URL(fileURLWithPath:CommandLine.arguments[1],isDirectory:true)
        func read(_ file: String) throws -> Data { try Data(contentsOf:directory.appendingPathComponent(file)) }
        let report = try JSONDecoder().decode(Report.self,from:read("PointLoads.json"))
        var model = try read("Skin.nskinmodel"), anchors = try read("Skin.nskinanchors")
        guard let table = PointLoads(model:model,anchors:anchors) else { fatalError("Failed to open point loads.") }
        precondition(report.exportable && table.count == report.rows.count)
        if let sites = expectedSites {
            precondition(table.count == sites && Set(report.rows.compactMap(\.holdoutVertex)).count == sites)
            for (score,total) in [(report.calibrated.interpolation,sites*4),(report.calibrated.extrapolation,sites*2)] {
                precondition(score.total == total && score.valid == total && score.profilePassed == total)
                precondition(score.nearestPassed < score.profilePassed)
            }
            for (score,total) in [(report.untrained.interpolation,sites*4),(report.untrained.extrapolation,sites*2)] {
                precondition(score.total == total && score.valid == total && score.profilePassed < total)
            }
        }
        anchors[anchors.count-1] ^= 1
        precondition(PointLoads(model:model,anchors:anchors) == nil)
        model.removeAll()
        anchors.removeAll()
        var expected = 0
        for row in report.rows {
            let limit = row.maxDepthMM
            precondition(table.limitMM(vertex:row.vertex) == limit)
            precondition(table.force(vertex:row.vertex,depthM:(Float(limit)/1000).nextUp,angleRad:0) == nil)
            if let other = row.holdoutVertex {
                precondition(table.limitMM(vertex:other) == nil)
                precondition(table.force(vertex:other,depthM:0.01,angleRad:0) == nil)
            }
            expected += limit == 20 ? 40 : 32
        }
        precondition(table.limitMM(vertex:-1) == nil && table.limitMM(vertex:Int.max) == nil)
        let csv = String(decoding:try read("PointLoads.csv"),as:UTF8.self)
        let samples = csv.split(separator:"\n").dropFirst()
        precondition(samples.count == expected && expected > 0)
        var worst: Float = 0
        for line in samples {
            let values = line.split(separator:",")
            let numbers = values.dropFirst().compactMap { Float($0) }
            guard values.count == 6, numbers.count == 5, let vertex = Int(values[0]),
                  let force = table.force(vertex:vertex,depthM:numbers[0],angleRad:numbers[1]) else {
                fatalError("Missing or invalid point-load sample.")
            }
            for k in 0..<3 {
                let error = abs(force[k]-numbers[k+2])
                precondition(error <= 0.0002 + 0.00001*abs(numbers[k+2]))
                worst = max(worst,error)
            }
        }
        print("Swift verified \(samples.count) vectors across \(table.count) sites. Max component difference \(worst) N.")
    }
}

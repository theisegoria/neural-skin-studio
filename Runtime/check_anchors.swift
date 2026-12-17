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
        let dynamic = CommandLine.arguments.count == 3 && CommandLine.arguments[2] == "--dynamic"
        guard CommandLine.arguments.count == 2 || expectedSites != nil || dynamic else {
            fatalError("Expected a point-load folder.")
        }
        let directory = URL(fileURLWithPath:CommandLine.arguments[1],isDirectory:true)
        func read(_ file: String) throws -> Data { try Data(contentsOf:directory.appendingPathComponent(file)) }
        let report = try JSONDecoder().decode(Report.self,from:read("PointLoads.json"))
        var model = try read("Skin.nskinmodel"), anchors = try read("Skin.nskinanchors")
        guard let table = PointLoads(model:model,anchors:anchors) else { fatalError("Failed to open point loads.") }
        precondition(report.exportable && table.count == report.rows.count)
        if dynamic { precondition(table.usesTemporalCorrection && report.rows.map(\.vertex) == [559]) }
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
        if dynamic || expectedSites != nil || FileManager.default.fileExists(atPath:directory.appendingPathComponent("PointPoses.csv").path) {
            checkPoses(try read("PointPoses.csv"),table:table)
        }
    }

    private static func checkPoses(_ data: Data, table: PointLoads) {
        let lines = String(decoding:data,as:UTF8.self).split(separator:"\n").dropFirst()
        precondition(lines.count == 28*table.count)
        var player = table.makePlayer()
        var current: PointLoads.Frame?, first: PointLoads.Frame?
        var origin: SIMD3<Float>?
        var untrained = 0, ambiguous = 0
        var worstPosition = 0.0, worstForce: Float = 0
        for (i,line) in lines.enumerated() {
            let fields = line.split(separator:",")
            let values = fields.compactMap { Float($0) }
            guard fields.count == 17, values.count == 17, let tick = Int(fields[0]), tick == i/table.count,
                  let vertex = Int(fields[2]), let neighbour = Int(fields[13]) else { fatalError("Bad pose vector.") }
            if i.isMultiple(of:table.count) {
                precondition(player.pose(angleRad:.nan) == nil)
                current = player.pose(angleRad:values[1])
                if tick == 0 { first = current; origin = current?.position(vertex:0) }
            }
            guard let frame = current, frame.angleRad == values[1], let point = frame.position(vertex:vertex) else {
                fatalError("Missing posed vertex.")
            }
            func vector(_ index: Int) -> SIMD3<Float> { SIMD3(values[index],values[index+1],values[index+2]) }
            let normal = vector(6), depth = values[9]
            let sample = frame.resolve(position:vector(3),normal:normal,depthM:depth,toleranceM:0.00001)
            guard sample.status == .accepted, sample.vertex == vertex, sample.handle != nil,
                  let maxMM = sample.limitMM, let force = sample.force, let distance = sample.distanceM else {
                fatalError("Reference pose failed to match its own vertex.")
            }
            precondition((sample.normalCosine ?? 0) > 0.99999 && (sample.secondDistanceM ?? 0) > distance)
            worstPosition = max(worstPosition,distance)
            let expected = vector(10)
            for k in 0..<3 {
                let error = abs(force[k]-expected[k])
                precondition(error <= 0.0002+0.00001*abs(expected[k]))
                worstForce = max(worstForce,error)
            }
            let exact = frame.resolve(position:point,normal:normal,depthM:depth)
            precondition(exact.force == force && exact.distanceM == 0 && exact.vertex == vertex)
            if (exact.secondDistanceM ?? .infinity) <= Double(Float(0.001)) {
                let tie = frame.resolve(position:point,normal:normal,depthM:depth,toleranceM:0.001)
                precondition(tie.status == .ambiguous && tie.force == nil && tie.secondVertex != nil)
                ambiguous += 1
            }
            if neighbour >= 0 {
                let other = frame.resolve(position:vector(14),normal:normal,depthM:depth,toleranceM:0.00001)
                precondition(other.vertex == neighbour && other.status == .untrained && other.force == nil)
                untrained += 1
            }
            let far = frame.resolve(position:point+normal,normal:normal,depthM:depth,toleranceM:0.001)
            precondition(far.status == .tooFar && far.force == nil)
            let deep = frame.resolve(position:point,normal:normal,depthM:(Float(maxMM)/1000).nextUp)
            precondition(deep.status == .depthLimit && deep.force == nil)
            let tangent = abs(normal.x) > 0.8 ? SIMD3(-normal.y,normal.x,0) : SIMD3(0,-normal.z,normal.y)
            let unit = tangent/sqrt((tangent*tangent).sum())
            let tilted = normal*cos(Float(0.21))+unit*sin(Float(0.21))
            let wrong = frame.resolve(position:point,normal:tilted,depthM:depth)
            precondition(wrong.status == .oblique && wrong.force == nil && (wrong.normalCosine ?? 1) < 0.98)
            let aligned = normal*cos(Float(0.19))+unit*sin(Float(0.19))
            let good = frame.resolve(position:point,normal:aligned,depthM:depth)
            precondition(good.status == .accepted && good.force == force)
            if i == 0 {
                precondition(frame.position(vertex:Int.max) == nil && frame.position(vertex:-1) == nil)
                frame.withPositions { buffer in
                    precondition(buffer.count == 3*frame.vertexCount && buffer[3*vertex] == point.x)
                }
                precondition(frame.resolve(position:point,normal:.zero,depthM:depth).status == .invalidNormal)
                precondition(frame.resolve(position:point,normal:normal,depthM:.nan).status == .invalid)
            }
        }
        precondition(origin != nil && first?.position(vertex:0) == origin)
        player.reset()
        precondition(player.pose(angleRad:0)?.position(vertex:0) == origin)
        print("Swift resolved \(lines.count) poses. Rejected \(untrained) untrained and \(ambiguous) ambiguous at 1 mm.")
        print("Max position difference \(worstPosition) m. Max component difference \(worstForce) N.")
    }
}

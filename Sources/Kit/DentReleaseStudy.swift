import Foundation
import simd

enum DentReleaseStudy {
    private struct Summary: Encodable {
        let reference = "Nonlinear rest lattice with lumped mass and mass-proportional damping"
        let calibrationDepthMeters = 0.003
        let calibrationSeconds = 0.05
        let forceFeedback = false
        let handle, vertex: Int
        let moving: Bool
        let depthMeters, densityKgPerCubicMeter, dragPerSecond, frequencyHz, dampingRatio: Double
        let referenceHz, outputHz, frames: Int
        let referencePeakEnergyRatio, rmsErrorMeters, maxErrorMeters: Double
        let integrated, projected, analytic: ReleaseTiming
        let periodRelativeError, settlingTimeRatio: Double?
    }

    static func run(_ project: Project,to output: URL,options: [String]) throws -> String {
        var index: Int?, depthMM = 10.0, drag = 120.0
        var args = options.makeIterator()
        var seen = Set<String>()
        while let key = args.next() {
            guard seen.insert(key).inserted else { throw StudioError(Engine.help) }
            switch key {
            case "--moving","--refine": break
            case "--handle":
                guard let text = args.next(), let h = Int(text), h >= 0 else { throw StudioError(Engine.help) }
                index = h
            case "--depth-mm","--drag":
                guard let text = args.next(), let value = Double(text), value.isFinite else { throw StudioError(Engine.help) }
                if key == "--drag" { drag = value } else { depthMM = value }
            default: throw StudioError(Engine.help)
            }
        }
        guard (1...20).contains(depthMM), (10...2000).contains(drag) else {
            throw StudioError("Use 1–20 mm depth and 10–2,000 per second drag.")
        }
        let fm = FileManager.default
        guard !fm.fileExists(atPath:output.path) else { throw StudioError("Choose a new output directory.") }
        let (grid,trained) = try Engine.cache.read(project,train:true)
        guard let model = trained else { throw StudioError("Missing corrective model.") }
        let field = try Engine.cache.dents(grid,project)
        let body = field.body
        let id = index ?? field.handles.firstIndex { body.weights[$0.vertex] > 0.9 } ?? 0
        guard field.handles.indices.contains(id) else {
            throw StudioError("Choose a handle between 0 and \(field.handles.count-1).")
        }
        let handle = field.handles[id], depth = Float(depthMM/1000)
        let moving = seen.contains("--moving")
        let test = try ReleaseReference(grid:grid,project:project,handle:handle,depth:depth,
                                        drag:drag,refinement:seen.contains("--refine") ? 2 : 1)
        let calibration = try ReleaseReference(grid:grid,project:project,handle:handle,depth:0.003,
                                               drag:drag,ticks:ReleaseReference.rate/20)
        let mode = try calibration.fit()
        let held = try field.apply([DentContact(position:body.points[handle.vertex],normal:handle.normal,depth:depth)])
        guard held.active == 1 else { throw StudioError("Unsupported release handle.") }
        let stage = output.deletingLastPathComponent().appendingPathComponent(".release-\(UUID().uuidString)")
        try fm.createDirectory(at:stage,withIntermediateDirectories:false)
        defer { try? fm.removeItem(at:stage) }
        let rate = ReleaseReference.rate, playbackRate = mode.frequencyHz < 250 ? 600 : 2400
        guard mode.frequencyHz < 1000, (playbackRate/2+1)*body.points.count*12 <= 128*1024*1024 else {
            throw StudioError("Release playback exceeds this fixture's sampling or memory budget.")
        }
        var analytic = [Double](), projected = [Double](), peak = 0.0, squared = 0.0
        var trace = "sample,seconds,angleRad,handle,depthM,frequencyHz,dampingRatio,gain,velocityPerSecond,analyticM,integratedM\n"
        var frames = Data()
        let bend = Engine.radians(project)
        for (tick,reference) in test.indentation.enumerated() {
            let seconds = Double(tick)/Double(rate)
            let angle = moving ? bend*Float(0.5+0.5*cos(4*Double.pi*seconds)) : bend
            let q = try mode.sample(at:seconds)
            projected.append(Double(depth) * (try test.projection.sample(at:seconds).gain))
            let predicted = Double(depth)*q.gain
            analytic.append(predicted)
            let error = predicted-reference
            squared += error*error
            peak = max(peak,abs(error))
            trace += "\(tick),\(seconds),\(angle),\(id),\(depth),\(mode.frequencyHz),\(mode.dampingRatio),\(q.gain),\(q.velocity),\(predicted),\(reference)\n"
            if tick.isMultiple(of:rate/playbackRate) {
                try Task.checkCancellation()
                let displacement = try mode.displacement(held.displacement,at:seconds)
                let combined = zip(model.predict(angle:angle),displacement).map { $0+$1 }
                let posed = body.pose(angle:angle,dq:true,correction:combined)
                for v in posed { frames.floats([v.x,v.y,v.z]) }
            }
        }
        let reference = ReleaseTiming(test.indentation), simulated = ReleaseTiming(analytic)
        let periodError = reference.periodSeconds.flatMap { a in simulated.periodSeconds.map { abs($0-a)/a } }
        let settlingRatio = reference.settledSeconds.flatMap { a in simulated.settledSeconds.map { $0/a } }
        let report = Summary(handle:id,vertex:handle.vertex,moving:moving,
                             depthMeters:Double(depth),densityKgPerCubicMeter:Double(ReleaseReference.density),
                             dragPerSecond:drag,frequencyHz:mode.frequencyHz,dampingRatio:mode.dampingRatio,
                             referenceHz:rate*test.substeps,outputHz:playbackRate,frames:playbackRate/2+1,
                             referencePeakEnergyRatio:test.peakEnergyRatio,rmsErrorMeters:sqrt(squared/Double(analytic.count)),
                             maxErrorMeters:peak,integrated:reference,projected:ReleaseTiming(projected),analytic:simulated,
                             periodRelativeError:periodError,settlingTimeRatio:settlingRatio)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        let data = try encoder.encode(report)
        try data.write(to:stage.appendingPathComponent("report.json"))
        try Data(trace.utf8).write(to:stage.appendingPathComponent("trace.csv"))
        try frames.write(to:stage.appendingPathComponent("posed.f32"))
        try fm.moveItem(at:stage,to:output)
        return String(decoding:data,as:UTF8.self)
    }
}

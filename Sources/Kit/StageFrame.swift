import Foundation

/// Posed metres before the camera, display scale, lattice and collider guides.
/// The arrays share storage with the solve so exporting the displayed result
/// does not re-run the solver or depend on later document edits.
public struct ReferenceSurface: Sendable {
    let vertices: [SIMD3<Float>]
    let triangles: [SIMD3<Int>]
    public let angleDegrees: Double
    public let convergence: ContactConvergence?

    init(_ solution: Solution, body: Body, angle: Float, convergence: ContactConvergence? = nil) {
        self.init(solution.vertices,body:body,angle:angle,convergence:convergence)
    }

    init(_ vertices: [SIMD3<Float>], body: Body, angle: Float, convergence: ContactConvergence? = nil) {
        self.vertices = vertices
        triangles = body.triangles
        angleDegrees = Double(angle) * 180 / .pi
        self.convergence = convergence
    }

    public func writeOBJ(to url: URL) throws {
        var text = ""
        for (i,v) in vertices.enumerated() {
            if i.isMultiple(of:4096) { try Task.checkCancellation() }
            text += "v \(v.x) \(v.y) \(v.z)\n"
        }
        for (i,f) in triangles.enumerated() {
            if i.isMultiple(of:4096) { try Task.checkCancellation() }
            text += "f \(f.x+1) \(f.y+1) \(f.z+1)\n"
        }
        try Task.checkCancellation()
        try text.write(to:url,atomically:true,encoding:.utf8)
    }
}

public struct StageFrame: Sendable {
    public let panes: [Mesh]
    public let titles: [String]
    public var captions: [String] = []
    public var ratios: [[String:Double]] = []
    public var curves: [[Float]] = []
    public var labels: [String] = []
    public var duration: Double = 4
    public var count: Int = 240
    public var current: Int = 0
    public var clip: String = ""
    public var joints: [String] = []
    public var skinJointCount: Int?
    public var feet: [Int] = []
    public var cuts: [Int] = []
    public var paintNodes: [PaintNode] = []
    public var metrics: [(String,String)] = []
    public var reference: ReferenceSurface?
}

/// Background jobs check this gate at computation boundaries. UI controls never wait for the worker.
public final class TrainingGate: @unchecked Sendable {
    private let condition = NSCondition()
    private var paused = false
    private var cancelled = false
    private var log: [Measurement] = []
    public func append(_ measurement: Measurement) {
        condition.lock(); log.append(measurement); condition.unlock()
    }
    public var samples: [Measurement] {
        condition.lock(); defer { condition.unlock() }
        return log
    }
    public init() {}
    public func pause(_ paused: Bool) {
        condition.lock(); self.paused = paused; condition.broadcast(); condition.unlock()
    }
    public func cancel() {
        condition.lock(); cancelled = true; condition.broadcast(); condition.unlock()
    }
    public func check() throws {
        condition.lock()
        while paused && !cancelled { condition.wait() }
        let stop = cancelled
        condition.unlock()
        if stop { throw CancellationError() }
        try Task.checkCancellation()
    }
}

public struct Measurement: Identifiable, Sendable, Codable, Equatable {
    public var id: String { "\(name)-\(step)" }
    public let name: String
    public let step: Int
    public let value: Double
}
public typealias TrainingProgress = @Sendable (Double,String,Measurement?) throws -> Void

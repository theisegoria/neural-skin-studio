// Neural Skin Studio. Apache-2.0. Compile alongside your host with -I Runtime.
import CSkinAnchors
import Foundation

/// Immutable paired files, validated on open. No dependencies on StudioKit,
/// Accelerate or the trainer. Preserve nil as an explicit unsupported load.
public final class PointLoads {
    private let modelBytes: NSData
    private let anchorBytes: NSData
    private let table: nskin_anchor_table

    public init?(model: Data, anchors: Data) {
        // Imported C pointers must never escape a Data.withUnsafeBytes scope.
        // Own two stable, immutable allocations for the lifetime of the view.
        let modelStorage = NSData(data:model), anchorStorage = NSData(data:anchors)
        var view = nskin_anchor_table()
        guard nskin_anchors_open(&view,modelStorage.bytes,modelStorage.length,
                                 anchorStorage.bytes,anchorStorage.length) != 0 else { return nil }
        modelBytes = modelStorage
        anchorBytes = anchorStorage
        table = view
    }

    public var count: Int { Int(table.count) }
    public var usesTemporalCorrection: Bool { table.model.gates != nil }

    /// One player per animated instance. Temporal models advance at 60 Hz.
    public func makePlayer() -> Player { Player(self) }

    public func limitMM(vertex: Int) -> Int? {
        guard let id = UInt32(exactly:vertex) else { return nil }
        return withExtendedLifetime(self) {
            var limit: UInt32 = 0
            let ok = withUnsafePointer(to:table) { nskin_anchors_find($0,id,nil,&limit) }
            guard ok != 0 else { return nil }
            return Int(limit)
        }
    }

    /// Positive depth in metres and bend angle in radians. Returns the
    /// isolated force in posed model axes (N), or nil outside calibration.
    public func force(vertex: Int, depthM: Float, angleRad: Float) -> SIMD3<Float>? {
        guard let id = UInt32(exactly:vertex) else { return nil }
        return withExtendedLifetime(self) {
            var result = SIMD3<Float>.zero
            let ok = withUnsafePointer(to:table) { view in
                withUnsafeMutableBytes(of:&result) { raw in
                    nskin_anchors_force(view,id,depthM,angleRad,raw.bindMemory(to:Float.self).baseAddress)
                }
            }
            return ok == 0 ? nil : result
        }
    }
}

extension PointLoads {
    public struct Player {
        private let owner: PointLoads
        private var state = nskin_state()

        fileprivate init(_ owner: PointLoads) { self.owner = owner }
        public mutating func reset() { state = nskin_state() }

        /// Build once for each undented pose. Failed poses leave history alone.
        public mutating func pose(angleRad: Float) -> Frame? {
            Frame(owner:owner,angle:angleRad,state:&state)
        }
    }

    public struct Match {
        public enum Status: String, Sendable {
            case invalid, invalidNormal, tooFar, ambiguous, untrained, depthLimit, oblique, accepted
        }
        public let status: Status
        public let vertex, secondVertex, handle, limitMM: Int?
        public let distanceM, secondDistanceM: Double?
        public let normalCosine: Float?
        public let force: SIMD3<Float>?

        fileprivate init(_ info: nskin_anchor_match, _ result: SIMD3<Float>?) {
            switch info.status {
            case NSKIN_ANCHOR_BAD_NORMAL: status = .invalidNormal
            case NSKIN_ANCHOR_TOO_FAR: status = .tooFar
            case NSKIN_ANCHOR_AMBIGUOUS: status = .ambiguous
            case NSKIN_ANCHOR_UNTRAINED: status = .untrained
            case NSKIN_ANCHOR_DEPTH_LIMIT: status = .depthLimit
            case NSKIN_ANCHOR_OBLIQUE: status = .oblique
            case NSKIN_ANCHOR_MATCH: status = .accepted
            default: status = .invalid
            }
            vertex = info.vertex == .max ? nil : Int(info.vertex)
            secondVertex = info.second_vertex == .max ? nil : Int(info.second_vertex)
            handle = info.handle == .max ? nil : Int(info.handle)
            limitMM = info.max_depth_mm == 0 ? nil : Int(info.max_depth_mm)
            distanceM = info.distance_m.isFinite ? info.distance_m : nil
            secondDistanceM = info.second_distance_m.isFinite ? info.second_distance_m : nil
            normalCosine = info.normal_cosine.isFinite ? info.normal_cosine : nil
            force = status == .accepted ? result : nil
        }
    }

    /// An immutable learned pose. Owns its buffers independently of subsequent
    /// player updates, so rendering and all lookups see the same geometry.
    public final class Frame {
        private let owner: PointLoads
        private let positions: UnsafeMutableBufferPointer<Float>
        private let view: nskin_anchor_pose
        public var vertexCount: Int { positions.count/3 }
        public var angleRad: Float { view.angle_rad }

        fileprivate init?(owner: PointLoads, angle: Float, state: inout nskin_state) {
            let buffer = UnsafeMutableBufferPointer<Float>.allocate(capacity:3*Int(owner.table.model.count))
            var frame = nskin_anchor_pose()
            let ok = withUnsafePointer(to:owner.table) {
                nskin_anchors_pose(&frame,$0,angle,&state,buffer.baseAddress,buffer.count)
            }
            guard ok != 0 else { buffer.deallocate(); return nil }
            self.owner = owner
            positions = buffer
            view = frame
        }

        deinit { positions.deallocate() }

        public func position(vertex: Int) -> SIMD3<Float>? {
            guard (0..<vertexCount).contains(vertex) else { return nil }
            return withExtendedLifetime(self) {
                SIMD3(positions[3*vertex],positions[3*vertex+1],positions[3*vertex+2])
            }
        }

        /// Read the packed XYZ positions within the supplied closure.
        public func withPositions<T>(_ body: (UnsafeBufferPointer<Float>) throws -> T) rethrows -> T {
            try withExtendedLifetime(self) { try body(UnsafeBufferPointer(positions)) }
        }

        /// Match the undented surface point in posed model axes. Only allow
        /// a nonzero tolerance for numerical coordinate noise, up to 1 mm.
        public func resolve(position: SIMD3<Float>, normal: SIMD3<Float>, depthM: Float,
                            toleranceM: Float = 0) -> Match {
            withExtendedLifetime(self) {
                var input = nskin_contact(position:(position.x,position.y,position.z),
                                          normal:(normal.x,normal.y,normal.z),depth:depthM)
                var info = nskin_anchor_match()
                var result = SIMD3<Float>.zero
                let ok = withUnsafePointer(to:view) { pose in
                    withUnsafeMutableBytes(of:&result) { raw in
                        nskin_anchors_resolve(pose,&input,toleranceM,&info,raw.bindMemory(to:Float.self).baseAddress)
                    }
                }
                return Match(info,ok == 0 ? nil : result)
            }
        }
    }
}

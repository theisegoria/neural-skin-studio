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

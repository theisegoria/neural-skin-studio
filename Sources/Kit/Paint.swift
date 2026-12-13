import Foundation
import simd

/// Brush marks live in the unposed body, so edits survive reposing or changing grid resolution.
public struct MaterialMark: Codable, Sendable, Equatable {
    public let center: SIMD3<Float>
    public let radius: Float
    public let multiplier: Float

    public init(center: SIMD3<Float>, radius: Float, multiplier: Float) {
        self.center = center
        self.radius = radius
        self.multiplier = multiplier
    }

    var valid: Bool {
        simd_length(center) < 10_000 && (0.001...2).contains(radius) && (0.25...4).contains(multiplier)
    }

    func apply(_ prior: Float, at position: SIMD3<Float>) -> Float {
        let distance = simd_distance_squared(center,position)
        if distance >= radius * radius { return prior }
        let weight = min(1,2*(1-sqrt(distance)/radius))
        return prior + (multiplier-prior)*weight
    }
}

public struct PaintNode: Sendable {
    public let display: SIMD3<Float>
    public let rest: SIMD3<Float>
}

public extension Project {
    var materialMarks: [MaterialMark] {
        get { paint ?? [] }
        set { paint = newValue.isEmpty ? nil:newValue }
    }

    func stiffness(at position: SIMD3<Float>, weight: Float) -> Float {
        let region = weight < 0.1 ? "stationaryGain" : (weight > 0.9 ? "movingGain" : "hingeGain")
        var gain = Float(max(0.25,min(4,values[region] ?? 1)))
        for mark in materialMarks { gain = mark.apply(gain,at:position) }
        return gain
    }
}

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

    /// Frontmost rest-space centers in stroke order. Index the small stroke,
    /// not the lattice. Each 15-point pick disk overlaps at most four tiles.
    public static func strokeCenters(nodes: [PaintNode], samples: [CGPoint], size: CGSize,
                                     yaw: Double, pitch: Double, zoom: Double) -> [SIMD3<Float>] {
        guard !nodes.isEmpty, !samples.isEmpty, size.width > 0, size.height > 0 else { return [] }
        let radius = 15.0
        func tile(_ x: Double, _ y: Double) -> SIMD2<Double> {
            SIMD2(floor(x / (2 * radius)), floor(y / (2 * radius)))
        }
        var tiles = [SIMD2<Double>:[Int]]()
        var lowerX = Double.infinity, lowerY = Double.infinity
        var upperX = -Double.infinity, upperY = -Double.infinity
        for (i,p) in samples.enumerated() where p.x.isFinite && p.y.isFinite {
            lowerX = min(lowerX,p.x-radius); upperX = max(upperX,p.x+radius)
            lowerY = min(lowerY,p.y-radius); upperY = max(upperY,p.y+radius)
            for x in [p.x-radius,p.x+radius] {
                for y in [p.y-radius,p.y+radius] {
                    tiles[tile(x,y),default:[]].append(i)
                }
            }
        }
        // Match Scene.metal and project each visible node exactly once.
        let cy = cos(Float(yaw)), sy = sin(Float(yaw)), cp = cos(Float(pitch)), sp = sin(Float(pitch))
        let scale = min(0.78*size.height,0.61*size.width)*zoom*0.5
        var hits = [Int?](repeating:nil,count:samples.count)
        var depths = [Float](repeating:-.infinity,count:samples.count)
        for (index,node) in nodes.enumerated() {
            let p = node.display
            let x = cy*p.x+sy*p.z, back = cy*p.z-sy*p.x
            let y = cp*p.y-sp*back, z = sp*p.y+cp*back
            let factor = scale / max(0.1,1-0.105*Double(z))
            let u = size.width*0.5+Double(x)*factor, v = size.height*0.5-Double(y)*factor
            guard u >= lowerX, u <= upperX, v >= lowerY, v <= upperY,
                  let candidates = tiles[tile(u,v)] else { continue }
            for i in candidates where z > depths[i] {
                guard hypot(u-samples[i].x,v-samples[i].y) < radius else { continue }
                depths[i] = z
                hits[i] = index
            }
        }
        var seen = Set<SIMD3<Float>>()
        return hits.compactMap { hit in
            guard let hit, seen.insert(nodes[hit].rest).inserted else { return nil }
            return nodes[hit].rest
        }
    }
}

public extension Project {
    /// Brush controls affect the next mark, not the displayed lattice.
    var latticePreviewInput: Project {
        var input = self
        for key in ["painting","brushSize","brushGain"] { input.values[key] = nil }
        return input
    }

    /// A new mark recolors nodes without changing their positions. Reuse the
    /// displayed pick targets during that refresh, but never across a new pose,
    /// grid, visibility filter or character.
    func sharesPaintTargets(with other: Project) -> Bool {
        var a = latticePreviewInput, b = other.latticePreviewInput
        a.paint = nil; b.paint = nil
        return a == b
    }

    var materialMarks: [MaterialMark] {
        get { paint ?? [] }
        set { paint = newValue.isEmpty ? nil:newValue }
    }

    internal func regionGain(_ region: String) -> Float {
        Float(max(0.25,min(4,values[region] ?? 1)))
    }

    func stiffness(at position: SIMD3<Float>, weight: Float) -> Float {
        let region = weight < 0.1 ? "stationaryGain" : (weight > 0.9 ? "movingGain" : "hingeGain")
        var gain = regionGain(region)
        for mark in materialMarks { gain = mark.apply(gain,at:position) }
        return gain
    }
}

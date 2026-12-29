import Foundation
import simd

private struct GLTFFile: Decodable {
    struct Asset: Decodable { let version: String }
    struct Scene: Decodable { let nodes: [Int]? }
    struct Buffer: Decodable { let byteLength: Int; let uri: String? }
    struct View: Decodable { let buffer, byteLength: Int; let byteOffset, byteStride, target: Int? }
    struct Accessor: Decodable {
        struct Sparse: Decodable {
            struct Indices: Decodable { let bufferView, componentType: Int; let byteOffset: Int? }
            struct Values: Decodable { let bufferView: Int; let byteOffset: Int? }
            let count: Int
            let indices: Indices
            let values: Values
        }
        let type: String
        let componentType, count: Int
        let bufferView, byteOffset: Int?
        let normalized: Bool?
        let sparse: Sparse?
    }
    let asset: Asset
    let scene: Int?
    let scenes: [Scene]?
    let nodes: [GLTF.Node]
    let buffers: [Buffer]
    let bufferViews: [View]
    let accessors: [Accessor]
    let animations: [GLTF.Animation]?
    let meshes: [GLTF.Shape]?
    let skins: [GLTF.Skin]?
}

/// Reads self-contained glTF 2.0 files without filesystem or network access.
struct GLTF {
    static let maximumNodeCount = 4096
    struct Node: Decodable {
        let name: String?
        let children: [Int]?
        let translation, rotation, scale, matrix: [Float]?
        let skin, mesh: Int?
    }
    struct Animation: Decodable {
        struct Sampler: Decodable { let input, output: Int; let interpolation: String? }
        struct Channel: Decodable {
            struct Target: Decodable { let node: Int?; let path: String }
            let sampler: Int
            let target: Target
        }
        let samplers: [Sampler]
        let channels: [Channel]
    }
    struct Shape: Decodable {
        struct Primitive: Decodable {
            let attributes: [String: Int]
            let indices, mode: Int?
            var isTriangleSurface: Bool { (4...6).contains(mode ?? 4) }
        }
        let primitives: [Primitive]
    }
    struct Skin: Decodable { let joints: [Int]; let inverseBindMatrices: Int? }
    private let file: GLTFFile
    private let bytes: [Data]
    var nodes: [Node] { file.nodes }
    var animation: Animation? { file.animations?.first }
    var shapes: [Shape] { file.meshes ?? [] }
    var skins: [Skin] { file.skins ?? [] }
    let parents: [Int]
    let order: [Int]

    init(_ data: Data) throws {
        let invalid = StudioError("Invalid or unsupported glTF 2.0 scene.")
        var json = data
        var binary: Data?
        if data.starts(with: "glTF".utf8) {
            func word(_ offset: Int) -> Int {
                data.withUnsafeBytes { Int($0.loadUnaligned(fromByteOffset: offset, as: UInt32.self)) }
            }
            guard data.count >= 20, word(4) == 2, word(8) == data.count, word(16) == 0x4E4F534A else { throw invalid }
            let end = 20 + word(12)
            guard end <= data.count else { throw invalid }
            json = data.subdata(in: 20..<end)
            if end < data.count {
                guard end + 8 <= data.count, word(end + 4) == 0x004E4942, end + 8 + word(end) <= data.count else { throw invalid }
                binary = data.subdata(in: end+8..<end+8+word(end))
            }
        }
        let file = try JSONDecoder().decode(GLTFFile.self, from: json)
        guard file.asset.version == "2.0", (1...Self.maximumNodeCount).contains(file.nodes.count) else { throw invalid }
        self.file = file
        bytes = try file.buffers.enumerated().map { index, buffer in
            let result: Data
            if let uri = buffer.uri {
                guard uri.hasPrefix("data:"), let i = uri.range(of: ";base64,"),
                      let decoded = Data(base64Encoded: String(uri[i.upperBound...])) else {
                    throw StudioError("Use a .glb or a .gltf with embedded base64 buffers.")
                }
                result = decoded
            } else if index == 0, let binary { result = binary }
            else { throw invalid }
            guard buffer.byteLength > 0, buffer.byteLength <= result.count else { throw invalid }
            return result
        }
        var parents = [Int](repeating: -1, count: file.nodes.count)
        for (i, node) in file.nodes.enumerated() {
            for child in node.children ?? [] {
                guard parents.indices.contains(child), parents[child] == -1 else { throw invalid }
                parents[child] = i
            }
            for (v, n) in [(node.translation,3),(node.rotation,4),(node.scale,3),(node.matrix,16)] {
                if let v, v.count != n || !v.allSatisfy({ $0.isFinite && abs($0) <= 100_000 }) { throw invalid }
            }
        }
        var queue = parents.indices.filter { parents[$0] < 0 }
        var cursor = 0
        while cursor < queue.count {
            queue += file.nodes[queue[cursor]].children ?? []
            cursor += 1
        }
        guard queue.count == parents.count else { throw invalid }
        self.parents = parents
        order = queue
    }

    /// Files without an explicit default scene can serve as libraries of rigs.
    func defaultSceneNodes() throws -> Set<Int>? {
        guard let index = file.scene else { return nil }
        let invalid = StudioError("Invalid or unsupported glTF 2.0 scene.")
        guard let scenes = file.scenes, scenes.indices.contains(index),
              let roots = scenes[index].nodes, roots.count <= nodes.count else { throw invalid }
        var members = Set<Int>()
        for root in roots {
            guard nodes.indices.contains(root), parents[root] == -1,
                  members.insert(root).inserted else { throw invalid }
        }
        // The validated order visits each parent before its children, even if
        // the file stores a mesh before the group that makes it visible.
        for i in order where members.contains(parents[i]) { members.insert(i) }
        return members
    }

    /// Convert each surface to a triangle list before combining material parts.
    func triangleIndices(_ part: Shape.Primitive, vertexCount: Int, remainingTriangles: inout Int) throws -> [Int] {
        let invalid = StudioError("Invalid triangle array.")
        guard part.isTriangleSurface else { throw invalid }
        let mode = part.mode ?? 4
        // Charge every candidate face, even a repeated-index strip connector.
        let limit = mode == 4 ? remainingTriangles * 3 : remainingTriangles + 2
        let rows: [Int]
        if let id = part.indices {
            let values = try read(id,"SCALAR",allowed:[5121,5123,5125],maximumCount:limit)
            // Reject restart markers in strips and fans. The vertex cap already
            // excludes wider sentinels. Keep legacy triangle-list decoding intact.
            let byteStripOrFan = mode != 4 && file.accessors[id].componentType == 5121
            let upperBound = byteStripOrFan ? min(255,vertexCount) : vertexCount
            rows = try values.map { value in
                let row = Int(value)
                guard (0..<upperBound).contains(row) else { throw invalid }
                return row
            }
        } else {
            guard vertexCount <= limit else { throw StudioError("Too many triangles.") }
            rows = Array(0..<vertexCount)
        }
        guard rows.count >= 3 else { throw invalid }
        if mode == 4 {
            guard rows.count.isMultiple(of:3) else { throw invalid }
            remainingTriangles -= rows.count / 3
            return rows
        }
        remainingTriangles -= rows.count - 2
        var result = [Int]()
        result.reserveCapacity((rows.count - 2) * 3)
        for i in 2..<rows.count {
            if i.isMultiple(of:4096) { try Task.checkCancellation() }
            let a = mode == 6 ? rows[0] : rows[i-2], b = rows[i-1], c = rows[i]
            guard a != b, b != c, a != c else { continue }
            // Strip parity follows source positions, including skipped connectors.
            let flip = mode == 5 && !i.isMultiple(of:2)
            result.append(flip ? b : a)
            result.append(flip ? a : b)
            result.append(c)
        }
        guard !result.isEmpty else { throw invalid }
        return result
    }

    func read(_ index: Int, _ type: String, allowed: [Int] = [5126],
              expectedCount: Int? = nil, normalizedIntegers: Bool = false,
              sparseLimit: Int = 4_000_000, maximumCount: Int = 4_000_000) throws -> [Float] {
        let invalid = StudioError("Invalid glTF accessor \(index). Check data type, bounds and stride.")
        guard file.accessors.indices.contains(index) else { throw invalid }
        let a = file.accessors[index]
        guard a.type == type, allowed.contains(a.componentType),
              expectedCount == nil || expectedCount == a.count,
              (a.normalized == true) == (normalizedIntegers && a.componentType != 5126),
              let width = ["SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16][type],
              let size = [5121:1, 5123:2, 5125:4, 5126:4][a.componentType],
              a.count <= maximumCount, (1...4_000_000).contains(a.count), a.count * width <= 16_000_000,
              a.sparse == nil || a.count <= sparseLimit else { throw invalid }

        typealias Stream = (data: Data, start: Int, stride: Int)
        func stream(_ id: Int, _ offset: Int, count: Int, element: Int, packedAlignment: Int? = nil) throws -> Stream {
            guard file.bufferViews.indices.contains(id) else { throw invalid }
            let view = file.bufferViews[id]
            guard bytes.indices.contains(view.buffer) else { throw invalid }
            let length = file.buffers[view.buffer].byteLength
            let start = view.byteOffset ?? 0, stride = view.byteStride ?? element
            guard start >= 0, start <= length, view.byteLength >= 0, view.byteLength <= length - start,
                  offset >= 0, offset <= view.byteLength, (element...252).contains(stride),
                  (count - 1) * stride + element <= view.byteLength - offset else { throw invalid }
            if let alignment = packedAlignment {
                guard view.byteStride == nil, view.target == nil,
                      offset.isMultiple(of: alignment), (start + offset).isMultiple(of: alignment) else { throw invalid }
            }
            return (bytes[view.buffer], start + offset, stride)
        }
        func component(_ bytes: UnsafeRawBufferPointer, _ i: Int) throws -> Float {
            let value: Float
            switch a.componentType {
            case 5121: value = Float(bytes[i]) / (a.normalized == true ? 255 : 1)
            case 5123: value = Float(bytes.loadUnaligned(fromByteOffset: i, as: UInt16.self)) / (a.normalized == true ? 65535 : 1)
            case 5125: value = Float(bytes.loadUnaligned(fromByteOffset: i, as: UInt32.self))
            default: value = bytes.loadUnaligned(fromByteOffset: i, as: Float.self)
            }
            guard value.isFinite else { throw invalid }
            return value
        }
        // A sparse accessor can replace complete rows of a strided base or
        // start at zero. Validate both tightly packed streams before expansion.
        let overlay: (indices: Stream, values: Stream, count: Int)?
        if let sparse = a.sparse {
            let ids = sparse.indices, values = sparse.values
            guard (1...a.count).contains(sparse.count),
                  let indexSize = [5121:1,5123:2,5125:4][ids.componentType] else { throw invalid }
            let rows = try stream(ids.bufferView, ids.byteOffset ?? 0, count:sparse.count,
                                  element:indexSize, packedAlignment:indexSize)
            let replacements = try stream(values.bufferView, values.byteOffset ?? 0, count:sparse.count,
                                          element:width * size, packedAlignment:size)
            overlay = (rows, replacements, sparse.count)
        } else { overlay = nil }

        var result = [Float]()
        if let view = a.bufferView {
            let base = try stream(view, a.byteOffset ?? 0, count:a.count, element:width * size)
            if overlay != nil {
                guard (a.byteOffset ?? 0).isMultiple(of:size), base.start.isMultiple(of:size),
                      base.stride.isMultiple(of:size) else { throw invalid }
            }
            result.reserveCapacity(a.count * width)
            try base.data.withUnsafeBytes { bytes in
                for row in 0..<a.count {
                    let start = base.start + row * base.stride
                    for col in 0..<width { result.append(try component(bytes,start + col * size)) }
                }
            }
        } else {
            guard overlay != nil, a.byteOffset == nil else { throw invalid }
            result = [Float](repeating:0,count:a.count * width)
        }
        guard let overlay else { return result }
        try overlay.indices.data.withUnsafeBytes { (indices: UnsafeRawBufferPointer) in
            try overlay.values.data.withUnsafeBytes { values in
                var previous = -1
                for i in 0..<overlay.count {
                    if i.isMultiple(of:4096) { try Task.checkCancellation() }
                    let offset = overlay.indices.start + i * overlay.indices.stride
                    let row: Int
                    switch overlay.indices.stride {
                    case 1: row = Int(indices[offset])
                    case 2: row = Int(indices.loadUnaligned(fromByteOffset:offset,as:UInt16.self))
                    default: row = Int(indices.loadUnaligned(fromByteOffset:offset,as:UInt32.self))
                    }
                    guard row > previous, row < a.count else { throw invalid }
                    previous = row
                    let start = overlay.values.start + i * overlay.values.stride
                    for col in 0..<width { result[row * width + col] = try component(values,start + col * size) }
                }
            }
        }
        return result
    }
}

import Foundation
import simd

/// Immutable local surface frames. Build once off the main actor. Playback and
/// scrubbing index the cached meshes without rerunning either solver.
public struct DentReleasePreview: Sendable {
    public struct Frame: Sendable, Identifiable {
        public let id: Int
        public let milliseconds, integratedMM, fittedMM: Double
        public let integratedMesh, fittedMesh: Mesh
    }

    public let frames: [Frame]
    public let handleCount: Int
    public let mode: DentRelease
    public let integrated, fitted: ReleaseTiming
    public let maxErrorMM, rmsErrorMM: Double
    public struct HeldLoad: Sendable {
        public let predicted, reference, relativeError, minimumVolumeRatio, relativeResidual: Double
    }
    /// Static load just before release. No force acts during the visual tail.
    public let heldLoad: HeldLoad?

    public init(project p: Project,handle index: Int,depthMM: Int,drag: Int) throws {
        guard (1...20).contains(depthMM), (10...2000).contains(drag) else {
            throw StudioError("Invalid release preview settings.")
        }
        try Task.checkCancellation()
        let (grid,model) = try Engine.cache.read(p,train:true)
        try Task.checkCancellation()
        let field = try Engine.cache.dents(grid,p)
        guard let model, field.handles.indices.contains(index) else {
            throw StudioError("Choose an available dent handle.")
        }
        let handle = field.handles[index], depth = Float(depthMM)/1000
        let contact = DentContact(position:grid.body.points[handle.vertex],normal:handle.normal,depth:depth)
        let referenceLoad = try? HeldPointReference(grid,p,handle:handle,depth:depth)
        if let load = referenceLoad,load.newtons > 0,load.residual <= 0.001,load.minimumDeterminant > 0,
           let compliance = try? grid.pointCompliance(handle,p) {
            let force = Double(depth/compliance)
            heldLoad = HeldLoad(predicted:force,reference:load.newtons,
                                relativeError:abs(force-load.newtons)/load.newtons,
                                minimumVolumeRatio:Double(load.minimumDeterminant),relativeResidual:load.residual)
        } else {
            heldLoad = nil
        }
        try Task.checkCancellation()
        let held = try field.apply([contact])
        guard held.active == 1 else { throw StudioError("Unsupported release handle.") }
        let patch = ReleasePatch(grid:grid,handle:handle,held:held.displacement,
                                 model:model,angle:Engine.radians(p))
        let calibration = try ReleaseReference(grid:grid,project:p,handle:handle,depth:0.003,
                                               drag:Double(drag),ticks:ReleaseReference.rate/20)
        let fit = try calibration.fit()
        var meshes = [(Mesh,Mesh)]()
        var prediction = [Double]()
        let reference = try ReleaseReference(grid:grid,project:p,handle:handle,depth:depth,
                                              drag:Double(drag)) { tick,u in
            let elapsed = Double(tick)/Double(ReleaseReference.rate)
            let q = try fit.sample(at:elapsed)
            prediction.append(Double(depth)*q.gain)
            if tick <= 144 { meshes.append(patch.surface(u,gain:Float(q.gain))) }
        }
        frames = meshes.indices.map { tick in
            Frame(id:tick,milliseconds:1000*Double(tick)/Double(ReleaseReference.rate),
                  integratedMM:1000*reference.indentation[tick],fittedMM:1000*prediction[tick],
                  integratedMesh:meshes[tick].0,fittedMesh:meshes[tick].1)
        }
        handleCount = field.handles.count
        mode = fit
        integrated = ReleaseTiming(reference.indentation)
        fitted = ReleaseTiming(prediction)
        let errors = zip(prediction,reference.indentation).map { 1000*abs($0-$1) }
        maxErrorMM = errors.max() ?? 0
        rmsErrorMM = sqrt(errors.reduce(0.0) { $0+$1*$1 }/Double(errors.count))
    }
}

/// The same camera, spatial scale and vertex neighbourhood serve both meshes.
/// Face the original contact normal so rear-facing and end-cap handles are visible.
private struct ReleasePatch {
    private let triangles: [SIMD3<Int>]
    private let points: [Point]
    private let rotations: [Matrix]
    private let held: [Point]
    private let rows: [[(Int,Float)]]
    private let scale: Float
    private let center: Int

    init(grid: Lattice, handle: DentField.Handle, held: [Point], model: Correctives, angle: Float) {
        let body = grid.body
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        let base = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle))
        let v = handle.vertex
        let normal = bend.blended(body.weights[v]).act(handle.normal)
        let helper = abs(normal.y) < 0.9 ? Point(0,1,0) : Point(1,0,0)
        let right = simd_normalize(simd_cross(helper,normal))
        let basis = Matrix(columns:(right,simd_cross(normal,right),normal)).transpose
        let distances = body.points.map { simd_distance_squared($0,body.points[v]) }
        // Bound memory independently of imported mesh size. Radius is in rest metres.
        let ranked = body.triangles.enumerated().compactMap { i,t -> (Float,Int)? in
            let d = min(distances[t.x],distances[t.y],distances[t.z])
            return d < 0.09*0.09 ? (d,i) : nil
        }.sorted { $0 < $1 }.prefix(320)
        var indices = [v], mapping = [v:0]
        func local(_ i: Int) -> Int {
            if let known = mapping[i] { return known }
            let result = indices.count
            mapping[i] = result
            indices.append(i)
            return result
        }
        triangles = ranked.map { _,i in
            let t = body.triangles[i]
            return SIMD3(local(t.x),local(t.y),local(t.z))
        }
        center = 0
        scale = 0.95/max(0.025,sqrt(ranked.last?.0 ?? 0.0081)+0.015)
        points = indices.map { basis*(base[$0]-base[v]) }
        rotations = indices.map { basis * Matrix(bend.blended(body.weights[$0])) }
        self.held = indices.map { held[$0] }
        rows = indices.map { grid.bindings[$0] }
    }

    func surface(_ offsets: [Point],gain: Float) -> (Mesh,Mesh) {
        var simulated = [Point](), predicted = [Point]()
        for i in points.indices {
            let u = rows[i].reduce(Point.zero) { $0 + offsets[$1.0]*$1.1 }
            simulated.append((points[i]+rotations[i]*u)*scale)
            predicted.append((points[i]+rotations[i]*(held[i]*gain))*scale)
        }
        func mesh(_ vertices: [Point],_ tint: Point) -> Mesh {
            var m = Mesh()
            for t in triangles { m.triangle(vertices[t.x],vertices[t.y],vertices[t.z],tint) }
            m.sphere(vertices[center],radius:0.038,color:Point(1,0.86,0.16))
            return m
        }
        return (mesh(simulated,Point(0.16,0.58,0.95)),mesh(predicted,Point(0.97,0.33,0.21)))
    }
}

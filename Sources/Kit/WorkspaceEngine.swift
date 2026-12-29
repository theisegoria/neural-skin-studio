import Foundation
import simd
import Darwin

/// A Save panel confirms replacement of this particular file, not anything
/// else that may appear at the same path while the export is being built.
private struct ExportFile: Equatable {
    let device: dev_t
    let inode: ino_t
    let seconds: Int
    let nanoseconds: Int

    init?(at url: URL, project: URL?, history: HistoryTimeline?) throws {
        guard url.pathExtension.lowercased() != Studio.projectExtension else {
            throw StudioError(verbatim:"Choose a different output. Project files cannot be export destinations.")
        }
        var info = stat()
        guard lstat(url.path,&info) == 0 else {
            if errno == ENOENT { return nil }
            throw StudioError(verbatim:"Could not check this export destination.")
        }
        guard (info.st_mode & S_IFMT) == S_IFREG, info.st_nlink == 1 else {
            throw StudioError(verbatim:"Choose a new destination instead of a folder or linked file.")
        }
        device = info.st_dev
        inode = info.st_ino
        seconds = info.st_ctimespec.tv_sec
        nanoseconds = info.st_ctimespec.tv_nsec
        if let project {
            let inputs = try Engine.linkedInputs(for:project,including:history,protecting:url) + [project]
            for input in inputs {
                var item = stat()
                if stat(input.path,&item) == 0, item.st_dev == device, item.st_ino == inode {
                    throw StudioError(verbatim:"Choose a different output. This file belongs to the project or its history.")
                }
            }
        }
    }
}

extension Engine {
    /// Keep the work off the main actor, but check the live document again just
    /// before publishing. An intervening edit can link an existing output.
    @concurrent public static func writeEditorExport(to destination: URL,
        document: @MainActor @Sendable () -> (URL?, HistoryTimeline?),
        write: @Sendable (URL) throws -> Void) async throws {
        let (source, history) = await document()
        let prior = try ExportFile(at:destination,project:source,history:history)
        try Task.checkCancellation()
        let fm = FileManager.default
        let folder = destination.deletingLastPathComponent().appendingPathComponent(".skin-export-" + UUID().uuidString,isDirectory:true)
        try fm.createDirectory(at:folder,withIntermediateDirectories:false)
        defer { try? fm.removeItem(at:folder) }
        let staged = folder.appendingPathComponent(destination.lastPathComponent)
        try write(staged)
        try Task.checkCancellation()
        let (current, updated) = await document()
        guard current == source, try ExportFile(at:destination,project:current,history:updated) == prior else {
            throw StudioError(verbatim:"The project location or output changed during export. Choose the destination again.")
        }
        try Task.checkCancellation()
        if prior == nil {
            try fm.moveItem(at:staged,to:destination)
        } else {
            guard try staged.resourceValues(forKeys:[.isRegularFileKey]).isRegularFile == true else {
                throw StudioError(verbatim:"Choose a new folder for this export.")
            }
            _ = try fm.replaceItemAt(destination,withItemAt:staged)
        }
    }

    public static func train(_ p: Project, progress: @escaping TrainingProgress) throws -> [String:Double] {
        try train(p,cache:cache,results:.current,progress:progress)
    }

    static func train(_ p: Project, cache: SkinCache, results: TrainedResults?, progress: @escaping TrainingProgress) throws -> [String:Double] {
        let start = ContinuousClock.now
        let (grid,model) = try cache.read(p,train:true,progress:progress)
        guard let model else { throw StudioError("The learned model is not available.") }
        // Before the comparison below, which can still be cancelled.
        if let results {
            try results.store(model.payload(),key:p.trainingKey(),name:p.name,seconds:(ContinuousClock.now-start) / .seconds(1))
        }
        try progress(0.90,"Comparing held-out poses",nil)
        let report = try evaluate(p,lattice:grid,model:model)
        try progress(1,"Evaluation complete",nil)
        return report
    }

    public static func exportChoice(_ p: Project,name: String,to url: URL) throws {
        if name == "Model" { return try export(p,to:url) }
        if name == "Elastic" { return try exportElastic(p,to:url) }
        if name != "Cloth" {
            let suffix = url.pathExtension.lowercased()
            if name == "GLB" {
                guard suffix == "glb" else {
                    throw StudioError(verbatim:"Choose a .glb file for Animated GLB.")
                }
            } else if name != "Morph" || !["", "gltf", "glb"].contains(suffix) {
                throw StudioError(verbatim:"Choose a .gltf or .glb file for the morph animation.")
            }
        }
        let (grid,model) = try cache.read(p,train:true)
        guard let model else { throw StudioError("Training did not produce a model.") }
        if name == "Cloth" {
            let offsets = try cache.offsets(p,model)
            _ = try BodyCache.save(model:model,body:grid.body,project:p,offsets:offsets,to:url)
        } else {
            try exportMorph(p,grid.body,model,to:url)
        }
    }

    public static func stage(_ p: Project, page: Int, mode: Int, time: Double,
                             convergedReference: Bool = false, volumeGuard: Bool = false) throws -> StageFrame {
        let (grid,model) = try cache.read(p,train:page == 4)
        let body = grid.body
        let coral = Point(0.98,0.29,0.17), blue = Point(0.26,0.56,0.96), grey = Point(0.7,0.76,0.86)
        let cycle = FlexionCycle(p)
        let angle = page == 4 ? cycle.angle(at:time) : (page == 0 ? 0:cycle.high)
        let lift = simd_quatf(angle:Float(p["shoulder"])*Float.pi/180,axis:Point(0,0,1))
        let dq = body.pose(angle:angle,dq:true)
        let shift = dq.reduce(dq[0],simd_min), extent = dq.reduce(dq[0],simd_max)-shift
        let center = shift + extent*0.5
        let scale: Float = 1.68 / max(0.001,extent.max())
        func map(_ value: Point) -> Point { lift.act((value-center)*scale) }
        func surface(_ points: [Point], _ tint: Point, wire: Bool = false) -> Mesh {
            let display = points.map(map)
            var mesh = Mesh()
            for t in body.triangles {
                if wire {
                    mesh.line(display[t.x],display[t.y],tint,width:0.003)
                    mesh.line(display[t.y],display[t.z],tint,width:0.003)
                } else {
                    let w = 0.16 + 0.36*body.weights[t.y]
                    mesh.triangle(display[t.x],display[t.y],display[t.z],tint + (Point(1,0.84,0.71)-tint)*w)
                }
            }
            return mesh
        }
        var paintNodes = [PaintNode]()
        func nodes(_ positions: [Point], _ mesh: inout Mesh, overlay: Bool) {
            let axis = min(2,max(0,Int(p.values["sliceAxis"] ?? 2)))
            let minimum = positions.map { $0[axis] }.min() ?? 0
            let maximum = positions.map { $0[axis] }.max() ?? 1
            let slice = minimum + Float(p.values["slice"] ?? 0.65)*(maximum-minimum)
            for (i,x) in positions.enumerated() {
                let w = grid.weights[i], rigid = abs(2*w-1)>0.95
                if rigid && (p.values["showRigid"] ?? 1)<0.5 { continue }
                if !overlay && (x[axis] > slice || (mode == 1 && !rigid)) { continue }
                let color: Point
                switch mode {
                case 1: color = grey
                case 2: color = blue*(1-w)+coral*w
                case 3:
                    let v = min(1,max(0,(log2(grid.gains[i])+2)*0.25))
                    color = (1-v)*blue + v*coral
                default: color = rigid ? blue : coral
                }
                let side = grid.spacing * scale * (overlay ? 0.10:0.49)
                let display = map(x)
                if !overlay { paintNodes.append(PaintNode(display:display,rest:grid.nodes[i])) }
                mesh.box(display,size:Point(repeating:side),color:color)
            }
        }
        let joints = [body.joint]
        var meta = [("Vertices","\(body.points.count)"),("Tetrahedra","\(grid.count)"),("Joint",body.joint)]
        switch page {
        case 0:
            var mesh = surface(body.points,coral)
            let pivot = map(body.pivot)
            mesh.sphere(pivot+Point(0,0,0.22),radius:0.04,color:blue)
            for moving in [false,true] {
                let ids = body.points.indices.filter { (body.weights[$0]>=0.5) == moving }
                guard !ids.isEmpty else { continue }
                let mean = ids.reduce(Point.zero) { $0+body.points[$1] }/Float(ids.count)
                mesh.line(pivot+Point(0,0,0.22),map(mean)+Point(0,0,0.22),blue,width:0.03)
            }
            return StageFrame(panes:[mesh],titles:["Character"],joints:joints,skinJointCount:body.jointCount,metrics:meta)
        case 1:
            var mesh = Mesh()
            nodes(grid.nodes.indices.map { Bend(angle:angle,axis:body.axis,pivot:body.pivot).apply(grid.nodes[$0],weight:grid.weights[$0],dq:true) },&mesh,overlay:false)
            return StageFrame(panes:[mesh],titles:["Active lattice"],joints:joints,paintNodes:paintNodes,metrics:meta)
        case 4:
            guard let model else { throw StudioError("Train a model first.") }
            let signals = try cache.volumeSignals(p,body,body.volume(body.points))
            let animated = (p.values["temporal"] ?? 1) > 0 && (p.values["static"] ?? 1) > 0.5
            let extra = animated ? FlexionCycle.offset(try cache.offsets(p,model),at:time) : nil
            let factor = Float(p.values["exaggerate"] ?? 1)
            let delta = (p.values["static"] ?? 1) > 0.5 ? model.predict(angle:angle,offset:extra).map { $0*factor } : nil
            let posed: [Point]
            var markers = Mesh()
            if p["dents"] > 0.5 {
                let field = try cache.dents(grid,p)
                let poses = p.elasticPoses(model)
                let (points,result) = try field.pose(angle,delta ?? Array(repeating:.zero,count:body.points.count),
                                                     p.colliders,latticePoses:poses)
                posed = points
                if p["showHandles"] > 0.5 {
                    for h in field.handles {
                        let contact = simd_length(result.displacement[h.vertex]) > 0.0002
                        markers.sphere(map(posed[h.vertex]),radius:contact ? 0.022:0.011,color:contact ? Point(1,1,0.1):blue)
                    }
                }
                meta.append(("Dent handles",String(field.handles.count)))
                meta.append(("Active dents",String(result.active)))
                meta.append(("Rejected dents",String(result.rejected)))
                if field.elasticPatch != nil {
                    let elastic = result.foldFallback ? "Rest fallback" : (poses == nil ? "Elastic" : "Posed elastic")
                    let path = result.patchPairs > 0 ? elastic : (result.active > 0 ? "Point" : "No contact")
                    meta.append(("Contact method",path))
                    if result.foldRisk {
                        meta.append(("Folded contact","Beyond 20 mm"))
                        if result.foldChecked {
                            meta.append(("Peak solver difference",String(format:"%.2f mm",1000*result.branchDifference)))
                        }
                    }
                    if let volume = signals.rest {
                        let unpressed = body.pose(angle:angle,dq:true,correction:delta)
                        let change = (body.volume(posed)-body.volume(unpressed))/volume
                        meta.append(("Dent volume / rest",String(format:"%+.3f%%",change*100)))
                    }
                }
            } else {
                posed = body.pose(angle:angle,dq:true,correction:delta)
            }
            var preview = surface(posed,coral)
            preview.vertices += markers.vertices
            return StageFrame(panes:[preview],titles:["Learned preview"],curves:signals.curves,
                              labels:signals.labels,duration:p["period"],count:FlexionCycle.frameCount(p),
                              joints:joints,metrics:meta,reference:ReferenceSurface(posed,body:body,angle:angle))
        default:
            let solution: Solution
            let convergence: ContactConvergence?
            if page == 2 && (convergedReference || volumeGuard) {
                // Never reuse the relaxation cache as a converged result or change a training target.
                let penalty = volumeGuard ? VolumePenalty() : nil
                let result = try solveConverged(grid,p,angle,options:.init(volumePenalty:penalty))
                solution = result.0
                convergence = result.1
            } else {
                solution = try reference(grid,p,angle,external:true)
                convergence = nil
            }
            let snapshot = ReferenceSurface(solution,body:body,angle:angle,convergence:convergence)
            let lbs = body.pose(angle:angle,dq:false)
            let ratios = [lbs,dq,solution.vertices].map { grid.regions(angle,$0) }
            var solved = surface(solution.vertices,coral)
            if (p.values["showLattice"] ?? 1)>0.5 { nodes(solution.positions,&solved,overlay:true) }
            if let result = solution.contact {
                meta.append(("Penetration",String(format:"%.3f mm",result.maximumPenetrationMeters*1000)))
                meta.append(("Contact pairs",String(result.activePairs)))
                for c in p.colliders {
                    if let force = result.reactionNewtons[c.name] {
                        meta.append(("Reaction · " + c.name,String(format:"%.3f N",simd_length(force))))
                    }
                    c.drawGuide { a,b in solved.line(map(a),map(b),blue,width:0.004) }
                }
            }
            if p["overlay"] > 0.5 {
                solved.vertices += surface(lbs,grey,wire:true).vertices
                solved.vertices += surface(dq,blue,wire:true).vertices
                return StageFrame(panes:[solved],titles:["Overlay"],
                                  captions:[convergence == nil ? "LBS · DQS · Reference" : "LBS · DQS · Convergence study"],
                                  ratios:ratios,joints:joints,metrics:meta,reference:snapshot)
            }
            return StageFrame(panes:[surface(lbs,grey),surface(dq,blue),solved],
                              titles:["Linear blend skinning","Dual quaternion","Reference solve"],
                              captions:["Weighted transforms","Volume-preserving blend",
                                        convergence == nil ? "Relaxed soft body" : "Convergence study"],
                              ratios:ratios,joints:joints,metrics:meta,reference:snapshot)
        }
    }
}

extension ExternalCollider {
    /// Lines in posed metres. Grid dashes mark the sampling domain. They do
    /// not suggest a box-shaped contact surface for an arbitrary signed field.
    func drawGuide(_ line: (Point,Point) -> Void) {
        func arc(_ centre: Point, _ a: Point, _ b: Point, steps: Int) {
            func point(_ i: Int) -> Point {
                let t = Float(i) * Float.pi / 18
                return centre + a*cos(t) + b*sin(t)
            }
            for i in 0..<steps { line(point(i),point(i+1)) }
        }
        switch kind {
        case .sphere:
            guard let radius else { return }
            for axis in 0..<3 {
                var a = Point.zero, b = Point.zero
                a[axis] = radius
                b[(axis+1)%3] = radius
                arc(center,a,b,steps:36)
            }
        case .capsule:
            guard let end, let radius else { return }
            let axis = simd_normalize(end-center)
            let seed = abs(axis.y) < 0.9 ? Point(0,1,0) : Point(1,0,0)
            let u = simd_normalize(simd_cross(axis,seed)) * radius
            let v = simd_cross(axis,u)
            arc(center,u,v,steps:36)
            arc(end,u,v,steps:36)
            for transverse in [u,v] {
                line(center+transverse,end+transverse)
                line(center-transverse,end-transverse)
                arc(center,transverse,-axis*radius,steps:18)
                arc(end,transverse,axis*radius,steps:18)
            }
        case .box, .grid:
            let half: Point
            if kind == .grid, let n = dimensions, let spacing {
                half = Point(Float(n[0]-1),Float(n[1]-1),Float(n[2]-1)) * (spacing * 0.5)
            } else if let halfSize { half = halfSize }
            else { return }
            for axis in 0..<3 {
                var edge = Point.zero
                edge[axis] = 2 * half[axis]
                for i in 0..<4 {
                    var start = center-half
                    for bit in 0..<2 where (i & (1 << bit)) != 0 {
                        let j = (axis+1+bit)%3
                        start[j] += 2 * half[j]
                    }
                    if kind == .grid {
                        for k in stride(from:0,to:15,by:2) {
                            line(start+edge*(Float(k)/15),start+edge*(Float(k+1)/15))
                        }
                    } else { line(start,start+edge) }
                }
            }
        }
    }
}

extension Project {
    public var hasGridCollider: Bool { colliders.contains { $0.kind == .grid } }
}

import Foundation
import simd

extension Engine {
    public static func train(_ p: Project, progress: @escaping TrainingProgress) throws -> [String:Double] {
        let (grid,model) = try cache.read(p,train:true,progress:progress)
        guard let model else { throw StudioError("The learned model is not available.") }
        try progress(0.90,"Comparing held-out poses",nil)
        let report = try evaluate(p,lattice:grid,model:model)
        try progress(1,"Evaluation complete",nil)
        return report
    }

    public static func exportChoice(_ p: Project,name: String,to url: URL) throws {
        if name == "Model" { return try export(p,to:url) }
        let (grid,model) = try cache.read(p,train:true)
        guard let model else { throw StudioError("Training did not produce a model.") }
        if name == "Cloth" {
            let offsets = try cache.offsets(p,model)
            _ = try BodyCache.save(model:model,body:grid.body,project:p,offsets:offsets,to:url)
        } else {
            try exportMorph(p,grid.body,model,to:url)
        }
    }

    public static func stage(_ p: Project, page: Int, mode: Int, time: Double) throws -> StageFrame {
        let (grid,model) = try cache.read(p,train:page == 4)
        let body = grid.body
        let coral = Point(0.98,0.29,0.17), blue = Point(0.26,0.56,0.96), grey = Point(0.7,0.76,0.86)
        let low = Float(min(135,max(0,p["minAngle"]))) * .pi/180
        let high = max(low,min(Float(p.values["maxAngle"] ?? 135)*Float.pi/180,radians(p)))
        let angle = page == 4 ? low + (high-low)*Float(0.5+0.5*cos(2*Double.pi*time)) : (page == 0 ? 0:high)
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
            return StageFrame(panes:[mesh],titles:["Character"],joints:joints,metrics:meta)
        case 1:
            var mesh = Mesh()
            nodes(grid.nodes.indices.map { Bend(angle:angle,axis:body.axis,pivot:body.pivot).apply(grid.nodes[$0],weight:grid.weights[$0],dq:true) },&mesh,overlay:false)
            return StageFrame(panes:[mesh],titles:["Active lattice"],joints:joints,paintNodes:paintNodes,metrics:meta)
        case 4:
            guard let model else { throw StudioError("Train a model first.") }
            let offsets = try cache.offsets(p,model)
            let i = min(max(0,Int(time*Double(offsets.count))),max(0,offsets.count-1))
            let extra = offsets.isEmpty || (p.values["temporal"] ?? 1) == 0 ? nil : offsets[i]
            let factor = Float(p.values["exaggerate"] ?? 1)
            let delta = (p.values["static"] ?? 1) > 0.5 ? model.predict(angle:angle,offset:extra).map { $0*factor } : nil
            let posed: [Point]
            var markers = Mesh()
            if p["dents"] > 0.5 {
                let field = try cache.dents(grid,p)
                let (points,result) = try field.pose(angle,delta ?? Array(repeating:.zero,count:body.points.count),p.colliders)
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
            } else {
                posed = body.pose(angle:angle,dq:true,correction:delta)
            }
            let curves = try cache.curves(p,body,body.volume(body.points))
            var preview = surface(posed,coral)
            preview.vertices += markers.vertices
            return StageFrame(panes:[preview],titles:["Learned preview"],curves:curves,
                              labels:["LBS volume","DQS volume"],duration:p["period"],count:Int(p["period"]*60),
                              joints:joints,metrics:meta)
        default:
            let solution = try reference(grid,p,angle,external:true)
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
                    if c.kind == .sphere, let radius = c.radius {
                        for axis in 0...2 {
                            var a = Point.zero, b = Point.zero
                            a[axis] = radius
                            b[(axis+1)%3] = radius
                            for i in 0..<36 {
                                func ring(_ k:Int) -> Point {
                                    let t = Float(k)*Float.pi/18
                                    return map(c.center+a*cos(t)+b*sin(t))
                                }
                                solved.line(ring(i),ring(i+1),blue,width:0.004)
                            }
                        }
                    }
                }
            }
            if p["overlay"] > 0.5 {
                solved.vertices += surface(lbs,grey,wire:true).vertices
                solved.vertices += surface(dq,blue,wire:true).vertices
                return StageFrame(panes:[solved],titles:["Overlay"],captions:["LBS · DQS · Reference"],ratios:ratios,joints:joints,metrics:meta)
            }
            return StageFrame(panes:[surface(lbs,grey),surface(dq,blue),solved],
                              titles:["Linear blend skinning","Dual quaternion","Reference solve"],
                              captions:["Weighted transforms","Volume-preserving blend","Relaxed soft body"],
                              ratios:ratios,joints:joints,metrics:meta)
        }
    }
}

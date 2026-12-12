import Foundation
import simd

private final class SkinCache: @unchecked Sendable {
    private let lock = NSLock()
    private var saved: (Project,Lattice,Correctives?)?
    private var timeline: (Project,[[Float]])?

    func curves(_ p: Project, _ body: Body, _ volume: Float) throws -> [[Float]] {
        try lock.withLock {
            if let (key,curves) = timeline, key == p { return curves }
            var curves = [[Float]]()
            for dq in [false,true] {
                var values = [Float]()
                for i in 0...16 {
                    try Task.checkCancellation()
                    let angle = Engine.radians(p) * (0.5 + 0.5*cos(Float(i) * Float.pi / 16))
                    values.append(body.volume(body.pose(angle:angle,dq:dq)) / max(1e-10,volume))
                }
                curves.append(values + values.dropLast().reversed())
            }
            timeline = (p,curves)
            return curves
        }
    }
    func read(_ p: Project, train: Bool) throws -> (Lattice,Correctives?) {
        try lock.withLock {
            var key = p
            key["bend"] = 0; key["period"] = 4
            let hit = saved?.0 == key
            let lattice = try hit ? saved!.1 : Lattice(Body.load(p),spacing:Float(p["cell"])*0.01)
            var model = hit ? saved!.2 : nil
            if train && model == nil { model = try Correctives(lattice:lattice,project:p) }
            saved = (key,lattice,model)
            return (lattice, train ? model : nil)
        }
    }
}

public enum Engine {
    public static let controls: [Control] = [
        Control("bend","Flexion · degrees",0...135,105,1),
        Control("stiffness","Young’s modulus · kPa",5...120,30,1),
        Control("poisson","Poisson ratio",0.1...0.49,0.45,0.01),
        Control("cell","Cell size · cm",1...15,2,0.5),
        Control("iterations","Solver iterations",1...80,12,1),
        Control("gravity","Gravity · m/s²",0...15,9.81,0.01),
        Control("period","Cycle · seconds",0.5...12,4,0.1),
        Control("joint","glTF joint index",0...255,1,1),
        Control("axis","glTF axis · X 0, Y 1, Z 2",0...2,2,1)
    ]
    public static let modes = ["Solve","LBS","DQS","Lattice","Learned","Compare"]
    public static let inputExtensions = ["glb","gltf"]
    public static let outputExtension = "nskinmodel"
    public static let help = """
    import mesh.glb|mesh.gltf --out scene.nskinproject
    lattice project
    solve project --out posed.obj
    train project --out model.nskinmodel
    evaluate project
    """
    private static let cache = SkinCache()
    static func solve(_ lattice: Lattice, _ p: Project, _ angle: Float) throws -> Solution {
        try lattice.solve(angle:angle,young:Float(p["stiffness"])*1000,poisson:Float(p["poisson"]),gravity:Float(p["gravity"]),iterations:Int(p["iterations"]))
    }
    static func radians(_ p: Project) -> Float { Float(p["bend"])*Float.pi/180 }

    public static func preview(_ project: Project, mode: Int, time: Double) throws -> Preview {
        let (lattice,model) = try cache.read(project,train:mode >= 4)
        let body = lattice.body
        let angle = radians(project) * Float(0.5 + 0.5*cos(time * 2 * Double.pi))
        let solution = [0,3,5].contains(mode) ? try solve(lattice,project,angle) : nil
        let posed: [Point]
        switch mode {
        case 1: posed = body.pose(angle:angle,dq:false)
        case 2: posed = body.pose(angle:angle,dq:true)
        case 4,5: posed = body.pose(angle:angle,dq:true,correction:model?.predict(angle:angle))
        default: posed = solution?.vertices ?? body.points
        }
        let low = posed.reduce(posed[0],simd_min)
        let high = posed.reduce(posed[0],simd_max)
        let scale = 1.62 / max(0.001,(high-low).max())
        let center = (high+low)*0.5
        var mesh = Mesh()
        let coral = Point(0.98,0.33,0.21), ivory = Point(1,0.77,0.56)
        let blue = Point(0.15,0.6,0.9)
        func draw(_ vertices: [Point], origin: Point, factor: Float, color: Point) {
            let points = vertices.map { ($0-center)*scale*factor + origin }
            for t in body.triangles {
                let w = (body.weights[t.x]+body.weights[t.y]+body.weights[t.z])/3
                mesh.triangle(points[t.x],points[t.y],points[t.z],color + (ivory-color)*w)
            }
        }
        if mode == 3, let solution {
            for (i,x) in solution.positions.enumerated() {
                let color = lattice.weights[i]*coral + (1-lattice.weights[i])*blue
                mesh.box((x-center)*scale,size:Point(repeating:lattice.spacing*scale*0.38),color:color)
            }
        } else if mode == 5, let solution {
            draw(solution.vertices,origin:Point(-0.64,0,0),factor:0.69,color:blue)
            draw(posed,origin:Point(0.64,0,0),factor:0.69,color:coral)
        } else {
            draw(posed,origin:.zero,factor:1,color:coral)
        }
        let volume = body.volume(body.points)
        let ratio = volume < 1e-10 ? "Open mesh" : String(format:"%.2f%%",100*body.volume(posed)/volume)
        let curves = try cache.curves(project,body,volume)
        var metrics = [("Joint",body.joint),("Flexion",String(format:"%.1f°",angle * 180 / .pi)),("Volume",ratio)]
        if let solution, mode == 5 {
            let mean = zip(posed,solution.vertices).reduce(Float.zero) { $0 + simd_distance($1.0,$1.1) } / Float(posed.count)
            metrics.append(("Reference | Learned",String(format:"%.4f mm",mean*1000)))
        } else if let solution {
            metrics.append(("Tetrahedra","\(lattice.count)"))
            metrics.append(("Energy",String(format:"%.1f J/m³",solution.energy)))
        }
        return Preview(mesh:mesh,metrics:metrics,curves:curves,labels:["LBS volume","DQS volume"],duration:project["period"])
    }

    public static func export(_ project: Project, to url: URL) throws {
        let (lattice,model) = try cache.read(project,train:true)
        guard let model else { throw StudioError("Training did not produce a model.") }
        try model.pack(body:lattice.body).write(to:url,options:.atomic)
    }

    public static func run(_ args: [String]) throws -> String {
        guard args.count >= 2 else { throw StudioError(help) }
        let source = URL(fileURLWithPath:args[1])
        func destination() throws -> URL {
            guard args.count == 4, args[2] == "--out" else { throw StudioError(help) }
            return URL(fileURLWithPath:args[3])
        }
        if args[0] == "import" {
            var p = Project(); p.input = try Data(contentsOf:source); p.inputName = source.lastPathComponent
            let body = try Body.load(p)
            try p.encoded().write(to:destination(),options:.atomic)
            return "Imported \(body.points.count) vertices."
        }
        let p = try Project.read(Data(contentsOf:source))
        let (lattice,model) = try cache.read(p,train:args[0] == "evaluate")
        let body = lattice.body
        switch args[0] {
        case "lattice": return "\(lattice.nodes.count) nodes, \(lattice.count) tetrahedra at \(lattice.spacing) m"
        case "train":
            let dest = try destination()
            try export(p,to:dest); return dest.lastPathComponent
        case "solve":
            let solution = try solve(lattice,p,radians(p))
            var text = solution.vertices.map { "v \($0.x) \($0.y) \($0.z)\n" }.joined()
            for f in body.triangles { text += "f \(f.x+1) \(f.y+1) \(f.z+1)\n" }
            try text.write(to:destination(),atomically:true,encoding:.utf8)
            return "Exported \(solution.vertices.count) vertices."
        case "evaluate":
            guard let model else { throw StudioError("No model.") }
            var distances = [[Float]](repeating:[],count:3)
            var latency: Double = 0
            for i in 0..<12 {
                let angle = (Float(i)+0.375) * .pi * 0.75 / 12
                let reference = try solve(lattice,p,angle)
                let start = Date()
                let predicted = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle))
                latency -= start.timeIntervalSinceNow * 1e6
                for (j,positions) in [body.pose(angle:angle,dq:false),body.pose(angle:angle,dq:true),predicted].enumerated() {
                    distances[j] += zip(positions,reference.vertices).map { simd_distance($0,$1) }
                }
            }
            var result: [String:Double] = ["modelBytes":Double(model.pack(body:body).count),"predictionMicroseconds":latency/12]
            for (i,name) in ["lbs","dqs","learned"].enumerated() {
                let sorted = distances[i].sorted()
                result[name+"MeanMeters"] = Double(sorted.reduce(0,+)) / Double(sorted.count)
                result[name+"P95Meters"] = Double(sorted[sorted.count*95/100])
            }
            return String(decoding:try JSONEncoder().encode(result),as:UTF8.self)
        default: throw StudioError(help)
        }
    }
}

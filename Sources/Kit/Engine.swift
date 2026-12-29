import Foundation
import simd

/// The same closed bend cycle drives the viewport, signals and baked animation.
struct FlexionCycle: Sendable, Equatable {
    let low, high: Float

    init(_ project: Project) {
        low = Float(min(135,max(0,project["minAngle"]))) * .pi / 180
        let limit = min(135,project.values["maxAngle"] ?? 135)
        high = max(low,Float(min(limit,project["bend"])) * .pi / 180)
    }

    func angle(at time: Double) -> Float {
        low + (high-low) * Float(0.5 + 0.5*cos(2 * Double.pi * time))
    }

    static func frameCount(_ project: Project) -> Int {
        max(2,Int((project["period"]*60).rounded()))
    }

    static func offset(_ offsets: [[Float]], at time: Double) -> [Float]? {
        guard !offsets.isEmpty else { return nil }
        // Scrubs and morph keys fall between 60 Hz samples. The closing key
        // blends back to frame zero, with exact cache samples kept intact.
        let phase = time.isFinite ? time - floor(time) : 0
        let position = phase * Double(offsets.count)
        let nearest = position.rounded()
        if abs(position - nearest) <= 2 * position.ulp {
            return offsets[Int(nearest) % offsets.count]
        }
        let lower = Int(position)
        let upper = (lower + 1) % offsets.count
        let fraction = Float(position - Double(lower))
        return zip(offsets[lower],offsets[upper]).map { $0 + ($1 - $0) * fraction }
    }
}

final class SkinCache: @unchecked Sendable {
    private let lock = NSLock()
    private var cachedDents: (Project,DentField)?
    func dents(_ grid: Lattice,_ p: Project) throws -> DentField {
        try lock.withLock {
            var key = p.withoutHistory
            key.contactCases = nil
            for name in ["showHandles","probe","probeX","probeY","probeZ","probeRadius","bend","shoulder","overlay","exaggerate","period","temporal","static"] {
                key.values[name] = nil
            }
            if let previous = cachedDents, previous.0 == key { return previous.1 }
            let field = try DentField(grid,p)
            cachedDents = (key,field)
            return field
        }
    }
    /// One per rig and settings, the last used at the end. Several windows share this cache, and a look at other
    /// settings must not cost anyone a trained model.
    private struct Slot {
        let key: Project
        let lattice: Lattice
        var model: Correctives?
    }
    private static let slotLimit = 4
    private var slots = [Slot]()
    /// Held during a fit, so there is one at a time. `lock` is only for the values here and never waits for a fit.
    private let fitting = NSLock()
    private let results: @Sendable () -> TrainedResults?

    init(results: @escaping @Sendable () -> TrainedResults? = { .current }) { self.results = results }

    private var temporal: (Project,FlexionCycle,Int,[[Float]])?
    func offsets(_ p: Project, _ model: Correctives) throws -> [[Float]] {
        guard let head = model.dynamics else { return [] }
        return try lock.withLock {
            let key = Self.modelKey(p)
            let cycle = FlexionCycle(p)
            let frames = FlexionCycle.frameCount(p)
            if let (previous,range,count,values) = temporal,
               frames == count, cycle == range, key == previous { return values }
            var state = Dynamics.State(), values = [[Float]]()
            for i in 0..<(2*frames) {
                try Task.checkCancellation()
                let a = cycle.angle(at:Double(i%frames)/Double(frames))
                let offset = head.offset(angle:a,state:&state)
                if i >= frames { values.append(offset) }
            }
            temporal = (key,cycle,frames,values)
            return values
        }
    }

    /// LBS and DQS only depend on the rig and the effective range. Moving a
    /// probe or adjusting the solver must not pose the whole mesh 34 times.
    private struct CurveKey: Equatable {
        let cycle: FlexionCycle
        let joint, axis: Double
        let input: Data?
        let allPrimitives, defaultSceneSkin: Bool
    }
    struct VolumeSignals: Equatable {
        let rest: Float?
        let curves: [[Float]]
        var labels: [String] { rest == nil ? ["Open mesh"] : ["LBS volume","DQS volume"] }
    }

    private var timeline: (CurveKey,VolumeSignals)?

    func volumeSignals(_ p: Project, _ body: Body, _ volume: @autoclosure () -> Float) throws -> VolumeSignals {
        try lock.withLock {
            let key = CurveKey(cycle:FlexionCycle(p),joint:p["joint"],axis:p["axis"],input:p.input,
                               allPrimitives:p.allSkinPrimitives == true,defaultSceneSkin:p.defaultSceneSkin == true)
            let rest: Float
            // A different joint can open a split seam. Changing the bend
            // axis or range only changes the poses, never the bind mesh.
            if let (previous, signals) = timeline, previous.joint == key.joint,
               previous.allPrimitives == key.allPrimitives, previous.defaultSceneSkin == key.defaultSceneSkin,
               previous.input == key.input {
                guard let cached = signals.rest, previous != key else { return signals }
                rest = cached
            } else {
                rest = volume()
                guard rest >= 1e-10, try body.hasClosedSurface() else {
                    let signals = VolumeSignals(rest:nil,curves:[])
                    timeline = (key,signals)
                    return signals
                }
            }
            var curves = [[Float]]()
            for dq in [false,true] {
                var values = [Float]()
                for i in 0...16 {
                    try Task.checkCancellation()
                    let angle = key.cycle.angle(at:Double(i)/32)
                    values.append(body.volume(body.pose(angle:angle,dq:dq)) / rest)
                }
                curves.append(values + values.dropLast().reversed())
            }
            let signals = VolumeSignals(rest:rest,curves:curves)
            timeline = (key,signals)
            return signals
        }
    }

    static func modelKey(_ p: Project) -> Project {
        var key = p.withoutHistory
        key.contactCases = nil
        for k in ["showHandles","probe","probeX","probeY","probeZ","probeRadius","dentRegion","dentDetail","dents","elasticDents","posedDents","guardFolds"] { key.values[k] = nil }
        key["bend"] = 0; key["period"] = 4
        for k in ["painting","brushSize","brushGain","showLattice","showRigid","overlay","slice","sliceAxis","shoulder","exaggerate","static","temporal","maxAngle","minAngle"] { key.values[k] = nil }
        return key
    }

    func read(_ p: Project, train: Bool, progress: TrainingProgress? = nil) throws -> (Lattice,Correctives?) {
        let key = Self.modelKey(p)
        let (lattice,known) = try slot(key,p)
        guard train else { return (lattice,nil) }
        // A run with progress was asked for, so it always fits again.
        if progress == nil, let model = known ?? results()?.correctives(for:p,on:lattice) {
            keep(model,key,lattice)
            return (lattice,model)
        }
        while !fitting.lock(before:Date(timeIntervalSinceNow:0.05)) { try Task.checkCancellation() }
        defer { fitting.unlock() }
        if progress == nil, let model = try slot(key,p).1 { return (lattice,model) }
        let model = try Correctives(lattice:lattice,project:p,progress:progress)
        keep(model,key,lattice)
        return (lattice,model)
    }

    private func slot(_ key: Project,_ p: Project) throws -> (Lattice,Correctives?) {
        try lock.withLock {
            if let i = slots.firstIndex(where:{ $0.key == key }) {
                slots.append(slots.remove(at:i))
            } else {
                add(Slot(key:key,lattice:try Lattice(Body.load(p),spacing:Float(p["cell"])*0.01,project:p),model:nil))
            }
            return (slots[slots.count-1].lattice,slots[slots.count-1].model)
        }
    }

    private func keep(_ model: Correctives,_ key: Project,_ lattice: Lattice) {
        lock.withLock {
            slots.removeAll { $0.key == key }
            add(Slot(key:key,lattice:lattice,model:model))
        }
    }

    /// Lattices are quick to build again, so they make room before a model does.
    private func add(_ slot: Slot) {
        if slots.count >= Self.slotLimit { slots.remove(at:slots.firstIndex { $0.model == nil } ?? 0) }
        slots.append(slot)
    }
}

public enum Engine {
    public static let maximumJointIndex = GLTF.maximumNodeCount - 1
    public static let controls: [Control] = [
        Control("bend","Flexion · degrees",0...135,105,1),
        Control("stiffness","Young’s modulus · kPa",5...120,30,1),
        Control("poisson","Poisson ratio",0.1...0.49,0.45,0.01),
        Control("cell","Cell size · cm",1...15,2,0.5),
        Control("iterations","Solver iterations",1...80,12,1),
        Control("gravity","Gravity · m/s²",0...15,9.81,0.01),
        Control("period","Cycle · seconds",0.5...12,4,0.1),
        Control("joint","glTF joint index",0...Double(maximumJointIndex),1,1),
        Control("axis","glTF axis · X 0, Y 1, Z 2",0...2,2,1)
    ]
    public static let modes = ["Solve","LBS","DQS","Lattice","Learned","Compare"]
    public static let inputExtensions = ["glb","gltf"]
    public static let outputExtension = "nskinmodel"
    public static let help = """
    import mesh.glb|mesh.gltf --out scene.nskinproject
    lattice project
    contacts project cases.json --out <new.nskinproject>
    solve project --out posed.obj [--converged | --guard-volume] [--self-contact with either study]
    contact-cache project --out folder [--poses 1...64] [--case cases.json]...
    train project --out model.nskinmodel [--guard-volume] [--energy] [--dynamics] [--dents | --reactions] [--force]
      Keeps a model that already exists, unless --force replaces it.
    export-elastic project --out new-directory [--guard-volume] [--posed-dents | --guard-folds] [--energy] [--dynamics] [--reactions]
    dent project --out posed.obj [--guard-volume] [--elastic-dents | --posed-dents | --guard-folds]
    check-dents project [--out vectors.f32 | --patch-out patches.bin | --capsule-out capsules.bin] [--elastic-dents | --posed-dents | --guard-folds] [--guard-volume] [--seed unsigned]
    dent-release project --out new-directory [--moving] [--handle N] [--depth-mm 10] [--drag 120] [--refine]
    check-reactions project [--handle N] [--depth-mm 10] [--paired] [--vectors parity.csv]
    check-reactions project (--off-handle [--handle N] | --vertex V) [--profile] [--depth-mm 10] [--vectors sites.csv]
    point-loads project [--vertex V | --handle H] [--out new-directory]
      Compare six withheld loads at each fixed site and at a separate untrained neighbour.
      --out writes the checked NSKN v4 model, fixed-site table, JSON report and host vectors.
    check-block --subdivisions 1|2|4|8|16 [--width-mm 160|320] [--trilinear S | --triquadratic S | --local-cubic S] [--extra-depths] (S = 1|2|4|8)
    check-rigs [--seed unsigned] [--iterations 1...80] [--converged | --guard-volume] [--elastic-dents | --posed-dents | --guard-folds | --audit-folds] [--only arm|thigh|calf|slab|capsule]
      --posed-dents includes --guard-volume and --elastic-dents
      --guard-folds includes --posed-dents and checks for over-budget contact across a folded joint
      --audit-folds compares triangle orientation and penetration offline in the study only
    evaluate project [--guard-volume] [--energy] [--dynamics]
    cloth project --out new-directory [--guard-volume]
    morph project --out clip.gltf|clip.glb [--guard-volume]
    """
    static let cache = SkinCache()
    static func solve(_ lattice: Lattice, _ p: Project, _ angle: Float, external: Bool = false) throws -> Solution {
        try lattice.solve(angle:angle,young:Float(p["stiffness"])*1000,poisson:Float(p["poisson"]),gravity:Float(p["gravity"]),iterations:Int(p["iterations"]),selfContact:p["selfContact"] > 0.5,gradientStrength:Float(p.values["gradient"] ?? 0.75),colliders:external ? p.colliders : [])
    }
    static func radians(_ p: Project) -> Float { FlexionCycle(p).high }

    public static func preview(_ project: Project, mode: Int, time: Double) throws -> Preview {
        let (lattice,model) = try cache.read(project,train:mode >= 4)
        let body = lattice.body
        let angle = FlexionCycle(project).angle(at:time)
        let solution: Solution?
        if mode == 5 && project.guardedTraining {
            solution = try trainingTarget(lattice,project,angle).solution
        } else { solution = [0,3,5].contains(mode) ? try reference(lattice,project,angle) : nil }
        let posed: [Point]
        switch mode {
        case 1: posed = body.pose(angle:angle,dq:false)
        case 2: posed = body.pose(angle:angle,dq:true)
        case 4,5:
            guard let model else { throw StudioError("Training did not produce a model.") }
            let offsets = try cache.offsets(project,model)
            let offset = FlexionCycle.offset(offsets,at:time)
            posed = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle,offset:offset))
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
        let signals = try cache.volumeSignals(project,body,body.volume(body.points))
        let ratio = signals.rest.map { String(format:"%.2f%%",100*body.volume(posed)/$0) } ?? "Open mesh"
        var metrics = [("Joint",body.joint),("Flexion",String(format:"%.1f°",angle * 180 / .pi)),("Volume",ratio)]
        if let solution, mode == 5 {
            let mean = zip(posed,solution.vertices).reduce(Float.zero) { $0 + simd_distance($1.0,$1.1) } / Float(posed.count)
            metrics.append(("Reference | Learned",String(format:"%.4f mm",mean*1000)))
        } else if let solution {
            metrics.append(("Tetrahedra","\(lattice.count)"))
            metrics.append(("Energy",String(format:"%.1f J/m³",solution.energy)))
        }
        if let report = model?.energyTraining {
            metrics.append(("Elastic loss",String(format:"%.3f → %.3f J",report.initial,report.final)))
        }
        return Preview(mesh:mesh,metrics:metrics,curves:signals.curves,labels:signals.labels,duration:project["period"])
    }

    public static func export(_ project: Project, to url: URL) throws {
        try export(project,to:url,reactions:false)
    }

    public static func export(_ project: Project, to url: URL, reactions: Bool) throws {
        let (lattice,model) = try cache.read(project,train:true)
        guard let model else { throw StudioError("Training did not produce a model.") }
        if reactions {
            let coupling = try DentCoupling(grid:lattice,project:project)
            try coupling.pack(model).write(to:url,options:.atomic)
            return
        }
        let bytes = try project["dents"] > 0.5 ? cache.dents(lattice,project).pack(model) : model.pack(body:lattice.body)
        try bytes.write(to:url,options:.atomic)
    }

    /// Protect assets used by any recoverable state. Read only the link
    /// metadata in the shared journal, without materializing every mesh.
    public static func linkedInputs(for source: URL, including unsaved: HistoryTimeline? = nil,
                                    protecting output: URL? = nil) throws -> [URL] {
        struct Links: Decodable { let references: [HistoryReference] }
        struct Change: Decodable { let before, after: Links }
        let saved = try HistoryTimeline(data:Data(contentsOf:source),tool:Studio.cli)
        var paths = Set<String>()
        let encoder = JSONEncoder(), decoder = JSONDecoder()
        for history in [saved,unsaved].compactMap({ $0 }) {
            guard history.warnings.isEmpty else {
                throw StudioError(verbatim:"Recover this project's history before replacing existing files.")
            }
            paths.formUnion(history.references.map(\.path))
            for step in history.steps {
                let change = try decoder.decode(Change.self,from:encoder.encode(step))
                paths.formUnion(change.before.references.map(\.path))
                paths.formUnion(change.after.references.map(\.path))
            }
        }
        var files = [URL]()
        let roots = Set([source.deletingLastPathComponent(), source.resolvingSymlinksInPath().deletingLastPathComponent()])
        // A bundle pin records its manifest. Replacing a nested mesh or
        // collider leaves the manifest intact but makes the bundle unusable.
        // Check ancestors instead of enumerating a potentially large tree.
        var ancestors = Set<String>()
        if let output {
            for var item in [output.standardizedFileURL, output.standardizedFileURL.resolvingSymlinksInPath()] {
                while item.path != "/" && !item.path.isEmpty {
                    ancestors.insert(item.path.lowercased())
                    item.deleteLastPathComponent()
                }
            }
        }
        for root in roots {
            for path in paths {
                try Task.checkCancellation()
                let asset = root.appendingPathComponent(path)
                var folder: ObjCBool = false
                guard FileManager.default.fileExists(atPath:asset.path,isDirectory:&folder) else { continue }
                files.append(asset)
                if folder.boolValue {
                    if ancestors.contains(asset.standardizedFileURL.resolvingSymlinksInPath().path.lowercased()) {
                        throw StudioError(verbatim:"Choose another output. This folder is linked to this project.")
                    }
                    let manifest = asset.appendingPathComponent("manifest.json")
                    if FileManager.default.fileExists(atPath:manifest.path) { files.append(manifest) }
                }
            }
        }
        return files
    }

    public static func run(_ args: [String]) throws -> String {
        if args.first == "check-block" { return try BlockIndentation.run(args) }
        if args.first == "check-rigs" { return try RigStudy.run(args) }
        guard args.count >= 2 else { throw StudioError(help) }
        let source = URL(fileURLWithPath:args[1])
        func destination() throws -> URL {
            guard args.count >= 4, args[2] == "--out" else { throw StudioError(help) }
            return URL(fileURLWithPath:args[3])
        }
        if args[0] == "import" {
            let imported = try importCharacter(Data(contentsOf:source),from:source,replacing:Project())
            try imported.project.encoded().write(to:destination(),options:.withoutOverwriting)
            return "Imported \(imported.vertices) vertices."
        }
        if args[0] == "contacts" {
            guard args.count == 5, args[3] == "--out" else { throw StudioError(help) }
            let output = URL(fileURLWithPath:args[4])
            guard output.pathExtension.lowercased() == Studio.projectExtension else { throw StudioError(help) }
            var history = try HistoryTimeline(data:Data(contentsOf:source),tool:Studio.cli)
            guard !history.enrolled || source.deletingLastPathComponent().resolvingSymlinksInPath() ==
                    output.deletingLastPathComponent().resolvingSymlinksInPath() else {
                throw StudioError(verbatim:"Save the copy beside the original so history links stay valid.")
            }
            let original = try Project.read(history.current)
            var project = original
            try project.importColliders(Data(contentsOf:URL(fileURLWithPath:args[2])))
            let count = project.importedColliderCount
            if project != original {
                try history.record(project.encoded(),op:"Import contacts",params:["colliders":String(count)])
            }
            try history.encoded().write(to:output,options:.withoutOverwriting)
            return "Embedded \(count) reference colliders."
        }
        var p = try Project.read(Data(contentsOf:source))
        if args[0] == "check-reactions" {
            return try DentForceStudy.run(p,options:Array(args.dropFirst(2)))
        }
        if args[0] == "point-loads" {
            return try PointLoadStudy.run(p,options:Array(args.dropFirst(2)))
        }
        if args[0] == "dent-release" {
            return try DentReleaseStudy.run(p,to:destination(),options:Array(args.dropFirst(4)))
        }
        if args[0] == "check-dents" {
            var seed: UInt32 = 761
            var options = Array(args.dropFirst(2))
            guard !(options.contains("--guard-folds") && options.contains("--posed-dents")) else { throw StudioError(help) }
            if let i = options.firstIndex(of:"--guard-folds") { options.remove(at:i); p.enableFoldCheck() }
            if let i = options.firstIndex(of:"--posed-dents") { options.remove(at:i); p.enablePosedDents() }
            if let i = options.firstIndex(of:"--elastic-dents") { options.remove(at:i); p["elasticDents"] = 1 }
            if let i = options.firstIndex(of:"--guard-volume") { options.remove(at:i); p["guardedTraining"] = 1 }
            if options.count >= 2, options[options.count-2] == "--seed" {
                guard let value = UInt32(options.removeLast()) else { throw StudioError(help) }
                options.removeLast()
                seed = value
            }
            guard options.isEmpty || (options.count == 2 && ["--out","--patch-out","--capsule-out"].contains(options[0]))
            else { throw StudioError(help) }
            let (lattice,model) = try cache.read(p,train:true)
            guard let model else { throw StudioError(help) }
            let url = options.last.map { URL(fileURLWithPath:$0) }
            return try checkDents(p,lattice,model,vectors:options.first == "--out" ? url:nil,
                                  patches:options.first == "--patch-out" ? url:nil,
                                  capsules:options.first == "--capsule-out" ? url:nil,seed:seed)
        }
        if args[0] == "contact-cache" {
            let (lattice,_) = try cache.read(p,train:false)
            return try ContactCache.run(p,lattice:lattice,source:source,options:Array(args.dropFirst(2)))
        }
        var reactions = false, replaces = false
        if args[0] == "solve", args.count > 4 {
            let flags = args.dropFirst(4)
            let allowed = ["--converged","--guard-volume","--self-contact"]
            guard Set(flags).count == flags.count, flags.allSatisfy(allowed.contains),
                  flags.contains("--converged") != flags.contains("--guard-volume") else { throw StudioError(help) }
            if flags.contains("--self-contact") { p["selfContact"] = 1 }
            let (lattice,_) = try cache.read(p,train:false)
            let penalty = flags.contains("--guard-volume") ? VolumePenalty() : nil
            let (solution,convergence) = try solveConverged(lattice,p,radians(p),options:.init(volumePenalty:penalty))
            try ReferenceSurface(solution,body:lattice.body,angle:radians(p),convergence:convergence)
                .writeOBJ(to:destination())
            struct Output: Encodable { let contact: ContactReport?; let convergence: ContactConvergence }
            let encoder = JSONEncoder()
            encoder.outputFormatting = [.sortedKeys,.prettyPrinted]
            return String(decoding:try encoder.encode(Output(contact:solution.contact,convergence:convergence)),as:UTF8.self)
        }
        if args.count > 4 || (args[0] == "evaluate" && args.count > 2) {
            guard ["train","evaluate","cloth","dent","morph","export-elastic"].contains(args[0]) else { throw StudioError(help) }
            let flags = args.dropFirst(4)
            guard !(flags.contains("--guard-folds") && flags.contains("--posed-dents")) else { throw StudioError(help) }
            for flag in args.dropFirst(args[0] == "evaluate" ? 2 : 4) {
                if ["dent","export-elastic"].contains(args[0]), flag == "--guard-folds" { p.enableFoldCheck(); continue }
                if ["dent","export-elastic"].contains(args[0]), flag == "--posed-dents" { p.enablePosedDents(); continue }
                if args[0] == "dent", flag == "--elastic-dents" { p["elasticDents"] = 1; continue }
                if ["dent","morph"].contains(args[0]), flag != "--guard-volume" { throw StudioError(help) }
                switch flag {
                case "--reactions" where ["train","export-elastic"].contains(args[0]) && !reactions: reactions = true
                case "--dents" where args[0] == "train": p["dents"] = 1
                case "--force" where args[0] == "train": replaces = true
                case "--energy": p["energy"] = 1
                case "--dynamics": p["dynamics"] = 1
                case "--self-contact": p["selfContact"] = 1
                case "--guard-volume": p["guardedTraining"] = 1
                default: throw StudioError(help)
                }
            }
        }
        if args[0] == "export-elastic" {
            try exportElastic(p,to:destination(),reactions:reactions)
            return "Wrote Skin.nskinmodel and Skin.nskinpatch."
        }
        if args[0] == "morph" {
            let target = try destination()
            try exportChoice(p,name:"Morph",to:target)
            return target.lastPathComponent
        }
        if args[0] == "train" {
            return try ModelOutput.write(to:destination(),source:source,force:replaces) { try export(p,to:$0,reactions:reactions) }
        }
        let (lattice,model) = try cache.read(p,train:["evaluate","cloth","dent"].contains(args[0]))
        let body = lattice.body
        switch args[0] {
        case "dent":
            guard let model, !p.colliders.isEmpty else { throw StudioError("Add a probe or import contact cases first.") }
            let field = try cache.dents(lattice,p)
            let angle = radians(p)
            let (vertices,result) = try field.pose(angle,model.predict(angle:angle),p.colliders,latticePoses:p.elasticPoses(model))
            try ReferenceSurface(vertices,body:body,angle:angle).writeOBJ(to:destination())
            var message = "Handles \(field.handles.count), active \(result.active), merged \(result.merged), rejected \(result.rejected), sphere patch pairs \(result.patchPairs)."
            if result.foldRisk {
                message += " A probe covers both sides of the hinge beyond the 20 mm budget."
                if result.foldChecked {
                    message += String(format:" Peak solver difference %.2f mm.",1000*result.branchDifference)
                    message += result.foldFallback ? " Used the rest solve." : " Kept the posed solve."
                }
            }
            return message
        case "lattice": return "\(lattice.nodes.count) nodes, \(lattice.count) tetrahedra at \(lattice.spacing) m"
        case "cloth":
            guard let model else { throw StudioError("No model.") }
            let offsets = try cache.offsets(p,model)
            let dest = try destination()
            let frames = try BodyCache.save(model:model,body:body,project:p,offsets:offsets,to:dest)
            return "Exported \(frames) corrected body frames."
        case "solve":
            let solution = try solve(lattice,p,radians(p),external:true)
            try ReferenceSurface(solution,body:body,angle:radians(p)).writeOBJ(to:destination())
            if let contact = solution.contact {
                let encoder = JSONEncoder()
                encoder.outputFormatting = [.sortedKeys,.prettyPrinted]
                return String(decoding:try encoder.encode(contact),as:UTF8.self)
            }
            return "Exported \(solution.vertices.count) vertices."
        case "evaluate":
            guard let model else { throw StudioError("No model.") }
            let result = try evaluate(p,lattice:lattice,model:model)
            return String(decoding:try JSONEncoder().encode(result),as:UTF8.self)
        default: throw StudioError(help)
        }
    }

    static func evaluate(_ p: Project, lattice: Lattice, model: Correctives) throws -> [String:Double] {
        let body = lattice.body
        var distances = [[Float]](repeating:[],count:3)
        var volumes = [String:Double]()
        var latency: Double = 0
        var minRatio = Double.infinity, maxResidual = 0.0
        var relaxationGaps = [Float]()
        for i in 0..<12 {
            let angle = (Float(i)+0.375) * .pi * 0.75 / 12
            let (reference,report) = try trainingTarget(lattice,p,angle)
            if let report {
                minRatio = min(minRatio,report.minimumVolumeRatio)
                maxResidual = max(maxResidual,report.relativeResidual)
                let relaxed = try solve(lattice,p,angle)
                relaxationGaps += zip(relaxed.vertices,reference.vertices).map { simd_distance($0,$1) }
            }
            let start = Date()
            let predicted = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle))
            latency -= start.timeIntervalSinceNow * 1e6
            let methods = [("lbs",body.pose(angle:angle,dq:false)),("dqs",body.pose(angle:angle,dq:true)),
                           ("learned",predicted),("reference",reference.vertices)]
            for (j,method) in methods.enumerated() {
                let (name,positions) = method
                if j < 3 { distances[j] += zip(positions,reference.vertices).map { simd_distance($0,$1) } }
                for (region,ratio) in lattice.regions(angle,positions) {
                    volumes[name+region,default:0] += ratio/12
                }
            }
        }
        var result: [String:Double] = ["modelBytes":Double(model.pack(body:body).count),"predictionMicroseconds":latency/12]
        result.merge(volumes,uniquingKeysWith:{_,value in value})
        if let quality = model.referenceQuality, !relaxationGaps.isEmpty {
            relaxationGaps.sort()
            result["trainingMinimumVolumeRatio"] = quality.minimumRatio
            result["trainingMaximumResidual"] = quality.maximumResidual
            result["heldOutMinimumVolumeRatio"] = minRatio
            result["heldOutMaximumResidual"] = maxResidual
            result["relaxationP95Meters"] = Double(relaxationGaps[relaxationGaps.count*95/100])
            result["relaxationMaximumMeters"] = Double(relaxationGaps[relaxationGaps.count-1])
        }
        if let report = model.energyTraining {
            result["energyBeforeJoules"] = Double(report.initial)
            result["energyAfterJoules"] = Double(report.final)
        }
        for (i,name) in ["lbs","dqs","learned"].enumerated() {
            let sorted = distances[i].sorted()
            result[name+"MeanMeters"] = Double(sorted.reduce(0,+)) / Double(sorted.count)
            result[name+"P95Meters"] = Double(sorted[sorted.count*95/100])
        }
        return result
    }
}

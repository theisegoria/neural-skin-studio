import SwiftUI
import Charts
import StudioKit
import GameController
import UniformTypeIdentifiers

struct Controls: View {
    let document: StudioDocument
    let page: Int
    let frame: StageFrame?
    let jointCount: Int?
    @Binding var mode: Int
    @Binding var time: Double
    @Binding var converged: Bool
    @Binding var volumeGuard: Bool
    let run: TrainingRun
    @Binding var controller: Bool
    @Binding var connected: Bool
    let choice: String
    @State private var importingCases = false
    @State private var showingRelease = false
    @State private var showingIndentation = false
    @State private var showingPointLoads = false
    @State private var importFailure: String?
    @Environment(\.undoManager) private var undo

    func set(_ key:String,_ value:Double) {
        var next = document.project
        next[key] = value
        document.change(next,undo:undo,name:"Change " + key)
    }

    func index(_ key:String, initial:Int = 0) -> Binding<Int> {
        Binding(get:{ Int(document.project.values[key] ?? Double(initial)) },set:{ set(key,Double($0)) })
    }
    @ViewBuilder func rows(_ keys:[String]) -> some View {
        ForEach(Engine.controls.filter { keys.contains($0.key) }) { control in
            ParameterRow(control:control,document:document)
        }
    }

    private var jointSelector: some View {
        let maximum = max(0, (jointCount ?? 1) - 1)
        let selection = Binding<Int>(
            get: { Int(document.project["joint"]) },
            set: { value in
                let selected = Double(min(maximum,max(0,value)))
                if selected != document.project["joint"] { set("joint",selected) }
            })
        return LabeledContent("glTF joint index") {
            TextField("glTF joint index",value:selection,format:.number.grouping(.never))
                .labelsHidden().multilineTextAlignment(.trailing).monospacedDigit().frame(width:58)
            Stepper("glTF joint index",value:selection,in:0...maximum)
                .labelsHidden()
        }
        .controlSize(.small)
        .disabled(jointCount == nil || (maximum == 0 && document.project["joint"] == 0))
    }

    var body: some View {
        VStack(spacing:0) {
            ScrollView {
                VStack(alignment:.leading,spacing:12) {
                    if page == Workspace.names.count-1 {
                        InspectorHeader("Output")
                        if let item = Workspace.exports.first(where:{$0.id == choice}) {
                            Text(LocalizedStringKey(item.title)).font(.headline)
                            Text(LocalizedStringKey(item.detail)).font(.callout).foregroundStyle(.secondary)
                        }
                        outputControls
                    } else {
                        settings
                    }
                }.frame(maxWidth:.infinity,alignment:.leading)
                    .padding(Theme.Spacing.inspector)
            }
            Divider()
            HStack {
                Button("Reset") {
                    var p = document.project
                    p.values = Project().values
                    // The sample's default joint 1 may not exist on the imported character.
                    if p.input != nil {
                        let active = document.project["joint"]
                        p["joint"] = jointCount.map { (0..<$0).contains(Int(active)) ? active : 0 } ?? active
                    }
                    p.materialMarks = []
                    p.clearColliders()
                    converged = false
                    volumeGuard = false
                    document.change(p,undo:undo,name:"Reset Controls")
                }
                Spacer()
                if document.project.input != nil {
                    Button("Use Sample") {
                        Task {
                            guard await TrainingGuard.shared.allowsNewInput(in:document) else { return }
                            document.change(Project(),undo:undo,name:"Use Sample")
                        }
                    }
                }
            }.controlSize(.small).padding(Theme.Spacing.inspector)
        }
    }
    @ViewBuilder var outputControls: some View {
        if choice != "Runtime" { trainingReference }
        InspectorToggle(document:document,key:"dynamics",label:"Dynamic response")
        InspectorToggle(document:document,key:"energy",label:"Minimize tissue energy")
        if choice == "Model" || choice == "Elastic" { dentControls }
        Text("Preview exaggeration is for inspection only. Export uses the trained magnitude.").font(.caption).foregroundStyle(.secondary)
    }
    @ViewBuilder private var trainingReference: some View {
        InspectorToggle(document:document,key:"guardedTraining",label:"Guard volume during training")
            .disabled(document.project["selfContact"] >= 0.5 && !document.project.guardedTraining)
        if document.project.guardedTraining {
            Text("Train on converged poses with a compression penalty. The fit stops on inverted cells or a missed residual limit.")
                .font(.caption).foregroundStyle(.secondary)
        } else if document.project["selfContact"] >= 0.5 {
            Text("Turn off Self-contact to train on converged poses.")
                .font(.caption).foregroundStyle(.secondary)
        }
    }
    private var selfContact: some View {
        InspectorToggle(document:document,key:"selfContact",label:"Self-contact")
            .disabled(document.project.guardedTraining && document.project["selfContact"] < 0.5)
            .help("Turn off Guard volume during training to enable self-contact.")
    }

    @ViewBuilder private var tissue: some View {
        InspectorHeader("Material")
        rows(["stiffness","poisson"])
        ParameterRow(control:Control("gradient","Stiffer toward bone",0...2,0.75,0.05),document:document)
    }
    @ViewBuilder private var lattice: some View {
        InspectorHeader("Lattice")
        rows(["cell"])
        InspectorToggle(document:document,key:"showRigid",label:"Show rigid nodes",initial:1)
        InspectorToggle(document:document,key:"showLattice",label:"Show lattice",initial:1)
    }
    @ViewBuilder private var posedDentControls: some View {
        if document.project.guardedTraining {
            InspectorToggle(document:document,key:"posedDents",label:"Use trained lattice poses")
                .help("Start dents from the bent tissue. This adds work per frame and stores 17 poses in the elastic table.")
            if document.project["posedDents"] > 0.5 {
                Text("The 20 mm displacement limit still applies. A probe crossing a folded joint can cause larger errors.")
                    .font(.caption).foregroundStyle(.secondary)
                InspectorToggle(document:document,key:"guardFolds",label:"Prefer rest solve on opposing folds")
                    .help("Compare both solvers on deep presses across the joint. Use the rest solve if the two responses oppose each other.")
                if document.project["guardFolds"] > 0.5 {
                    Text("This preference increased error in 12 of 16 affected groups. Compare both poses against Solve before exporting.")
                        .font(.caption).foregroundStyle(.secondary)
                }
            }
        } else {
            Text("Enable Guard volume during training to use the bent lattice for contacts.")
                .font(.caption).foregroundStyle(.secondary)
        }
    }

    @ViewBuilder private var dentControls: some View {
        InspectorHeader("Contact responses")
        let pair = page == Workspace.names.count-1 && choice == "Elastic"
        if !pair { InspectorToggle(document:document,key:"dents",label:"Precomputed dents") }
        if pair || document.project["dents"] > 0.5 {
            Picker("Dent region",selection:index("dentRegion")) {
                Text("Both sides").tag(0)
                Text("Stationary").tag(1)
                Text("Moving").tag(2)
            }
            InspectorToggle(document:document,key:"dentDetail",label:"Fine spacing · 2 cm")
            Text("The default is 3 cm. Handles exclude the nearest 5 cm around the joint.")
                .font(.caption).foregroundStyle(.secondary)
            if page == 4 {
                InspectorToggle(document:document,key:"elasticDents",label:"Refine dents with elasticity")
                    .help("Solve the local tissue response around sphere and capsule contacts. This adds work per frame.")
                if document.project["elasticDents"] > 0.5 { posedDentControls }
                InspectorToggle(document:document,key:"showHandles",label:"Show handles")
                if let frame {
                    ForEach(Array(frame.metrics.dropFirst(3)),id:\.0) { key,value in
                        LabeledContent(LocalizedStringKey(key),value:key == "Contact method" || key == "Folded contact" ? studioString(value) : value)
                    }.font(.caption.monospacedDigit())
                }
                Text(document.project["elasticDents"] > 0.5
                     ? "Pause and choose Export Pose to save the refined surface. Use up to eight spheres or capsules. Boxes and grids use point loads."
                     : "Use Solve to position a probe. Preview maps each collider to one dent.")
                    .font(.caption).foregroundStyle(.secondary)
            } else if pair {
                posedDentControls
                Text("Includes precomputed dents and painted stiffness. Keep Skin.nskinmodel and Skin.nskinpatch together for the elastic host.")
                    .font(.caption).foregroundStyle(.secondary)
            } else {
                Text("Model export includes a v3 response table. Contact cases stay in the project.")
                    .font(.caption).foregroundStyle(.secondary)
                if document.project["elasticDents"] > 0.5 {
                    Text("Choose Model with elastic contacts to include the table needed for elastic refinement.")
                        .font(.caption).foregroundStyle(.secondary)
                }
            }
        }
    }

    @ViewBuilder private var contactControls: some View {
        InspectorHeader("External contact")
        Button("Import Contacts…") { importingCases = true }
            .fileImporter(isPresented:$importingCases,allowedContentTypes:[.json]) { result in
                Task {
                    do {
                        let url = try result.get()
                        let previous = document.project
                        let next = try await Task.detached {
                            let access = url.startAccessingSecurityScopedResource()
                            defer { if access { url.stopAccessingSecurityScopedResource() } }
                            var next = previous
                            try next.importColliders(Data(contentsOf:url,options:.mappedIfSafe))
                            return next
                        }.value
                        guard previous == document.project else {
                            throw StudioError("Project changed during import. Please retry.")
                        }
                        document.change(next,undo:undo,name:studioString("Import Contacts…"))
                        importFailure = nil
                    } catch { importFailure = error.localizedDescription }
                }
            }
        if let importFailure { Text(studioString(importFailure)).font(.caption).foregroundStyle(.red) }
        InspectorToggle(document:document,key:"probe",label:"Sphere probe")
        if document.project["probe"] > 0.5 {
            ParameterRow(control:Control("probeX","Probe X · cm",-100...100,-11.5,0.1),document:document)
            ParameterRow(control:Control("probeY","Probe Y · cm",-100...100,8.4,0.1),document:document)
            ParameterRow(control:Control("probeZ","Probe Z · cm",-100...100,0,0.1),document:document)
            ParameterRow(control:Control("probeRadius","Probe radius · cm",0.1...25,4,0.1),document:document)
        }
        if document.project.importedColliderCount > 0 || document.project["probe"] > 0.5 {
            if document.project.hasGridCollider {
                Text("Dashed lines show grid bounds. Contact uses the signed field inside.")
                    .font(.caption).foregroundStyle(.secondary)
            }
            Text("Forces are uncalibrated estimates.").font(.caption).foregroundStyle(.secondary)
            Text("The reference uses these colliders. Enable precomputed dents in Preview to compare.")
                .font(.caption).foregroundStyle(.secondary)
            if let frame {
                ForEach(Array(frame.metrics.dropFirst(3)),id:\.0) { key,value in
                    if key.hasPrefix("Reaction · ") {
                        LabeledContent(studioString("Reaction") + " · " + String(key.dropFirst("Reaction · ".count)),value:value)
                    } else {
                        LabeledContent(LocalizedStringKey(key),value:value)
                    }
                }.font(.caption.monospacedDigit())
            }
            Button("Clear contacts") {
                var next = document.project
                next.clearColliders()
                document.change(next,undo:undo,name:studioString("Clear contacts"))
            }
        }
    }

    @ViewBuilder private var referenceControls: some View {
        InspectorHeader("Reference solve")
        Button("Sphere Indentation…",systemImage:"chart.xyaxis.line") { showingIndentation = true }
            .disabled(run.running)
            .help("Check contact force on a separate test block")
            .sheet(isPresented:$showingIndentation) { BlockStudySheet() }
        Button("Point Loads…",systemImage:"scope") { showingPointLoads = true }
            .disabled(run.running)
            .help("Calibrate isolated forces on this mesh and check nearby vertices")
            .sheet(isPresented:$showingPointLoads) { PointLoadSheet(project:document.project.withoutHistory) }
        Toggle("Convergence study",isOn:$converged)
        if converged {
            Toggle("Penalize compression",isOn:$volumeGuard)
                .help("Increase resistance below 20% of rest volume. Check for inverted cells after solving.")
            Text("Solves to a residual and penetration limit. Applies only to this window and leaves training unchanged.")
                .font(.caption).foregroundStyle(.secondary)
        }
        if let reference = frame?.reference {
            LabeledContent("Solved flexion",value:String(format:"%.1f°",reference.angleDegrees))
                .font(.caption.monospacedDigit())
            if let report = reference.convergence {
                if report.converged {
                    Label("Solver limits met",systemImage:"checkmark.circle")
                } else {
                    Label("Solver limits missed",systemImage:"exclamationmark.triangle")
                        .foregroundStyle(.orange)
                }
                if report.invertedTetrahedra > 0 {
                    Label("Inverted cells make this pose unreliable.",systemImage:"exclamationmark.triangle.fill")
                        .font(.callout).foregroundStyle(.orange)
                }
                Group {
                    LabeledContent("Inverted cells",value:String(report.invertedTetrahedra))
                    LabeledContent("Minimum volume ratio",value:String(format:"%.4f",report.minimumVolumeRatio))
                    LabeledContent("Relative residual",value:String(format:"%.2e",report.relativeResidual))
                    LabeledContent("Energy evaluations",value:String(report.evaluations))
                    LabeledContent("Multiplier updates",value:String(report.multiplierUpdates))
                    if let pairs = report.selfContactPairs, let overlap = report.maximumSelfPenetrationMeters {
                        LabeledContent("Self-contact pairs",value:String(pairs))
                        LabeledContent("Tissue overlap",value:String(format:"%.3f mm",overlap*1000))
                    }
                }.font(.caption.monospacedDigit())
            }
        }
    }

    @ViewBuilder var settings: some View {
        switch page {
        case 0:
            InspectorHeader("Import")
            Text(document.project.inputName ?? document.project.name).font(.headline)
            if document.project.input != nil {
                jointSelector
                Picker("Axis",selection:index("axis",initial:2)) {
                    Text("X").tag(0); Text("Y").tag(1); Text("Z").tag(2)
                }.pickerStyle(.segmented)
            }
            InspectorHeader("Validation")
            if let frame {
                ForEach(frame.metrics,id:\.0) { key,value in LabeledContent(LocalizedStringKey(key),value:studioString(value)) }
            }
            InspectorHeader("Joint limits")
            ParameterRow(control:Control("minAngle","Minimum · °",0...135,0,1),document:document)
            ParameterRow(control:Control("maxAngle","Maximum · °",0...135,135,1),document:document)
        case 1:
            lattice
            Picker("Slice axis",selection:index("sliceAxis",initial:2)) {
                Text("X").tag(0); Text("Y").tag(1); Text("Z").tag(2)
            }.pickerStyle(.segmented)
            tissue
            InspectorHeader("Region stiffness")
            ParameterRow(control:Control("stationaryGain","Stationary region",0.25...4,1,0.05),document:document)
            ParameterRow(control:Control("hingeGain","Hinge region",0.25...4,1,0.05),document:document)
            ParameterRow(control:Control("movingGain","Moving region",0.25...4,1,0.05),document:document)
            dentControls
            InspectorHeader("Material brush")
            Toggle("Paint material",isOn:Binding(get:{document.project["painting"] > 0.5 && mode == 3},set:{enabled in
                if enabled { mode = 3 }
                set("painting",enabled ? 1:0)
            })).toggleStyle(.switch)
            ParameterRow(control:Control("brushSize","Radius · cm",1...16,4,0.5),document:document)
            ParameterRow(control:Control("brushGain","Stiffness multiplier",0.25...4,1.75,0.05),document:document)
            Text("Drag across the sliced lattice. Blue is softer and coral is stiffer.").font(.caption).foregroundStyle(.secondary)
            HStack {
                Text("\(document.project.materialMarks.count) / 512").font(.caption.monospacedDigit())
                Spacer()
                Button("Clear paint") {
                    var next = document.project; next.materialMarks = []
                    document.change(next,undo:undo,name:studioString("Clear paint"))
                }.disabled(document.project.materialMarks.isEmpty)
            }
            InspectorHeader("Solve")
            rows(["gravity","iterations"])
            selfContact
        case 2:
            InspectorHeader("Pose")
            ParameterRow(control:Control("bend",String(format:studioString("%@ flex · °"),studioString(frame?.joints.first ?? "Elbow")),0...135,105,1),document:document)
            ParameterRow(control:Control("shoulder","Shoulder raise · °",-55...65,0,1),document:document)
            referenceControls
            contactControls
            tissue
            lattice
            InspectorHeader("Compare")
            Picker("Compare",selection:index("overlay")) {
                Text("Side by side").tag(0); Text("Overlay").tag(1)
            }.pickerStyle(.segmented).labelsHidden()
        case 3:
            InspectorHeader("Training")
            LabeledContent("Reference poses",value:"49")
            LabeledContent("Correctives",value:"48")
            LabeledContent("Hidden layers",value:"3 × 128")
            LabeledContent("Seed",value:"761")
            Group {
                trainingReference
                InspectorToggle(document:document,key:"energy",label:"Minimize tissue energy")
                InspectorToggle(document:document,key:"dynamics",label:"Dynamic response")
                selfContact
            }.disabled(run.running)
            Text("The solver samples flexion from 0° to 135°. The training curves show each pose in order.").foregroundStyle(.secondary).font(.caption)
        default:
            InspectorHeader("Preview")
            rows(["period","bend"])
            Button("Dent Release…",systemImage:"waveform.path.ecg") { showingRelease = true }
                .disabled(run.running)
                .help("Compare a released dent against the lattice simulation")
                .sheet(isPresented:$showingRelease) {
                    DentReleaseSheet(project:document.project.withoutHistory)
                }
            dentControls
            InspectorToggle(document:document,key:"static",label:"Static correctives",initial:1)
            InspectorToggle(document:document,key:"temporal",label:"Dynamic part",initial:1).disabled(document.project["dynamics"] < 0.5)
            ParameterRow(control:Control("exaggerate","Exaggerate",1...5,1,0.1),document:document)
            Text("Exaggeration is for inspection only.").font(.caption).foregroundStyle(.secondary)
        }
    }
}

struct RegionChart: View {
    struct Bar: Identifiable {
        let method: String, region: String
        let ratio: Double
        var id: String { method+region }
    }
    let frame: StageFrame?
    private var values: [Bar] {
        guard let frame else { return [] }
        var output = [Bar]()
        for (i,method) in ["Linear blend","Dual quaternion","Reference"].enumerated() where frame.ratios.indices.contains(i) {
            for label in ["Stationary","Hinge","Moving"] {
                guard let ratio = frame.ratios[i][label+"VolumeRatio"] else { continue }
                output.append(Bar(method:studioString(method),region:studioString(label == "Hinge" ? (frame.joints.first ?? label) : label),ratio:ratio))
            }
        }
        return output
    }
    var body: some View {
        VStack(alignment:.leading,spacing:6) {
            HStack {
                Text("Volume ratio against rest, per region").font(.callout.weight(.semibold))
                Spacer()
                Text("Rest = 1.0").font(.caption).foregroundStyle(.secondary)
            }
            let data = values
            if data.isEmpty { Text("Solve to see volume per region").font(.caption).foregroundStyle(.secondary) }
            else {
                Chart {
                    ForEach(data) { item in
                        BarMark(x:.value("Ratio",item.ratio),y:.value("Region",item.region))
                            .position(by:.value("Method",item.method))
                            .foregroundStyle(by:.value("Method",item.method))
                            .accessibilityLabel("\(item.region), \(item.method)")
                            .accessibilityValue(String(format:"%.3f of rest",item.ratio))
                    }
                    RuleMark(x:.value("Rest",1.0)).foregroundStyle(.primary.opacity(0.7)).lineStyle(StrokeStyle(lineWidth:1,dash:[3,3]))
                }
                .chartForegroundStyleScale([studioString("Linear blend"):Color.gray,studioString("Dual quaternion"):Color.blue,studioString("Reference"):Theme.accent])
                .chartXScale(domain:0...max(1.15,(data.map(\.ratio).max() ?? 1)*1.05))
                .frame(height:132)
            }
        }
    }
}
struct Signals: View {
    let data: [[Float]]
    let labels: [String]
    @Binding var time: Double
    private let colors: [Color] = [.studio, .teal, .indigo, .orange, .pink, .green]

    private func sample(_ index: Int) -> Float? {
        guard data.indices.contains(index), !data[index].isEmpty else { return nil }
        let values = data[index]
        let last = values.count - 1
        let position = min(1,max(0,time)) * Double(last)
        let i = Int(position)
        return values[i] + (values[min(i+1,last)] - values[i]) * Float(position-Double(i))
    }

    var body: some View {
        let series = Array(data.enumerated())
        // Both methods measure fractions of the same rest volume. A separate
        // scale per line makes unequal volumes appear equal at their peaks.
        let minY = data.reduce(Float(0.99)) { min($0,$1.min() ?? 1) }
        let maxY = data.reduce(Float(1.01)) { max($0,$1.max() ?? 1) }
        VStack(alignment: .leading, spacing: 8) {
            HStack(spacing: 16) {
                ForEach(labels, id: \.self) { name in
                    let i = labels.firstIndex(of: name) ?? 0
                    Label {
                        HStack(spacing:4) {
                            Text(LocalizedStringKey(name)).lineLimit(1)
                            if let value = sample(i) {
                                Text(value,format:.percent.precision(.fractionLength(2))).monospacedDigit()
                            }
                        }
                    } icon: {
                        Circle().fill(colors[i % colors.count]).frame(width: 7, height: 7)
                    }
                }
            }.font(.caption)
            GeometryReader { geometry in
                Canvas { context, size in
                    for i in 0...8 {
                        let x = CGFloat(i) * size.width / 8
                        context.fill(Path(CGRect(x: x, y: 0, width: 1, height: size.height)), with: .color(.secondary.opacity(0.16)))
                    }
                    let restY = 2 + Double((maxY - 1)/(maxY - minY)) * (size.height - 4)
                    context.fill(Path(CGRect(x:0,y:restY,width:size.width,height:1)),with:.color(.secondary.opacity(0.35)))
                    for (index, values) in series where values.count > 1 {
                        var line = Path()
                        for (i,v) in values.enumerated() {
                            let p = CGPoint(x: Double(i) * size.width / Double(values.count-1),
                                y: 2 + Double((maxY - v)/(maxY - minY)) * (size.height - 4))
                            if i == 0 { line.move(to: p) } else { line.addLine(to: p) }
                        }
                        context.stroke(line, with: .color(colors[index % colors.count]), lineWidth: 1.5)
                    }
                    context.fill(Path(CGRect(x: time * size.width, y: 0, width: 1.5, height: size.height)), with: .color(.primary))
                }.contentShape(Rectangle()).gesture(DragGesture(minimumDistance: 0).onChanged { event in
                    time = min(1, max(0, event.location.x / max(1, geometry.size.width)))
                })
            }
        }.accessibilityElement(children: .combine)
    }
}

struct PaintSurface: View {
    let document: StudioDocument
    let nodes: [PaintNode]
    let camera: Camera
    @Environment(\.undoManager) private var undo
    @State private var positions: [CGPoint] = []
    @State private var startCamera: Camera?
    @State private var startSize: CGSize?

    private func commit(_ size: CGSize) {
        guard startCamera == camera, startSize == size else { return }
        var next = document.project
        let room = 512-next.materialMarks.count
        guard room > 0 else { return }
        let centers = PaintNode.strokeCenters(nodes:nodes,samples:positions,size:size,
                                              yaw:camera.yaw,pitch:camera.pitch,zoom:camera.zoom)
        guard !centers.isEmpty else { return }
        let radius = Float(next.values["brushSize"] ?? 4)/100
        let gain = Float(next.values["brushGain"] ?? 1.75)
        next.materialMarks.append(contentsOf:centers.prefix(room).map {
            MaterialMark(center:$0,radius:radius,multiplier:gain)
        })
        document.change(next,undo:undo,name:studioString("Paint material"))
    }

    var body: some View {
        GeometryReader { geometry in
            ZStack {
                Color.clear.contentShape(Rectangle())
                Canvas { context,_ in
                    for p in positions {
                        let box = CGRect(x:p.x-7,y:p.y-7,width:14,height:14)
                        context.fill(Path(ellipseIn:box),with:.color(Theme.accent.opacity(0.5)))
                    }
                }.allowsHitTesting(false)
            }
            .contentShape(Rectangle())
            .gesture(DragGesture(minimumDistance:0).onChanged { entry in
                if positions.isEmpty { startCamera = camera; startSize = geometry.size }
                if positions.count < 128, positions.last.map({ hypot($0.x-entry.location.x,$0.y-entry.location.y)>5 }) ?? true {
                    positions.append(entry.location)
                }
            }.onEnded { _ in commit(geometry.size); positions = [] })
            .onChange(of:camera) { startCamera = nil }
            .onChange(of:geometry.size) { startSize = nil }
        }.accessibilityLabel("Material brush")
    }
}

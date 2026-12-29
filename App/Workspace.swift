import SwiftUI
import Charts
import StudioKit

struct OutputItem: Identifiable, Hashable {
    let id: String
    let title: String
    let destination: String
    let icon: String
    let detail: String
    init(_ key:String,_ title:String,_ path:String,_ icon:String,_ detail:String) {
        self.id = key; self.title = title; destination = path; self.icon = icon; self.detail = detail
    }
}

struct Sidebar: View {
    @Binding var page: Int
    var body: some View {
        List(selection:$page) {
            Section("Workspaces") {
                ForEach(Workspace.names,id: \.self) { name in
                    let i = Workspace.names.firstIndex(of:name) ?? 0
                    Label(LocalizedStringKey(name),systemImage:Workspace.icons[i]).tag(i)
                        .help("⌘\(i+1)").symbolRenderingMode(.hierarchical)
                }
            }
        }
        .listStyle(.sidebar)
        .navigationSplitViewColumnWidth(min:138,ideal:Theme.Size.sidebar,max:230)
    }
}

struct InspectorHeader: View {
    let title: LocalizedStringKey
    init(_ title: LocalizedStringKey) { self.title = title }
    var body: some View {
        HStack {
            Text(title).font(.caption.weight(.semibold)).foregroundStyle(.secondary).textCase(.uppercase)
            Rectangle().fill(Theme.separator).frame(height:1)
        }.padding(.top,3)
    }
}

struct ExportList: View {
    @Binding var selection: String
    var body: some View {
        List(selection:$selection) {
            Section("Choose an output") {
                ForEach(Workspace.exports) { item in
                    HStack(spacing:12) {
                        Image(systemName:item.icon).font(.title2).frame(width:24)
                        VStack(alignment:.leading,spacing:4) {
                            Text(LocalizedStringKey(item.title)).font(.headline)
                            Text(LocalizedStringKey(item.detail)).font(.callout).foregroundStyle(.secondary)
                            Text(item.destination).font(.caption.monospaced())
                        }
                        Spacer()
                        if selection == item.id { Image(systemName:"checkmark.circle.fill") }
                    }.padding(.vertical,7).tag(item.id)
                }
            }
        }.listStyle(.inset)
    }
}

@MainActor @Observable final class TrainingRun: RunningTraining {
    var status = "Ready"
    var fraction = 0.0
    var samples = [StudioKit.Measurement]()
    var report = [String:Double]()
    var paused = false
    var running = false
    var error: String?
    var iteration = 0
    var selected: UUID?
    private var gate = TrainingGate()
    private var operation: Task<Void,Never>?

    func train(_ document: StudioDocument, undo: UndoManager?) {
        guard !running else { return }
        let p = document.project
        var record: TrainingRecord
        do { record = try TrainingRecord(project:p) }
        catch { self.error = error.localizedDescription; return }
        gate = TrainingGate()
        let handle = gate
        fraction = 0; samples = []; report = [:]; error = nil; paused = false
        selected = nil
        iteration = record.number; running = true; status = "Preparing run"
        TrainingGuard.shared.began(self,in:document)
        let run = iteration
        let recordID = record.id
        // Save the intent to run before computing. Recovery restarts the deterministic
        // fit from this exact configuration, with the last recorded chart still visible.
        var initial = p
        initial.record(record)
        document.change(initial,undo:undo,name:studioString("Start Run"))
        let receive: @MainActor @Sendable (Double,String,StudioKit.Measurement?) -> Void = { [weak self] progress,title,sample in
            guard let self, self.iteration == run, self.running, self.gate === handle else { return }
            guard progress >= self.fraction else { return }
            self.fraction = progress
            self.status = title
            if sample != nil { self.samples = handle.samples }
            if var checkpoint = document.project.history.first(where:{ $0.id == recordID }),
               progress >= checkpoint.fraction + 0.25, progress < 1 {
                checkpoint.samples = self.samples
                checkpoint.fraction = progress
                var snapshot = document.project
                snapshot.record(checkpoint)
                document.change(snapshot,undo:undo,name:studioString("Training checkpoint"))
            }
        }
        let worker = Task.detached(priority:.userInitiated) {
            try Engine.train(p.withoutHistory) { fraction,title,sample in
                try handle.check()
                if let sample { handle.append(sample) }
                Task { @MainActor in receive(fraction,title,sample) }
            }
        }
        operation = Task {
            defer { running = false; paused = false }
            do {
                report = try await withTaskCancellationHandler { try await worker.value } onCancel: {
                    handle.cancel(); worker.cancel()
                }
                try Task.checkCancellation()
                status = "Evaluation complete"; record.state = .completed
                fraction = 1
            } catch is CancellationError { status = "Cancelled"; record.state = .cancelled }
            catch { status = "Run failed"; record.state = .failed; self.error = error.localizedDescription }
            guard document.project.history.contains(where: { $0.id == record.id }) else { return }
            samples = handle.samples
            record.samples = samples; record.report = report; record.fraction = fraction
            var saved = document.project
            saved.record(record)
            document.change(saved,undo:undo,name:studioString("Training results"))
            selected = record.id
        }
    }

    func toggle() { paused.toggle(); gate.pause(paused) }
    func cancel() { gate.cancel(); operation?.cancel() }
    var isTraining: Bool { running }
    func stopTraining() { cancel() }
}

struct TrainingBoard: View {
    @Bindable var run: TrainingRun
    let document: StudioDocument
    @Environment(\.undoManager) private var undo
    private var record: TrainingRecord? {
        guard !run.running else { return nil }
        let records = document.project.history
        return records.first { $0.id == run.selected } ?? records.first
    }
    private var measurements: [StudioKit.Measurement] { record?.samples ?? run.samples }
    private var scores: [String:Double] { record?.report ?? run.report }
    private var seriesNames: [String] {
        measurements.contains { $0.name == "Minimum volume ratio" }
            ? Workspace.series + ["Minimum volume ratio"] : Workspace.series
    }

    @discardableResult private func restore(_ record: TrainingRecord) -> Bool {
        do {
            let recovered = try document.project.restoring(record)
            document.change(recovered,undo:undo,name:studioString("Restore settings"))
            return true
        } catch { run.error = error.localizedDescription; return false }
    }

    private func saveMetrics(_ record: TrainingRecord) {
        let panel = NSSavePanel()
        panel.nameFieldStringValue = "metrics.jsonl"
        guard panel.runModal() == .OK,let url = panel.url else { return }
        do { try record.metricsJSONL().write(to:url,options:.atomic) }
        catch { run.error = error.localizedDescription }
    }

    @ViewBuilder private var historyBar: some View {
        if let record {
            Picker("Run history",selection:Binding(get:{record.id},set:{run.selected = $0})) {
                ForEach(document.project.history) { entry in
                    Text("#\(entry.number)  \(entry.started.formatted(date:.abbreviated,time:.shortened)) · \(studioString(entry.state.rawValue))").tag(entry.id)
                }
            }
            HStack {
                Button("Restore settings") { _ = restore(record) }
                if record.state != .completed {
                    Button("Restart run") { if restore(record) { run.train(document,undo:undo) } }
                }
                Spacer()
                Button("Export Metrics…") { saveMetrics(record) }.disabled(record.samples.isEmpty)
            }.controlSize(.small)
            Divider()
        }
    }

    var body: some View {
        ScrollView {
            VStack(alignment:.leading,spacing:14) {
                historyBar
                HStack {
                    Label("Run \(record?.number ?? max(1,run.iteration))",systemImage:"chart.line.uptrend.xyaxis").font(.headline)
                    Spacer()
                    Text(LocalizedStringKey(record?.state.rawValue ?? (run.paused ? "Paused":run.status))).foregroundStyle(.secondary)
                }
                ProgressView(value:record?.fraction ?? run.fraction).accessibilityLabel("Training progress")
                if !run.running {
                    KeptModelNote(project:document.project.withoutHistory,shown:record?.id,settings:{ [record] project in
                        record.flatMap { try? project.restoring($0) }
                    })
                }
                if let error = run.error { Label(studioString(error),systemImage:"exclamationmark.triangle").foregroundStyle(.secondary) }
                ForEach(seriesNames,id:\.self) { key in
                    let series = measurements.filter { $0.name == key }
                    VStack(alignment:.leading,spacing:4) {
                        HStack {
                            Text(LocalizedStringKey(key)).font(.subheadline.weight(.semibold))
                            Spacer()
                            if let last = series.last { Text(String(format:"%.6g",last.value)).font(.caption.monospacedDigit()) }
                        }
                        if series.isEmpty {
                            Text("Start a run to collect measurements.").font(.caption).foregroundStyle(.secondary)
                                .frame(maxWidth:.infinity,minHeight:46,alignment:.leading)
                        } else {
                            Chart(series) { point in
                                LineMark(x:.value("Sample",point.step),y:.value("Value",point.value))
                                    .foregroundStyle(Theme.accent)
                            }.frame(height:76).accessibilityLabel(Text(LocalizedStringKey(key)))
                        }
                    }
                }
                Divider()
                Text("Evaluation").font(.headline)
                if scores.isEmpty { Text("—").foregroundStyle(.secondary) }
                else {
                    Grid(alignment:.leading,horizontalSpacing:20,verticalSpacing:7) {
                        ForEach(scores.keys.sorted(),id:\.self) { key in
                            GridRow {
                                Text(LocalizedStringKey("metric."+key))
                                    .foregroundStyle(.secondary)
                                Text(String(format:"%.6g",scores[key] ?? 0)).monospacedDigit().textSelection(.enabled)
                            }
                        }
                    }.font(.callout)
                }
            }.padding(18)
        }
    }
}

struct InspectorToggle: View {
    let document: StudioDocument
    let key: String
    let label: String
    var initial: Double = 0
    @Environment(\.undoManager) private var undo
    var body: some View {
        Toggle(LocalizedStringKey(label),isOn:Binding(get:{(document.project.values[key] ?? initial) > 0.5},set:{ enabled in
            var next = document.project
            next[key] = enabled ? 1:0
            document.change(next,undo:undo,name:label)
        })).toggleStyle(.switch).controlSize(.small)
    }
}

struct ParameterRow: View {
    let control: Control
    let document: StudioDocument
    @Environment(\.undoManager) private var undo
    @State private var draft: Double?
    private var value: Double { draft ?? document.project.values[control.key] ?? control.initial }
    private func update(_ newValue: Double) {
        var next = document.project
        next[control.key] = max(control.range.lowerBound,min(control.range.upperBound,newValue))
        document.change(next, undo: undo, name: studioString(control.title))
    }
    var body: some View {
        if control.step == 1 && control.range == 0...1 {
            InspectorToggle(document:document,key:control.key,label:control.title,initial:control.initial)
        } else {
            VStack(spacing:4) {
                HStack {
                    Text(LocalizedStringKey(control.title)).font(.callout)
                    Spacer(minLength:4)
                    TextField(LocalizedStringKey(control.title),value:Binding(get:{value},set:update),format:.number.precision(.fractionLength(0...3)))
                        .multilineTextAlignment(.trailing).font(.caption.monospacedDigit())
                        .frame(width:58).controlSize(.small)
                }
                Slider(value:Binding(get:{value},set:{ newValue in
                    if draft == nil { update(newValue) } else { draft = newValue }
                }),in:control.range,step:control.step) {
                    Text(LocalizedStringKey(control.title))
                } onEditingChanged: { editing in
                    if editing { draft = value }
                    else if let current = draft { draft = nil; update(current) }
                }.labelsHidden().controlSize(.small)
            }
        }
    }
}

enum Workspace {
    static let names = ["Character","Lattice","Solve","Train","Preview","Export"]
    static let icons = ["figure.stand","square.grid.3x3","flask","chart.line.uptrend.xyaxis","play.fill","square.and.arrow.up"]
    static let series = ["Energy density","Volume ratio","Coefficient MSE"]
    static let exports = [
        OutputItem("Model","Skin model",".nskinmodel","person","Rest geometry, corrective basis and learned predictor."),
        OutputItem("Elastic","Model with elastic contacts","Elastic Skin","square.stack.3d.up","A new folder containing a skin model and its matching elastic patch table."),
        OutputItem("Morph","Animated glTF",".gltf","cube","A self-contained morph animation with sixteen sampled poses."),
        OutputItem("GLB","Animated GLB",".glb","cube.fill","A self-contained morph animation with sixteen sampled poses."),
        OutputItem("Cloth","Corrected body cache","Surface cache","tshirt","A full cycle of corrected positions at 60 Hz."),
        OutputItem("Runtime","C99 and Metal runtime","Runtime","chevron.left.forwardslash.chevron.right","CPU reader, Metal blend kernel and parity test.")
    ]
}

/// Keep interface translations separate from persistent project and file keys.
func studioString(_ key: String) -> String {
    Bundle.main.localizedString(forKey:key,value:key,table:nil)
}

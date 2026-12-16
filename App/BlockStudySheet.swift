import Charts
import StudioKit
import SwiftUI
import UniformTypeIdentifiers

struct BlockStudySettings: Equatable, Sendable {
    var widthMM = 160
    var element = BlockStudy.Element.localCubic
    var splits = 4
    var extra = false
    var contactSplits: Int { element == .tetrahedral ? 1 : splits }
    var depths: [Float] { extra ? BlockStudy.extraDepthsMM : BlockStudy.depthsMM }
}

/// Run one depth at a time off the main actor. Changing controls or closing
/// the sheet cancels the outstanding solve, including its fine surface audit.
struct BlockStudySheet: View {
    @State private var choice = BlockStudySettings()
    @State private var active: BlockStudySettings?
    @State private var rows = [BlockIndentation]()
    @State private var failure: String?

    var body: some View {
        BlockStudyPanel(choice:$choice,rows:active == choice ? rows : [],failure:active == choice ? failure : nil)
            .task(id:choice) { await calculate(choice) }
    }

    private func calculate(_ request: BlockStudySettings) async {
        guard !Task.isCancelled && choice == request else { return }
        active = request
        rows = []
        failure = nil
        do {
            try await Task.sleep(for:.milliseconds(125))
            let study = try await Task.detached(priority:.userInitiated) {
                try BlockStudy(widthMM:request.widthMM,element:request.element,contactSplits:request.contactSplits)
            }.value
            for depth in request.depths {
                try Task.checkCancellation()
                let solve = Task.detached(priority:.userInitiated) { try study.press(depthMM:depth) }
                let result = try await withTaskCancellationHandler {
                    try await solve.value
                } onCancel: { solve.cancel() }
                try Task.checkCancellation()
                guard choice == request else { return }
                rows.append(result)
            }
        } catch is CancellationError {
            return
        } catch {
            if !Task.isCancelled && choice == request { failure = error.localizedDescription }
        }
    }
}

struct BlockStudyPanel: View {
    @Binding var choice: BlockStudySettings
    let rows: [BlockIndentation]
    let failure: String?
    @Environment(\.dismiss) private var dismiss
    @State private var saveFailure: String?

    var body: some View {
        VStack(alignment:.leading,spacing:12) {
            HStack {
                Text("Sphere Indentation").font(.title2.weight(.semibold))
                Spacer()
                Button("Done") { dismiss() }.keyboardShortcut(.cancelAction)
            }
            Text("Press a rigid sphere into a test block. The results apply to this fixture only and leave your character unchanged.")
                .font(.callout).foregroundStyle(.secondary).fixedSize(horizontal:false,vertical:true)
            HStack(spacing:18) {
                Picker("Block width",selection:$choice.widthMM) {
                    ForEach([160,320],id:\.self) { width in Text(verbatim:"\(width) mm").tag(width) }
                }
                Picker("Element",selection:$choice.element) {
                    Text("Tetrahedral").tag(BlockStudy.Element.tetrahedral)
                    Text("Trilinear").tag(BlockStudy.Element.trilinear)
                    Text("Triquadratic").tag(BlockStudy.Element.triquadratic)
                    Text("Local cubic").tag(BlockStudy.Element.localCubic)
                }
                Picker("Surface splits",selection:Binding(get:{choice.contactSplits},set:{ choice.splits = $0 })) {
                    ForEach([1,2,4,8],id:\.self) { split in Text(verbatim:"\(split)×").tag(split) }
                }
                .disabled(choice.element == .tetrahedral)
                .help("Divide each gap between displacement nodes to sample contact more finely.")
                Toggle("Extra depths",isOn:$choice.extra)
                    .help("Test 0.25, 0.5, 1.5, 2.5, 3.5 and 3.9 mm in place of the three standard presses.")
            }
            Text("Sphere radius 40 mm · Cell width 10 mm · Young’s modulus 30 kPa · Poisson’s ratio 0.35")
                .font(.callout).foregroundStyle(.secondary)
            Divider()
            if let failure {
                ContentUnavailableView {
                    Label("Indentation unavailable",systemImage:"exclamationmark.triangle")
                } description: { Text(studioString(failure)) }
            } else if rows.isEmpty {
                ProgressView("Solving the first press…").frame(maxWidth:.infinity,maxHeight:.infinity)
            } else {
                BlockForceChart(rows:rows,extra:choice.extra)
                BlockForceTable(rows:rows)
            }
            Divider()
            if let saveFailure { Text(saveFailure).font(.callout).foregroundStyle(.red) }
            HStack {
                if failure == nil && rows.count != choice.depths.count {
                    ProgressView(value:Double(rows.count),total:Double(choice.depths.count))
                        .frame(width:126).accessibilityLabel("Completed presses")
                    Text(verbatim:"\(rows.count) / \(choice.depths.count)").monospacedDigit()
                } else if failure == nil {
                    if rows.allSatisfy(\.withinLimit) {
                        Label("All presses met the limits",systemImage:"checkmark.circle")
                    } else {
                        Label("One or more presses missed a limit",systemImage:"exclamationmark.triangle")
                            .foregroundStyle(.orange)
                    }
                }
                Spacer()
                Button("Save Report…",systemImage:"square.and.arrow.down") { save() }
                    .disabled(failure != nil || rows.count != choice.depths.count)
            }
        }
        .padding(20)
        .frame(width:766,height:568)
        .onChange(of:choice) { saveFailure = nil }
    }

    private func save() {
        let panel = NSSavePanel()
        panel.allowedContentTypes = [.json]
        let suffix = choice.extra ? "-extra" : ""
        panel.nameFieldStringValue = "Indentation-\(choice.widthMM)mm\(suffix).json"
        guard panel.runModal() == .OK, let url = panel.url else { return }
        do {
            try BlockStudy.report(rows).write(to:url,options:.atomic)
            saveFailure = nil
        } catch { saveFailure = error.localizedDescription }
    }
}

private struct BlockForceChart: View {
    let rows: [BlockIndentation]
    let extra: Bool

    var body: some View {
        let simulated = studioString("Simulated force")
        let reference = studioString("Hertz reference")
        VStack(alignment:.leading,spacing:6) {
            HStack(spacing:14) {
                Text("Force (N) by indentation (mm)").font(.headline)
                Spacer()
                Label { Text("Simulated force") } icon: { Image(systemName:"circle.fill").foregroundStyle(Theme.accent) }
                Label { Text("Hertz reference") } icon: { Image(systemName:"square.fill").foregroundStyle(.blue) }
                    .help("Theoretical force for a rigid sphere on an elastic half-space.")
            }
            Chart(rows,id:\.depthMM) { r in
                let depth = (r.depthMM*100).rounded()/100
                LineMark(x:.value("Indentation (mm)",depth),y:.value("Force (N)",r.hertzN),
                         series:.value("Force",reference))
                    .foregroundStyle(.blue).lineStyle(StrokeStyle(lineWidth:2,dash:[5,3])).symbol(.square)
                LineMark(x:.value("Indentation (mm)",depth),y:.value("Force (N)",r.penaltyN),
                         series:.value("Force",simulated))
                    .foregroundStyle(Theme.accent).lineStyle(StrokeStyle(lineWidth:2)).symbol(.circle)
            }
            .chartXScale(domain:extra ? -0.1...4.1 : 0.9...3.1)
            .chartXAxis { AxisMarks(values:extra ? [0,1,2,3,4] : [1,2,3]) }
            .chartYScale(domain:0...max(1.8,(rows.map(\.penaltyN).max() ?? 0)*1.1))
            .frame(maxHeight:.infinity)
        }
    }
}

private struct BlockForceTable: View {
    let rows: [BlockIndentation]

    var body: some View {
        Grid(alignment:.trailing,horizontalSpacing:22,verticalSpacing:5) {
            GridRow {
                Text("Depth")
                Text("Simulated force")
                Text("Hertz reference")
                Text("Force error")
                Text("Penetration").help("Largest sampled overlap, including the finer surface check for local cubic elements.")
                Text("Relative residual")
                Text("Result")
            }.foregroundStyle(.secondary)
            ForEach(rows,id:\.depthMM) { r in
                GridRow {
                    Text(verbatim:r.depthMM.formatted(.number.precision(.fractionLength(0...2)))+" mm")
                    Text(verbatim:String(format:"%.3f N",r.penaltyN))
                    Text(verbatim:String(format:"%.3f N",r.hertzN))
                    Text(verbatim:String(format:"%+.2f%%",100*(r.penaltyN/r.hertzN-1)))
                    Text(verbatim:String(format:"%.4f mm",r.maximumPenetrationMM))
                    Text(verbatim:String(format:"%.3e",r.relativeResidual))
                    if r.withinLimit {
                        Label("Pass",systemImage:"checkmark.circle")
                    } else {
                        Label("Miss",systemImage:"exclamationmark.triangle").foregroundStyle(.orange)
                    }
                }
            }
        }.font(.callout.monospacedDigit()).frame(maxWidth:.infinity)
        if let first = rows.first {
            HStack(spacing:18) {
                Text("Near the probe").fontWeight(.medium)
                detail("Node spacing",first.nodalSpacingMM ?? first.surfaceCellMM)
                detail("Contact spacing",first.contactSpacingMM ?? first.surfaceCellMM)
                if let audit = first.auditSpacingMM { detail("Audit spacing",audit) }
            }.font(.caption.monospacedDigit())
        }
        Text("Limits · Force error ≤ 15% · Penetration ≤ 1 mm · Relative residual < 0.001")
            .font(.callout).foregroundStyle(.secondary)
    }

    private func detail(_ label: LocalizedStringKey, _ value: Double) -> some View {
        HStack(spacing:5) {
            Text(label).foregroundStyle(.secondary)
            Text(verbatim:String(format:"%.3f mm",value))
        }
    }
}

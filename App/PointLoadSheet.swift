import Charts
import StudioKit
import SwiftUI
import UniformTypeIdentifiers

/// A read-only snapshot of the rig. Changing the requested vertex cancels
/// the row loop. The completed study owns the exact rig used for export.
struct PointLoadSheet: View {
    let project: Project
    @State private var session = PointLoadSession()

    var body: some View {
        PointLoadPanel(session:session)
            .task(id:session.request) { await session.measure(project) }
            .task(id:session.destination) { await session.publish() }
    }
}

@Observable @MainActor
final class PointLoadSession {
    var request: Int?
    var destination: URL?
    var study: PointLoadStudy?
    var selected = 0
    var transfer = false
    var completed = 0
    var total = 0
    var failure: String?
    var saveFailure: String?
    var saved: String?

    func measure(_ project: Project) async {
        let vertex = request
        study = nil
        failure = nil
        saved = nil
        saveFailure = nil
        completed = 0
        total = 0
        transfer = false
        let work = Task.detached(priority:.userInitiated) { [weak self] in
            try PointLoadStudy(project:project,vertex:vertex) { [weak self] done, count in
                Task { @MainActor in
                    guard let self, self.request == vertex else { return }
                    self.completed = done
                    self.total = count
                }
            }
        }
        do {
            let result = try await withTaskCancellationHandler { try await work.value } onCancel: { work.cancel() }
            try Task.checkCancellation()
            guard request == vertex else { return }
            let report = result.report
            selected = report.blockedVertices.first ?? report.restrictedVertices.first ?? report.rows.first?.vertex ?? 0
            study = result
        } catch is CancellationError { return }
        catch { if !Task.isCancelled && request == vertex { failure = error.localizedDescription } }
    }

    func publish() async {
        guard let folder = destination, let study else { return }
        let work = Task.detached(priority:.userInitiated) { try study.export(to:folder) }
        defer { destination = nil }
        do {
            try await withTaskCancellationHandler { try await work.value } onCancel: { work.cancel() }
            saved = folder.lastPathComponent
        } catch is CancellationError { return }
        catch { saveFailure = error.localizedDescription }
    }
}

struct PointLoadPanel: View {
    @Bindable var session: PointLoadSession
    @State private var input = ""
    @Environment(\.dismiss) private var dismiss
    private var vertex: Int? { Int(input.trimmingCharacters(in:.whitespaces)) }

    var body: some View {
        VStack(alignment:.leading,spacing:14) {
            HStack {
                Text("Point Loads").font(.title2.weight(.semibold))
                Spacer()
                TextField("Vertex ID",text:$input).frame(width:96)
                    .onSubmit { if let vertex, vertex >= 0 { session.request = vertex } }
                Button("Check Vertex") { session.request = vertex }
                    .disabled((vertex ?? -1) < 0 || vertex == session.request)
                Button("All Handles") { input = ""; session.request = nil }
                    .disabled(session.request == nil)
                Button("Done") { dismiss() }.keyboardShortcut(.cancelAction)
            }
            Text("Compare a fixed vertex with a neighbouring point. The curve uses 3, 8 and 16 mm presses. Each check uses a separate nonlinear solve.")
                .font(.callout).foregroundStyle(.secondary).fixedSize(horizontal:false,vertical:true)
            Divider()
            if let study = session.study {
                PointLoadResults(session:session,report:study.report)
                Divider()
                actions(study)
            } else if let failure = session.failure {
                ContentUnavailableView {
                    Label("Calibration unavailable",systemImage:"exclamationmark.triangle")
                } description: { Text(studioString(failure)) }
            } else {
                VStack {
                    if session.total > 0 {
                        ProgressView(value:Double(session.completed),total:Double(session.total))
                            .frame(width:260).accessibilityLabel("Completed vertices")
                        Text(verbatim:"\(session.completed) / \(session.total)").monospacedDigit()
                    } else {
                        ProgressView().controlSize(.small)
                    }
                    Text("Checking forces and nearby vertices…")
                }.frame(maxWidth:.infinity,maxHeight:.infinity)
            }
        }
        .disabled(session.destination != nil)
        .padding(20)
        .frame(width:856,height:588)
    }

    private func actions(_ study: PointLoadStudy) -> some View {
        HStack {
            if session.destination != nil {
                ProgressView().controlSize(.small)
                Text("Preparing game files…")
            } else if let failure = session.saveFailure {
                Text(studioString(failure)).foregroundStyle(.red).font(.callout)
            } else if let saved = session.saved {
                Label(saved,systemImage:"checkmark.circle").lineLimit(1)
            } else if !study.report.exportable {
                Label("Check each failed vertex before export",systemImage:"exclamationmark.triangle")
                    .foregroundStyle(.orange)
            } else if session.transfer {
                Text("Only calibrated vertices can be exported.").foregroundStyle(.secondary)
            } else {
                Label {
                    Text(verbatim:"\(studioString("Vertices to export"))   \(study.report.rows.count)")
                } icon: { Image(systemName:"scope") }.foregroundStyle(.secondary)
            }
            Spacer()
            Button("Save Report…",systemImage:"square.and.arrow.down") { save(study,game:false) }
            Button("Export Game Files…",systemImage:"shippingbox") { save(study,game:true) }
                .disabled(!study.report.exportable || session.transfer)
        }
    }

    private func save(_ study: PointLoadStudy, game: Bool) {
        let panel = NSSavePanel()
        panel.nameFieldStringValue = game ? "PointLoads" : "PointLoads.json"
        if !game { panel.allowedContentTypes = [.json] }
        guard panel.runModal() == .OK, let url = panel.url else { return }
        session.saveFailure = nil
        session.saved = nil
        if game { session.destination = url }
        else {
            do {
                try study.json().write(to:url,options:.atomic)
                session.saved = url.lastPathComponent
            } catch { session.saveFailure = error.localizedDescription }
        }
    }
}

private struct PointLoadResults: View {
    @Bindable var session: PointLoadSession
    let report: PointLoadStudy.Report

    var body: some View {
        if let row = report.rows.first(where:{ $0.vertex == session.selected }) {
            let summary = session.transfer ? report.untrained : report.calibrated
            let checks = session.transfer ? row.holdoutChecks : row.checks
            HStack {
                Picker("Compare sites",selection:$session.transfer) {
                    Text("Calibrated vertex").tag(false)
                    Text("Untrained neighbour").tag(true)
                }.pickerStyle(.segmented).labelsHidden().frame(width:330)
                Spacer()
                Picker("Calibration",selection:$session.selected) {
                    ForEach(report.rows) { site in
                        Text(verbatim:"#\(site.vertex)  ·  \(studioString("Handle")) \(site.handle)").tag(site.vertex)
                    }
                }.frame(width:248)
            }
            HStack(spacing:18) {
                score("Interpolation",range:"1, 5, 10, 14 mm",value:summary.interpolation)
                Divider()
                score("Extrapolation",range:"18, 20 mm",value:summary.extrapolation)
                Divider()
                VStack(alignment:.leading,spacing:5) {
                    if session.transfer {
                        Text("Transfer error").font(.headline)
                        let worst = [summary.interpolation.worstError,summary.extrapolation.worstError].compactMap { $0 }.max()
                        let error = worst.map { String(format:"%.1f%%",100*$0) } ?? "—"
                        Text(verbatim:"\(studioString("Maximum"))   \(error)")
                        Text("Excluded from export").foregroundStyle(.secondary)
                    } else {
                        Text("Export limits").font(.headline)
                        let full = report.rows.count-report.blockedVertices.count-report.restrictedVertices.count
                        Text(verbatim:"20 mm  ×  \(full)    ·    16 mm  ×  \(report.restrictedVertices.count)")
                        Text(verbatim:"\(studioString("Blocked"))  \(report.blockedVertices.count)")
                            .foregroundStyle(report.exportable ? Color.secondary : .orange)
                    }
                }.frame(maxWidth:.infinity,alignment:.leading)
            }
            .monospacedDigit().padding(12).frame(height:94)
            .background(.quaternary.opacity(0.55),in:RoundedRectangle(cornerRadius:10))
            if checks.isEmpty {
                ContentUnavailableView {
                    Label("No force samples",systemImage:"chart.xyaxis.line")
                } description: { Text(studioString(row.issue ?? "No distinct neighbour shares this handle.")) }
            } else {
                HStack {
                    if session.transfer, let other = row.holdoutVertex, let distance = row.holdoutDistanceMM {
                        Text(verbatim:"#\(row.vertex) → #\(other)   ·   \(String(format:"%.1f mm",distance))")
                            .font(.headline)
                        Text("The same curve is applied without fitting this point.").foregroundStyle(.secondary)
                    } else {
                        Text(verbatim:"#\(row.vertex)   ·   \(studioString("Handle")) \(row.handle)").font(.headline)
                        if row.maxDepthMM == 0 {
                            Label("Interpolation failed",systemImage:"exclamationmark.triangle").foregroundStyle(.orange)
                        } else {
                            Text(verbatim:"\(studioString("Maximum depth"))   \(row.maxDepthMM) mm")
                                .foregroundStyle(.secondary)
                        }
                    }
                    Spacer()
                    Text("Pass at ≤20% error").font(.callout)
                }
                HStack(alignment:.center,spacing:20) {
                    PointLoadPlot(row:row,checks:checks)
                    Divider()
                    PointLoadTable(checks:checks)
                }.frame(maxWidth:.infinity,maxHeight:.infinity)
            }
        }
    }

    private func score(_ title: LocalizedStringKey, range: String, value: PointLoadStudy.Score) -> some View {
        VStack(alignment:.leading,spacing:5) {
            HStack {
                Text(title).font(.headline)
                Text(verbatim:range).font(.caption).foregroundStyle(.secondary)
            }
            Text(verbatim:"\(studioString("Curve"))   \(value.profilePassed) / \(value.total)")
                .font(.body.weight(.semibold))
            Text(verbatim:"\(studioString("Nearest handle"))   \(value.nearestPassed) / \(value.total)")
                .foregroundStyle(.secondary)
        }.frame(maxWidth:.infinity,alignment:.leading)
    }
}

private struct PointLoadPlot: View {
    let row: PointLoadStudy.Row
    let checks: [PointLoadStudy.Check]

    private struct Knot: Identifiable {
        let id: Int
        let force: Float
    }

    /// Draw the actual piecewise curve through the fitted knots. The six
    /// independently solved reference samples stay discrete.
    private var knots: [Knot] {
        guard let c = row.metersPerNewton, let f8 = row.force8MM, let f16 = row.force16MM,
              let deep = checks.last else { return [] }
        return [Knot(id:0,force:0),Knot(id:3,force:0.003/c),Knot(id:8,force:f8),
                Knot(id:16,force:f16),Knot(id:deep.depthMM,force:deep.profileN)]
    }

    var body: some View {
        let reference = studioString("Reference"), nearest = studioString("Nearest handle"), curve = studioString("Curve")
        Chart {
            RectangleMark(xStart:.value("Start",16),xEnd:.value("End",20))
                .foregroundStyle(.orange.opacity(0.09))
            ForEach(knots) { knot in
                LineMark(x:.value("mm",knot.id),y:.value("N",Double(knot.force)))
                    .foregroundStyle(by:.value("Method",curve))
                    .lineStyle(StrokeStyle(lineWidth:2))
            }
            ForEach(checks) { check in
                let x = PlottableValue.value("mm",check.depthMM)
                LineMark(x:x,y:.value("N",Double(check.nearestN)))
                    .foregroundStyle(by:.value("Method",nearest))
                    .lineStyle(StrokeStyle(lineWidth:1.5,dash:[4,3]))
                if check.validReference, let force = check.referenceN {
                    PointMark(x:x,y:.value("N",force)).symbolSize(30)
                        .foregroundStyle(by:.value("Method",reference))
                }
            }
        }
        .chartForegroundStyleScale(domain:[reference,curve,nearest],range:[Color.primary,Color.blue,Color.orange])
        .chartXScale(domain:0...21)
        .chartXAxis {
            AxisMarks(values:[0,5,10,15,20]) {
                AxisGridLine()
                AxisValueLabel(centered:false)
            }
        }
        .chartXAxisLabel("mm").chartYAxisLabel("N")
        .chartLegend(position:.bottom,alignment:.leading)
        .frame(minWidth:310,maxWidth:.infinity)
    }
}

private struct PointLoadTable: View {
    let checks: [PointLoadStudy.Check]

    var body: some View {
        Grid(horizontalSpacing:18,verticalSpacing:10) {
            GridRow {
                Text("Depth")
                Text("Reference")
                Text("Nearest")
                Text("Curve")
                Text("Error")
            }.font(.caption.weight(.semibold)).foregroundStyle(.secondary)
            ForEach(checks) { check in
                if check.depthMM == 18 { Divider().gridCellUnsizedAxes(.horizontal) }
                GridRow {
                    Text(verbatim:"\(check.depthMM) mm")
                    Text(verbatim:check.validReference ? force(check.referenceN) : "—")
                    Text(verbatim:force(Double(check.nearestN)))
                    Text(verbatim:force(Double(check.profileN)))
                    HStack(spacing:4) {
                        Image(systemName:check.profilePassed ? "checkmark.circle" : "exclamationmark.triangle")
                            .foregroundStyle(check.profilePassed ? Color.secondary : .orange)
                        Text(verbatim:check.profileError.map { String(format:"%.1f%%",100*$0) } ?? "—")
                    }
                }
                .help(studioString(check.issue ?? (check.extrapolated ? "Extrapolation" : "Interpolation")))
            }
        }.monospacedDigit().gridColumnAlignment(.trailing)
    }

    private func force(_ value: Double?) -> String {
        value.map { String(format:"%.1f N",$0) } ?? "—"
    }
}

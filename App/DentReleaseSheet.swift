import Charts
import StudioKit
import SwiftUI

/// A read-only experiment. These inputs belong to this presentation, not the document.
struct DentReleaseSheet: View {
    private struct Settings: Equatable {
        var handle = 0
        var depthMM = 10
        var drag = 120
    }

    let project: Project
    @Environment(\.dismiss) private var dismiss
    @State private var selection = Settings()
    @State private var handleCount = 1
    @State private var preview: DentReleasePreview?
    @State private var issue: String?

    var body: some View {
        VStack(alignment:.leading,spacing:12) {
            HStack {
                Text("Dent Release").font(.title2.weight(.semibold))
                Spacer()
                Button("Done") { dismiss() }.keyboardShortcut(.cancelAction)
            }
            Text("One simulated press on the current rig. Scene colliders are ignored. No force feedback or project changes.")
                .font(.callout).foregroundStyle(.secondary).fixedSize(horizontal:false,vertical:true)
            controls
            Divider()
            if let preview {
                ReleasePlayback(preview:preview)
            } else if let issue {
                ContentUnavailableView {
                    Label("Release unavailable",systemImage:"exclamationmark.triangle")
                } description: {
                    Text(studioString(issue))
                } actions: {
                    Button("Reset Preview") { selection = Settings() }
                        .disabled(selection == Settings())
                }
            } else {
                ProgressView("Simulating release…")
                    .frame(maxWidth:.infinity,maxHeight:.infinity)
            }
        }
        .padding(20)
        .frame(width:800,height:600)
        .task(id:selection) { await calculate(selection) }
    }

    private var controls: some View {
        HStack(spacing:18) {
            Stepper(value:$selection.handle,in:0...max(0,handleCount-1)) {
                HStack {
                    Text("Handle")
                    Text(verbatim:"\(selection.handle) / \(max(0,handleCount-1))")
                        .monospacedDigit().frame(minWidth:62,alignment:.trailing)
                }
            }
            .disabled(handleCount == 1)
            .help("Zero-based handle index and highest available index")
            Spacer()
            Picker("Depth",selection:$selection.depthMM) {
                ForEach([5,10,15,20],id:\.self) { depth in Text(verbatim:"\(depth) mm").tag(depth) }
            }.frame(maxWidth:174)
            Picker("Drag",selection:$selection.drag) {
                ForEach([60,120,240,1500],id:\.self) { drag in Text(verbatim:"\(drag) s⁻¹").tag(drag) }
            }.frame(maxWidth:186)
        }
    }

    private func calculate(_ request: Settings) async {
        preview = nil
        issue = nil
        do {
            // Coalesce key repeats from the handle stepper.
            try await Task.sleep(for:.milliseconds(125))
            let snapshot = project
            let worker = Task.detached(priority:.userInitiated) {
                try DentReleasePreview(project:snapshot,handle:request.handle,
                                       depthMM:request.depthMM,drag:request.drag)
            }
            let result = try await withTaskCancellationHandler {
                try await worker.value
            } onCancel: { worker.cancel() }
            try Task.checkCancellation()
            guard selection == request else { return }
            handleCount = result.handleCount
            preview = result
        } catch is CancellationError {
            return
        } catch {
            if !Task.isCancelled && selection == request { issue = error.localizedDescription }
        }
    }
}

private struct ReleasePlayback: View {
    let preview: DentReleasePreview
    @State private var position = 0.0
    @State private var playing = false
    @State private var renderingError: String?
    private var current: DentReleasePreview.Frame { preview.frames[Int(position)] }
    private var end: Double { Double(preview.frames.count-1) }

    var body: some View {
        VStack(alignment:.leading,spacing:9) {
            if let renderingError {
                Text(studioString(renderingError)).foregroundStyle(.secondary)
            }
            HStack(spacing:Theme.Spacing.content) {
                surface("Lattice simulation",current.integratedMesh,current.integratedMM,.blue)
                surface("Fitted response",current.fittedMesh,current.fittedMM,Theme.accent)
            }
            HStack(spacing:12) {
                Button(playing ? "Pause":"Play",systemImage:playing ? "pause.fill":"play.fill") {
                    if position == end { position = 0 }
                    playing.toggle()
                }.labelStyle(.iconOnly).keyboardShortcut(.space,modifiers:[])
                Button("Rewind release",systemImage:"backward.end.fill") {
                    playing = false
                    position = 0
                }.labelStyle(.iconOnly)
                Slider(value:$position,in:0...end,step:1) { Text("Release time") }
                    onEditingChanged: { if $0 { playing = false } }
                    .accessibilityValue(Text(verbatim:measurement(current.milliseconds,"ms")))
                Text(verbatim:measurement(current.milliseconds,"ms")).monospacedDigit()
                    .frame(width:78,alignment:.trailing)
                Text("40× slower").font(.callout).foregroundStyle(.secondary)
            }
            ReleasePlot(frames:preview.frames,time:current.milliseconds)
            Divider()
            ReleaseMeasurements(preview:preview)
        }
        .task(id:playing) {
            guard playing else { return }
            // 2,400 physical samples per second become 60 display samples per second.
            let start = Date(), offset = position
            while position < end && !Task.isCancelled {
                do { try await Task.sleep(for:.milliseconds(16)) } catch { return }
                guard !Task.isCancelled else { return }
                position = min(end,offset+max(0,-start.timeIntervalSinceNow*60).rounded(.down))
            }
            if !Task.isCancelled { playing = false }
        }
    }

    private func surface(_ title: LocalizedStringKey,_ mesh: Mesh,_ mm: Double,_ tint: Color) -> some View {
        VStack(spacing:5) {
            HStack {
                Circle().fill(tint).frame(width:8,height:8)
                Text(title).font(.headline)
                Spacer()
                Text(verbatim:measurement(mm,"mm")).monospacedDigit()
            }
            Viewport(mesh:mesh,revision:current.id,camera:Camera(yaw:0.58,pitch:0.28,zoom:1.12)) {
                renderingError = $0
            }
            .background(Theme.viewportBackground)
            .clipShape(RoundedRectangle(cornerRadius:Theme.Radius.viewportPanel))
            .accessibilityLabel(Text(title))
            .accessibilityValue(Text(verbatim:measurement(mm,"mm")))
        }
    }
}

private func measurement(_ value: Double,_ unit: String) -> String {
    value.formatted(.number.precision(.fractionLength(2)))+" "+unit
}

private struct ReleasePlot: View {
    let frames: [DentReleasePreview.Frame]
    let time: Double
    var body: some View {
        let simulation = studioString("Lattice simulation")
        let fitted = studioString("Fitted response")
        VStack(alignment:.leading,spacing:3) {
            Text("Indentation (mm) over 60 ms · Negative values show rebound")
                .font(.caption).foregroundStyle(.secondary)
            Chart {
                ForEach(frames) { frame in
                    LineMark(x:.value("Time (ms)",frame.milliseconds),y:.value("Indentation (mm)",frame.integratedMM),
                             series:.value("Response",simulation))
                        .foregroundStyle(Color.blue).lineStyle(StrokeStyle(lineWidth:2))
                    LineMark(x:.value("Time (ms)",frame.milliseconds),y:.value("Indentation (mm)",frame.fittedMM),
                             series:.value("Response",fitted))
                        .foregroundStyle(Theme.accent).lineStyle(StrokeStyle(lineWidth:2,dash:[5,3]))
                }
                RuleMark(y:.value("Rest",0)).foregroundStyle(.secondary.opacity(0.4))
                RuleMark(x:.value("Release time",time)).foregroundStyle(.primary.opacity(0.65))
            }.chartXScale(domain:0...60).frame(height:94)
        }
    }
}

private struct ReleaseMeasurements: View {
    let preview: DentReleasePreview
    @State private var showingFit = false

    private func duration(_ seconds: Double?) -> String {
        seconds.map { measurement($0*1000,"ms") } ?? studioString("Not observed")
    }

    @ViewBuilder private var assessment: some View {
        let a = preview.integrated, b = preview.fitted
        if let reference = a.periodSeconds, let fitted = b.periodSeconds,
           let settled = a.settledSeconds, let estimate = b.settledSeconds {
            let period = abs(fitted-reference) <= 0.2*reference
            let decay = estimate <= 1.2*settled
            if period && decay {
                Label("Within both proposed timing limits",systemImage:"checkmark.circle")
            } else if period {
                Label("Settling took over 1.2× the simulated time",systemImage:"exclamationmark.triangle")
            } else if decay {
                Label("Period error exceeded 20%",systemImage:"exclamationmark.triangle")
            } else {
                Label("Period and settling exceeded the proposed limits",systemImage:"exclamationmark.triangle")
            }
        } else {
            Label("A complete timing comparison was unavailable",systemImage:"info.circle")
        }
    }

    var body: some View {
        let a = preview.integrated, b = preview.fitted
        HStack(spacing:20) {
            Grid(alignment:.leading,horizontalSpacing:18,verticalSpacing:5) {
                GridRow {
                    Text("First 500 ms")
                    Text("Period")
                    Text("Below 0.5 mm")
                }.fontWeight(.semibold)
                GridRow {
                    Text("Lattice simulation")
                    Text(duration(a.periodSeconds))
                    Text(duration(a.settledSeconds))
                }
                GridRow {
                    Text("Fitted response")
                    Text(duration(b.periodSeconds))
                    Text(duration(b.settledSeconds))
                }
            }
            Spacer(minLength:0)
            VStack(alignment:.leading,spacing:5) {
                LabeledContent("Natural frequency",value:measurement(preview.mode.frequencyHz,"Hz"))
                LabeledContent("Damping ratio",value:preview.mode.dampingRatio.formatted(.number.precision(.fractionLength(3))))
                LabeledContent("Peak error",value:measurement(preview.maxErrorMM,"mm"))
            }.frame(width:240)
        }.font(.callout.monospacedDigit())
        HStack {
            assessment.font(.caption.weight(.medium)).foregroundStyle(.secondary)
            Spacer()
            Text("RMS error").font(.caption)
            Text(verbatim:measurement(preview.rmsErrorMM,"mm")).font(.caption.monospacedDigit())
            Button("Fit details",systemImage:"info.circle") { showingFit.toggle() }
                .buttonStyle(.borderless)
                .popover(isPresented:$showingFit,arrowEdge:.bottom) {
                    VStack(alignment:.leading,spacing:10) {
                        Text("Fit details").font(.headline)
                        Text("The first 50 ms of a separate 3 mm release determine frequency and damping. Errors cover the full 500 ms at the selected depth.")
                        if let load = preview.heldLoad {
                            Divider()
                            LabeledContent("Smallest cell volume ratio",
                                value:load.minimumVolumeRatio.formatted(.percent.precision(.fractionLength(1))))
                            LabeledContent("Relative force residual",
                                value:load.relativeResidual.formatted(.percent.precision(.fractionLength(3))))
                            Text("The static solve resists cell inversion at high compression. These measurements apply just before lift-off.")
                                .foregroundStyle(.secondary)
                        }
                    }
                    .font(.callout).fixedSize(horizontal:false,vertical:true)
                    .frame(width:330).padding(16)
                }
        }
        if let load = preview.heldLoad {
            HStack(spacing:12) {
                Text("Before lift-off").fontWeight(.medium)
                Text("Estimated")
                Text(verbatim:measurement(load.predicted,"N"))
                Text("Reference")
                Text(verbatim:measurement(load.reference,"N"))
                Spacer()
                Label(load.relativeError <= 0.2 ? "Within 20%" : "Above 20%",
                      systemImage:load.relativeError <= 0.2 ? "checkmark.circle" : "exclamationmark.triangle")
                Text(verbatim:load.relativeError.formatted(.percent.precision(.fractionLength(1))))
            }
            .font(.callout.monospacedDigit())
            .accessibilityElement(children:.combine)
            .help("Static point load in newtons. No reaction after lift-off.")
        } else {
            Text("Static load comparison unavailable").font(.caption).foregroundStyle(.secondary)
        }
    }
}

import SwiftUI
import StudioKit
import UniformTypeIdentifiers
import Charts
import GameController

private struct Request: Equatable {
    var project: Project
    var page,mode,revision: Int
    var time: Double
    var converged: Bool
    var volumeGuard: Bool
}

struct Editor: View {
    let document: StudioDocument
    @Environment(\.undoManager) private var undo
    @Environment(\.appearsActive) private var active
    @SceneStorage("workspace") private var page = 2
    @SceneStorage("inspector") private var inspector = true
    @State private var frame: StageFrame?
    @State private var jointCount: Int?
    @State private var displayedRequest: Request?
    @State private var converged = false
    @State private var volumeGuard = false
    @State private var mode = 0
    @State private var refreshID = 0
    @State private var revision = 0
    @State private var time = 0.25
    @State private var playing = false
    @State private var camera = Camera()
    @State private var dragStart: Camera?
    @State private var importing = false
    @State private var failure: String?
    @State private var rendererFailure: String?
    @State private var output: URL?
    @State private var exportChoice = "Model"
    @State private var exporting = false
    @State private var busy = false
    @State private var run = TrainingRun()
    @State private var status: String?
    @State private var controller = false
    @State private var connected = false
    @State private var stick: CGPoint?
    @State private var exportJob: Task<Void,Never>?
    @State private var stageJob: Task<StageFrame,Error>?
    @AppStorage("metrics") private var showMetrics = true
    @AppStorage("hints") private var hints = true
    private var exportingPage: Bool { page == Workspace.names.count-1 }
    private var request: Request {
        var p = document.project.withoutHistory
        if page == 1 { p = p.latticePreviewInput }
        if let stick, isMotion, page == 2 {
            p["turn"] = min(100,max(-100,stick.x*100))
            p["speed"] = min(3,max(0,stick.y*3))
        }
        let study = page == 2 && converged
        return Request(project:p,page:page,mode:mode,revision:refreshID,time:time,
                       converged:study,volumeGuard:study && volumeGuard)
    }

    // Keep the last image during a long solve, but never label or save it as the new result.
    private var currentFrame: StageFrame? {
        (page == 2 || (page == 4 && !playing)) && displayedRequest != request ? nil : frame
    }

    private var split: some View {
        NavigationSplitView {
            Sidebar(page:$page)
        } detail: {
            content
                .navigationTitle(Studio.name)
                .navigationSubtitle(document.project.name + "." + Studio.projectExtension)
                .inspector(isPresented:$inspector) {
                    Controls(document:document,page:page,frame:currentFrame,jointCount:jointCount,mode:$mode,time:$time,
                             converged:$converged,volumeGuard:$volumeGuard,run:run,
                             controller:$controller,connected:$connected,choice:exportChoice)
                        .inspectorColumnWidth(min:250,ideal:250,max:350)
                }
                .toolbar {
                    ToolbarItemGroup(placement:.primaryAction) {
                        modePicker
                        if page == 3 && run.running {
                            Button(run.paused ? "Resume":"Pause",systemImage:run.paused ? "play.fill":"pause.fill") { run.toggle() }
                        }
                        Button(LocalizedStringKey(primaryTitle),systemImage:primarySymbol,action:performPrimary)
                            .labelStyle(.titleAndIcon)
                            .primaryStudioAction().keyboardShortcut(.return,modifiers:.command)
                            .disabled(exporting || (page == 3 && run.running))
                        StudioHistoryButton(document:document)
                        GameLinkButton(document:document)
                        Menu("More",systemImage:"ellipsis.circle") { moreItems }
                            .disabled(page != 2 && page != 4)
                        Button("Inspector",systemImage:"sidebar.right") { inspector.toggle() }
                            .keyboardShortcut("i",modifiers:[.command,.option])
                    }
                }
        }
    }

    var body: some View {
        split
        .onReceive(NotificationCenter.default.publisher(for:.studioWorkspace)) { event in
            if active, let i = event.object as? Int, Workspace.names.indices.contains(i) { page = i }
        }
        .onChange(of:page) { _,_ in
            playing = false; mode = 0; status = nil; failure = nil; stick = nil
        }
        .onChange(of:document.project.input) { _,_ in run.inputChanged(in:document); frame = nil; jointCount = nil }
        .onDisappear { run.cancel(); exportJob?.cancel(); stageJob?.cancel() }
        .task(id:request) { await refresh(request) }
        .task(id:playing) { await playback() }
        .fileImporter(isPresented:$importing,allowedContentTypes:Engine.inputExtensions.map { UTType(filenameExtension:$0) ?? .data },allowsMultipleSelection:isMotion) { result in
            switch result {
            case .success(let urls): Task { await load(urls) }
            case .failure(let error): failure = error.localizedDescription
            }
        }
        .background {
            Button("Export…") { page = Workspace.names.count-1; save() }
                .keyboardShortcut("e",modifiers:.command).hidden()
        }
        .tint(Theme.accent)
    }

    private var content: some View {
        VStack(spacing:0) {
            if let issue = failure ?? rendererFailure {
                HStack {
                    Image(systemName:"exclamationmark.triangle.fill").foregroundStyle(.orange)
                    VStack(alignment:.leading,spacing:2) {
                        Text(studioString(issue)).lineLimit(2).font(.callout)
                        Text("Check the source and settings, or use the sample.").font(.caption).foregroundStyle(.secondary)
                    }
                    Spacer()
                    Button("Use Sample") {
                        Task {
                            guard await TrainingGuard.shared.allowsNewInput(in:document) else { return }
                            document.change(Project(),undo:undo,name:"Use Sample"); failure = nil; refreshID += 1
                        }
                    }
                }.padding(10)
            }
            if page == 3 {
                TrainingBoard(run:run,document:document)
            } else if exportingPage {
                ExportList(selection:$exportChoice)
            } else {
                scene
                    .padding(Theme.Spacing.content)
                    .dropDestination(for:URL.self) { urls,_ in
                        Task { await load(urls) }
                        return true
                    }
                footer
            }
            Divider()
            statusBar
        }
    }

    private func viewport(_ frame: StageFrame, index: Int) -> some View {
        ZStack {
            Theme.viewportBackground
            Viewport(mesh:frame.panes[index],revision:revision,camera:camera) { rendererFailure = $0 }
                .accessibilityLabel(Text(LocalizedStringKey(frame.titles[index])))
                .accessibilityValue(accessibleDescription(frame,index))
                .gesture(DragGesture().onChanged { value in
                    let start = dragStart ?? camera
                    dragStart = start
                    camera.yaw = start.yaw + value.translation.width*0.008
                    camera.pitch = max(-1.55,min(1.55,start.pitch+value.translation.height*0.008))
                }.onEnded { _ in dragStart = nil })
                .onTapGesture(count:2) { resetCamera() }
                .focusable()
                .onKeyPress(.space) { guard canPlay else { return .ignored }; playing.toggle(); return .handled }
                .onKeyPress(characters:.init(charactersIn:"wasd")) { press in
                    guard isMotion && page == 2 else { return .ignored }
                    var s = stick ?? CGPoint(x:document.project["turn"]/100,y:document.project["speed"]/3)
                    if press.characters == "w" { s.y = min(1,s.y+0.09) }
                    if press.characters == "s" { s.y = max(0,s.y-0.09) }
                    if press.characters == "a" { s.x = max(-1,s.x-0.12) }
                    if press.characters == "d" { s.x = min(1,s.x+0.12) }
                    stick = s
                    return .handled
                }
            if page == 1, mode == 3, document.project["painting"] > 0.5, document.project.materialMarks.count < 512 {
                if let shown = displayedRequest, shown.page == 1, shown.mode == 3,
                   shown.project.sharesPaintTargets(with:request.project) {
                    PaintSurface(document:document,nodes:frame.paintNodes,camera:camera)
                } else {
                    // A brush drag while the lattice is changing must not orbit
                    // the camera. Offer a rebuild if that refresh was cancelled.
                    Color.clear.contentShape(Rectangle()).gesture(DragGesture(minimumDistance:0))
                    if !busy { Button("Build Lattice") { refreshID += 1 } }
                }
            }
            panelOverlay(frame,index)
        }
        .clipShape(RoundedRectangle(cornerRadius:Theme.Radius.viewportPanel))
    }

    @ViewBuilder private var scene: some View {
        if let frame, !frame.panes.isEmpty {
            HStack(spacing:Theme.Spacing.content) {
                ForEach(frame.titles,id:\.self) { title in
                    let i = frame.titles.firstIndex(of:title) ?? 0
                    viewport(frame,index:i)
                }
            }
        } else if failure != nil {
            ContentUnavailableView("Preview unavailable",systemImage:Workspace.icons[page])
        } else { ProgressView("Preparing preview…").frame(maxWidth:.infinity,maxHeight:.infinity) }
    }

    private var statusBar: some View {
        HStack(spacing:10) {
            if canPlay,let frame {
                Button(playing ? "Pause":"Play",systemImage:playing ? "pause.fill":"play.fill") { playing.toggle() }
                    .labelStyle(.iconOnly).keyboardShortcut(.space,modifiers:[])
                Slider(value:$time,in:0...1) { Text("Playback") }.frame(minWidth:44,maxWidth:145)
                Text(String(format:"%.2f / %.2f s",time*frame.duration,frame.duration)).monospacedDigit()
            }
            if run.running || exporting || (busy && !playing) {
                ProgressView().controlSize(.small)
                if run.running { Text(LocalizedStringKey(run.paused ? "Paused" : run.status)).lineLimit(1) }
                else if exporting { Text("Saving…") }
                Button("Cancel") { cancel() }.keyboardShortcut(".",modifiers:.command)
            } else if let output {
                Button("Show in Finder") { NSWorkspace.shared.activateFileViewerSelecting([output]) }
            } else if let status {
                Text(LocalizedStringKey(status)).font(.caption).lineLimit(1)
            } else if hints && !canPlay && page != 3 && !exportingPage {
                Text("Drag to orbit · Double-click to reset").font(.caption).foregroundStyle(.secondary).lineLimit(1)
            }
            Spacer(minLength:2)
            if page != 3 && !exportingPage {
                Button("Reset Camera",systemImage:"viewfinder") { resetCamera() }
                    .labelStyle(.iconOnly).keyboardShortcut("0",modifiers:.command)
                Slider(value:$camera.zoom,in:0.35...3) { Text("Zoom") }.frame(width:76)
                Text(camera.zoom,format:.percent.precision(.fractionLength(0))).monospacedDigit().frame(width:40)
            }
        }.padding(.horizontal,12).frame(height:36).font(.caption).controlSize(.small)
    }

    private func resetCamera() {
        camera = Camera()
        if isMotion { camera.yaw = -0.47; camera.pitch = 0.20 }
    }
    private func cancel() {
        run.cancel(); stageJob?.cancel(); exportJob?.cancel(); busy = false; playing = false
        status = "Cancelled"
    }

    private func playback() async {
        guard playing else { return }
        var last = ProcessInfo.processInfo.systemUptime
        while !Task.isCancelled {
            do { try await Task.sleep(for:.milliseconds(16)) } catch { return }
            guard !busy,let frame,frame.duration > 0 else { continue }
            if isMotion && controller && active, let pad = GCController.controllers().first?.extendedGamepad {
                let axis = pad.leftThumbstick
                stick = CGPoint(x:Double(axis.xAxis.value),y:max(0,Double(axis.yAxis.value)))
            }
            let now = ProcessInfo.processInfo.systemUptime
            time = (time+(now-last)/frame.duration).truncatingRemainder(dividingBy:1)
            last = now
        }
    }

    private func refresh(_ input: Request) async {
        guard input.page != 3 && input.page != Workspace.names.count-1 else { busy = false; return }
        if Task.isCancelled { return }
        busy = true
        do {
            let delay = !playing
            let task = Task.detached(priority:.userInitiated) {
                if delay { try await Task.sleep(for:.milliseconds(55)) }
                try Task.checkCancellation()
                return try Engine.stage(input.project,page:input.page,mode:input.mode,time:input.time,
                                        convergedReference:input.converged,volumeGuard:input.volumeGuard)
            }
            stageJob = task
            let result = try await withTaskCancellationHandler { try await task.value } onCancel: { task.cancel() }
            try Task.checkCancellation()
            guard !task.isCancelled else { return }
            displayedRequest = input
            if input.page == 0 { jointCount = result.skinJointCount }
            frame = result; revision += 1; failure = nil
        } catch {
            guard !Task.isCancelled else { return }
            if !(error is CancellationError) {
                failure = error.localizedDescription; frame = nil; playing = false
                if input.page == 0, jointCount == nil, let data = input.project.input {
                    let count = try? await Engine.importedJointCount(data,matching:input.project)
                    guard !Task.isCancelled, data == document.project.input else { return }
                    jointCount = count
                }
            }
        }
        busy = false
    }

    private func save(reference: ReferenceSurface? = nil) {
        let source = document.project.withoutHistory
        let choice = exportChoice
        guard let item = Workspace.exports.first(where:{ $0.id == choice }) else { return }
        let panel = NSSavePanel()
        if let reference {
            panel.allowedContentTypes = [UTType(filenameExtension:"obj") ?? .data]
            let suffix = page == 4 ? "-preview.obj" : (reference.convergence == nil ? "-reference.obj" : "-study.obj")
            panel.nameFieldStringValue = source.name + suffix
            panel.message = studioString("Save the posed surface in metres without viewport transforms or guides.")
        } else {
            panel.nameFieldStringValue = source.name + (item.destination.hasPrefix(".") ? item.destination : " " + item.destination)
            if item.destination.hasPrefix("."), let type = UTType(filenameExtension:String(item.destination.dropFirst())) {
                panel.allowedContentTypes = [type]
            }
        }
        panel.canCreateDirectories = true
        guard panel.runModal() == .OK, let url = panel.url else { return }
        let runtime = Bundle.main.resourceURL?.appendingPathComponent("Runtime")
        exporting = true; failure = nil; output = nil
        exportJob = Task {
            defer { exporting = false }
            do {
                try await Engine.writeEditorExport(to:url,document:{
                    (document.configuration?.fileURL,document.history)
                }) { staged in
                    if let reference {
                        try reference.writeOBJ(to:staged)
                    } else if choice == "Runtime" {
                        guard let runtime else { throw StudioError("Runtime files are missing from this build.") }
                        try FileManager.default.copyItem(at:runtime,to:staged)
                    } else {
                        try Engine.exportChoice(source,name:choice,to:staged)
                    }
                }
                output = url
                if reference == nil, let results = TrainedResults.current {
                    Task.detached { results.exported(source,choice:choice) }
                }
            } catch is CancellationError { status = "Cancelled" }
            catch { failure = error.localizedDescription }
        }
    }

    private let isMotion = false
    private var canPlay: Bool { page == 4 }
    private var primaryTitle: String {
        switch page {
        case 0: "Import…"
        case 1: "Build Lattice"
        case 2: "Solve"
        case 3: "Start Run"
        case 4: playing ? "Pause":"Play"
        default: "Export…"
        }
    }
    private var primarySymbol: String { canPlay ? (playing ? "pause.fill":"play.fill") : Workspace.icons[page] }
    private func performPrimary() {
        switch page {
        case 0: importing = true
        case 1,2: refreshID += 1
        case 3: run.train(document,undo:undo)
        case 4: playing.toggle()
        default: save()
        }
    }
    /// A menu, because four segments leave no room for the other buttons in a narrow window.
    @ViewBuilder private var modePicker: some View {
        if page == 1 {
            Picker("Overlay",selection:$mode) {
                Text("Cells").tag(0); Text("Rigid nodes").tag(1); Text("Weights").tag(2); Text("Material").tag(3)
            }.pickerStyle(.menu).labelsHidden().fixedSize()
        }
    }

    @ViewBuilder private var moreItems: some View {
        if page == 2 {
            Button("Reset Pose") {
                var next = document.project
                next["bend"] = 0; next["shoulder"] = 0
                document.change(next,undo:undo,name:"Reset Pose")
            }
        }
        if page == 2 || page == 4 {
            Button("Export Pose…",systemImage:"square.and.arrow.up") {
                if let reference = currentFrame?.reference { save(reference:reference) }
            }
            .disabled(exporting || busy || playing || currentFrame?.reference == nil)
        }
    }

    private func accessibleDescription(_ frame: StageFrame,_ i: Int) -> String {
        guard frame.ratios.indices.contains(i),let value = frame.ratios[i]["HingeVolumeRatio"] else { return frame.titles[i] }
        return String(format:studioString("Joint volume %.3f of rest"),value)
    }

    @ViewBuilder private func panelOverlay(_ frame: StageFrame,_ i: Int) -> some View {
        VStack(alignment:.leading) {
            if showMetrics {
                StudioHUD(text:studioString(frame.titles[i]))
                if page != 2 {
                    ForEach(frame.metrics,id:\.0) { pair in
                        Text(studioString(pair.0) + "  " + pair.1).font(.caption.monospacedDigit())
                    }
                }
            }
            Spacer()
            if frame.captions.indices.contains(i) { Text(LocalizedStringKey(frame.captions[i])).font(.caption) }
        }.frame(maxWidth:.infinity,alignment:.leading)
            .padding(10).foregroundStyle(Theme.hudSecondary).allowsHitTesting(false)
    }

    @ViewBuilder private var footer: some View {
        if page == 2 {
            RegionChart(frame:currentFrame).padding(.horizontal,14).padding(.vertical,7)
        } else if page == 4, let frame {
            Signals(data:frame.curves,labels:frame.labels,time:$time)
                .frame(height:98).padding(.horizontal,14).padding(.bottom,6)
        } else if page == 1 {
            ParameterRow(control:Control("slice","Slice position",0...1,0.65,0.01),document:document)
                .padding(.horizontal,14).padding(.vertical,8)
        } else {
            Text("Drop a rigged glTF or GLB here").font(.callout).foregroundStyle(.secondary).padding(8)
        }
    }

    private func load(_ urls: [URL]) async {
        guard let url = urls.first, urls.count == 1 else { failure = "Choose a single glTF mesh."; return }
        do {
            func read(_ source: Project) async throws -> Project {
                try await Task.detached(priority:.userInitiated) {
                    let scope = url.startAccessingSecurityScopedResource()
                    defer { if scope { url.stopAccessingSecurityScopedResource() } }
                    return try Engine.importCharacter(Data(contentsOf:url),from:url,replacing:source).project
                }.value
            }
            if TrainingGuard.shared.asks(in:document) {
                // A file that can't be read is no reason to stop a training.
                _ = try await read(document.project)
                guard await TrainingGuard.shared.allowsNewInput(in:document) else { return }
            }
            let source = document.project
            let next = try await read(source)
            guard source == document.project else { throw StudioError("Project changed during import. Please retry.") }
            failure = nil
            guard next != source else { return }
            document.change(next,undo:undo,name:"Import Character")
        } catch { failure = error.localizedDescription }
    }
}

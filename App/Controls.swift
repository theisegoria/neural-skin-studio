import SwiftUI
import StudioKit

struct Controls: View {
    let document: StudioDocument
    @Environment(\.undoManager) private var undo
    @State private var tab = "Pose"
    var body: some View {
        VStack(spacing: 0) {
            ScrollView {
                VStack(alignment: .leading, spacing: 18) {
                    Picker("Workspace",selection:$tab) {
                        ForEach(["Pose","Tissue","Train"],id: \.self) { Text($0) }
                    }.pickerStyle(.segmented).labelsHidden()
                    switch tab {
                    case "Tissue":
                        Text("Reference solve").font(.headline)
                        ForEach(Engine.controls.filter { ["stiffness","poisson","cell","iterations","gravity"].contains($0.key) }) { control in
                            ParameterRow(control:control,document:document)
                        }
                        Text("Each cell contains six tetrahedra. Select Lattice to inspect the stationary and moving nodes.").font(.callout).foregroundStyle(.secondary)
                    case "Train":
                        Text("Fit correctives").font(.headline)
                        Text("Choose Learned or Compare to fit 48 corrective shapes from 49 solved poses on this Mac.").font(.callout).foregroundStyle(.secondary)
                        Text("Compare places the reference on the left and the learned surface on the right.").font(.callout).foregroundStyle(.secondary)
                        Divider()
                        Text("Export").font(.headline)
                        Text(Workspace.details).font(.callout).foregroundStyle(.secondary)
                        Label(".nskinmodel",systemImage:"doc").font(.system(.caption,design:.monospaced))
                    default:
                        Text("Joint motion").font(.headline)
                        ForEach(Engine.controls.filter { ["bend","period"].contains($0.key) }) { control in
                            ParameterRow(control:control,document:document)
                        }
                        if document.project.input != nil {
                            Divider()
                            Text("Imported rig").font(.headline)
                            ForEach(Engine.controls.filter { $0.key == "joint" }) { control in
                                ParameterRow(control:control,document:document)
                            }
                            Picker("Axis",selection:Binding(get: { Int(document.project["axis"]) },set:{ newAxis in
                                var next = document.project
                                next["axis"] = Double(newAxis)
                                document.change(next,undo:undo,name:"Change Bend Axis")
                            })) {
                                Text("X").tag(0); Text("Y").tag(1); Text("Z").tag(2)
                            }.pickerStyle(.segmented)
                        }
                        Divider()
                        Text("Scrub from maximum flexion to the straight pose at half a cycle. Compare LBS and DQS using the volume traces below.").font(.callout).foregroundStyle(.secondary)
                    }
                }.padding(18)
            }
            Divider()
            HStack {
                Button("Reset Controls") {
                    var updated = document.project
                    updated.values = Project().values
                    document.change(updated, undo: undo, name: "Reset Controls")
                }
                Spacer()
                if document.project.input != nil {
                    Button("Use Sample") { document.change(Project(), undo: undo, name: "Use Sample") }
                }
            }.controlSize(.small).padding(14)
        }
    }
}

private struct ParameterRow: View {
    let control: Control
    let document: StudioDocument
    @Environment(\.undoManager) private var undo
    @State private var draft: Double?
    private var value: Double { draft ?? document.project[control.key] }
    private func update(_ newValue: Double) {
        var next = document.project
        next[control.key] = newValue
        document.change(next, undo: undo, name: control.title)
    }
    var body: some View {
        if control.step == 1 && control.range == 0...1 {
            Toggle(control.title, isOn: Binding(get: { value > 0.5 }, set: { update($0 ? 1 : 0) }))
        } else {
            VStack(spacing: 5) {
                HStack {
                    Text(control.title).font(.callout)
                    Spacer()
                    Text(value, format: .number.precision(.fractionLength(0...3))).monospacedDigit().foregroundStyle(.secondary)
                }
                Slider(value: Binding(get: { value }, set: { newValue in
                    if draft == nil { update(newValue) } else { draft = newValue }
                }), in: control.range, step: control.step) {
                    Text(control.title)
                } onEditingChanged: { editing in
                    if editing { draft = value }
                    else if let current = draft { draft = nil; update(current) }
                }.labelsHidden().controlSize(.small)
            }
        }
    }
}

struct Signals: View {
    let data: [[Float]]
    let labels: [String]
    @Binding var time: Double
    private let colors: [Color] = [.studio, .teal, .indigo, .orange, .pink, .green]
    var body: some View {
        let series = Array(data.enumerated())
        VStack(alignment: .leading, spacing: 8) {
            HStack(spacing: 16) {
                ForEach(labels, id: \.self) { name in
                    let i = labels.firstIndex(of: name) ?? 0
                    Label { Text(name).lineLimit(1) } icon: {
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
                    for (index, values) in series where values.count > 1 {
                        let minY = min(0, values.min() ?? 0), maxY = max(0.001, values.max() ?? 1)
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

import Foundation
import StudioKit

let args = Array(CommandLine.arguments.dropFirst())
let usage = """
\(Studio.name) \(Studio.version)
  \(Studio.cli) --version
  \(Studio.cli) demo --out sample.\(Studio.projectExtension)
  \(Studio.cli) inspect <project>
  \(Studio.cli) preview <project>
  \(Studio.cli) export <project> --out <file-or-folder>
\(Engine.help)
\(StudioBench.usage)
\(StudioLink.usage)
\(HistoryCommand.usage)
"""

func read(_ path: String) throws -> Project {
    try Project.read(Data(contentsOf: URL(fileURLWithPath: path)))
}

/// Compare the underlying files before fitting a model. This also
/// protects inputs reached through a symlink, hard link or another spelling.
private func checkOutputPaths(_ arguments: [String]) throws {
    let flags: Set<String> = ["--out", "--patch-out", "--capsule-out", "--vectors"]
    func identity(_ path: String) -> (dev_t, ino_t)? {
        var info = stat()
        guard stat(path, &info) == 0 else { return nil }
        return (info.st_dev, info.st_ino)
    }
    for i in arguments.indices.dropLast() where flags.contains(arguments[i]) {
        let path = arguments[i + 1]
        guard let destination = identity(path) else { continue }
        for j in arguments.indices.dropFirst() where j != i + 1 {
            if let input = identity(arguments[j]), input == destination {
                throw StudioError(verbatim: "Choose another output. \(path) is also an input of this command.")
            }
        }
        if URL(fileURLWithPath:path).pathExtension.lowercased() == Studio.projectExtension {
            throw StudioError(verbatim: "Choose another output. An existing project would be replaced.")
        }
        // A linked mesh or reference model can itself have a valid export
        // suffix. Compare file identities without loading the linked data.
        if i > 1 && !["import","history","bench","link","contact-cache","check-block","check-rigs"].contains(arguments[0]) {
            let source = URL(fileURLWithPath:arguments[1])
            for asset in try Engine.linkedInputs(for:source,protecting:URL(fileURLWithPath:path)) {
                if let id = identity(asset.path), id == destination {
                    throw StudioError(verbatim: "Choose another output. \(path) is linked to this project.")
                }
            }
        }
    }
}

func execute() throws -> String {
    try checkOutputPaths(args)
    if args.first == "history" {
        return try HistoryCommand.run(Array(args.dropFirst()),tool:Studio.cli,
                                      extensions:[Studio.projectExtension]) { bytes,_ in
            _ = try Project.read(bytes)
        }
    }
    if args.first == "link" { return try StudioLink.run(Array(args.dropFirst()),tool:Studio.cli) }
    if args.first == "bench" { return try StudioBench.run(Array(args.dropFirst())) }
    switch args.first {
    case nil, "-h", "help", "--help":
        return usage
    case "--version" where args.count == 1:
        return "\(Studio.cli) \(Studio.version)"
    case "demo" where args.count == 3 && args[1] == "--out":
        try Project().encoded().write(to: URL(fileURLWithPath: args[2]), options: .withoutOverwriting)
        return args[2]
    case "inspect" where args.count == 2 && args[1].hasSuffix("." + Studio.projectExtension):
        let p = try read(args[1])
        let summary: [String:Any] = ["format":p.format, "version":p.version, "name":p.name, "values":p.values, "inputBytes":p.input?.count ?? 0]
        let data = try JSONSerialization.data(withJSONObject: summary, options: [.sortedKeys, .prettyPrinted])
        return String(decoding: data, as: UTF8.self)
    case "preview" where args.count == 2:
        let view = try Engine.preview(read(args[1]), mode: 0, time: 0.25)
        return (view.metrics + [("Triangles", String(view.mesh.vertices.count / 3))])
            .map { "\($0.0)\t\($0.1)" }.joined(separator: "\n")
    case "export" where args.count == 4 && args[2] == "--out":
        try Engine.export(read(args[1]), to: URL(fileURLWithPath: args[3]))
        return args[3]
    default:
        return try Engine.run(args)
    }
}

do { print(try execute()) }
catch {
    FileHandle.standardError.write(Data(("\(Studio.cli): \(error.localizedDescription)\n").utf8))
    exit(1)
}

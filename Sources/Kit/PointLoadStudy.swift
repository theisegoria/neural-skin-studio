import Foundation
import simd

/// Fit isolated normal loads at named mesh vertices. A disjoint neighbour
/// probes transfer error but can never enter the exported fixed-site table.
public struct PointLoadStudy: Sendable {
    public struct Check: Encodable, Sendable, Identifiable {
        public var id: Int { depthMM }
        public let depthMM: Int
        public let extrapolated: Bool
        public let nearestN, profileN: Float
        public let referenceN, residual: Double?
        public let minimumDeterminant: Float?
        public let nearestError, profileError: Double?
        public let validReference, nearestPassed, profilePassed: Bool
        public let issue: String?

        init(depthMM: Int, nearest: Float, profile: Float, reference: HeldPointReference?, issue: String?) {
            self.depthMM = depthMM
            extrapolated = depthMM > 16
            nearestN = nearest
            profileN = profile
            self.issue = issue
            referenceN = reference?.newtons.isFinite == true ? reference?.newtons : nil
            residual = reference?.residual.isFinite == true ? reference?.residual : nil
            minimumDeterminant = reference?.minimumDeterminant.isFinite == true ? reference?.minimumDeterminant : nil
            validReference = (referenceN ?? 0) > 0 && (residual ?? .infinity) <= 0.001 && (minimumDeterminant ?? 0) > 0
            nearestError = validReference ? referenceN.map { abs(Double(nearest)/$0 - 1) } : nil
            profileError = validReference ? referenceN.map { abs(Double(profile)/$0 - 1) } : nil
            nearestPassed = (nearestError ?? .infinity) <= 0.20
            profilePassed = (profileError ?? .infinity) <= 0.20
        }
    }

    public struct Row: Encodable, Sendable, Identifiable {
        public var id: Int { vertex }
        public let vertex, handle: Int
        public let restNormal: SIMD3<Float>
        public let offsetMM: Float
        public let metersPerNewton, force8MM, force16MM: Float?
        public let checks: [Check]
        public let holdoutVertex: Int?
        public let holdoutDistanceMM: Float?
        public let holdoutChecks: [Check]
        public let maxDepthMM: Int
        public let issue: String?
    }

    public struct Score: Encodable, Sendable {
        public let total, valid, nearestPassed, profilePassed: Int
        public let worstError: Double?
        init(_ rows: [Check], expected: Int) {
            total = expected
            valid = rows.filter(\.validReference).count
            nearestPassed = rows.filter(\.nearestPassed).count
            profilePassed = rows.filter(\.profilePassed).count
            worstError = rows.compactMap(\.profileError).max()
        }
    }

    public struct Summary: Encodable, Sendable {
        public let interpolation, extrapolation: Score
        init(_ rows: [Check], sites: Int) {
            // A failed fit cannot silently improve the pass fraction.
            interpolation = Score(rows.filter { !$0.extrapolated },expected:sites*depths.filter { $0 <= 16 }.count)
            extrapolation = Score(rows.filter(\.extrapolated),expected:sites*depths.filter { $0 > 16 }.count)
        }
    }

    public struct Report: Encodable, Sendable {
        public let format = "nskin.point-loads"
        public let version = 1
        public let fitDepthsMM = [3,8,16]
        public let checkDepthsMM = PointLoadStudy.depths
        public let maxRelativeError = 0.20
        public let handleCount: Int
        public let unrepresentedHandles: [Int]
        public let rows: [Row]
        public let calibrated, untrained: Summary
        public let blockedVertices, restrictedVertices: [Int]
        public let exportable: Bool
    }

    private let project: Project
    public let report: Report
    private static let depths = [1,5,10,14,18,20]

    public init(project: Project, vertex: Int? = nil, handle: Int? = nil,
                progress: (@Sendable (Int,Int) -> Void)? = nil) throws {
        guard vertex == nil || handle == nil else { throw StudioError("Choose a vertex or a handle, not both.") }
        let source = project.withoutHistory
        let (grid,_) = try Engine.cache.read(source,train:false)
        if let vertex, !grid.body.points.indices.contains(vertex) { throw StudioError("Invalid surface vertex.") }
        let field = try DentField(grid,source,reactions:true)
        if let handle, !field.handles.indices.contains(handle) { throw StudioError("Invalid contact handle.") }
        let eligible = AnchorStudy.eligible(field,project:source,handle:handle)
        let selected = try AnchorStudy.select(eligible,vertex:vertex)
        let groups = Dictionary(grouping:eligible,by:\.handle)
        let used = Set(selected.map { $0.binding.vertex })
        let points = grid.body.points
        var rows = [Row]()
        progress?(0,selected.count)
        for site in selected {
            try Task.checkCancellation()
            let initial = points[site.binding.vertex], id = site.handle
            let middle = (initial+points[field.handles[id].vertex])*0.5
            // Choose by geometry alone, before fitting forces. No handle
            // vertex, coincident site or other calibration may be held out.
            let candidates = groups[id,default:[]].filter {
                $0.distance > 0 && !used.contains($0.binding.vertex) && points[$0.binding.vertex] != initial
            }
            let other = candidates.min {
                simd_distance_squared(middle,points[$0.binding.vertex]) < simd_distance_squared(middle,points[$1.binding.vertex])
            }
            rows.append(try Self.measure(site:site,holdout:other,field:field,grid:grid,project:source))
            progress?(rows.count,selected.count)
        }
        let covered = Set(selected.map(\.handle))
        let missing = vertex == nil && handle == nil ? field.handles.indices.filter { !covered.contains($0) } : []
        let blocked = rows.filter { $0.maxDepthMM == 0 }.map(\.vertex)
        let controls = rows.filter { $0.holdoutVertex != nil }.count
        self.project = source
        report = Report(handleCount:field.handles.count,unrepresentedHandles:missing,rows:rows,
                        calibrated:Summary(rows.flatMap(\.checks),sites:rows.count),
                        untrained:Summary(rows.flatMap(\.holdoutChecks),sites:controls),
                        blockedVertices:blocked,restrictedVertices:rows.filter { $0.maxDepthMM == 16 }.map(\.vertex),
                        exportable:!rows.isEmpty && blocked.isEmpty)
    }

    static func limit(_ checks: [Check]) -> Int {
        guard checks.map(\.depthMM) == depths,
              checks.allSatisfy({ $0.extrapolated || $0.profilePassed }) else { return 0 }
        return checks.allSatisfy(\.profilePassed) ? 20 : 16
    }

    private static func measure(site: AnchorStudy.Site, holdout: AnchorStudy.Site?, field: DentField,
                                grid: Lattice, project: Project) throws -> Row {
        let binding = site.binding, v = binding.vertex
        let offset = holdout.map { 1000*simd_distance(grid.body.points[v],grid.body.points[$0.binding.vertex]) }
        do {
            let compliance = try grid.pointCompliance(binding,project)
            let profile = try AnchorStudy.Profile(grid:grid,project:project,site:binding,compliance:compliance)
            func checks(at point: DentField.Handle) throws -> [Check] {
                try depths.map { mm in
                    try Task.checkCancellation()
                    let depth = Float(mm)/1000
                    let request = DentContact(position:grid.body.points[point.vertex],normal:point.normal,depth:depth)
                    let nearest = try field.reactions([request],angle:0,mesh:false).reactions[0]
                    guard nearest.handle == site.handle else { throw StudioError("Lost the anchor contact.") }
                    // The held-out vertex never contributes compliance, a knot
                    // or a tuning depth. Deliberately copy the same load curve.
                    let predicted = profile.force(depth:depth,compliance:compliance)
                    guard predicted.isFinite && predicted >= 0 else { throw StudioError("Invalid fixed-site force.") }
                    do {
                        let reference = try HeldPointReference(grid,project,handle:point,depth:depth)
                        return Check(depthMM:mm,nearest:nearest.newtons,profile:predicted,reference:reference,issue:nil)
                    } catch is CancellationError { throw CancellationError() }
                    catch {
                        return Check(depthMM:mm,nearest:nearest.newtons,profile:predicted,reference:nil,
                                     issue:error.localizedDescription)
                    }
                }
            }
            let fixed = try checks(at:binding)
            let control = try holdout.map { try checks(at:$0.binding) } ?? []
            return Row(vertex:v,handle:site.handle,restNormal:binding.normal,offsetMM:1000*site.distance,
                       metersPerNewton:compliance,force8MM:profile.force8MM,force16MM:profile.force16MM,checks:fixed,
                       holdoutVertex:holdout?.binding.vertex,holdoutDistanceMM:offset,holdoutChecks:control,
                       maxDepthMM:limit(fixed),issue:nil)
        } catch is CancellationError { throw CancellationError() }
        catch {
            return Row(vertex:v,handle:site.handle,restNormal:binding.normal,offsetMM:1000*site.distance,
                       metersPerNewton:nil,force8MM:nil,force16MM:nil,checks:[],holdoutVertex:holdout?.binding.vertex,
                       holdoutDistanceMM:offset,holdoutChecks:[],maxDepthMM:0,issue:error.localizedDescription)
        }
    }

    public func json() throws -> Data {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys,.prettyPrinted,.withoutEscapingSlashes]
        return try encoder.encode(report)
    }

    static func run(_ project: Project, options: [String]) throws -> String {
        var args = options.makeIterator(), seen = Set<String>()
        var vertex: Int?, handle: Int?, target: URL?
        while let option = args.next() {
            guard seen.insert(option).inserted, let value = args.next() else { throw StudioError(Engine.help) }
            if option == "--out" {
                guard !value.isEmpty && !value.hasPrefix("--") else { throw StudioError(Engine.help) }
                target = URL(fileURLWithPath:value,isDirectory:true)
            } else {
                guard let n = Int(value), n >= 0 else { throw StudioError(Engine.help) }
                switch option {
                case "--vertex": vertex = n
                case "--handle": handle = n
                default: throw StudioError(Engine.help)
                }
            }
        }
        if let target, FileManager.default.fileExists(atPath:target.path) {
            throw StudioError("Choose a new folder for the point load files.")
        }
        let study = try Self(project:project,vertex:vertex,handle:handle)
        if let target { try study.export(to:target) }
        return String(decoding:try study.json(),as:UTF8.self)
    }
}

extension PointLoadStudy {
    /// NSKA binds the exact v4 bytes and a small sorted list of fixed sites.
    /// The hash is a pairing and corruption check, not an authenticity token.
    private func packed(for model: Data) throws -> Data {
        guard report.exportable, report.rows.count <= min(256,report.handleCount),
              UInt32(exactly:model.count) != nil else { throw StudioError("Point load calibration failed.") }
        var header = Data("NSKA".utf8), payload = Data()
        func hash(_ bytes: Data, initial: UInt64 = 14695981039346656037) -> UInt64 {
            bytes.reduce(initial) { ($0 ^ UInt64($1)) &* 1099511628211 }
        }
        func appendDigest(_ x: UInt64) {
            header.integer(Int(x & 0xffffffff))
            header.integer(Int(x >> 32))
        }
        header.integer(1)
        header.integer(model.count)
        header.integer(report.rows.count)
        appendDigest(hash(model))
        for row in report.rows.sorted(by:{ $0.vertex < $1.vertex }) {
            guard let c = row.metersPerNewton, let f8 = row.force8MM, let f16 = row.force16MM,
                  c.isFinite, c > 0, f16.isFinite, f16 > f8, f8 > 0.003/c,
                  [16,20].contains(row.maxDepthMM), (0..<report.handleCount).contains(row.handle),
                  abs(simd_length_squared(row.restNormal)-1) < 0.001 else {
                throw StudioError("Invalid fixed-site force.")
            }
            payload.integer(row.vertex)
            payload.integer(row.handle)
            payload.floats([row.restNormal.x,row.restNormal.y,row.restNormal.z,c,f8,f16])
            payload.integer(row.maxDepthMM)
        }
        appendDigest(hash(payload,initial:hash(header)))
        header.append(payload)
        return header
    }

    /// Independent posed vectors for checking host readers, including the fit
    /// knots, exact limits and both ends of the allowed angle interval.
    private func vectors(_ body: Body) throws -> Data {
        var csv = "vertex,depthM,angleRad,fx,fy,fz\n"
        let angles: [Float] = [0,1.2,Engine.radians(project),2.3561945]
        for row in report.rows {
            try Task.checkCancellation()
            guard let c = row.metersPerNewton, let f8 = row.force8MM, let f16 = row.force16MM else {
                throw StudioError("Point load calibration failed.")
            }
            var loads: [Int:Float] = [0:0,3:0.003/c,8:f8,16:f16]
            for check in row.checks where check.depthMM <= row.maxDepthMM { loads[check.depthMM] = check.profileN }
            for angle in angles {
                let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
                let normal = bend.blended(body.weights[row.vertex]).act(row.restNormal)
                for (mm,load) in loads.sorted(by:{ $0.key < $1.key }) {
                    let force = normal * load
                    let values = [Float(mm)/1000,angle,force.x,force.y,force.z]
                    csv += "\(row.vertex)," + values.map { String($0) }.joined(separator:",") + "\n"
                }
            }
        }
        return Data(csv.utf8)
    }

    /// A 60 Hz sequence through all 135 degrees. These undented positions
    /// come directly from the trainer, independently of the portable reader.
    private func poseVectors(_ body: Body, model: Correctives) throws -> Data {
        var csv = "tick,angleRad,vertex,x,y,z,nx,ny,nz,depthM,fx,fy,fz,other,otherX,otherY,otherZ\n"
        var state = Dynamics.State()
        for tick in 0...27 {
            try Task.checkCancellation()
            let angle = Float(tick*5)*Float.pi/180
            let temporal = model.dynamics?.offset(angle:angle,state:&state)
            let positions = body.pose(angle:angle,dq:true,correction:model.predict(angle:angle,offset:temporal))
            let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
            for row in report.rows {
                guard let check = row.checks.first(where:{ $0.depthMM == 10 }) else {
                    throw StudioError("Point load calibration failed.")
                }
                let position = positions[row.vertex]
                let normal = bend.blended(body.weights[row.vertex]).act(row.restNormal)
                let force = normal*check.profileN
                let other = row.holdoutVertex.map { positions[$0] } ?? .zero
                let values = [position.x,position.y,position.z,normal.x,normal.y,normal.z,
                              0.010,force.x,force.y,force.z]
                guard values.allSatisfy({ $0.isFinite }), other.x.isFinite, other.y.isFinite, other.z.isFinite else {
                    throw StudioError("Invalid point load pose.")
                }
                csv += "\(tick),\(angle),\(row.vertex)," + values.map { String($0) }.joined(separator:",")
                csv += ",\(row.holdoutVertex ?? -1),\(other.x),\(other.y),\(other.z)\n"
            }
        }
        return Data(csv.utf8)
    }

    /// Publish only a complete, validated selection. An unsupported vertex is
    /// never silently dropped or redirected to a different calibration.
    public func export(to url: URL) throws {
        guard report.exportable else { throw StudioError("Point load calibration failed.") }
        let fm = FileManager.default
        guard !fm.fileExists(atPath:url.path) else { throw StudioError("Choose a new folder for the point load files.") }
        let (grid,trained) = try Engine.cache.read(project,train:true)
        guard let trained else { throw StudioError("Training did not produce a model.") }
        let model = try DentCoupling(grid:grid,project:project).pack(trained)
        let anchors = try packed(for:model)
        let stage = url.deletingLastPathComponent().appendingPathComponent(".points-\(UUID().uuidString)",isDirectory:true)
        try fm.createDirectory(at:stage,withIntermediateDirectories:false)
        do {
            try model.write(to:stage.appendingPathComponent("Skin.nskinmodel"))
            try anchors.write(to:stage.appendingPathComponent("Skin.nskinanchors"))
            try vectors(grid.body).write(to:stage.appendingPathComponent("PointLoads.csv"))
            try poseVectors(grid.body,model:trained).write(to:stage.appendingPathComponent("PointPoses.csv"))
            try json().write(to:stage.appendingPathComponent("PointLoads.json"))
            try Task.checkCancellation()
            try fm.moveItem(at:stage,to:url)
        } catch {
            try? fm.removeItem(at:stage)
            throw error
        }
    }
}

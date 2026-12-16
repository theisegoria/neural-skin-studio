import Foundation
import simd

/// Evaluate the normal load at a real mesh vertex between selected handles.
/// Linear compliance uses the fixed 3 mm mode scale. The optional nonlinear
/// profile additionally fits 8 and 16 mm loads and marks both as training depths.
enum AnchorStudy {
    struct Site: Sendable {
        let handle: Int
        let binding: DentField.Handle
        let distance: Float
    }

    /// Fixed-site, piecewise linear force fit. The last segment extrapolates
    /// at most 4 mm. Refuse a fit whose sampled force decreases with depth.
    struct Profile: Codable {
        let force8MM, force16MM: Float

        init(grid:Lattice,project:Project,site:DentField.Handle,compliance:Float) throws {
            func sample(_ depth:Float) throws -> Float {
                let fit = try HeldPointReference(grid,project,handle:site,depth:depth)
                guard fit.newtons > 0,fit.residual <= 0.001,fit.minimumDeterminant > 0 else {
                    throw StudioError("The nonlinear point profile failed its equilibrium check.")
                }
                return Float(fit.newtons)
            }
            force8MM = try sample(0.008)
            force16MM = try sample(0.016)
            guard force16MM.isFinite,force16MM > force8MM,force8MM > 0.003/compliance else {
                throw StudioError("The point profile is not strictly increasing.")
            }
        }

        func force(depth:Float,compliance:Float) -> Float {
            if depth <= 0.003 { return depth/compliance }
            if depth <= 0.008 {
                let first: Float = 0.003/compliance
                return first+(force8MM-first)*((depth-0.003)/0.005)
            }
            return force8MM+(force16MM-force8MM)*((depth-0.008)/0.008)
        }
    }

    struct Result: Codable {
        let vertex, handle: Int
        let restNormal: Point
        let offsetMM, jointDistanceMM: Float
        let metersPerNewton: Float
        let nearestN, calibratedN, referenceN: Double
        let nearestError, calibratedError, residual: Double
        let minimumDeterminant: Float
        let validReference, nearestPassed, calibratedPassed: Bool
        let profile: Profile?
        let fittedN, fittedError: Double?
        let fittedPassed: Bool?
    }

    struct Report: Codable {
        let depthMM, handleCount, total, nearestPassed, calibratedPassed: Int
        let fittedPassed: Int?
        let trainingDepth: Bool?
        let uncoveredHandles: [Int]
        let results: [Result]
    }

    static func eligible(_ field: DentField,project: Project,handle: Int? = nil,vertex: Int? = nil) -> [Site] {
        let body = field.body, normals = DentField.surfaceNormals(body)
        let region = Int(project["dentRegion"])
        var available = [Site]()
        for i in body.points.indices where vertex == nil || vertex == i {
            if (region == 1 && body.weights[i] >= 0.5) || (region == 2 && body.weights[i] < 0.5) { continue }
            let c = DentContact(position:body.points[i],normal:normals[i],depth:0.003)
            guard let id = field.handle(for:c),handle == nil || handle == id else { continue }
            let other = field.handles[id].vertex
            let d = simd_distance(body.points[i],body.points[other])
            available.append(Site(handle:id,binding:.init(vertex:i,normal:normals[i]),distance:d))
        }
        return available
    }

    static func sites(_ field: DentField,project:Project,handle:Int?,vertex:Int?) throws -> [Site] {
        try select(eligible(field,project:project,handle:handle,vertex:vertex),vertex:vertex)
    }

    static func select(_ available: [Site],vertex: Int?) throws -> [Site] {
        var best = [Int:Site]()
        for site in available {
            guard vertex.map({ site.binding.vertex == $0 }) ?? (site.distance > 0),
                  site.distance > (best[site.handle]?.distance ?? -1) else { continue }
            best[site.handle] = site
        }
        guard !best.isEmpty else { throw StudioError("No eligible point at this vertex or handle. Check the dent region and joint exclusion.") }
        return best.values.sorted { $0.handle < $1.handle }
    }

    static func run(grid:Lattice,project:Project,field:DentField,depthMM:Int,
                    handle:Int?,vertex:Int?,vectors:URL?,profile:Bool) throws -> String {
        let sites = try sites(field,project:project,handle:handle,vertex:vertex)
        let angle = Engine.radians(project), depth = Float(depthMM)/1000
        let body = grid.body
        let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
        var rows = [Result]()
        var csv = "vertex,handle,nx,ny,nz,metersPerNewton,force8MM,force16MM,depthM,angleRad,nearestN,selectedN,fx,fy,fz\n"
        for site in sites {
            try Task.checkCancellation()
            let h = site.binding, v = h.vertex
            let contact = DentContact(position:body.points[v],normal:h.normal,depth:depth)
            let nearest = try field.reactions([contact],angle:angle,mesh:false).reactions[0]
            guard nearest.handle == site.handle else { throw StudioError("Lost the anchor contact.") }
            let compliance = try grid.pointCompliance(h,project)
            let load = depth/compliance
            let curve = profile ? try Profile(grid:grid,project:project,site:h,compliance:compliance) : nil
            let fitted = curve?.force(depth:depth,compliance:compliance)
            let selected = fitted ?? load
            let force = bend.blended(body.weights[v]).act(h.normal)*selected
            let reference = try HeldPointReference(grid,project,handle:h,depth:depth)
            let target = reference.newtons
            let valid = target > 0 && reference.residual <= 0.001 && reference.minimumDeterminant > 0
            let before = abs(Double(nearest.newtons)-target)/max(1e-9,abs(target))
            let after = abs(Double(load)-target)/max(1e-9,abs(target))
            let fittedError = fitted.map { abs(Double($0)-target)/max(1e-9,abs(target)) }
            rows.append(Result(vertex:v,handle:site.handle,restNormal:h.normal,offsetMM:site.distance*1000,
                               jointDistanceMM:simd_distance(body.points[v],body.pivot)*1000,
                               metersPerNewton:compliance,nearestN:Double(nearest.newtons),calibratedN:Double(load),
                               referenceN:target,nearestError:before,calibratedError:after,
                               residual:reference.residual,minimumDeterminant:reference.minimumDeterminant,
                               validReference:valid,nearestPassed:valid && before <= 0.2,calibratedPassed:valid && after <= 0.2,
                               profile:curve,fittedN:fitted.map(Double.init),fittedError:fittedError,
                               fittedPassed:fittedError.map { valid && $0 <= 0.2 }))
            if vectors != nil {
                let numbers = [h.normal.x,h.normal.y,h.normal.z,compliance,curve?.force8MM ?? 0,
                               curve?.force16MM ?? 0,depth,angle,nearest.newtons,selected,force.x,force.y,force.z]
                csv += "\(v),\(site.handle)," + numbers.map { String($0) }.joined(separator:",") + "\n"
            }
        }
        let covered = Set(sites.map(\.handle))
        let missing = vertex != nil || handle != nil ? [] : field.handles.indices.filter { !covered.contains($0) }
        let report = Report(depthMM:depthMM,handleCount:field.handles.count,total:rows.count,
                            nearestPassed:rows.filter(\.nearestPassed).count,
                            calibratedPassed:rows.filter(\.calibratedPassed).count,
                            fittedPassed:profile ? rows.filter { $0.fittedPassed == true }.count : nil,
                            trainingDepth:profile ? [8,16].contains(depthMM) : nil,
                            uncoveredHandles:missing,results:rows)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        let data = try encoder.encode(report)
        if let vectors { try Data(csv.utf8).write(to:vectors,options:.withoutOverwriting) }
        return String(decoding:data,as:UTF8.self)
    }
}

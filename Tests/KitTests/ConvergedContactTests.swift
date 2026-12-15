import Foundation
import Testing
import simd
@testable import StudioKit

@Test func tissueContactEnergyAndForcesAgreeThroughARejectedTrial() {
    typealias V = SIMD3<Double>
    let rest = [Point.zero,Point(0.03,0,0),Point(0,0.01,0)]
    var contact = TissueContact(nodes:rest,spacing:0.01,young:30000)
    var p = [V.zero,V(0.005,0,0),V(0,0.001,0)]
    func evaluate(_ points: [V]) -> (Double,[V]) {
        var g = [V](repeating:.zero,count:points.count), d = [Double](repeating:0,count:points.count)
        let e = contact.evaluate(points,gradient:&g,diagonal:&d)
        return (e,g)
    }
    // The third point is a rest neighbour of the first. Keep it away from
    // the second point to isolate the one nonlocal pair.
    p[2] = V(-0.005,0,0)
    let (energy,gradient) = evaluate(p)
    #expect(contact.active == 1 && energy > 0)
    #expect(gradient[0] == -gradient[1] && gradient[2] == .zero)
    var plus = p, minus = p
    plus[1].x += 1e-7
    minus[1].x -= 1e-7
    let finite = (evaluate(plus).0-evaluate(minus).0)/2e-7
    #expect(abs(gradient[1].x-finite) < 1e-6)
    contact.update(p)
    let held = evaluate(p)
    #expect(held.1[0].x > gradient[0].x)
    _ = evaluate(rest.map { V($0) })
    #expect(contact.active == 0)
    #expect(evaluate(p).0 == held.0)
    p[1] = p[0]
    #expect(evaluate(p).0.isFinite)
}

@Test func convergedSelfContactResolvesAFoldAndReportsTheBudget() throws {
    var project = Project()
    project["selfContact"] = 1
    let grid = try Lattice(Body.demo(),spacing:0.03,project:project)
    let angle: Float = 2.3
    let limited = try Engine.solveConverged(grid,project,angle,options:.init(maximumEvaluations:1)).1
    #expect(!limited.converged)
    let exact = try Engine.solveConverged(grid,project,angle,options:.init(volumePenalty:VolumePenalty()))
    print("Tissue contact at flexion",limited,exact.1)
    #expect(exact.0.contact == nil)
    #expect(exact.1.converged && exact.1.relativeResidual <= 1e-4)
    #expect(exact.1.invertedTetrahedra == 0 && exact.1.minimumVolumeRatio > 0)
    #expect((exact.1.selfContactPairs ?? 0) > 0)
    #expect((exact.1.maximumSelfPenetrationMeters ?? 1) <= 5e-5)
    #expect(exact.1.maximumPenetrationMeters == exact.1.maximumSelfPenetrationMeters)
}

@Test func volumePenaltyChecksDerivativesAndExtremeFlexion() throws {
    let penalty = VolumePenalty()
    for j in [-0.4,0,0.02,0.05,0.08,0.16,0.195,0.2,0.7,1] {
        let h = 1e-7, k = 1200.0
        let finite = (penalty.response(j+h,modulus:k).density-penalty.response(j-h,modulus:k).density)/(2*h)
        let response = penalty.response(j,modulus:k)
        #expect(abs(response.derivative-finite) < 0.001)
        let slope = (penalty.response(j+h,modulus:k).derivative-penalty.response(j-h,modulus:k).derivative)/(2*h)
        #expect(abs(response.curvature-slope) < max(0.01,2e-6*abs(slope)))
        if j >= penalty.threshold { #expect(response.density == 0 && response.derivative == 0) }
    }
    let p = Project()
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    let angle: Float = 2.3
    let original = try Engine.solveConverged(lattice,p,angle).1
    let guarded = try Engine.solveConverged(lattice,p,angle,options:.init(volumePenalty:penalty)).1
    print("Flexion \(angle) rad · unguarded \(original) · guarded \(guarded)")
    #expect(original.invertedTetrahedra > 0 && original.volumePenalty == nil)
    #expect(guarded.converged && guarded.invertedTetrahedra == 0 && guarded.minimumVolumeRatio > 0)
    var bent = p
    bent["bend"] = 132
    let frame = try Engine.stage(bent,page:2,mode:0,time:0,convergedReference:true,volumeGuard:true)
    let report = try #require(frame.reference?.convergence)
    #expect(report.volumePenalty == penalty && report.converged && report.minimumVolumeRatio > 0)
}

@Test func guardedTrainingTargetsStayFreeOfContacts() throws {
    var p = Project()
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    let angle: Float = 0.4
    let plain = try Engine.trainingTarget(lattice,p,angle)
    let defaultSolution = try Engine.solve(lattice,p,angle)
    #expect(plain.report == nil && plain.solution.vertices == defaultSolution.vertices)
    p["guardedTraining"] = 1
    let free = try Engine.trainingTarget(lattice,p,angle)
    p["probe"] = 1
    p.contactCases = [press(lattice,vertex:site(lattice.body),angle:angle,depth:0.012,capsule:true)]
    let loaded = try Engine.trainingTarget(lattice,p,angle)
    #expect(p.colliders.count == 2 && loaded.solution.contact == nil)
    #expect(loaded.solution.correction == free.solution.correction)
    #expect(loaded.report == free.report && loaded.report?.volumePenalty != nil)
    p["selfContact"] = 1
    #expect(throws:StudioError.self) { try Engine.trainingTarget(lattice,p,angle) }
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--guard-volume","--iterations","12"]) }
}

/// Evaluate both models against exactly the same held-out, guarded reference.
/// The larger study is opt-in because it evaluates four rigs and 244 distinct poses.
@Test func guardedTrainingStudy() throws {
    guard ProcessInfo.processInfo.environment["SKIN_GUARDED_STUDY"] == "1" else { return }
    for fixture in RigStudy.fixtures() where !fixture.capsules {
        let original = Project()
        var guarded = original
        guarded["guardedTraining"] = 1
        let grid = try Lattice(fixture.body,spacing:0.02,project:guarded)
        let baseline = try Correctives(lattice:grid,project:original)
        let trained = try Correctives(lattice:grid,project:guarded)
        let old = try Engine.evaluate(guarded,lattice:grid,model:baseline)
        let next = try Engine.evaluate(guarded,lattice:grid,model:trained)
        let before = try #require(old["learnedP95Meters"])
        let after = try #require(next["learnedP95Meters"])
        let trainingJ = try #require(next["trainingMinimumVolumeRatio"])
        let heldJ = try #require(next["heldOutMinimumVolumeRatio"])
        print(String(format:"%@ · held-out p95 %.4f to %.4f mm · minimum J training %.4f held-out %.4f",
                     fixture.name,before*1000,after*1000,trainingJ,heldJ))
        #expect(after < before && trainingJ > 0 && heldJ > 0)
        #expect((next["trainingMaximumResidual"] ?? 1) <= 1e-4)
        #expect((next["heldOutMaximumResidual"] ?? 1) <= 1e-4)
        #expect(trained.pack(body:fixture.body).count == baseline.pack(body:fixture.body).count)
    }
}

@Test func solveInspectorExportsTheDisplayedSurfaceWithoutGuides() throws {
    var p = Project()
    p["bend"] = 23
    p["shoulder"] = 41
    p["showLattice"] = 1
    let grid = try Lattice(Body.demo(),spacing:0.02,project:p)
    p.contactCases = [press(grid,vertex:site(grid.body),angle:Engine.radians(p),depth:0.015,capsule:true)]
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:folder) }
    let project = folder.appendingPathComponent("Arm.nskinproject")
    try p.encoded().write(to:project)
    var surfaces = [Data]()
    for study in [false,true] {
        let frame = try Engine.stage(p,page:2,mode:0,time:0,convergedReference:study)
        let snapshot = try #require(frame.reference)
        #expect(abs(snapshot.angleDegrees-23) < 1e-4)
        #expect(snapshot.vertices.count == grid.body.points.count)
        #expect(snapshot.triangles == grid.body.triangles)
        #expect(frame.panes.count == 3)
        let app = folder.appendingPathComponent("app-\(study).obj")
        let cli = folder.appendingPathComponent("cli-\(study).obj")
        try snapshot.writeOBJ(to:app)
        let report = try Engine.run(["solve",project.path,"--out",cli.path] + (study ? ["--converged"] : []))
        let bytes = try Data(contentsOf:app)
        #expect(try bytes == Data(contentsOf:cli))
        surfaces.append(bytes)
        if study {
            let result = try #require(snapshot.convergence)
            #expect(result.converged && result.maximumPenetrationMeters <= 0.00005)
            #expect(result.invertedTetrahedra == 0 && result.minimumVolumeRatio > 0)
            let json = try #require(try JSONSerialization.jsonObject(with:Data(report.utf8)) as? [String:Any])
            let convergence = try #require(json["convergence"] as? [String:Any])
            #expect(convergence["evaluations"] as? Int == result.evaluations)
            #expect(convergence["relativeResidual"] as? Double == result.relativeResidual)
        } else { #expect(snapshot.convergence == nil) }
    }
    #expect(surfaces[0] != surfaces[1])
    p["overlay"] = 1
    p["showLattice"] = 0
    p["shoulder"] = 0
    let overlay = try Engine.stage(p,page:2,mode:0,time:0,convergedReference:true)
    #expect(overlay.panes.count == 1)
    let replay = folder.appendingPathComponent("overlay.obj")
    try #require(overlay.reference).writeOBJ(to:replay)
    #expect(try Data(contentsOf:replay) == surfaces[1])
    p["selfContact"] = 1
    let combined = try Engine.stage(p,page:2,mode:0,time:0,convergedReference:true)
    #expect(combined.reference?.convergence?.selfContactPairs == 0)
}

@Test func solveGuidesFollowCapsulesBoxesAndGridBounds() throws {
    let c = Point(0.5,0.2,-0.1)
    let box = ExternalCollider(name:"Box",kind:.box,center:c,halfSize:Point(0.05,0.1,0.15))
    let grid = ExternalCollider(name:"Grid",kind:.grid,center:c,dimensions:[3,5,7],spacing:0.05,
                                distances:Array(repeating:0.1,count:105))
    let shapes = [box,grid,ExternalCollider(name:"Sphere",kind:.sphere,center:c,radius:0.1)]
        + [Point(0,1,0),Point(0.5,0.2,0.3)].map {
            ExternalCollider(name:"Pad",kind:.capsule,center:c,radius:0.05,end:c+$0)
        }
    for shape in shapes {
        try shape.validate()
        var samples = [Point]()
        shape.drawGuide { a,b in samples += [a,b] }
        let boundary = shape.kind == .grid ? box : shape
        #expect(!samples.isEmpty && samples.allSatisfy { abs(boundary.sample($0).distance) < 1e-5 })
        if shape.kind == .box { #expect(samples.count == 24) }
        if shape.kind == .grid { #expect(samples.count == 192) }
    }
}

/// A probe pressed `depth` metres along the surface normal at one vertex of the posed arm.
private func press(_ lattice: Lattice,vertex: Int,angle: Float,depth: Float,capsule: Bool = false) -> ExternalCollider {
    let body = lattice.body
    let base = body.pose(angle:angle,dq:true)
    let turn = Bend(angle:angle,axis:body.axis,pivot:body.pivot).blended(body.weights[vertex])
    let n = turn.act(DentField.surfaceNormals(body)[vertex])
    if capsule {
        let along = turn.act(Point(1,0,0))*0.025
        let centre = base[vertex]+n*(0.030-depth)
        return ExternalCollider(name:"Probe",kind:.capsule,center:centre-along,radius:0.030,end:centre+along)
    }
    return ExternalCollider(name:"Probe",kind:.sphere,center:base[vertex]+n*(0.035-depth),radius:0.035)
}

/// A vertex on the stationary side, away from the joint and from the end cap.
private func site(_ body: Body) -> Int {
    body.points.indices.filter { body.weights[$0] < 0.01 && abs(body.points[$0].x+0.12) < 0.02 }
        .max { body.points[$0].y < body.points[$1].y }!
}

private func farthest(_ a: Solution,_ b: Solution) -> Float {
    zip(a.vertices,b.vertices).map { simd_distance($0,$1) }.max()!
}

@Test func convergedSolveIsTheLimitOfTheDefaultRelaxation() throws {
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:Project())
    let angle: Float = 0.6
    func relax(_ n: Int,_ colliders: [ExternalCollider]) throws -> Solution {
        try lattice.solve(angle:angle,young:30000,poisson:0.45,gravity:9.81,iterations:n,colliders:colliders)
    }
    // Without colliders the default solver, given enough steps, reaches the same surface.
    let (free,unloaded) = try lattice.solveConverged(angle:angle,young:30000,poisson:0.45,gravity:9.81)
    #expect(unloaded.converged && unloaded.relativeResidual <= 1e-4 && unloaded.multiplierUpdates == 0)
    #expect(unloaded.invertedTetrahedra == 0 && unloaded.minimumVolumeRatio > 0.5)
    #expect(free.contact == nil)
    let short = try relax(12,[]), long = try relax(300,[])
    #expect(farthest(long,free) < 0.0001)
    #expect(farthest(short,free) > 0.0005)
    #expect(abs(long.energy-free.energy) < 1e-3*abs(free.energy))

    // With the plain penalty the converged solve is still that limit, and it keeps
    // the penetration that the default solver cannot remove with more steps.
    let probe = press(lattice,vertex:site(lattice.body),angle:angle,depth:0.010)
    let (penalised,plain) = try lattice.solveConverged(angle:angle,young:30000,poisson:0.45,gravity:9.81,
                                                       colliders:[probe],options:.init(multipliers:false))
    let relaxed = try relax(300,[probe])
    #expect(plain.relativeResidual <= 1e-4 && !plain.converged && plain.multiplierUpdates == 0)
    #expect(plain.maximumPenetrationMeters > 0.0003,"\(plain.maximumPenetrationMeters)")
    #expect(farthest(relaxed,penalised) < 0.0001)
    #expect(abs(Double(relaxed.contact!.maximumPenetrationMeters)-plain.maximumPenetrationMeters) < 0.00005)

    // Multipliers remove it without changing the penalty stiffness.
    let (exact,report) = try lattice.solveConverged(angle:angle,young:30000,poisson:0.45,gravity:9.81,colliders:[probe])
    #expect(report.converged && report.relativeResidual <= 1e-4 && report.multiplierUpdates >= 1)
    #expect(report.maximumPenetrationMeters <= 0.00005 && report.invertedTetrahedra == 0)
    #expect(exact.contact!.maximumPenetrationMeters <= 0.00005 && exact.contact!.activePairs > 0)
    #expect(exact.vertices.allSatisfy { probe.sample($0).distance > -0.00006 })
    let held = simd_length(exact.contact!.reactionNewtons["Probe"]!)
    let soft = simd_length(penalised.contact!.reactionNewtons["Probe"]!)
    #expect(held > soft && held < 2*soft)
    #expect(exact.correction.count == lattice.body.points.count && exact.volume.isFinite)
}

@Test func convergedSolveHandlesCapsulesAndRejectsBadInput() throws {
    let p = Project()
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    let capsule = press(lattice,vertex:site(lattice.body),angle:0.3,depth:0.015,capsule:true)
    var pressed = p
    pressed.contactCases = [capsule]
    let (solution,report) = try Engine.solveConverged(lattice,pressed,0.3)
    #expect(report.converged && report.maximumPenetrationMeters <= 0.00005 && report.minimumVolumeRatio > 0)
    #expect(solution.vertices.allSatisfy { capsule.sample($0).distance > -0.00006 })
    // The double-precision sampler agrees with the Float one for every collider kind.
    let grid = ExternalCollider(name:"Grid",kind:.grid,center:Point(0.01,0.02,0),dimensions:[3,3,3],spacing:0.05,
                                distances:(0..<27).map { $0 == 13 ? -0.01 : 0.02+0.001*Float($0) })
    let box = ExternalCollider(name:"Box",kind:.box,center:Point(0,0.01,0),halfSize:Point(0.03,0.02,0.04))
    for collider in [capsule,grid,box,press(lattice,vertex:0,angle:0,depth:0.01)] {
        for point in [Point(0.012,0.031,0.004),Point(-0.02,0.005,-0.013),Point(0.2,0.3,-0.1),capsule.center+Point(0.004,0.003,0)] {
            let a = collider.sample(point), b = collider.sample(precise:SIMD3<Double>(point))
            #expect(a.distance == Float(b.distance) || abs(Double(a.distance)-b.distance) < 1e-6)
            if a.distance.isFinite { #expect(simd_distance(a.gradient,Point(b.gradient)) < 1e-3) }
        }
    }
    var folded = pressed
    folded["selfContact"] = 1
    let combined = try Engine.solveConverged(lattice,folded,0.3)
    #expect(combined.1.converged && combined.1.selfContactPairs == 0)
    #expect(combined.0.vertices == solution.vertices)
    #expect(throws: StudioError.self) {
        try lattice.solveConverged(angle:0,young:30000,poisson:0.45,gravity:0,options:.init(residual:0))
    }
    // An exhausted budget is reported, not thrown.
    let (_,cut) = try lattice.solveConverged(angle:0.3,young:30000,poisson:0.45,gravity:9.81,colliders:[capsule],
                                             options:.init(maximumEvaluations:5))
    #expect(!cut.converged && cut.relativeResidual > 1e-4)
}

@Test func solveCommandOffersTheConvergedReference() throws {
    let root = FileManager.default.temporaryDirectory.appendingPathComponent("converged-"+UUID().uuidString)
    try FileManager.default.createDirectory(at:root,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:root) }
    var p = Project()
    p["bend"] = 30
    p["probe"] = 1
    let project = root.appendingPathComponent("press.nskinproject"), plain = root.appendingPathComponent("plain.obj")
    let exact = root.appendingPathComponent("exact.obj")
    try p.encoded().write(to:project)
    struct Output: Decodable {
        struct Contact: Decodable { let maximumPenetrationMeters: Float; let activePairs: Int }
        struct Convergence: Decodable { let converged: Bool; let relativeResidual, maximumPenetrationMeters: Double }
        let contact: Contact
        let convergence: Convergence
    }
    let before = try Engine.run(["solve",project.path,"--out",plain.path])
    let text = try Engine.run(["solve",project.path,"--out",exact.path,"--converged"])
    let output = try JSONDecoder().decode(Output.self,from:Data(text.utf8))
    #expect(output.convergence.converged && output.convergence.relativeResidual <= 1e-4)
    #expect(output.contact.activePairs > 0 && output.contact.maximumPenetrationMeters <= 0.00005)
    #expect(!text.contains("volumePenalty"))
    let combined = try Engine.run(["solve",project.path,"--out",exact.path,"--converged","--self-contact"])
    #expect(combined.contains("maximumSelfPenetrationMeters") && combined.contains("selfContactPairs"))
    #expect(throws:StudioError.self) {
        try Engine.run(["solve",project.path,"--out",exact.path,"--converged","--guard-volume"])
    }
    let guarded = try Engine.run(["solve",project.path,"--out",exact.path,"--guard-volume"])
    #expect(guarded.contains("continued-logarithm"))
    let guardedOutput = try JSONDecoder().decode(Output.self,from:Data(guarded.utf8))
    #expect(guardedOutput.convergence.converged && guardedOutput.contact.activePairs > 0)
    #expect(throws:StudioError.self) {
        try Engine.run(["train",project.path,"--out",root.appendingPathComponent("fold.nskinmodel").path,
                        "--guard-volume","--self-contact"])
    }
    #expect(!FileManager.default.fileExists(atPath:root.appendingPathComponent("fold.nskinmodel").path))
    // The default command and its report are unchanged by the option existing.
    #expect(try Engine.run(["solve",project.path,"--out",plain.path]) == before && !before.contains("convergence"))
    #expect(try String(contentsOf:exact,encoding:.utf8) != String(contentsOf:plain,encoding:.utf8))
    #expect(throws: StudioError.self) { try Engine.run(["solve",project.path,"--out",exact.path,"--exact"]) }
}

/// SKIN_CONTACT_CONVERGED=1 with `-c release` prints the measurements behind the documented
/// tables: what the default relaxation leaves at each step count and what the converged solve does.
@Test func convergedContactDiagnosis() throws {
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGED"] == "1" else { return }
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:Project())
    let body = lattice.body
    // The stationary side from above, the same place from below, and the moving side.
    let under = body.points.indices.filter { body.weights[$0] < 0.01 && abs(body.points[$0].x+0.12) < 0.02 }
        .min { body.points[$0].y < body.points[$1].y }!
    let moving = body.points.indices.filter { body.weights[$0] > 0.99 }
        .min { abs(body.points[$0].x-0.12)-body.points[$0].y < abs(body.points[$1].x-0.12)-body.points[$1].y }!
    func relax(_ angle: Float,_ n: Int,_ colliders: [ExternalCollider]) throws -> Solution {
        try lattice.solve(angle:angle,young:30000,poisson:0.45,gravity:9.81,iterations:n,colliders:colliders)
    }
    for (place,vertex) in [("stationary, above",site(body)),("stationary, below",under),("moving, above",moving)] {
      for depth: Float in [0.005,0.010,0.015,0.020] {
        let angle: Float = 0.6
        let probe = press(lattice,vertex:vertex,angle:angle,depth:depth)
        let (penalised,plain) = try lattice.solveConverged(angle:angle,young:30000,poisson:0.45,gravity:9.81,
                                                           colliders:[probe],options:.init(multipliers:false))
        let start = Date()
        let (exact,report) = try lattice.solveConverged(angle:angle,young:30000,poisson:0.45,gravity:9.81,colliders:[probe])
        let seconds = -start.timeIntervalSinceNow
        var line = String(format:"%@, press %.0f mm |",place,depth*1000)
        for n in [12,80,500,3000] {
            let s = try relax(angle,n,[probe])
            line += String(format:" %d steps: %.3f mm in, %.3f mm from penalty minimum |",n,
                           1000*s.contact!.maximumPenetrationMeters,1000*farthest(s,penalised))
            if n >= 500 { #expect(farthest(s,penalised) < 0.00005) }
        }
        line += String(format:" penalty minimum: %.3f mm in, residual %.1e | multipliers: %.3f mm in, residual %.1e, %d updates, %d evaluations, min J %.3f, %.3f s, %.3f mm from penalty minimum",
                       1000*plain.maximumPenetrationMeters,plain.relativeResidual,1000*report.maximumPenetrationMeters,
                       report.relativeResidual,report.multiplierUpdates,report.evaluations,report.minimumVolumeRatio,seconds,
                       1000*farthest(exact,penalised))
        print(line)
        #expect(report.converged && plain.relativeResidual <= 1e-4)
        #expect(plain.maximumPenetrationMeters > 5*report.maximumPenetrationMeters)
      }
    }
    for angle: Float in [0,0.6,1.2,1.8,2.3] {
        let (free,report) = try lattice.solveConverged(angle:angle,young:30000,poisson:0.45,gravity:9.81)
        let gaps = try [12,80,500].map { 1000*farthest(try relax(angle,$0,[]),free) }
        print(String(format:"flexion %.1f rad, no collider | 12 steps %.2f mm, 80 steps %.2f mm, 500 steps %.3f mm from the converged surface | min J %.3f, %d inverted",
                     angle,gaps[0],gaps[1],gaps[2],report.minimumVolumeRatio,report.invertedTetrahedra))
        #expect(report.converged)
    }
}

@Test func elasticDentsMoveTheContactPatchTowardTheGuardedReference() throws {
    var p = Project()
    p["elasticDents"] = 1
    let body = Body.demo(), angle: Float = 0.6
    let lattice = try Lattice(body,spacing:0.02,project:p)
    let options = ConvergedContactOptions(volumePenalty:VolumePenalty())
    let (free,unloaded) = try Engine.solveConverged(lattice,p,angle,options:options)
    let field = try DentField(lattice,p)
    #expect(unloaded.converged)
    let undented = body.pose(angle:angle,dq:true,correction:free.correction)
    #expect(try field.pose(angle,free.correction,[]).0 == undented)
    for capsule in [false,true] {
        let probe = press(lattice,vertex:site(body),angle:angle,depth:0.018,capsule:capsule)
        p.contactCases = [probe]
        let (reference,report) = try Engine.solveConverged(lattice,p,angle,options:options)
        try #require(report.converged && report.minimumVolumeRatio > 0)
        let legacy = try field.pose(angle,free.correction,[probe],useElastic:false)
        let elastic = try field.pose(angle,free.correction,[probe])
        #expect(elastic.1.patchPairs == legacy.1.patchPairs && elastic.1.active == 1)
        let inside = undented.indices.filter { probe.sample(undented[$0]).distance < 0 }
        try #require(!inside.isEmpty)
        func error(_ points: [Point]) -> Float {
            let distances = inside.map { simd_distance(reference.vertices[$0],points[$0]) }.sorted()
            return distances[distances.count*95/100]
        }
        let before = error(legacy.0), after = error(elastic.0)
        print("18 mm",probe.kind,"p95 in mm",before*1000,after*1000)
        #expect(after < before && after < 0.003)
        #expect(elastic.1.displacement.allSatisfy { simd_length($0).isFinite && simd_length($0) <= 0.020001 })
    }
    let box = ExternalCollider(name:"Box",kind:.box,center:undented[site(body)],halfSize:Point(repeating:0.015))
    let unsupported = try field.pose(angle,free.correction,[box])
    #expect(unsupported.1.patchPairs == 0)
    #expect(try unsupported.0 == field.pose(angle,free.correction,[box],refine:false).0)
}

@Test func elasticPreviewOBJMatchesTheCLIWithoutGuides() throws {
    var p = Project()
    p["dents"] = 1
    p["showHandles"] = 1
    p["shoulder"] = 24
    p["bend"] = 57
    let lattice = try Lattice(Body.demo(),spacing:0.02,project:p)
    p.contactCases = [press(lattice,vertex:site(lattice.body),angle:Engine.radians(p),depth:0.017,capsule:true)]
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:folder) }
    let project = folder.appendingPathComponent("before.nskinproject")
    let cli = folder.appendingPathComponent("cli.obj"), app = folder.appendingPathComponent("app.obj")
    try p.encoded().write(to:project)
    let legacy = try Engine.stage(p,page:4,mode:0,time:0)
    p["elasticDents"] = 1
    let restored = try Project.read(p.encoded())
    let refined = try Engine.stage(restored,page:4,mode:0,time:0)
    let snapshot = try #require(refined.reference)
    #expect(legacy.reference?.vertices != snapshot.vertices)
    #expect(refined.metrics.contains { $0.0 == "Contact method" && $0.1 == "Elastic" })
    #expect(refined.metrics.contains { $0.0 == "Dent volume / rest" })
    #expect(snapshot.vertices.count == lattice.body.points.count && snapshot.triangles == lattice.body.triangles)
    try snapshot.writeOBJ(to:app)
    _ = try Engine.run(["dent",project.path,"--out",cli.path,"--elastic-dents"])
    #expect(try Data(contentsOf:app) == Data(contentsOf:cli))
    #expect(throws:StudioError.self) { try Engine.run(["train",project.path,"--out",cli.path,"--elastic-dents"]) }
}

@Test func posedElasticInterpolationAndBoundedPatch() throws {
    let samples = (0..<17).map { [Point(Float($0),-1,0)] }
    let poses = try LatticePoses(frames:samples,nodes:1)
    #expect(poses.sample(0) == samples[0])
    #expect(abs(poses.sample(0.75 * .pi)[0].x-16) < 1e-5)
    #expect(abs(poses.sample(0.75 * .pi/32)[0].x-0.5) < 1e-6)
    #expect(throws:StudioError.self) { try LatticePoses(frames:Array(samples.dropLast()),nodes:1) }
    #expect(throws:StudioError.self) { try LatticePoses(frames:samples,nodes:2) }
    var invalid = samples
    invalid[3][0].x = .nan
    #expect(throws:StudioError.self) { try LatticePoses(frames:invalid,nodes:1) }
    invalid[3][0].x = 4097
    #expect(throws:StudioError.self) { try LatticePoses(frames:invalid,nodes:1) }

    var p = Project()
    p.enablePosedDents()
    let body = Body.demo(), angle: Float = 0.6
    let grid = try Lattice(body,spacing:0.02,project:p)
    let field = try DentField(grid,p)
    let frames = (0..<17).map { frame -> [Point] in
        let bend = Bend(angle:Float(frame)*0.75 * .pi/16,axis:body.axis,pivot:body.pivot)
        return grid.nodes.indices.map { bend.apply(grid.nodes[$0],weight:grid.weights[$0],dq:true) }
    }
    let training = try LatticePoses(frames:frames,nodes:grid.nodes.count)
    let zero = Array(repeating:Point.zero,count:body.points.count)
    let base = body.pose(angle:angle,dq:true,correction:zero)
    let empty = try field.pose(angle,zero,[],latticePoses:training)
    #expect(empty.0 == base && empty.1.displacement == zero)
    let highest = try #require(base.max(by:{ $0.y < $1.y }))
    let separated = ExternalCollider(name:"Near",kind:.sphere,center:highest+Point(0,0.035,0),radius:0.03)
    let clear = try field.pose(angle,zero,[separated],latticePoses:training)
    #expect(clear.0 == base && clear.1.active == 0 && clear.1.patchPairs == 0)
    let capsule = press(grid,vertex:site(body),angle:angle,depth:0.018,capsule:true)
    let sphere = press(grid,vertex:site(body),angle:angle,depth:0.020)
    let pressed = try field.pose(angle,zero,[sphere,sphere,capsule],latticePoses:training)
    #expect(pressed.1.active > 0 && pressed.1.merged > 0 && pressed.1.patchPairs > 0)
    #expect(pressed.1.displacement.allSatisfy { simd_length($0) <= 0.020001 })
    #expect(pressed.1.displacement.contains { simd_length($0) > 0.01 })
    #expect(throws:StudioError.self) { try field.pose(angle,zero,[sphere],latticePoses:poses) }
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--posed-dents","--converged"]) }
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--posed-dents","--iterations","2"]) }
}

@Test func foldWarningRequiresOneDeepProbeAcrossTheHinge() throws {
    var p = Project()
    p.enableFoldCheck()
    let body = Body.demo(), grid = try Lattice(body,spacing:0.02,project:p)
    let patch = ElasticPatch(grid,p)
    let sphere = ExternalCollider(name:"S",kind:.sphere,center:.zero,radius:0.035)
    let capsule = ExternalCollider(name:"C",kind:.capsule,center:Point(0,0,-0.01),
                                   radius:0.035,end:Point(0,0,0.01))
    let left = 0, right = body.points.count-1
    var base = Array(repeating:Point(1,0,0),count:body.points.count)
    base[left] = Point(0.008,0,0)
    base[1] = Point(-0.03,0,0)
    #expect(patch.foldedProbes([sphere,capsule],base).isEmpty)
    base[right] = Point(0.022,0,0)
    let folded = patch.foldedProbes([sphere,capsule],base)
    #expect(folded.count == 2)
    base[left] = Point(0.018,0,0)
    #expect(patch.foldedProbes([sphere,capsule],base).isEmpty)
    base[left] = Point(0.008,0,0)
    var a = Array(repeating:Point.zero,count:base.count), b = a
    a[left] = Point(0.01,0,0)
    b[left] = Point(-0.002,0,0)
    #expect(!patch.compareDirections(folded,base,a,b).opposed)
    b[left] = Point(0,0.01,0)
    #expect(!patch.compareDirections(folded,base,a,b).opposed)
    b[left] = Point(-0.01,0,0)
    let crossed = patch.compareDirections(folded,base,a,b)
    #expect(crossed.opposed && abs(crossed.peak-0.02) < 1e-6)
    #expect(!patch.compareDirections([],base,a,b).opposed)
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--guard-folds","--converged"]) }
}

#if !DEBUG
/// The complete guarded model fit and nonlinear study run in the optimized suite.
@Test func posedElasticTrainingPreviewAndCompanionAgree() throws {
    var p = Project()
    p["dents"] = 1
    p["bend"] = 57
    let grid = try Lattice(Body.demo(),spacing:0.02,project:p)
    p.contactCases = [press(grid,vertex:site(grid.body),angle:Engine.radians(p),depth:0.018,capsule:true)]
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:folder) }
    let file = folder.appendingPathComponent("arm.nskinproject")
    let app = folder.appendingPathComponent("app.obj"), cli = folder.appendingPathComponent("cli.obj")
    try p.encoded().write(to:file)
    _ = try Engine.run(["dent",file.path,"--out",cli.path,"--posed-dents"])
    p.enablePosedDents()
    let restored = try Project.read(p.encoded())
    let frame = try Engine.stage(restored,page:4,mode:0,time:0)
    #expect(frame.metrics.contains { $0.0 == "Contact method" && $0.1 == "Posed elastic" })
    try #require(frame.reference).writeOBJ(to:app)
    #expect(try Data(contentsOf:app) == Data(contentsOf:cli))
    let model = try #require(Engine.cache.read(restored,train:true).1)
    let poses = try #require(model.latticePoses)
    #expect(poses.frames.count == 17)
    // Re-evaluate a training knot with the probes removed. A loaded
    // reference must never be embedded in the exported lattice.
    var unloaded = restored
    unloaded.clearColliders()
    let knot = try Engine.trainingTarget(grid,unloaded,Float(8)*135/16 * .pi/180)
    #expect(poses.frames[8] == knot.solution.positions)
    let pair = folder.appendingPathComponent("pair")
    _ = try Engine.run(["export-elastic",file.path,"--out",pair.path,"--posed-dents"])
    let bytes = try Data(contentsOf:pair.appendingPathComponent("Skin.nskinmodel"))
    let table = try Data(contentsOf:pair.appendingPathComponent("Skin.nskinpatch"))
    let v1 = try ElasticPatch(grid,p).packed(for:bytes)
    #expect(bytes == (try Engine.cache.dents(grid,restored).pack(model)))
    #expect(table[4] == 2 && v1[4] == 1)
    #expect(table.count == v1.count+204*grid.nodes.count)
    #expect(table[48..<v1.count] == v1[48...])
    var checked = restored
    checked.enableFoldCheck()
    let foldTable = try ElasticPatch(grid,checked).packed(for:bytes,poses:checked.elasticPoses(model))
    #expect(foldTable[4] == 3 && foldTable.count == table.count)
    #expect(foldTable[48...] == table[48...] && foldTable[40..<48] != table[40..<48])
    let checkedFrame = try Engine.stage(checked,page:4,mode:0,time:0)
    #expect(checkedFrame.reference?.vertices == frame.reference?.vertices)
    #expect(!checkedFrame.metrics.contains { $0.0 == "Folded contact" })
    #expect(throws:StudioError.self) { try Engine.exportElastic(restored,to:pair) }
    #expect(try Data(contentsOf:pair.appendingPathComponent("Skin.nskinpatch")) == table)
}
#endif

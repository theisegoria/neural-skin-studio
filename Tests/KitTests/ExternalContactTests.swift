import Foundation
import Testing
import simd
@testable import StudioKit

private let sphere = ExternalCollider(name:"Press",kind:.sphere,center:Point(-0.115,0.084,0),radius:0.04)

@Test func surfacePenaltyGradientAndValidation() throws {
    let lattice = try Lattice(Body.demo(),spacing:0.02)
    let areas = lattice.vertexAreas()
    let surface = lattice.body.points
    let n = lattice.nodes.count
    func evaluate(_ p: [Point]) -> (Float,[Point]) {
        var g = Array(repeating:Point.zero,count:n)
        var d = Array(repeating:Float.zero,count:n)
        let c = lattice.externalContact([sphere],areas,young:30_000,surface:p,gradient:&g,diagonal:&d)
        return (c.energyJoules,g)
    }
    let (_,g) = evaluate(surface)
    let index = try #require(g.indices.max { abs(g[$0].y) < abs(g[$1].y) })
    let h: Float = 0.00001
    func move(_ step: Float) -> [Point] {
        zip(surface,lattice.bindings).map { p,b in
            let w = b.first { $0.0 == index }?.1 ?? 0
            return p+Point(0,step*w,0)
        }
    }
    let numerical = (evaluate(move(h)).0-evaluate(move(-h)).0)/(2*h)
    #expect(abs(numerical-g[index].y) < 0.002*abs(g[index].y))
    let hidden = ExternalCollider(name:"Inside",kind:.sphere,center:Point(-0.115,0,0),radius:0.005)
    do {
        try hidden.checkPlacement(surface,lattice.body.triangles)
        Issue.record("Accepted an entirely buried sphere.")
    } catch { #expect(error.localizedDescription.contains("Inside")) }
    #expect(throws: StudioError.self) { try ExternalCollider.validate([sphere,sphere]) }
}

@Test func referencePressAndOpposingCapsules() throws {
    let lattice = try Lattice(Body.demo(),spacing:0.02)
    var p = Project()
    let original = try Engine.solve(lattice,p,Engine.radians(p))
    let empty = try Engine.solve(lattice,p,Engine.radians(p),external:true)
    #expect(original.vertices == empty.vertices)
    #expect(original.energy.bitPattern == empty.energy.bitPattern)
    #expect(empty.contact == nil)
    p["probe"] = 1
    let result = try Engine.solve(lattice,p,Engine.radians(p),external:true)
    let loads = try #require(result.contact)
    print("Demo sphere penetration \(loads.maximumPenetrationMeters) m, reaction \(loads.reactionNewtons)")
    #expect(loads.activePairs > 0)
    #expect(loads.maximumPenetrationMeters <= 0.001)
    #expect((loads.reactionNewtons["Probe"]?.y ?? 0) > 0)
    #expect(result.vertices != original.vertices)
    #expect(try Engine.solve(lattice,p,Engine.radians(p)).vertices == original.vertices)
    let squeeze = [Float(-1),Float(1)].map { sign in
        ExternalCollider(name:sign > 0 ? "Above":"Below",kind:.capsule,
                         center:Point(-0.145,sign*0.079,0),radius:0.03,end:Point(-0.09,sign*0.079,0))
    }
    let squeezed = try lattice.solve(angle:0,young:30000,poisson:0.45,gravity:0,iterations:50,colliders:squeeze)
    let c = try #require(squeezed.contact)
    print("Capsule penetration \(c.maximumPenetrationMeters) m, reactions \(c.reactionNewtons)")
    #expect(c.maximumPenetrationMeters <= 0.001)
    #expect((c.reactionNewtons["Above"]?.y ?? 0) > 0)
    #expect((c.reactionNewtons["Below"]?.y ?? 0) < 0)
}

@Test func colliderSamplingAndImport() throws {
    let box = ExternalCollider(name:"Box",kind:.box,center:.zero,halfSize:Point(1,2,3))
    let sample = box.sample(Point(0.75,0,0))
    #expect(sample.distance == -0.25 && sample.gradient == Point(1,0,0))
    var field = ExternalCollider(name:"Grid",kind:.grid,center:.zero,dimensions:[3,3,3],spacing:1,
                                 distances:Array(repeating:0.5,count:27))
    field.distances?[13] = -0.5
    try field.validate()
    #expect(field.sample(Point(0.25,0,0)).distance == -0.25)
    #expect(field.sample(Point(0.25,0,0)).gradient.x == 1)
    field.distances?[0] = -1
    #expect(throws: StudioError.self) { try field.validate() }
    let directory = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at:directory,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:directory) }
    let project = directory.appendingPathComponent("source.nskinproject")
    let cases = directory.appendingPathComponent("items.json")
    let pressed = directory.appendingPathComponent("pressed.nskinproject")
    let obj = directory.appendingPathComponent("posed.obj")
    try Project().encoded().write(to:project)
    try JSONEncoder().encode([sphere]).write(to:cases)
    _ = try Engine.run(["contacts",project.path,cases.path,"--out",pressed.path])
    let p = try Project.read(Data(contentsOf:pressed))
    #expect(p.colliders == [sphere])
    let preview = try Engine.stage(p,page:2,mode:0,time:0)
    #expect(preview.metrics.contains { $0.0 == "Penetration" })
    let report = try Engine.run(["solve",pressed.path,"--out",obj.path])
    #expect(report.contains("reactionNewtons"))
    #expect(try String(contentsOf:obj,encoding:.utf8).hasPrefix("v "))
}

/// Compare the actual discretised solver with an elastic half-space. A finite, tethered
/// lattice has different boundary conditions, so log the errors as well as the curve.
@Test func sphereOnFlatBlockComparison() throws {
    var points = [Point](), triangles = [SIMD3<Int>]()
    let side = 13
    for z in [Float(0.0001),Float(-0.0399)] {
        for y in 0..<side {
            for x in 0..<side {
                let i = points.count
                points.append(Point(Float(x-6)*0.01+0.0001,Float(y-6)*0.01+0.0001,z))
                if x > 0 && y > 0 {
                    triangles.append(SIMD3(i-side-1,i-side,i))
                    triangles.append(SIMD3(i-side-1,i,i-1))
                }
            }
        }
    }
    let block = Body(points:points,weights:Array(repeating:0,count:points.count),triangles:triangles,
                     pivot:.zero,joint:"Block",axis:Point(0,0,1))
    let grid = try Lattice(block,spacing:0.01)
    let radius: Float = 0.04, young: Float = 30000, poisson: Float = 0.35
    for depth in [Float(0.001),Float(0.002),Float(0.003)] {
        let collider = ExternalCollider(name:"Ball",kind:.sphere,
            center:Point(0.0001,0.0001,0.0001+radius-depth),radius:radius)
        let result = try grid.solve(angle:0,young:young,poisson:poisson,gravity:0,iterations:80,
                                    gradientStrength:0,colliders:[collider])
        let report = try #require(result.contact)
        let force = try #require(report.reactionNewtons["Ball"]?.z)
        let hertz = (4/3 as Float)*young/(1-poisson*poisson)*sqrt(radius)*pow(depth,1.5)
        let error = abs(force/hertz-1)
        print("Block depth \(depth) m, force \(force) N, Hertz \(hertz) N, relative error \(error), penetration \(report.maximumPenetrationMeters) m")
        #expect(force > 0 && force.isFinite)
        #expect(report.maximumPenetrationMeters < 0.001)
    }
}

/// Keep the historical, skeleton-tethered fixture above for comparison. Here the
/// indenter touches the outermost layer and support comes only from the block base.
@Test func sphereOnSupportedBlockComparison() throws {
    let cell: Float = 0.01
    let halfWidth = 8, layers = 8
    let side = halfWidth*2+1
    let inset = cell*0.0001
    let top = -inset, base = -Float(layers)*cell
    // The lattice bins each sample with floor(position / spacing). Stay a micron
    // inside each face to avoid introducing a full layer of material outside it.
    func coordinate(_ n: Int) -> Float {
        min(Float(n-halfWidth)*cell+inset,Float(halfWidth)*cell-inset)
    }
    var points = [Point](), triangles = [SIMD3<Int>]()
    for z in [top,base+inset] {
        for y in 0..<side {
            for x in 0..<side {
                let i = points.count
                points.append(Point(coordinate(x),coordinate(y),z))
                if x > 0 && y > 0 {
                    triangles.append(SIMD3(i-side-1,i-side,i))
                    triangles.append(SIMD3(i-side-1,i,i-1))
                }
            }
        }
    }
    let block = Body(points:points,weights:Array(repeating:0,count:points.count),triangles:triangles,
                     pivot:.zero,joint:"Block",axis:Point(0,0,1))
    let grid = try Lattice(block,spacing:cell)
    #expect(grid.count == 6*layers*(side-1)*(side-1))
    #expect(grid.nodes.map(\.z).max() == 0)
    #expect(grid.nodes.map(\.z).min() == base)
    let radius: Float = 0.04, young: Float = 30000, poisson: Float = 0.35
    let study = ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1"
    for count in study ? [80,500,1500] : [80] {
        var previous: Float = 0
        for depth in [Float(0.001),Float(0.002),Float(0.003)] {
            let sphere = ExternalCollider(name:"Ball",kind:.sphere,
                center:Point(inset,inset,top+radius-depth),radius:radius)
            let result = try grid.solve(angle:0,young:young,poisson:poisson,gravity:0,iterations:count,
                                        colliders:[sphere],support:.fixedBlockBase)
            let report = try #require(result.contact)
            let force = try #require(report.reactionNewtons["Ball"]?.z)
            let hertz = (4/3 as Float)*young/(1-poisson*poisson)*sqrt(radius)*pow(depth,1.5)
            let error = abs(force/hertz-1)
            print("Supported block \(count) iterations, depth \(depth) m, force \(force) N, Hertz \(hertz) N, relative error \(error), penetration \(report.maximumPenetrationMeters) m, pairs \(report.activePairs)")
            #expect(force > previous && force.isFinite)
            #expect(report.maximumPenetrationMeters < 0.001)
            #expect(grid.nodes.indices.allSatisfy { grid.nodes[$0].z != base || result.positions[$0] == grid.nodes[$0] })
            previous = force
        }
    }
}

@Test func compressionBarrierGradientAndOrientation() throws {
    let grid = try Lattice(blockDivisions:1)
    func response(_ jacobian: Float) -> (Double,Double) {
        let u = grid.nodes.map { Point(0,0,$0.z*(jacobian-1)) }
        var gradient = [Point](repeating:.zero,count:u.count)
        let energy = grid.releaseStress(u,mu:10_000,bulk:90_000,gradient:&gradient,measure:true,preserveOrientation:true)
        let derivative = grid.nodes.indices.reduce(0.0) { $0+Double(grid.nodes[$1].z*gradient[$1].z) }
        return (energy,derivative)
    }
    let h: Float = 0.0005
    for j: Float in [0.2,0.49,0.5,0.51,0.8] {
        let (energy,gradient) = response(j)
        let derivative = (response(j+h).0-response(j-h).0)/Double(2*h)
        #expect(energy.isFinite && gradient < 0 && abs(derivative/gradient-1) < 0.002)
    }
    #expect(response(-0.01).0 == .infinity)
    #expect(throws:StudioError.self) { try Lattice(blockDivisions:3) }
}

@Test func sphereOnLocallyRefinedBlocks() throws {
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1" else { return }
    for width in [160,320] {
        for m in [1,2,4] {
            let grid = try Lattice(blockDivisions:m,widthMM:width)
            #expect(abs(grid.nodes.last!.z+Float(width)/2000) < 1e-6)
            var previous = 0.0
            for i in 1...3 {
                let r = try BlockIndentation(grid:grid,subdivisions:m,depth:Float(i)/1000)
                #expect(r.penaltyN.isFinite && r.penaltyN > previous)
                #expect(r.relativeResidual <= 0.001 && r.penetrationMM < 1)
                #expect(r.withinLimit == (r.relativeError <= 0.15))
                if width == 320 && m == 4 { #expect(r.withinLimit) }
                previous = r.penaltyN
                print("Hertz block \(width) mm, contact spacing \(r.surfaceCellMM) mm, depth \(i) mm, penalty \(r.penaltyN) N, Hertz \(r.hertzN) N, error \(r.relativeError)")
            }
        }
    }
}

@Test func trilinearBlockRetainsItsLatticeAndContactWork() throws {
    // Include a spacing transition to check the independent axis scalings.
    let grid = try Lattice(blockDivisions:2,contactSplits:2)
    let nodal = try Lattice(blockDivisions:2)
    #expect(grid.nodes == nodal.nodes)
    #expect(grid.body.points.count == 21*21)
    #expect(grid.bindings.allSatisfy { row in
        !row.isEmpty && row.count <= 4 && row.reduce(Float.zero) { $0+$1.1 } == 1
    })
    #expect(abs(grid.vertexAreas().reduce(0,+)-0.08*0.08) < 1e-7)
    let elements = BlockBricks(grid)
    func evaluate(_ u: [Point], _ brick: Bool = true) -> (Double,[Point]) {
        var g = [Point](repeating:.zero,count:u.count)
        let e = brick ? elements.stress(u,mu:10_000,bulk:90_000,gradient:&g)
            : grid.releaseStress(u,mu:10_000,bulk:90_000,gradient:&g,measure:true,preserveOrientation:true)
        return (e,g)
    }
    let translation = evaluate(grid.nodes.map { _ in Point(0.01,-0.02,0.03) })
    #expect(translation.0 == 0 && translation.1.allSatisfy { $0 == .zero })
    let shear = grid.nodes.map { Point(0.1*$0.y,0.04*$0.z,0.08*$0.x-0.2*$0.z) }
    #expect(abs(evaluate(shear).0/evaluate(shear,false).0-1) < 1e-5)
    #expect(evaluate(grid.nodes.map { Point(0,0,-2*$0.z) }).0 == .infinity)
    let u = grid.nodes.map { Point($0.y*$0.z,-$0.x*$0.z,2*$0.z*$0.z) }
    let direction = grid.nodes.map { Point($0.x*$0.y,0.2*$0.z,-$0.z) }
    let g = evaluate(u).1
    let slope = u.indices.reduce(0.0) { $0 + Double(simd_dot(g[$1],direction[$1])) }
    func energy(_ step: Float) -> Double {
        evaluate(u.indices.map { u[$0]+step*direction[$0] }).0
    }
    let derivative = (energy(0.0005)-energy(-0.0005))/0.001
    #expect(abs(slope/derivative-1) < 0.001)
}

@Test func trilinearBlockRejectsIncompatibleSampling() throws {
    #expect(throws:StudioError.self) { try BlockIndentation.run(["check-block","--subdivisions","1","--trilinear","3"]) }
    #expect(throws:StudioError.self) { try BlockIndentation.run(["check-block","--subdivisions","1","--trilinear"]) }
    let grid = try Lattice(blockDivisions:1,contactSplits:2)
    #expect(throws:StudioError.self) { try BlockIndentation(grid:grid,subdivisions:1,depth:0.001) }
}

@Test func quadraticBlockIntegratesAnAxialStrainRamp() throws {
    let grid = try Lattice(blockDivisions:1,contactSplits:2,degree:2)
    let bricks = BlockBricks(grid,degree:2)
    #expect(bricks.count == 8*8*8 && grid.nodes.count == 17*17*17)
    #expect(grid.body.points.count == 33*33)
    let u = grid.nodes.map { Point(0,0,$0.z*$0.z) }
    var g = [Point](repeating:.zero,count:u.count)
    let energy = bricks.stress(u,mu:10_000,bulk:90_000,gradient:&g)
    // u_z = z² gives J−1 = 2z. Integrate (μ+K) (2z)²/2 over the quarter block.
    let expected = 2.0*100_000*pow(0.08,5.0)/3.0
    #expect(abs(energy/expected-1) < 1e-5)
    let work = u.indices.reduce(0.0) { $0+Double(simd_dot(u[$1],g[$1])) }
    #expect(abs(work/(2*expected)-1) < 1e-5)
    // Interpolation on a face reproduces x² for the extra samples, including
    // locations where one of the quadratic basis weights is negative.
    var error: Float = 0
    for (i,row) in grid.bindings.enumerated() {
        var value: Float = 0
        for (node,w) in row { value += w*grid.nodes[node].x*grid.nodes[node].x }
        let x = grid.body.points[i].x
        error = max(error,abs(value-x*x))
    }
    #expect(error < 1e-8)
    #expect(throws:StudioError.self) { try BlockIndentation(grid:grid,subdivisions:1,depth:0.001,brickDegree:1) }
}

@Test func quadraticBlockForceAndPenetration() throws {
    #if DEBUG
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1" else { return }
    #endif
    let grid = try Lattice(blockDivisions:1,degree:2)
    var previous = 0.0
    for i in 1...3 {
        let result = try BlockIndentation(grid:grid,subdivisions:1,depth:Float(i)/1000,brickDegree:2)
        #expect(result.penaltyN > previous)
        #expect(result.relativeResidual < 0.001 && result.relativeError <= 0.15 && result.penetrationMM <= 1)
        #expect(result.withinLimit)
        #expect(result.surfaceCellMM == 10 && result.nodalSpacingMM == 5 && result.contactSpacingMM == 5)
        #expect(result.quarterTetrahedra == 0 && result.quarterBricks == 512 && result.quarterDisplacementNodes == 4913)
        previous = result.penaltyN
    }
}

@Test func quadraticBlockRefinedContactCurve() throws {
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1" else { return }
    let json = try Engine.run(["check-block","--subdivisions","1","--width-mm","320","--triquadratic","8"])
    struct Trial: Decodable {
        let depthMM, surfaceCellMM, nodalSpacingMM, contactSpacingMM, relativeError, penetrationMM: Double
        let quarterBricks, quarterDisplacementNodes: Int
        let withinLimit: Bool
    }
    let curve = try JSONDecoder().decode([Trial].self,from:Data(json.utf8))
    #expect(curve.count == 3)
    for (i,r) in curve.enumerated() {
        #expect(abs(r.depthMM-Double(i+1)) < 1e-5)
        #expect(r.quarterBricks == 4096 && r.quarterDisplacementNodes == 35937)
        #expect(r.surfaceCellMM == 10 && r.nodalSpacingMM == 5 && r.contactSpacingMM == 0.625)
        #expect(r.withinLimit && r.relativeError <= 0.15 && r.penetrationMM < 1)
    }
}

@Test func localCubicBlockReproducesStrainAndSurfaceWork() throws {
    let grid = try Lattice(blockDivisions:1,contactSplits:4,degree:3)
    let bricks = BlockBricks(grid,degree:3)
    #expect(bricks.count == 512 && grid.nodes.count == 13*13*13)
    #expect(grid.body.points.count == 49*49)
    #expect(abs(grid.nodes[6].x-0.02) < 1e-8 && abs(grid.nodes[7].x-0.03) < 1e-8)
    #expect(abs(grid.vertexAreas().reduce(0,+)-0.08*0.08) < 1e-7)
    // A cubic cap ends smoothly at the shared cubic-to-linear face.
    func cap(_ x: Float) -> Float {
        let t = max(0,0.02-x)
        return 100*t*t*t
    }
    let u = grid.nodes.map { Point(0,0,cap(-$0.z)) }
    var g = [Point](repeating:.zero,count:u.count)
    let energy = bricks.stress(u,mu:10_000,bulk:90_000,gradient:&g)
    let expected = 0.5*100_000*300*300*0.08*0.08*pow(0.02,5.0)/5
    #expect(abs(energy/expected-1) < 1e-5)
    let work = u.indices.reduce(0.0) { $0+Double(simd_dot(u[$1],g[$1])) }
    #expect(abs(work/(2*expected)-1) < 1e-5)
    var error: Float = 0, partition: Float = 0
    for (i,row) in grid.bindings.enumerated() {
        var value: Float = 0
        for (node,w) in row { value += w*cap(grid.nodes[node].x) }
        error = max(error,abs(value-cap(grid.body.points[i].x)))
        partition = max(partition,abs(row.reduce(Float.zero) { $0+$1.1 }-1))
    }
    #expect(error < 1e-8 && partition < 1e-6)
    #expect(grid.bindings.contains { $0.contains { $0.1 < 0 } })
    // Check the signed contact transpose by perturbing a single displacement.
    let ball = ExternalCollider(name:"Test",kind:.sphere,center:Point(0,0,0.039),radius:0.04)
    let areas = grid.vertexAreas()
    func contact(_ shift: Float) -> (Double,Double) {
        var gradient = Array(repeating:Point.zero,count:grid.nodes.count)
        var diagonal = Array(repeating:Float.zero,count:grid.nodes.count)
        var points = grid.body.points
        for (i,row) in grid.bindings.enumerated() {
            for (node,w) in row where node == 1 { points[i].z += shift*w }
        }
        let report = grid.externalContact([ball],areas,young:30_000,surface:points,
                                          gradient:&gradient,diagonal:&diagonal,preciseSpheres:true)
        return (Double(report.energyJoules),Double(gradient[1].z))
    }
    let h: Float = 0.000001
    let derivative = (contact(h).0-contact(-h).0)/Double(2*h)
    #expect(abs(derivative/contact(0).1-1) < 0.002)
}

@Test func localCubicBlockRejectsMismatchedStudyInputs() throws {
    let study = try BlockStudy(widthMM:160,element:.localCubic,contactSplits:4)
    #expect(throws:StudioError.self) { try study.press(depthMM:0) }
    #expect(throws:StudioError.self) { try study.press(depthMM:4) }
    #expect(throws:StudioError.self) { try BlockStudy(widthMM:160,element:.tetrahedral,contactSplits:2) }
    #expect(throws:StudioError.self) { try BlockStudy(widthMM:160,element:.localCubic,contactSplits:3) }
    #expect(throws:StudioError.self) { try Engine.run(["check-block","--subdivisions","1","--local-cubic"]) }
    let grid = try Lattice(blockDivisions:1,degree:3)
    #expect(throws:StudioError.self) { try BlockIndentation(grid:grid,subdivisions:1,depth:0.001,brickDegree:2) }
    #expect(throws:StudioError.self) { try BlockIndentation(grid:grid,subdivisions:2,depth:0.001,brickDegree:3) }
}

@Test func localCubicBlockChecksBetweenTheContactSamples() throws {
    #if DEBUG
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1" else { return }
    #endif
    let study = try BlockStudy(widthMM:160,element:.localCubic,contactSplits:1)
    let r = try study.press(depthMM:1)
    let audit = try #require(r.auditPenetrationMM)
    #expect(audit > r.penetrationMM && r.maximumPenetrationMM == audit)
    #expect(r.withinLimit && r.relativeError <= 0.15)
    #expect(r.relativeResidual < 0.001 && audit < 1)
}

@Test func localCubicBlockDenseContactCurves() throws {
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1" else { return }
    for width in [160,320] {
        var previous = [Double]()
        for s in [4,8] {
            let study = try BlockStudy(widthMM:width,element:.localCubic,contactSplits:s)
            let results = try BlockStudy.depthsMM.map { try study.press(depthMM:$0) }
            var last = 0.0
            for (i,r) in results.enumerated() {
                #expect(abs(r.depthMM-Double(i+1)) < 1e-5)
                #expect(r.quarterBricks == (width == 160 ? 512 : 4096))
                #expect(r.quarterDisplacementNodes == (width == 160 ? 2197 : 9261))
                #expect(r.surfaceCellMM == 10 && r.nodalSpacingMM == 10.0/3 && r.cubicCellsPerAxis == 2)
                #expect(r.contactSpacingMM == 10.0/3/Double(s) && r.auditSpacingMM == 10.0/3/16)
                let audit = try #require(r.auditPenetrationMM)
                #expect(audit >= r.penetrationMM-1e-5 && r.maximumPenetrationMM < 1)
                #expect(r.penaltyN > last && r.relativeResidual < 0.001)
                #expect(r.withinLimit && r.relativeError <= 0.15)
                if !previous.isEmpty { #expect(abs(r.penaltyN/previous[i]-1) < 0.01) }
                last = r.penaltyN
            }
            previous = results.map(\.penaltyN)
        }
    }
}

@Test func localCubicBlockReportsEveryExtraDepth() throws {
    guard ProcessInfo.processInfo.environment["SKIN_CONTACT_CONVERGENCE"] == "1" else { return }
    struct Result: Decodable {
        let depthMM, penaltyN, hertzN, relativeResidual, penetrationMM, auditPenetrationMM: Double
        let withinLimit: Bool
    }
    for width in [160,320] {
        let arguments = ["check-block","--subdivisions","1","--width-mm",String(width),"--local-cubic","8","--extra-depths"]
        let data = Data(try Engine.run(arguments).utf8)
        let curve = try JSONDecoder().decode([Result].self,from:data)
        #expect(curve.count == 6)
        var previous = 0.0
        for (result,depth) in zip(curve,[0.25,0.5,1.5,2.5,3.5,3.9]) {
            #expect(abs(result.depthMM-depth) < 1e-5)
            #expect(result.penaltyN > previous && result.relativeResidual < 0.001)
            #expect(max(result.penetrationMM,result.auditPenetrationMM) <= 1)
            // These extra points include real force misses. Never drop or
            // relabel a converged result whose reaction is outside the band.
            let error = abs(result.penaltyN/result.hertzN-1)
            #expect(result.withinLimit == (error <= 0.15))
            previous = result.penaltyN
        }
    }
}

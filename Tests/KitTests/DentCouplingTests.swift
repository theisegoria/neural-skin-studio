import Foundation
import Testing
import simd
@testable import StudioKit

@Test func compressiveReactionsRejectTension() throws {
    // A 10 mm press already induces 5 mm on the neighbour. The requested
    // 1 mm therefore needs zero additional force, never an attractive load.
    let w = try DentField.unilateral([1,0.25,0.5,1],[0.01,0.001])
    #expect(w == [0.01,0])
    let pair = try DentField.unilateral([1,0.25,0.5,1],[0.005,0.006])
    #expect(abs(pair[0]-0.004) < 1e-7 && abs(pair[1]-0.004) < 1e-7)
    #expect(throws:StudioError.self) { try DentField.unilateral([0],[0.001]) }
    #expect(throws:StudioError.self) { try DentForceStudy.run(Project(),options:["--depth-mm","0"]) }
    #expect(throws:StudioError.self) { try DentForceStudy.run(Project(),options:["--handle","-1"]) }
}

@Test func reactionGradientAndLoadUnits() throws {
    let p = Project(), body = Body.demo()
    let grid = try Lattice(body,spacing:0.025,project:p)
    let h = DentField.Handle(vertex:body.points.count/2,normal:Point(0,1,0))
    let compliance = try grid.pointCompliance(h,p)
    var stiffer = p
    stiffer["stiffness"] = 2*p["stiffness"]
    let half = try grid.pointCompliance(h,stiffer)
    #expect(abs(2*half/compliance-1) < 0.0001)
    let x: Float = 0.005, step: Float = 0.00005
    let low = try HeldPointReference(grid,p,handle:h,depth:x-step)
    let ref = try HeldPointReference(grid,p,handle:h,depth:x)
    let high = try HeldPointReference(grid,p,handle:h,depth:x+step)
    let derivative = (high.energy-low.energy)/Double(2*step)
    #expect(abs(derivative/ref.newtons-1) < 0.01)
    #expect(ref.residual <= 0.001 && ref.minimumDeterminant > 0)
    #expect(abs(Double(x/compliance)/ref.newtons-1) < 0.2)
}

@Test func fullArmCouplingAndLaggedHold() throws {
    guard ProcessInfo.processInfo.environment["SKIN_FORCE_FULL"] == "1" else {return}
    let p = Project(), model = try DentCoupling(project:p)
    let field = model.field
    #expect(field.handles.count == 77 && model.modes.count == 77)
    let id = try #require(field.handles.firstIndex { field.body.weights[$0.vertex] > 0.95 })
    let h = field.handles[id]
    let body = field.body
    func contact(_ depth: Float) -> DentContact {
        DentContact(position:body.points[h.vertex],normal:h.normal,depth:depth)
    }
    let invalid = DentContact(position:body.pivot,normal:h.normal,depth:0.01)
    let inputs = [contact(0.005),contact(0.01),invalid,contact(0.01)]
    let a: Float = 1.35
    let held = try model.apply(inputs,angle:a)
    #expect(held.active == 1 && held.merged == 2 && held.rejected == 1)
    #expect(held.reactions.map(\.handle) == [id,id,nil,id])
    #expect(held.reactions[0].newtons == 0 && held.reactions[2].newtons == 0)
    #expect(held.reactions[1].newtons == held.reactions[3].newtons)
    let load = held.reactions.reduce(Point.zero) { $0 + $1.posedNewtons }
    let posedNormal = Bend(angle:a,axis:body.axis,pivot:body.pivot).blended(body.weights[h.vertex]).act(h.normal)
    #expect(simd_distance(load,posedNormal*(0.01/field.compliance[id])) < 0.0001)
    let zero = try model.release(held.reactions,seconds:[0,0,0,0])
    #expect(zip(zero,held.displacement).allSatisfy { simd_distance($0,$1) < 1e-7 })
    let later = try model.release(held.reactions,seconds:[1,1,1,1])
    #expect(later.allSatisfy { simd_length($0) < 1e-6 })
    #expect(throws:StudioError.self) { try model.release(held.reactions,seconds:[-1,0,0,0]) }
    #expect(throws:StudioError.self) { try model.apply(Array(repeating:invalid,count:9),angle:0) }
    #expect(throws:StudioError.self) { try model.apply([],angle:.nan) }
    let free = try model.apply([],angle:0)
    #expect(free.reactions.isEmpty && free.displacement.allSatisfy { $0 == .zero })
    let (grid,_) = try Engine.cache.read(p,train:false)
    for h in field.handles {
        let test = DentContact(position:body.points[h.vertex],normal:h.normal,depth:0.01)
        let runtime = try model.apply([test],angle:0)
        let ref = try HeldPointReference(grid,p,handle:h,depth:0.01)
        #expect(ref.minimumDeterminant > 0 && ref.residual <= 0.001)
        #expect(abs(Double(runtime.reactions[0].newtons)/ref.newtons-1) <= 0.2)
    }
    let paired = try DentForceStudy.run(p,options:["--paired"])
    let data = try #require(JSONSerialization.jsonObject(with:Data(paired.utf8)) as? [String:Any])
    #expect(data["total"] as? Int == 106)
    #expect(data["passed"] as? Int == 106)
    for depth in [3,5,15,20] {
        let study = try DentForceStudy.run(p,options:["--depth-mm",String(depth)])
        let result = try #require(JSONSerialization.jsonObject(with:Data(study.utf8)) as? [String:Any])
        #expect(result["total"] as? Int == 77)
        #expect(result["passed"] as? Int == 77)
    }
    let stiffest = try #require(field.compliance.indices.min { field.compliance[$0] < field.compliance[$1] })
    let hold = try DentHold(field:field,id:stiffest)
    #expect(hold.stable && hold.frames == 144_000 && hold.minDepth > 0 && hold.maxDepth <= 0.02)
    #expect(hold.peakJoules <= hold.initialJoules && hold.finalJoules < 1e-12)
    let unstable = try DentHold(field:field,id:stiffest,rate:60,mass:0.05,dampingRatio:0)
    #expect(!unstable.stable && unstable.peakJoules > unstable.initialJoules)
    let undamped = try DentHold(field:field,id:stiffest,dampingRatio:0)
    #expect(!undamped.stable && undamped.frames > 1 && undamped.peakJoules > undamped.initialJoules)
    let (_,trained) = try Engine.cache.read(p,train:true)
    let correctives = try #require(trained)
    let old = field.pack(correctives)
    let extended = model.pack(correctives)
    #expect(extended.count == old.count+16+12*field.handles.count)
    #expect(old[4] == 3 && extended[4] == 4 && old[8...] == extended[8..<old.count])
    #expect(extended[old.count..<(old.count+4)] == Data("FRC1".utf8))
}

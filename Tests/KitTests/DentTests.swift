import Foundation
import Testing
import simd
@testable import StudioKit

@Test func dentTwoHandleSystem() throws {
    let weights = try DentField.coefficients([1,0.25,0.5,1],[0.005,0.006])
    #expect(abs(weights[0]-0.004) < 1e-7)
    #expect(abs(weights[1]-0.004) < 1e-7)
    #expect(throws:StudioError.self) { try DentField.coefficients([1,1,1,1],[1,2]) }
}

@Test func restResponseConstraints() throws {
    var p = Project()
    p["dentRegion"] = 1
    let body = Body.demo()
    let grid = try Lattice(body,spacing:0.02)
    let field = try DentField(grid,p)
    #expect(field.handles.count >= 8)
    for (i,h) in field.handles.enumerated() {
        let v = body.points[h.vertex]
        #expect(simd_distance(v,body.pivot) >= 0.05)
        #expect(body.weights[h.vertex] < 0.5)
        for previous in field.handles.prefix(i) {
            #expect(simd_distance(v,body.points[previous.vertex]) >= 0.03)
        }
    }
    let contacts = field.handles.prefix(8).map {
        DentContact(position:body.points[$0.vertex],normal:$0.normal,depth:0.005)
    }
    let result = try field.apply(contacts)
    #expect(result.active == 8)
    for h in field.handles.prefix(8) {
        #expect(abs(simd_dot(h.normal,result.displacement[h.vertex])+0.005) < 1e-6)
    }
    let excluded = DentContact(position:.zero,normal:Point(0,1,0),depth:0.005)
    let duplicate = try field.apply([contacts[0],contacts[0],excluded])
    #expect(duplicate.rejected == 1 && duplicate.merged == 1 && duplicate.active == 1)
    let empty = try field.pose(0.8,Array(repeating:.zero,count:body.points.count),[])
    #expect(empty.0 == body.pose(angle:0.8,dq:true))
    let c = ExternalCollider(name:"Probe",kind:.sphere,center:Point(-0.115,0.084,0),radius:0.04)
    let pressed = try field.pose(0.8,Array(repeating:.zero,count:body.points.count),[c])
    #expect(pressed.1.active == 1)
    #expect(pressed.0 != empty.0)
    #expect(pressed.1.patchPairs > 1)
    let unsupported = ExternalCollider(name:"Outside",kind:.sphere,center:body.points.last!,radius:0.001)
    let zero = Array(repeating:Point.zero,count:body.points.count)
    let skipped = try field.pose(0,zero,[unsupported])
    #expect(skipped.1.rejected == 1 && skipped.1.patchPairs == 0)
    #expect(skipped.0 == body.pose(angle:0,dq:true))
    let box = ExternalCollider(name:"Box",kind:.box,center:c.center,halfSize:Point(repeating:0.04))
    let mixed = try field.pose(0.8,zero,[box,c])
    #expect(mixed.1.patchPairs == 0)
    #expect(mixed.0 == (try field.pose(0.8,zero,[box,c],refine:false)).0)
    for dynamic in [false,true] {
        p["dynamics"] = dynamic ? 1 : 0
        let model = try Correctives(lattice:grid,project:p)
        let old = model.pack(body:body), extended = field.pack(model)
        #expect(old[4] == (dynamic ? 2:1))
        #expect(extended[4] == 3)
        let end = old.count - (dynamic ? 7876:0)
        #expect(old[8..<end] == extended[8..<end])
        #expect(extended[end..<(end+4)] == Data("DENT".utf8))
        if dynamic { #expect(old.suffix(7876) == extended[(end+20)..<(end+20+7876)]) }
    }
}

@Test func sphereFootprintsAgainstNonlinearContact() throws {
    let project = Project()
    let (grid,fitted) = try Engine.cache.read(project,train:true)
    let model = try #require(fitted)
    let report = try Engine.checkDents(project,grid,model,vectors:nil)
    let values = try JSONDecoder().decode([String:Double].self,from:Data(report.utf8))
    #expect(values["contactSamples"] == 2128)
    #expect(values["timedSphereHandles"] == 8)
    #expect(try #require(values["pointContactP95Meters"]) > 0.009)
    #expect(try #require(values["contactP95Meters"]) < 0.003)
    #expect(try #require(values["deepContactP95Meters"]) < 0.003)
    #expect(try #require(values["allP95Meters"]) < #require(values["pointAllP95Meters"]))
}

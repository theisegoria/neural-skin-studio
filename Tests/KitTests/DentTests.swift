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

@Test func capsuleFootprintsAgainstNonlinearContact() throws {
    let project = Project()
    let (grid,fitted) = try Engine.cache.read(project,train:true)
    let model = try #require(fitted)
    let field = try Engine.cache.dents(grid,project)
    let body = grid.body
    var refined = [Float](), point = [Float]()
    var pairs = 0
    var last = [ExternalCollider]()
    for (i,handle) in [3,17,31,45,59,70].enumerated() {
        let angle = Float(i)*0.3, depth = Float(4+3*i)*0.001
        let correction = model.predict(angle:angle)
        let base = body.pose(angle:angle,dq:true,correction:correction)
        let h = field.handles[handle]
        let turn = Bend(angle:angle,axis:body.axis,pivot:body.pivot).blended(body.weights[h.vertex])
        let along = turn.act(Point(1,0,0))*0.025
        let centre = base[h.vertex]+turn.act(h.normal)*(0.030-depth)
        let capsule = ExternalCollider(name:"Probe",kind:.capsule,center:centre-along,radius:0.030,end:centre+along)
        var test = project
        test.contactCases = [capsule]
        let reference = try Engine.solve(grid,test,angle,external:true)
        let (plain,loads) = try field.pose(angle,correction,[capsule],refine:false)
        let (patched,result) = try field.pose(angle,correction,[capsule])
        #expect(loads.patchPairs == 0 && result.active == 1 && result.rejected == 0)
        #expect(result.patchPairs == base.filter { capsule.sample($0).distance < 0 }.count)
        pairs += result.patchPairs
        for v in base.indices where capsule.sample(base[v]).distance < 0 {
            refined.append(simd_distance(reference.vertices[v],patched[v]))
            point.append(simd_distance(reference.vertices[v],plain[v]))
        }
        last = [capsule]
    }
    refined.sort(); point.sort()
    print(String(format:"capsule footprint p95 %.3f mm, point p95 %.3f mm, %d pairs",
                 1000*refined[refined.count*95/100],1000*point[point.count*95/100],pairs))
    #expect(pairs > 50)
    #expect(refined[refined.count*95/100] < 0.003)
    #expect(point[point.count*95/100] > 0.009)
    // A list of spheres and capsules is refined together. Any other shape turns refinement off.
    let zero = [Point](repeating:.zero,count:body.points.count)
    let sphere = ExternalCollider(name:"Ball",kind:.sphere,center:Point(-0.115,0.084,0),radius:0.04)
    let both = try field.pose(1.5,zero,last+[sphere])
    let alone = try field.pose(1.5,zero,last), ball = try field.pose(1.5,zero,[sphere])
    #expect(both.1.patchPairs == alone.1.patchPairs+ball.1.patchPairs && ball.1.patchPairs > 1)
    let box = ExternalCollider(name:"Box",kind:.box,center:sphere.center,halfSize:Point(repeating:0.04))
    #expect(try field.pose(1.5,zero,last+[box]).1.patchPairs == 0)

    let root = FileManager.default.temporaryDirectory.appendingPathComponent("capsules-"+UUID().uuidString)
    try FileManager.default.createDirectory(at:root,withIntermediateDirectories:true)
    defer { try? FileManager.default.removeItem(at:root) }
    let file = root.appendingPathComponent("Capsules.bin")
    let counts = try Engine.capsuleVectors(project,grid,model,to:file,seed:761)
    let bytes = try Data(contentsOf:file)
    #expect(bytes.prefix(4) == Data("CDP1".utf8))
    let probes = (0..<100).reduce(0) { $0+1+($1/5)%4 }
    #expect(bytes.count == 12+100*(8+24*body.points.count)+28*probes)
    #expect(try #require(counts["capsulePairs"]) > 1000 && #require(counts["capsuleActive"]) > 200)
}

@Test func elasticCompanionPairsTheExactModelAndNeverOverwritesTheFolder() throws {
    let fm = FileManager.default
    let root = fm.temporaryDirectory.appendingPathComponent("elastic-"+UUID().uuidString)
    try fm.createDirectory(at:root,withIntermediateDirectories:false)
    defer { try? fm.removeItem(at:root) }
    let source = root.appendingPathComponent("sample.nskinproject")
    var p = Project()
    p["gradient"] = 1.15
    p.materialMarks = [MaterialMark(center:Point(-0.11,0.045,0),radius:0.064,multiplier:1.6)]
    try p.encoded().write(to:source)
    let cli = root.appendingPathComponent("CLI"), app = root.appendingPathComponent("App")
    let command = ["export-elastic",source.path,"--out",cli.path]
    _ = try Engine.run(command)
    try Engine.exportChoice(p,name:"Elastic",to:app)
    let modelURL = cli.appendingPathComponent("Skin.nskinmodel")
    let tableURL = cli.appendingPathComponent("Skin.nskinpatch")
    let bytes = try Data(contentsOf:modelURL), table = try Data(contentsOf:tableURL)
    #expect(try Data(contentsOf:app.appendingPathComponent("Skin.nskinmodel")) == bytes)
    #expect(try Data(contentsOf:app.appendingPathComponent("Skin.nskinpatch")) == table)
    let standard = root.appendingPathComponent("ordinary.nskinmodel")
    _ = try Engine.run(["train",source.path,"--out",standard.path,"--dents"])
    #expect(try Data(contentsOf:standard) == bytes)
    func u32(_ i:Int) -> Int {
        Int(table.withUnsafeBytes { $0.loadUnaligned(fromByteOffset:i,as:UInt32.self) }.littleEndian)
    }
    let grid = try Lattice(Body.demo(),spacing:0.02,project:p)
    #expect(table.prefix(4) == Data("NSKP".utf8) && u32(4) == 1)
    #expect(u32(8) == grid.body.points.count && u32(12) == grid.nodes.count && u32(16) == grid.count)
    #expect(u32(28) == bytes.count && table.count == 48 + 64*u32(8) + 4*u32(12) + 56*u32(16))
    #expect(throws:StudioError.self) { try Engine.run(command) }
    #expect(try Data(contentsOf:tableURL) == table)
    #expect(throws:StudioError.self) { try Engine.run(["export-elastic",source.path,"--out",app.path,"--unknown"]) }
}

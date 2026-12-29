import Foundation
import Testing
@testable import StudioKit

private func coarse(_ options: [String:Double] = [:]) -> Project {
    var p = Project()
    p["iterations"] = 2; p["cell"] = 5
    for (key,value) in options { p[key] = value }
    return p
}

private func scratch() throws -> URL {
    let url = FileManager.default.temporaryDirectory.appendingPathComponent("kept-model-" + UUID().uuidString)
    try FileManager.default.createDirectory(at:url,withIntermediateDirectories:false)
    return url
}

/// Fails the test when something trains that should have been read back.
private func only(_ model: Correctives?,_ body: () throws -> Correctives?) throws {
    let found = try #require(try body()), expected = try #require(model)
    #expect(found.payload() == expected.payload())
}

/// One at a time: each fit keeps a thread busy, and other tests wait for theirs.
@Suite(.serialized) struct KeptModelTests {
    @Test(arguments:[[:],["dynamics":1,"energy":1],["guardedTraining":1]] as [[String:Double]])
    func keptModelHasEveryBit(_ options: [String:Double]) throws {
        let p = coarse(options), lattice = try Lattice(Body.load(p),spacing:Float(p["cell"])*0.01,project:p)
        let model = try Correctives(lattice:lattice,project:p), bytes = model.payload()
        let copy = try Correctives(payload:bytes,lattice:lattice)
        #expect(copy.payload() == bytes)
        #expect(copy.pack(body:lattice.body) == model.pack(body:lattice.body))
        #expect((copy.dynamics == nil) == (options["dynamics"] == nil))
        #expect((copy.latticePoses == nil) == (options["guardedTraining"] == nil))
        let offset = [Float](repeating:0.1,count:Correctives.rank)
        #expect(copy.predict(angle:1,offset:offset) == model.predict(angle:1,offset:offset))
        #expect(throws:StudioError.self) { try Correctives(payload:bytes.dropLast(4),lattice:lattice) }
        #expect(throws:StudioError.self) { try Correctives(payload:bytes + Data(count:4),lattice:lattice) }
    }

    @Test func anotherProjectLeavesATrainedModelInMemory() throws {
        let cache = SkinCache(results:{ nil }), first = coarse()
        let lattice = try cache.read(first,train:false).0
        let model = try cache.read(first,train:true).1
        // Other windows and other settings, more than the cache holds.
        for cell in [4.5,5.5,6,6.5,7,7.5] { _ = try cache.read(coarse(["cell":cell]),train:false) }
        let again = try cache.read(first,train:true)
        #expect(again.0.nodes.count == lattice.nodes.count)
        // The same storage: it was not trained a second time.
        let a = try #require(model).basis.withUnsafeBufferPointer(\.baseAddress), b = try #require(again.1).basis.withUnsafeBufferPointer(\.baseAddress)
        #expect(a == b)
    }

    @Test func finishedTrainingIsOnDiskBeforeTheComparison() throws {
        let folder = try scratch()
        defer { try? FileManager.default.removeItem(at:folder) }
        let results = TrainedResults(directory:folder,discard:{ _ in }), p = coarse()
        // Cancelled right after the fit, while the poses are compared.
        #expect(throws:CancellationError.self) {
            _ = try Engine.train(p,cache:SkinCache(results:{ nil }),results:results) { progress,_,_ in
                if progress >= 0.90 { throw CancellationError() }
            }
        }
        let kept = try #require(results.entry(for:p.trainingKey()))
        #expect(kept.name == p.name && !kept.exported && kept.seconds > 0)

        // Other settings don't touch it, and after a restart it is there for these.
        let next = SkinCache(results:{ results }), expected = results.payload(for:try p.trainingKey())
        _ = try next.read(coarse(["cell":6]),train:false)
        let found = try #require(try next.read(p,train:true).1)
        #expect(found.payload() == expected)
        results.exported(p,choice:"Runtime")
        #expect(results.entries.map(\.exported) == [false])
        results.exported(p,choice:"Model")
        #expect(results.entries.map(\.exported) == [true])
    }

    @Test func keptModelIsUsedInsteadOfTraining() throws {
        let folder = try scratch()
        defer { try? FileManager.default.removeItem(at:folder) }
        let results = TrainedResults(directory:folder,discard:{ _ in }), p = coarse()
        let lattice = try SkinCache(results:{ nil }).read(p,train:false).0
        // Weights that no training gives, so reading them back can't be mistaken for one.
        let other = coarse(["stiffness":p["stiffness"]*2])
        let marked = try Correctives(lattice:Lattice(Body.load(other),spacing:Float(other["cell"])*0.01,project:other),project:other)
        #expect(marked.vertices == lattice.body.points.count)
        results.store(marked.payload(),key:try p.trainingKey(),name:"Marked",seconds:1)
        try only(marked) { try SkinCache(results:{ results }).read(p,train:true).1 }
        // Weights of another mesh are set aside.
        results.store(Data(count:64),key:try p.trainingKey(),name:"Damaged",seconds:1)
        #expect(results.correctives(for:p,on:lattice) == nil)
        #expect(results.entries.isEmpty)
    }

    @Test func trainingKeyCountsWhatTheFitUses() throws {
        let p = coarse(), key = try p.trainingKey()
        var same = p
        same.name = "Renamed"; same["probe"] = 1; same["energy"] = 0
        #expect(try same.trainingKey() == key)
        for (option,value) in [("cell",6.0),("energy",1),("dynamics",1),("stiffness",p["stiffness"]*2)] {
            #expect(try coarse([option:value]).trainingKey() != key,"\(option)")
        }
    }

    @Test func trainCommandKeepsAnExistingModel() throws {
        let folder = try scratch()
        defer { try? FileManager.default.removeItem(at:folder) }
        let source = folder.appendingPathComponent("arm.nskinproject"), model = folder.appendingPathComponent("arm.nskinmodel")
        let project = try coarse().encoded(), old = Data("trained for hours".utf8)
        try project.write(to:source)
        try old.write(to:model)
        #expect(throws:StudioError.self) { try Engine.run(["train",source.path,"--out",model.path]) }
        #expect(try Data(contentsOf:model) == old)
        #expect(throws:StudioError.self) { try Engine.run(["train",source.path,"--out",source.path,"--force"]) }
        #expect(try Data(contentsOf:source) == project)
        #expect(try Engine.run(["train",source.path,"--out",model.path,"--force"]) == "arm.nskinmodel")
        #expect(try Data(contentsOf:model) != old)
        #expect(try FileManager.default.contentsOfDirectory(atPath:folder.path).count == 2)
    }

    @Test func modelThatAppearedMeanwhileIsNotReplaced() throws {
        let folder = try scratch()
        defer { try? FileManager.default.removeItem(at:folder) }
        let model = folder.appendingPathComponent("arm.nskinmodel"), other = Data("other".utf8), mine = Data("mine".utf8)
        let report = try ModelOutput.write(to:model,source:folder.appendingPathComponent("arm.nskinproject"),force:false) { file in
            try other.write(to:model)
            try mine.write(to:file)
        }
        #expect(report.hasPrefix("arm-2.nskinmodel"))
        #expect(try Data(contentsOf:model) == other)
        #expect(try Data(contentsOf:folder.appendingPathComponent("arm-2.nskinmodel")) == mine)
    }
}

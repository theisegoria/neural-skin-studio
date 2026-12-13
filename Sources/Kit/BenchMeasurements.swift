import Foundation

extension StudioBench {
    static func measure(_ gate: String) throws -> ([BenchMetric],Int) {
        guard ["cpu"].contains(gate) else {
            throw StudioError("Available benchmark gates for this build: cpu.")
        }
        func elapsed(_ start: UInt64) -> Double { Double(DispatchTime.now().uptimeNanoseconds-start)/1e6 }
        var rows = [BenchMetric]()

        var p = Project()
        p["probe"] = 1
        let (lattice,_) = try Engine.cache.read(p,train:false)
        let angle = Engine.radians(p)
        let start = DispatchTime.now().uptimeNanoseconds
        let solution = try Engine.solve(lattice,p,angle,external:true)
        rows.append(BenchMetric("skin.solve",elapsed(start),"ms"))
        rows.append(BenchMetric("skin.elastic.energy",Double(solution.energy),"J/m³"))
        if let report = solution.contact {
            rows.append(BenchMetric("skin.contact.maxPenetration",Double(report.maximumPenetrationMeters)*1000,"mm",threshold:1))
        }
        for (name,ratio) in lattice.regions(angle,solution.vertices).sorted(by: { $0.key < $1.key }) {
            rows.append(BenchMetric("skin.volume.absoluteDeviation."+name,abs(ratio-1),"ratio"))
        }
        return (rows,0)
    }
}

import Foundation
import simd
import Testing
@testable import StudioKit

@Test func releaseMatchesIndependentTimeSteps() throws {
    // Integrate the scalar ODE by classical RK4, including both sides of critical damping.
    let hz = 13.0, omega = 2*Double.pi*hz, dt = 1.0/24_000
    for z in [0.13,0.999999999,1,1.000000001,3.5] {
        let mode = try DentRelease(frequencyHz:hz,dampingRatio:z)
        func derivative(_ q: SIMD2<Double>) -> SIMD2<Double> {
            SIMD2(q.y,-2*z*omega*q.y-omega*omega*q.x)
        }
        var q = SIMD2<Double>(1,0)
        var worst = 0.0
        for i in 1...4800 {
            let a = derivative(q)
            let b = derivative(q+a*(dt/2))
            let c = derivative(q+b*(dt/2))
            let d = derivative(q+c*dt)
            q += (a+d+(b+c)*2)*(dt/6)
            if i.isMultiple(of:24) {
                let sample = try mode.sample(at:Double(i)*dt)
                worst = max(worst,abs(sample.gain-q.x),abs(sample.velocity-q.y)/omega)
            }
        }
        #expect(worst < 1e-8)
    }
}

@Test func releaseIsStableAndRandomAccess() throws {
    for (f,z) in [(0.25,0.001),(96.0,0.2),(2000,1.0),(2000,8.0)] {
        let mode = try DentRelease(frequencyHz:f,dampingRatio:z)
        var energy = 1.0
        // Ten simulated minutes without input. This is not a coupled hold test.
        for tick in 0...36_000 {
            let q = try mode.sample(at:Double(tick)/60)
            let speed = q.velocity/(2*Double.pi*f)
            let e = q.gain*q.gain + speed*speed
            guard e.isFinite, e <= energy+1e-12 else { throw StudioError("Free motion gained energy.") }
            energy = e
        }
        let point = [Point(0,0.01,0)]
        #expect(try mode.displacement(point,at:0) == point)
        #expect(try mode.displacement([],at:2).isEmpty)
        #expect(throws: StudioError.self) { try mode.sample(at:-1) }
        #expect(throws: StudioError.self) { try mode.sample(at:.nan) }
        #expect(throws: StudioError.self) { try mode.displacement([Point(.nan,0,0)],at:0.2) }
    }
    #expect(throws: StudioError.self) { try DentRelease(frequencyHz:1,dampingRatio:0) }
    #expect(throws: StudioError.self) { try DentRelease(frequencyHz:.infinity,dampingRatio:1) }
    #expect(throws: StudioError.self) { try DentRelease(frequencyHz:0,dampingRatio:1) }
}

@Test func releaseLatticeCalibrationAndChangingPose() throws {
    let body = Body.demo(), p = Project()
    let grid = try Lattice(body,spacing:0.04)
    let h = DentField.Handle(vertex:560,normal:Point(0,0,1))
    let trial = try ReleaseReference(grid:grid,project:p,handle:h,depth:0.003,drag:120,ticks:120)
    let comparison = try ReleaseReference(grid:grid,project:p,handle:h,depth:0.01,drag:120,ticks:120)
    let refined = try ReleaseReference(grid:grid,project:p,handle:h,depth:0.01,drag:120,refinement:2,ticks:120)
    #expect(refined.substeps == 2*comparison.substeps)
    #expect(abs(comparison.indentation[0]-0.01) < 1e-7)
    #expect(comparison.indentation.contains(where: { $0 < 0 }))
    #expect(comparison.peakEnergyRatio <= 1.05 && refined.peakEnergyRatio <= 1.05)
    let delta = zip(comparison.indentation,refined.indentation).map { abs($0-$1) }.max()!
    #expect(delta < 0.001)
    let mode = try trial.fit()
    func loss(_ candidate: DentRelease) throws -> Double {
        try trial.indentation.enumerated().reduce(0.0) { prior, pair in
            let q = try candidate.sample(at:Double(pair.offset)/Double(ReleaseReference.rate))
            let difference = q.gain*trial.indentation[0]-pair.element
            return prior+difference*difference
        }
    }
    #expect(try loss(mode) < loss(trial.projection))
    let held = try grid.linearResponse(h,p)
    for frame in 0...24 {
        let angle = Float(frame)/12
        let change = try mode.displacement(held,at:Double(frame)/1200)
        let a = body.pose(angle:angle,dq:true)
        let b = body.pose(angle:angle,dq:true,correction:change)
        let normal = Bend(angle:angle,axis:body.axis,pivot:body.pivot).blended(body.weights[h.vertex]).act(h.normal)
        let distance = simd_dot(normal,b[h.vertex]-a[h.vertex])
        #expect(abs(distance-simd_dot(h.normal,change[h.vertex])) < 1e-6)
    }
}

@Test func releaseRejectsInvalidCLIOptions() throws {
    let demo = Project()
    let url = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    for args in [["--drag","0"],["--depth-mm","nan"],["--handle","-1"],["--moving","--moving"],["--other"]] {
        #expect(throws: StudioError.self) { try DentReleaseStudy.run(demo,to:url,options:args) }
    }
    #expect(!FileManager.default.fileExists(atPath:url.path))
}

@Test func allHandleReleaseFidelity() throws {
    guard ProcessInfo.processInfo.environment["SKIN_RELEASE_SURVEY"] == "1" else { return }
    let p = Project()
    let (grid,_) = try Engine.cache.read(p,train:false)
    let coupling = try DentCoupling(grid:grid,project:p)
    let field = coupling.field
    let refinement = ProcessInfo.processInfo.environment["SKIN_RELEASE_REFINE"] == "1" ? 2 : 1
    #expect(field.handles.count == 77)
    var periodHits = 0, decayHits = 0, both = 0
    for (i,h) in field.handles.enumerated() {
        let independent = try ReleaseReference(grid:grid,project:p,handle:h,depth:0.01,drag:120,
                                               refinement:refinement)
        let fit = coupling.modes[i]
        let estimate = try independent.indentation.indices.map {
            try fit.sample(at:Double($0)/2400).gain * 0.01
        }
        let a = ReleaseTiming(independent.indentation), b = ReleaseTiming(estimate)
        let period = abs((b.periodSeconds ?? 0)/(a.periodSeconds ?? 1)-1)
        let decay = (b.settledSeconds ?? 1)/(a.settledSeconds ?? 1e-9)
        let diff = zip(independent.indentation,estimate).map { ($0-$1)*1000 }
        let rms = sqrt(diff.reduce(0.0) { $0+$1*$1 }/Double(diff.count))
        let peak = diff.map(abs).max()!
        let goodPeriod = period <= 0.2 && a.periodSeconds != nil && b.periodSeconds != nil
        let goodDecay = decay <= 1.2 && a.settledSeconds != nil && b.settledSeconds != nil
        if goodPeriod { periodHits += 1 }
        if goodDecay { decayHits += 1 }
        if goodPeriod && goodDecay { both += 1 }
        print("Handle,\(i),\(fit.frequencyHz),\(fit.dampingRatio),\(period),\(decay),\(rms),\(peak)")
        #expect(goodPeriod && goodDecay, "Handle \(i), period error \(period), settling ratio \(decay)")
    }
    print("Release study: \(periodHits) periods, \(decayHits) settling times, \(both) both of \(field.handles.count)")
    #expect(both == field.handles.count)
}

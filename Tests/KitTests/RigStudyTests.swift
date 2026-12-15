import Foundation
import Testing
import simd
@testable import StudioKit

@Test func foldAuditRequiresFewerReversalsWithoutMorePenetration() throws {
    let base = [Point.zero,Point(1,0,0),Point(0,1,0)]
    let reversed = [base[0],base[2],base[1]]
    let collapsed = [base[0],base[1],base[1]]
    let triangles = [SIMD3(0,1,2),SIMD3(1,1,1)]
    let probe = ExternalCollider(name:"Origin",kind:.sphere,center:.zero,radius:0.1)
    let second = ExternalCollider(name:"Offset",kind:.sphere,center:Point(0.05,0,0),radius:0.1)
    func compare(_ a: [Point],_ b: [Point]) -> FoldComparison {
        FoldComparison(unloaded:base,posed:a,alternate:b,triangles:triangles,probes:[probe,second])
    }
    let improve = compare(reversed,base)
    #expect(improve.posed.reversedFaces == 1 && improve.alternate.reversedFaces == 0)
    #expect(abs(improve.posed.sumSquaredPenetrationM2-0.0125) < 1e-7)
    #expect(improve.choosesAlternate)
    #expect(compare(collapsed,base).choosesAlternate)
    #expect(!compare(base,reversed).choosesAlternate)
    #expect(!compare(base,base).choosesAlternate)
    let clear = reversed.map { $0+Point(0,0,0.5) }
    let tradeoff = compare(clear,base)
    #expect(tradeoff.posed.reversedFaces == 1 && tradeoff.posed.sumSquaredPenetrationM2 == 0)
    #expect(!tradeoff.choosesAlternate)
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--audit-folds","--iterations","12"]) }
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--audit-folds","--converged"]) }
    #expect(throws:StudioError.self) { try Engine.run(["check-rigs","--audit-folds","--posed-dents"]) }
}

@Test func syntheticLimbsAreClosedAndOutwardFacing() throws {
    for fixture in RigStudy.fixtures() {
        let body = fixture.body
        #expect(body.points.count == body.weights.count && body.volume(body.points) > 0.001)
        #expect(body.weights.allSatisfy { (0...1).contains($0) })
        #expect(body.weights.first == 0 && body.weights.last == 1)
        // Every edge is shared by exactly two triangles.
        var edges = [SIMD2<Int>:Int]()
        for t in body.triangles {
            for (a,b) in [(t.x,t.y),(t.y,t.z),(t.z,t.x)] { edges[SIMD2(min(a,b),max(a,b)),default:0] += 1 }
        }
        #expect(edges.values.allSatisfy { $0 == 2 })
        let normals = DentField.surfaceNormals(body)
        let centre = body.points.reduce(Point.zero,+)/Float(body.points.count)
        let outward = zip(body.points,normals).filter { p,n in
            simd_dot(Point(0,p.y-centre.y,p.z-centre.z),n) > 0
        }.count
        #expect(outward > body.points.count*9/10)
    }
}

/// The default run is a short smoke check in a debug build. Set SKIN_RIG_STUDY=1 with
/// `-c release` for the documented single-seed study, or SKIN_RIG_STUDY=converged for the
/// arm with spheres and with capsules against the converged reference.
@Test func precomputedDentsOnOtherRigsAndDepths() throws {
    let fixtures = RigStudy.fixtures()
    #expect(fixtures.map(\.name) == ["arm","arm","thigh","calf","slab"])
    for bad in [["check-rigs","--seed"],["check-rigs","--seed","x"],["check-rigs","--iterations","81"],
                ["check-rigs","--poses","3"],["check-rigs","--only","leg"],["check-rigs","--only"]] {
        #expect(throws: StudioError.self) { try Engine.run(bad) }
    }
    #expect(throws: StudioError.self) { try RigStudy(seeds:[],poses:100) }
    #expect(throws: StudioError.self) { try RigStudy(seeds:[1],poses:5) }
    if ProcessInfo.processInfo.environment["SKIN_RIG_STUDY"] == "converged" {
        for name in ["arm","capsule"] {
            let study = try RigStudy(seeds:[761],converged:true,only:name)
            let rig = try #require(study.rigs.first)
            #expect(study.reference == "converged" && study.rigs.count == 1 && rig.name == "arm")
            print(name,rig.bins.map { String(format:"%@ mm: %.3f mm over %d of %d poses, reference %.3f mm in",$0.depthMM,
                                             $0.comparableDentP95MM,$0.comparablePoses,$0.poses,$0.referencePenetrationMM) })
            // The reference meets its limits in nearly every pose and leaves 0.05 mm at most there.
            #expect(rig.bins.allSatisfy { $0.referenceUnconverged <= 2 && $0.resolvedPoses >= $0.poses-2 })
            #expect(rig.bins[0...2].allSatisfy { $0.referenceResidual <= 1.5e-3 })
            #expect(rig.bins.allSatisfy { $0.comparablePoses+$0.remotePoses+$0.shiftedPoses+$0.referenceUnconverged >= $0.poses })
            #expect(rig.bins.allSatisfy { $0.comparablePoses > $0.poses/2 && $0.comparableDentP95MM.isFinite })
            // Measured: within 3 mm up to 10 mm, a miss from 16 mm on.
            #expect(rig.bins[0].comparableWithinLimit && rig.bins[1].comparableWithinLimit)
            #expect(!rig.bins[3].comparableWithinLimit && !rig.bins[4].comparableWithinLimit)
            #expect(rig.bins.allSatisfy { $0.dentP95MM < $0.dentPointP95MM })
        }
        return
    }
    guard ProcessInfo.processInfo.environment["SKIN_RIG_STUDY"] == "1" else {
        let calf = try RigStudy.measure(fixtures[3],seeds:[761],poses:10)
        #expect(calf.name == "calf" && calf.probe == "sphere" && calf.handles > 32)
        #expect(calf.bins.count == 5 && calf.bins.map(\.poses).reduce(0,+) == 10)
        #expect(calf.bins.allSatisfy { $0.footprintP95MM.isFinite && $0.footprintP95MM <= $0.pointP95MM })
        #expect(calf.bins.contains { $0.samples > 0 && $0.footprintP95MM < $0.pointP95MM })
        // Against the relaxation the learned pose is the collider-free reference, so the dent
        // alone and the whole surface give the same distances to within the fit.
        #expect(calf.bins.allSatisfy { abs($0.dentP95MM-$0.footprintP95MM) < 0.2 && $0.shiftedPoses == 0 })
        #expect(calf.bins.allSatisfy { $0.comparablePoses+$0.remotePoses == $0.poses && $0.referenceUnconverged == 0 })
        return
    }
    let study = try RigStudy(seeds:[761])
    #expect(study.rigs.map(\.name) == fixtures.map(\.name))
    #expect(study.rigs.map(\.probe) == ["sphere","capsule","sphere","sphere","sphere"])
    #expect(study.iterations == 12 && study.posesPerSeed == 100)
    for rig in study.rigs {
        print(rig.name,rig.probe,rig.bins.map { String(format:"%@ mm %.3f mm",$0.depthMM,$0.footprintP95MM) })
        #expect(rig.bins.count == 5 && rig.bins.map(\.poses).reduce(0,+) == 100)
        #expect(rig.handles > 32 && rig.handles <= 256 && rig.tetrahedra.isMultiple(of:6))
        #expect(rig.bins.allSatisfy { $0.samples > 0 && $0.footprintP95MM.isFinite && $0.resolvedPoses <= $0.poses })
        // Requests beyond the 20 mm the runtime accepts are clamped, and miss the limit everywhere.
        #expect(rig.bins[4].depthMM == "21–30" && !rig.bins[4].withinLimit)
        if rig.probe == "sphere" {
            #expect(rig.bins.allSatisfy { $0.footprintP95MM < $0.pointP95MM })
            #expect(rig.bins[1].withinLimit && rig.bins[1].footprintP95MM < 2.5)
        } else {
            // Capsules are refined like spheres. The point field alone misses at every depth.
            #expect(rig.bins.allSatisfy { $0.footprintP95MM < $0.pointP95MM && $0.pointP95MM > 9 })
            #expect(rig.bins[1...2].allSatisfy { $0.withinLimit })
        }
    }
    let arm = study.rigs[0], thigh = study.rigs[2]
    #expect(arm.vertices == 660 && arm.handles == 77)
    #expect(arm.bins[1...3].allSatisfy { $0.withinLimit })
    #expect(arm.bins[3].footprintP95MM < 2.5)
    // Measured misses, kept visible: the thicker limb at 16–20 mm, and a reference
    // that leaves more than 1 mm of penetration in every pose that deep.
    #expect(thigh.thicknessMM > 150 && !thigh.bins[3].withinLimit)
    #expect(study.rigs.allSatisfy { $0.bins[3].resolvedPoses == 0 })
}

@Test func elasticStudyPairsBothMethodsWithTheSameReference() throws {
    let control = try RigStudy(seeds:[3917],poses:10,only:"arm")
    let study = try RigStudy(seeds:[3917],poses:10,elasticDents:true,only:"arm")
    #expect(study.elasticDents && !control.elasticDents)
    for (old,new) in zip(control.rigs[0].bins,study.rigs[0].bins) {
        #expect(old.comparableSamples == new.comparableSamples && old.samples == new.samples)
        #expect(old.originalDentP95MM == nil && new.originalDentP95MM == old.dentP95MM)
        if old.comparableSamples > 0 { #expect(new.originalComparableDentP95MM == old.comparableDentP95MM) }
        #expect((new.meanVolumeChangeError ?? -1) >= 0 && (new.originalMeanVolumeChangeError ?? -1) >= 0)
    }
}

#if !DEBUG
@Test func geometryAuditLeavesThePublishedTreatmentAndReferenceUntouched() throws {
    let ordinary = try RigStudy(seeds:[761],poses:10,guardFolds:true,only:"arm")
    let audited = try RigStudy(seeds:[761],poses:10,auditFolds:true,only:"arm")
    #expect(audited.guardFolds && audited.posedDents && audited.reference == "guarded")
    for (a,b) in zip(ordinary.rigs[0].bins,audited.rigs[0].bins) {
        let scored = try #require(b.geometryAudit)
        #expect(a.geometryAudit == nil && a.samples == scored.samples)
        #expect(a.footprintP95MM == b.footprintP95MM && a.uncheckedFootprintP95MM == b.uncheckedFootprintP95MM)
        #expect(a.referenceMinimumVolumeRatio == b.referenceMinimumVolumeRatio)
        #expect(scored.decisions.count == b.foldFallbacks)
        #expect(scored.alternateCount <= scored.decisions.count)
        if scored.alternateCount == 0 && scored.samples > 0 {
            #expect(scored.footprintP95MM == b.uncheckedFootprintP95MM)
            #expect(scored.meanVolumeChangeError == b.uncheckedMeanVolumeChangeError)
        }
    }
}

@Test func posedStudyPreservesTheGuardedFixturesAndBothJointBands() throws {
    let before = try RigStudy(seeds:[761],poses:10,guardedTraining:true,elasticDents:true,only:"arm")
    let after = try RigStudy(seeds:[761],poses:10,posedDents:true,only:"arm")
    #expect(after.reference == "guarded" && after.posedDents && after.elasticDents)
    let old = before.rigs[0], new = after.rigs[0]
    #expect(old.bins.count == 5 && new.bins.count == old.bins.count)
    #expect(new.coveredTo20MM?.samples == new.bins.dropLast().reduce(0) { $0+$1.samples })
    #expect(new.dentTo20MM?.samples == new.coveredTo20MM?.samples)
    for (prior,current) in zip(old.bins,new.bins) {
        #expect(prior.samples == current.samples && prior.poses == current.poses)
        #expect(prior.remotePoses == current.remotePoses && prior.contacts == current.contacts)
        #expect(prior.referenceMinimumVolumeRatio == current.referenceMinimumVolumeRatio)
        #expect(prior.referenceUnconverged == current.referenceUnconverged)
        guard current.samples > 0 else { continue }
        #expect(current.restElasticDentP95MM == prior.dentP95MM)
        #expect(current.restElasticFootprintP95MM == prior.footprintP95MM)
        #expect(current.restElasticMeanVolumeChangeError == prior.meanVolumeChangeError)
        let count = (current.within80MMOfJoint?.samples ?? 0)+(current.fartherFromJoint?.samples ?? 0)
        #expect(count == current.samples)
        #expect((current.capLowerBoundP95MM ?? .infinity) <= current.dentP95MM+0.001)
        #expect((current.footprintCapLowerBoundP95MM ?? .infinity) <= current.footprintP95MM+0.001)
    }
    #expect(new.bins.last?.dentWithinLimit == false)
    #expect((new.bins.last?.capLimitedSamples ?? 0) > 0)
}
#endif

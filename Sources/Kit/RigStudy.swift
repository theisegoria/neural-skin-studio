import Foundation
import simd

extension Body {
    /// A closed single-hinge limb for accuracy studies. `radius` maps the position along the
    /// limb, from −1 to 1, to the half-thickness in metres. `width` scales the hinge-axis
    /// direction. `corner` is the superellipse exponent of the cross-section: 2 is an ellipse
    /// and larger values flatten the sides. The winding matches `demo()`.
    static func limb(joint: String, length: Float, sections: Int, sides: Int, width: Float,
                     corner: Float, blend: Float, radius: (Float) -> Float) -> Body {
        var points: [Point] = [], weights: [Float] = [], indices: [SIMD3<Int>] = []
        for r in 0...sections {
            let t = Float(r)/Float(sections)*2-1
            let x = t*length*0.5
            let size = radius(t)
            let w = min(1,max(0,0.5+x/blend))
            for j in 0..<sides {
                let angle = Float(j)/Float(sides)*2 * .pi
                let s = sin(angle), c = cos(angle)
                let y = (s < 0 ? -1:1)*pow(abs(s),2/corner), z = (c < 0 ? -1:1)*pow(abs(c),2/corner)
                points.append(Point(x,size*y,size*width*z))
                weights.append(w*w*(3-2*w))
                if r > 0 {
                    let l = (r-1)*sides+j, h = (r-1)*sides+(j+1)%sides
                    indices.append(SIMD3(l,l+sides,h+sides))
                    indices.append(SIMD3(l,h+sides,h))
                }
            }
        }
        let top = sections*sides
        for i in 1..<(sides-1) {
            indices.append(SIMD3(0,i,i+1))
            indices.append(SIMD3(top,top+i+1,top+i))
        }
        return Body(points:points,weights:weights,triangles:indices,pivot:.zero,joint:joint,axis:Point(0,0,1))
    }
}

/// Precomputed dents against the nonlinear contact reference on synthetic limbs of other
/// sizes and cross-sections, with presses beyond the 20 mm the runtime accepts.
/// Every number compares two solvers in this tool. None is a physical measurement.
struct RigStudy: Encodable {
    /// Paired errors on the same initially covered vertices.
    struct PairedDistances: Encodable {
        let samples: Int
        let restElasticMeanMM, restElasticP95MM: Double
        let footprintMeanMM, footprintP95MM: Double
    }

    struct Bin: Encodable {
        let depthMM: String
        var poses = 0, contacts = 0, rejected = 0, samples = 0
        var footprintMeanMM = 0.0, footprintP95MM = 0.0
        var pointMeanMM = 0.0, pointP95MM = 0.0
        var surfaceMeanMM = 0.0, surfaceP95MM = 0.0
        var referencePenetrationMM = 0.0
        var withinLimit = false
        /// The subset of poses whose reference left no vertex more than 1 mm inside a probe.
        var resolvedPoses = 0, resolvedSamples = 0
        var resolvedFootprintP95MM = 0.0
        var resolvedWithinLimit = false
        /// Converged reference only: poses that missed the residual or penetration limit,
        /// the largest force residual and the smallest tetrahedral volume ratio.
        var referenceUnconverged = 0
        var referenceResidual = 0.0
        var referenceMinimumVolumeRatio = 1.0
        /// Converged reference only: poses where the press inverted a tetrahedron that the
        /// collider-free equilibrium leaves upright.
        var referenceInvertedPoses = 0
        /// The largest distance at a pressed handle between the collider-free reference
        /// surface and the predicted one. For the converged reference each probe is moved by
        /// that offset before the reference solve, so both solvers see the nominal depth.
        var referenceShiftMM = 0.0
        /// The dent alone: the reference with colliders minus the same reference without,
        /// against the predicted surface minus its collider-free pose, over the same vertices.
        var dentMeanMM = 0.0, dentP95MM = 0.0, dentPointP95MM = 0.0
        var dentWithinLimit = false
        /// Poses where a probe also covers a vertex more than 80 mm, measured on the rest
        /// mesh, from the handle it presses. This happens across a folded joint.
        var remotePoses = 0
        /// Poses where the collider-free reference surface is more than 2 mm from the
        /// predicted one at a pressed handle, so the two dents start from different states.
        var shiftedPoses = 0
        /// The dent error over the remaining poses: no remote cover, at most 2 mm of
        /// shift and, for the converged reference, both of its limits met.
        var comparablePoses = 0, comparableSamples = 0
        var comparableDentMeanMM = 0.0, comparableDentP95MM = 0.0
        var comparableWithinLimit = false
        var originalDentP95MM: Double?
        var originalComparableDentP95MM: Double?
        var restElasticFootprintMeanMM: Double?
        var restElasticFootprintP95MM: Double?
        var restElasticDentP95MM: Double?
        var restElasticMeanVolumeChangeError: Double?
        /// A 20 mm displacement budget cannot reduce error below
        /// max(0, distance to target - 20 mm), even with perfect direction.
        /// Dent compares loaded and free reference positions. Footprint
        /// compares the loaded reference to the predictor's starting pose.
        var capLowerBoundP95MM: Double?
        var capLimitedSamples: Int?
        var footprintCapLowerBoundP95MM: Double?
        var footprintCapLimitedSamples: Int?
        var within80MMOfJoint, fartherFromJoint: PairedDistances?
        var foldChecks = 0, foldFallbacks = 0
        var foldRiskPoses = 0
        var maximumBranchDifferenceMM: Double?
        var uncheckedFootprintMeanMM, uncheckedFootprintP95MM: Double?
        var uncheckedDentP95MM, uncheckedMeanVolumeChangeError: Double?
        var geometryAudit: FoldAudit?
        /// Mean absolute error of the change in enclosed volume, normalized
        /// by rest volume. The values are ratios, not percentage points.
        var meanVolumeChangeError: Double?
        var originalMeanVolumeChangeError: Double?
        var comparableVolumeChangeError: Double?
        var originalComparableVolumeChangeError: Double?
    }
    struct Rig: Encodable {
        let name, probe: String
        let vertices, tetrahedra, handles: Int
        let thicknessMM: Double
        var bins: [Bin]
        var coveredTo20MM: PairedDistances?
        var dentTo20MM: PairedDistances?
    }
    static let depths = [1...5,6...10,11...15,16...20,21...30]
    static let limitMM = 3.0
    let seeds: [UInt32]
    let posesPerSeed: Int
    /// Relaxation steps of training, or the guarded reference's warm start.
    let iterations: Int
    /// "guarded" uses the volume penalty for both fitting and loaded poses.
    let volumePenalty: VolumePenalty?
    let reference: String
    let elasticDents: Bool
    let posedDents: Bool
    let guardFolds: Bool
    let rigs: [Rig]

    struct Fixture {
        let name: String
        let body: Body
        var capsules = false
        var region = 0
    }

    static func fixtures() -> [Fixture] {
        func ends(_ t: Float) -> Float { pow(abs(t),18) }
        let thigh = Body.limb(joint:"Knee",length:0.44,sections:36,sides:28,width:0.92,corner:2,blend:0.20) {
            0.078-0.010*$0*$0-0.040*ends($0)
        }
        let calf = Body.limb(joint:"Ankle",length:0.42,sections:32,sides:22,width:0.95,corner:2,blend:0.16) {
            0.052-0.012*$0-0.022*ends($0)
        }
        let slab = Body.limb(joint:"Waist",length:0.46,sections:32,sides:32,width:2.0,corner:4,blend:0.18) {
            0.050-0.024*ends($0)
        }
        // "arm" with capsules is selected as "capsule" by `--only`.
        return [Fixture(name:"arm",body:Body.demo()),
                Fixture(name:"arm",body:Body.demo(),capsules:true),
                Fixture(name:"thigh",body:thigh,region:2),
                Fixture(name:"calf",body:calf),
                Fixture(name:"slab",body:slab,region:2)]
    }

    init(seeds: [UInt32] = [761,3917,246801], poses: Int = 100, iterations: Int = 12,
         converged: Bool = false, guardedTraining: Bool = false, elasticDents: Bool = false,
         posedDents: Bool = false, guardFolds: Bool = false, auditFolds: Bool = false, only: String? = nil) throws {
        guard !seeds.isEmpty, seeds.count <= 8, (10...200).contains(poses), (1...80).contains(iterations) else {
            throw StudioError("Use 1 to 8 seeds, 10 to 200 poses and 1 to 80 iterations.")
        }
        self.seeds = seeds
        let guardFolds = guardFolds || auditFolds
        self.guardFolds = guardFolds
        let posedDents = posedDents || guardFolds
        self.posedDents = posedDents
        let guardedTraining = guardedTraining || posedDents
        let elasticDents = elasticDents || posedDents
        self.elasticDents = elasticDents
        posesPerSeed = poses
        volumePenalty = guardedTraining ? VolumePenalty() : nil
        self.iterations = volumePenalty?.initialRelaxationSteps ?? iterations
        reference = guardedTraining ? "guarded" : (converged ? "converged" : "relaxation")
        let chosen = Self.fixtures().filter { only == nil || only == ($0.capsules ? "capsule" : $0.name) }
        guard !chosen.isEmpty else { throw StudioError("Use arm, thigh, calf, slab or capsule.") }
        rigs = try chosen.map {
            try Self.measure($0,seeds:seeds,poses:poses,iterations:iterations,converged:converged,
                             guardedTraining:guardedTraining,elasticDents:elasticDents,posedDents:posedDents,
                             guardFolds:guardFolds,auditFolds:auditFolds)
        }
    }

    static func measure(_ fixture: Fixture, seeds: [UInt32], poses: Int, iterations: Int = 12,
                        converged exact: Bool = false, guardedTraining: Bool = false, elasticDents: Bool = false,
                        posedDents: Bool = false, guardFolds: Bool = false, auditFolds: Bool = false) throws -> Rig {
        let guardFolds = guardFolds || auditFolds
        let posedDents = posedDents || guardFolds
        let guardedTraining = guardedTraining || posedDents
        let elasticDents = elasticDents || posedDents
        var p = Project()
        if guardedTraining { p["guardedTraining"] = 1 }
        if elasticDents { p["elasticDents"] = 1 }
        if posedDents { p["posedDents"] = 1 }
        if guardFolds { p["guardFolds"] = 1 }
        let options = ConvergedContactOptions(volumePenalty:guardedTraining ? VolumePenalty() : nil)
        p["dentRegion"] = Double(fixture.region)
        p["iterations"] = Double(iterations)
        let body = fixture.body
        let lattice = try Lattice(body,spacing:Float(p["cell"])*0.01,project:p)
        let model = try Correctives(lattice:lattice,project:p)
        let field = try DentField(lattice,p)
        var bins = depths.map { Bin(depthMM:"\($0.lowerBound)–\($0.upperBound)") }
        var footprint = [[Float]](repeating:[],count:bins.count), point = footprint, surface = footprint
        var resolved = footprint, dent = footprint, dentPoint = footprint, nominal = footprint
        var original = footprint, originalNominal = footprint
        var restElastic = footprint, restVolumeError = footprint, lowerBound = footprint
        var restFootprint = footprint, footprintBound = footprint
        var uncheckedFootprint = footprint, uncheckedDent = footprint, uncheckedVolume = footprint
        var auditError = footprint, auditDent = footprint, auditVolume = footprint
        var audits = [FoldAudit](repeating:FoldAudit(),count:bins.count)
        var near = footprint, away = footprint, nearBefore = footprint, awayBefore = footprint
        var volume = footprint, originalVolume = footprint, goodVolume = footprint, goodOriginalVolume = footprint
        let restVolume = body.volume(body.points)
        let span = depths.last!.upperBound
        for start in seeds {
            var seed = start
            for i in 0..<poses {
                try Task.checkCancellation()
                seed = seed &* 1664525 &+ 1013904223
                let angle = Float(seed%136)*Float.pi/180
                let correction = model.predict(angle:angle)
                let base = body.pose(angle:angle,dq:true,correction:correction)
                let bend = Bend(angle:angle,axis:body.axis,pivot:body.pivot)
                let millimetres = 1+(i*7)%span
                let depth = Float(millimetres)*0.001
                let bin = depths.firstIndex { $0.contains(millimetres) }!
                var colliders = [ExternalCollider](), pressed = [Int]()
                for j in 0...((i/5)%4) {
                    seed = seed &* 1664525 &+ 1013904223
                    let h = field.handles[Int(seed)%field.handles.count]
                    pressed.append(h.vertex)
                    let turn = bend.blended(body.weights[h.vertex])
                    let n = turn.act(h.normal)
                    if fixture.capsules {
                        // A 30 mm capsule lying along the limb, 50 mm between its end centres.
                        let along = turn.act(Point(1,0,0))*0.025
                        let centre = base[h.vertex]+n*(0.030-depth)
                        colliders.append(ExternalCollider(name:"Probe \(j)",kind:.capsule,center:centre-along,
                                                          radius:0.030,end:centre+along))
                    } else {
                        colliders.append(ExternalCollider(name:"Probe \(j)",kind:.sphere,
                                                          center:base[h.vertex]+n*(0.035-depth),radius:0.035))
                    }
                }
                var test = p
                test.contactCases = colliders
                let reference: Solution
                let free: Solution
                var settled = true
                var shift = Float.zero
                if exact || guardedTraining {
                    let (rest,unloaded) = try Engine.solveConverged(lattice,p,angle,options:options)
                    free = rest
                    test.contactCases = zip(colliders,pressed).map { collider,vertex in
                        let move = rest.vertices[vertex]-base[vertex]
                        return ExternalCollider(name:collider.name,kind:collider.kind,center:collider.center+move,
                                                radius:collider.radius,end:collider.end.map { $0+move })
                    }
                    let (solution,report) = try Engine.solveConverged(lattice,test,angle,options:options)
                    reference = solution
                    settled = report.converged && unloaded.converged
                    if report.invertedTetrahedra > unloaded.invertedTetrahedra { bins[bin].referenceInvertedPoses += 1 }
                    if !settled { bins[bin].referenceUnconverged += 1 }
                    bins[bin].referenceResidual = max(bins[bin].referenceResidual,report.relativeResidual)
                    bins[bin].referenceMinimumVolumeRatio = min(bins[bin].referenceMinimumVolumeRatio,
                                                                report.minimumVolumeRatio)
                } else {
                    reference = try Engine.solve(lattice,test,angle,external:true)
                    free = try Engine.solve(lattice,p,angle)
                }
                let (pointOnly,_) = try field.pose(angle,correction,colliders,refine:false)
                let (predicted,response) = try field.pose(angle,correction,colliders,latticePoses:p.elasticPoses(model))
                if response.foldRisk { bins[bin].foldRiskPoses += 1 }
                if response.foldChecked {
                    bins[bin].foldChecks += 1
                    bins[bin].maximumBranchDifferenceMM = max(bins[bin].maximumBranchDifferenceMM ?? 0,
                                                               Double(response.branchDifference)*1000)
                }
                if response.foldFallback { bins[bin].foldFallbacks += 1 }
                let unchecked = response.foldFallback
                    ? try field.pose(angle,correction,colliders,latticePoses:model.latticePoses).0
                    : predicted
                var audited = unchecked
                if auditFolds && response.foldFallback {
                    let choice = FoldComparison(unloaded:base,posed:unchecked,alternate:predicted,
                                                triangles:body.triangles,probes:colliders)
                    audits[bin].record(choice,seed:start,pose:i,depth:millimetres)
                    if choice.choosesAlternate { audited = predicted }
                }
                let before = posedDents ? try field.pose(angle,correction,colliders).0 : nil
                let legacy = elasticDents ? try field.pose(angle,correction,colliders,useElastic:false).0 : nil
                bins[bin].poses += 1
                bins[bin].contacts += colliders.count
                bins[bin].rejected += response.rejected
                bins[bin].referencePenetrationMM = max(bins[bin].referencePenetrationMM,
                    1000*Double(reference.contact?.maximumPenetrationMeters ?? 0))
                let converged = settled && (reference.contact?.maximumPenetrationMeters ?? 0) <= 0.001
                if converged { bins[bin].resolvedPoses += 1 }
                for vertex in pressed { shift = max(shift,simd_distance(free.vertices[vertex],base[vertex])) }
                bins[bin].referenceShiftMM = max(bins[bin].referenceShiftMM,1000*Double(shift))
                let remote = zip(colliders,pressed).contains { collider,vertex in
                    base.indices.contains {
                        collider.sample(base[$0]).distance < 0 && simd_distance(body.points[$0],body.points[vertex]) > 0.08
                    }
                }
                if remote { bins[bin].remotePoses += 1 }
                if shift > 0.002 { bins[bin].shiftedPoses += 1 }
                let comparable = settled && !remote && shift <= 0.002
                if comparable { bins[bin].comparablePoses += 1 }
                if let legacy {
                    let startVolume = body.volume(base)
                    let expected = body.volume(reference.vertices)-body.volume(free.vertices)
                    let error = abs(body.volume(predicted)-startVolume-expected)/restVolume
                    let oldError = abs(body.volume(legacy)-startVolume-expected)/restVolume
                    if let before { restVolumeError[bin].append(abs(body.volume(before)-startVolume-expected)/restVolume) }
                    if guardFolds { uncheckedVolume[bin].append(abs(body.volume(unchecked)-startVolume-expected)/restVolume) }
                    if auditFolds { auditVolume[bin].append(abs(body.volume(audited)-startVolume-expected)/restVolume) }
                    volume[bin].append(error)
                    originalVolume[bin].append(oldError)
                    if comparable {
                        goodVolume[bin].append(error)
                        goodOriginalVolume[bin].append(oldError)
                    }
                }
                for v in predicted.indices {
                    let error = simd_distance(reference.vertices[v],predicted[v])
                    surface[bin].append(error)
                    if colliders.contains(where:{ $0.sample(base[v]).distance < 0 }) {
                        footprint[bin].append(error)
                        if converged { resolved[bin].append(error) }
                        point[bin].append(simd_distance(reference.vertices[v],pointOnly[v]))
                        let moved = base[v]+reference.vertices[v]-free.vertices[v]
                        if auditFolds {
                            auditDent[bin].append(simd_distance(moved,audited[v]))
                            auditError[bin].append(simd_distance(reference.vertices[v],audited[v]))
                        }
                        if guardFolds {
                            uncheckedDent[bin].append(simd_distance(moved,unchecked[v]))
                            uncheckedFootprint[bin].append(simd_distance(reference.vertices[v],unchecked[v]))
                        }
                        if let before {
                            restElastic[bin].append(simd_distance(moved,before[v]))
                            lowerBound[bin].append(max(0,simd_distance(reference.vertices[v],free.vertices[v])-0.020))
                            let oldDistance = simd_distance(reference.vertices[v],before[v])
                            restFootprint[bin].append(oldDistance)
                            footprintBound[bin].append(max(0,simd_distance(reference.vertices[v],base[v])-0.020))
                            if simd_distance(body.points[v],body.pivot) < 0.08 {
                                near[bin].append(error)
                                nearBefore[bin].append(oldDistance)
                            } else {
                                away[bin].append(error)
                                awayBefore[bin].append(oldDistance)
                            }
                        }
                        if let legacy {
                            let old = simd_distance(moved,legacy[v])
                            original[bin].append(old)
                            if comparable { originalNominal[bin].append(old) }
                        }
                        dent[bin].append(simd_distance(moved,predicted[v]))
                        if comparable { nominal[bin].append(simd_distance(moved,predicted[v])) }
                        dentPoint[bin].append(simd_distance(moved,pointOnly[v]))
                    }
                }
            }
        }
        func mean(_ values: [Float]) -> Double {
            values.isEmpty ? 0 : 1000*values.reduce(0.0) { $0+Double($1) }/Double(values.count)
        }
        func p95(_ values: [Float]) -> Double {
            values.isEmpty ? 0 : 1000*Double(values.sorted()[values.count*95/100])
        }
        func band(_ a: [Float],_ b: [Float]) -> PairedDistances? {
            guard !b.isEmpty else { return nil }
            return PairedDistances(samples:b.count,restElasticMeanMM:mean(a),restElasticP95MM:p95(a),
                                   footprintMeanMM:mean(b),footprintP95MM:p95(b))
        }
        for i in bins.indices {
            if elasticDents {
                bins[i].originalDentP95MM = original[i].isEmpty ? nil : p95(original[i])
                bins[i].originalComparableDentP95MM = originalNominal[i].isEmpty ? nil : p95(originalNominal[i])
                func ratio(_ samples: [Float]) -> Double? {
                    samples.isEmpty ? nil : samples.reduce(0.0) { $0+Double($1) }/Double(samples.count)
                }
                bins[i].meanVolumeChangeError = ratio(volume[i])
                if auditFolds {
                    audits[i].meanVolumeChangeError = ratio(auditVolume[i])
                    audits[i].samples = auditError[i].count
                    if !auditError[i].isEmpty {
                        let p = p95(auditError[i])
                        audits[i].footprintMeanMM = mean(auditError[i])
                        audits[i].footprintP95MM = p
                        audits[i].dentP95MM = p95(auditDent[i])
                        audits[i].withinLimit = p < limitMM
                    }
                    bins[i].geometryAudit = audits[i]
                }
                if !uncheckedFootprint[i].isEmpty {
                    bins[i].uncheckedFootprintMeanMM = mean(uncheckedFootprint[i])
                    bins[i].uncheckedFootprintP95MM = p95(uncheckedFootprint[i])
                    bins[i].uncheckedDentP95MM = p95(uncheckedDent[i])
                    bins[i].uncheckedMeanVolumeChangeError = ratio(uncheckedVolume[i])
                }
                if !lowerBound[i].isEmpty {
                    bins[i].restElasticFootprintMeanMM = mean(restFootprint[i])
                    bins[i].restElasticFootprintP95MM = p95(restFootprint[i])
                    bins[i].restElasticDentP95MM = p95(restElastic[i])
                    bins[i].restElasticMeanVolumeChangeError = ratio(restVolumeError[i])
                    bins[i].capLowerBoundP95MM = p95(lowerBound[i])
                    bins[i].capLimitedSamples = lowerBound[i].filter { Double($0)*1000 >= limitMM }.count
                    bins[i].footprintCapLowerBoundP95MM = p95(footprintBound[i])
                    bins[i].footprintCapLimitedSamples = footprintBound[i].filter { Double($0)*1000 >= limitMM }.count
                    bins[i].within80MMOfJoint = band(nearBefore[i],near[i])
                    bins[i].fartherFromJoint = band(awayBefore[i],away[i])
                }
                bins[i].originalMeanVolumeChangeError = ratio(originalVolume[i])
                bins[i].comparableVolumeChangeError = ratio(goodVolume[i])
                bins[i].originalComparableVolumeChangeError = ratio(goodOriginalVolume[i])
            }
            bins[i].samples = footprint[i].count
            bins[i].footprintMeanMM = mean(footprint[i]); bins[i].footprintP95MM = p95(footprint[i])
            bins[i].pointMeanMM = mean(point[i]); bins[i].pointP95MM = p95(point[i])
            bins[i].surfaceMeanMM = mean(surface[i]); bins[i].surfaceP95MM = p95(surface[i])
            bins[i].withinLimit = bins[i].samples > 0 && bins[i].footprintP95MM < limitMM
            bins[i].dentMeanMM = mean(dent[i]); bins[i].dentP95MM = p95(dent[i])
            bins[i].dentPointP95MM = p95(dentPoint[i])
            bins[i].dentWithinLimit = bins[i].samples > 0 && bins[i].dentP95MM < limitMM
            bins[i].comparableSamples = nominal[i].count
            bins[i].comparableDentMeanMM = mean(nominal[i]); bins[i].comparableDentP95MM = p95(nominal[i])
            bins[i].comparableWithinLimit = !nominal[i].isEmpty && bins[i].comparableDentP95MM < limitMM
            bins[i].resolvedSamples = resolved[i].count
            bins[i].resolvedFootprintP95MM = p95(resolved[i])
            bins[i].resolvedWithinLimit = !resolved[i].isEmpty && bins[i].resolvedFootprintP95MM < limitMM
        }
        let low = body.points.reduce(body.points[0],simd_min), high = body.points.reduce(body.points[0],simd_max)
        var result = Rig(name:fixture.name,probe:fixture.capsules ? "capsule":"sphere",vertices:body.points.count,
                         tetrahedra:lattice.count,handles:field.handles.count,
                         thicknessMM:1000*Double(high.y-low.y),bins:bins)
        if posedDents {
            let inRange = depths.indices.filter { depths[$0].upperBound <= 20 }
            result.coveredTo20MM = band(inRange.flatMap { restFootprint[$0] },inRange.flatMap { footprint[$0] })
            result.dentTo20MM = band(inRange.flatMap { restElastic[$0] },inRange.flatMap { dent[$0] })
        }
        return result
    }

    /// `--guard-volume` changes both the converged reference and the training targets.
    static func run(_ args: [String]) throws -> String {
        var seeds: [UInt32] = [761,3917,246801], iterations = 12
        var only: String?
        var args = args
        let converged = args.contains("--converged")
        let audit = args.contains("--audit-folds")
        let folds = args.contains("--guard-folds") || audit
        guard !(folds && args.contains("--posed-dents")) else { throw StudioError(Engine.help) }
        let posed = args.contains("--posed-dents") || folds
        let guarded = args.contains("--guard-volume") || posed
        let elastic = args.contains("--elastic-dents") || posed
        guard !guarded || (!converged && !args.contains("--iterations")) else { throw StudioError(Engine.help) }
        args.removeAll { ["--converged","--guard-volume","--elastic-dents","--posed-dents","--guard-folds","--audit-folds"].contains($0) }
        var index = 1
        while index < args.count {
            guard index+1 < args.count else { throw StudioError(Engine.help) }
            switch args[index] {
            case "--seed":
                guard let seed = UInt32(args[index+1]) else { throw StudioError(Engine.help) }
                seeds = [seed]
            case "--iterations":
                guard let n = Int(args[index+1]), (1...80).contains(n) else { throw StudioError(Engine.help) }
                iterations = n
            case "--only": only = args[index+1]
            default: throw StudioError(Engine.help)
            }
            index += 2
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(RigStudy(seeds:seeds,iterations:iterations,converged:converged,
                                                          guardedTraining:guarded,elasticDents:elastic,
                                                          posedDents:posed,guardFolds:folds,auditFolds:audit,only:only)),as:UTF8.self)
    }
}

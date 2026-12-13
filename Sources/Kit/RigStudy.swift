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
    struct Bin: Encodable {
        let depthMM: String
        var poses = 0, contacts = 0, rejected = 0, samples = 0
        var footprintMeanMM = 0.0, footprintP95MM = 0.0
        var pointMeanMM = 0.0, pointP95MM = 0.0
        var surfaceP95MM = 0.0
        var referencePenetrationMM = 0.0
        var withinLimit = false
        /// The subset of poses whose reference left no vertex more than 1 mm inside a probe.
        var resolvedPoses = 0, resolvedSamples = 0
        var resolvedFootprintP95MM = 0.0
        var resolvedWithinLimit = false
    }
    struct Rig: Encodable {
        let name, probe: String
        let vertices, tetrahedra, handles: Int
        let thicknessMM: Double
        var bins: [Bin]
    }
    static let depths = [1...5,6...10,11...15,16...20,21...30]
    static let limitMM = 3.0
    let seeds: [UInt32]
    let posesPerSeed: Int
    /// Relaxation steps of the reference and of the training solves. The project default is 12.
    let iterations: Int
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
        return [Fixture(name:"arm",body:Body.demo()),
                Fixture(name:"arm",body:Body.demo(),capsules:true),
                Fixture(name:"thigh",body:thigh,region:2),
                Fixture(name:"calf",body:calf),
                Fixture(name:"slab",body:slab,region:2)]
    }

    init(seeds: [UInt32] = [761,3917,246801], poses: Int = 100, iterations: Int = 12) throws {
        guard !seeds.isEmpty, seeds.count <= 8, (10...200).contains(poses), (1...80).contains(iterations) else {
            throw StudioError("Use 1 to 8 seeds, 10 to 200 poses and 1 to 80 iterations.")
        }
        self.seeds = seeds
        posesPerSeed = poses
        self.iterations = iterations
        rigs = try Self.fixtures().map { try Self.measure($0,seeds:seeds,poses:poses,iterations:iterations) }
    }

    static func measure(_ fixture: Fixture, seeds: [UInt32], poses: Int, iterations: Int = 12) throws -> Rig {
        var p = Project()
        p["dentRegion"] = Double(fixture.region)
        p["iterations"] = Double(iterations)
        let body = fixture.body
        let lattice = try Lattice(body,spacing:Float(p["cell"])*0.01,project:p)
        let model = try Correctives(lattice:lattice,project:p)
        let field = try DentField(lattice,p)
        var bins = depths.map { Bin(depthMM:"\($0.lowerBound)–\($0.upperBound)") }
        var footprint = [[Float]](repeating:[],count:bins.count), point = footprint, surface = footprint
        var resolved = footprint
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
                var colliders = [ExternalCollider]()
                for j in 0...((i/5)%4) {
                    seed = seed &* 1664525 &+ 1013904223
                    let h = field.handles[Int(seed)%field.handles.count]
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
                let reference = try Engine.solve(lattice,test,angle,external:true)
                let (pointOnly,_) = try field.pose(angle,correction,colliders,refine:false)
                let (predicted,response) = try field.pose(angle,correction,colliders)
                bins[bin].poses += 1
                bins[bin].contacts += colliders.count
                bins[bin].rejected += response.rejected
                bins[bin].referencePenetrationMM = max(bins[bin].referencePenetrationMM,
                    1000*Double(reference.contact?.maximumPenetrationMeters ?? 0))
                let converged = (reference.contact?.maximumPenetrationMeters ?? 0) <= 0.001
                if converged { bins[bin].resolvedPoses += 1 }
                for v in predicted.indices {
                    let error = simd_distance(reference.vertices[v],predicted[v])
                    surface[bin].append(error)
                    if colliders.contains(where:{ $0.sample(base[v]).distance < 0 }) {
                        footprint[bin].append(error)
                        if converged { resolved[bin].append(error) }
                        point[bin].append(simd_distance(reference.vertices[v],pointOnly[v]))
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
        for i in bins.indices {
            bins[i].samples = footprint[i].count
            bins[i].footprintMeanMM = mean(footprint[i]); bins[i].footprintP95MM = p95(footprint[i])
            bins[i].pointMeanMM = mean(point[i]); bins[i].pointP95MM = p95(point[i])
            bins[i].surfaceP95MM = p95(surface[i])
            bins[i].withinLimit = bins[i].samples > 0 && bins[i].footprintP95MM < limitMM
            bins[i].resolvedSamples = resolved[i].count
            bins[i].resolvedFootprintP95MM = p95(resolved[i])
            bins[i].resolvedWithinLimit = !resolved[i].isEmpty && bins[i].resolvedFootprintP95MM < limitMM
        }
        let low = body.points.reduce(body.points[0],simd_min), high = body.points.reduce(body.points[0],simd_max)
        return Rig(name:fixture.name,probe:fixture.capsules ? "capsule":"sphere",vertices:body.points.count,
                   tetrahedra:lattice.count,handles:field.handles.count,
                   thicknessMM:1000*Double(high.y-low.y),bins:bins)
    }

    /// `check-rigs [--seed unsigned] [--iterations 1...80]`
    static func run(_ args: [String]) throws -> String {
        var seeds: [UInt32] = [761,3917,246801], iterations = 12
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
            default: throw StudioError(Engine.help)
            }
            index += 2
        }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(RigStudy(seeds:seeds,iterations:iterations)),as:UTF8.self)
    }
}

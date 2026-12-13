import Foundation
import simd

/// Independent quasi-static test. Minimise the full nonlinear elastic energy
/// under an exact normal-displacement constraint. The constraint multiplier
/// dE/d(depth) is the reaction. No response fields, capacitance entries or fitted
/// modes enter this solve.
struct HeldPointReference {
    let newtons, neighbourNewtons, residual, energy: Double
    let minimumDeterminant: Float
    let iterations: Int

    init(_ grid: Lattice,_ p: Project,handle: DentField.Handle,depth: Float,
         neighbour: DentField.Handle? = nil) throws {
        guard (0.001...0.02).contains(depth) else { throw StudioError("Invalid contact depth.") }
        let young = Float(p["stiffness"])*1000, nu = Float(p["poisson"])
        let mu = young/(2*(1+nu)), bulk = mu+young*nu/((1+nu)*(1-2*nu))
        let tether = Float(p.values["gradient"] ?? 0.75)
        let h = grid.spacing
        let k = grid.mass.indices.map { i in
            bulk*grid.mass[i]*(0.08+tether*abs(2*grid.weights[i]-1))/(h*h)
        }
        let inverse = grid.mass.indices.map { i in
            h*h/(bulk*grid.mass[i]*max(1,grid.gains[i]))
        }
        let row = grid.bindings[handle.vertex].map { ($0.0,-handle.normal*$0.1) }
        let other = neighbour.map { h in grid.bindings[h.vertex].map { ($0.0,-h.normal*$0.1) } } ?? []
        // Project onto one or two simultaneous constraints with the exact
        // binding Gram matrix. No sampled response matrix enters this step.
        let a = row.reduce(Float.zero) { $0+inverse[$1.0]*simd_length_squared($1.1) }
        let b = other.isEmpty ? 1 : other.reduce(Float.zero) { $0+inverse[$1.0]*simd_length_squared($1.1) }
        var cross: Float = 0
        for (i,v) in row {
            for (j,w) in other where i == j { cross += inverse[i]*simd_dot(v,w) }
        }
        let determinant = a*b-cross*cross
        guard determinant > 1e-6*a*b,determinant.isFinite else { throw StudioError("Degenerate contact binding.") }
        func multipliers(_ x: Float,_ y: Float) -> (Float,Float) {
            ((b*x-cross*y)/determinant,(a*y-cross*x)/determinant)
        }
        func evaluate(_ u: [Point],_ gradient: inout [Point]) -> Double {
            var attachment = 0.0
            for i in u.indices {
                gradient[i] = k[i]*u[i]
                attachment += Double(k[i]*simd_length_squared(u[i]))
            }
            return 0.5*attachment+grid.releaseStress(u,mu:mu,bulk:bulk,gradient:&gradient,
                                                    measure:true,preserveOrientation:true)
        }
        // Move the constraint by bounded increments. Projecting a deep press
        // into a flat rest pose in one step can invert the starting tetrahedra.
        let stages = max(1,Int(ceil(depth/(h*0.1))))
        var stage = 1, goal = depth/Float(stages)
        func project(_ u: inout [Point]) {
            let deficit = goal-row.reduce(Float.zero) { $0+simd_dot($1.1,u[$1.0]) }
            let second = other.isEmpty ? 0 : goal-other.reduce(Float.zero) { $0+simd_dot($1.1,u[$1.0]) }
            let (x,y) = multipliers(deficit,second)
            for (i,v) in row { u[i] += v*(inverse[i]*x) }
            for (i,v) in other { u[i] += v*(inverse[i]*y) }
        }
        var u = [Point](repeating:.zero,count:k.count)
        var trial = u, g = u, search = u, last = u
        project(&u)
        var value = evaluate(u,&g)
        var previousSquared = 0.0
        var step: Float = 0.045
        let limit = 256*stages
        for iteration in 0...limit {
            if iteration.isMultiple(of:8) { try Task.checkCancellation() }
            let first = row.reduce(Float.zero) { $0+inverse[$1.0]*simd_dot(g[$1.0],$1.1) }
            let second = other.reduce(Float.zero) { $0+inverse[$1.0]*simd_dot(g[$1.0],$1.1) }
            let (force,otherForce) = multipliers(first,second)
            for (i,v) in row { g[i] -= force*v }
            for (i,v) in other { g[i] -= otherForce*v }
            var norm = 0.0, squared = 0.0, difference = 0.0
            for i in g.indices {
                let magnitude = Double(simd_length_squared(g[i]))
                norm += magnitude
                squared += Double(inverse[i])*magnitude
                difference += Double(inverse[i]*simd_dot(g[i],g[i]-last[i]))
            }
            let relative = sqrt(norm)/max(1e-9,hypot(Double(force),Double(otherForce)))
            guard value.isFinite, force.isFinite,relative.isFinite else {
                throw StudioError("Nonfinite force reference.")
            }
            if stage < stages && relative <= 0.002 {
                stage += 1
                let previousGoal = goal
                goal = stage == stages ? depth : depth*Float(stage)/Float(stages)
                // Extrapolate the whole equilibrium, rather than putting the
                // next increment exclusively on the eight interpolation nodes.
                for i in u.indices { u[i] *= goal/previousGoal }
                project(&u)
                previousSquared = 0
                step = 0.045
                value = evaluate(u,&g)
                continue
            }
            if relative <= 0.001 || iteration == limit {
                guard stage == stages else { throw StudioError("Contact continuation did not converge.") }
                newtons = Double(force)
                neighbourNewtons = Double(otherForce)
                residual = relative
                energy = value
                iterations = iteration
                minimumDeterminant = grid.tets.reduce(Float.infinity) { lowest,tet in
                    let v = tet.indices, a = u[v.x]
                    let du = Matrix(columns:(u[v.y]-a,u[v.z]-a,u[v.w]-a))*tet.inv
                    return min(lowest,(matrix_identity_float3x3+du).determinant)
                }
                return
            }
            let beta = previousSquared > 0 ? Float(max(0,min(1,difference/previousSquared))) : 0
            var slope = 0.0
            for i in g.indices {
                search[i] = search[i]*beta-g[i]*inverse[i]
                slope += Double(simd_dot(search[i],g[i]))
                last[i] = g[i]
            }
            previousSquared = squared
            if slope >= -0.1*squared {
                for i in g.indices { search[i] = -g[i]*inverse[i] }
                slope = -squared
            }
            step = min(0.25,max(1e-4,step*1.5))
            var next = Double.infinity
            for _ in 0..<20 {
                for i in g.indices { trial[i] = u[i]+search[i]*step }
                project(&trial)
                next = evaluate(trial,&g)
                if next <= value*(1+2e-7)+0.0001*Double(step)*slope { break }
                step *= 0.5
            }
            guard next.isFinite,next <= value*(1+1e-6) else { throw StudioError("Force reference line search failed.") }
            swap(&u,&trial)
            value = next
        }
        throw StudioError("Force reference unavailable.")
    }
}

/// Position-positive-inward, one-step-lagged rigid slider. The press is held by
/// a constant dead load. The energy includes its potential relative to equilibrium.
struct DentHold: Encodable {
    let handle, frames, rateHz: Int
    let massKg, dampingNsPerM, stiffnessNPerM, preloadN: Double
    let initialJoules, peakJoules, finalJoules, peakStepGrowthJoules, minDepth, maxDepth: Double
    let stable: Bool

    init(field: DentField,id: Int,rate: Int = 240,mass: Double = 2,dampingRatio: Double = 1) throws {
        guard field.compliance.indices.contains(id), (30...1000).contains(rate),
              (0.01...1000).contains(mass), (0...10).contains(dampingRatio) else {
            throw StudioError("Invalid host parameters.")
        }
        let h = field.handles[id], dt = 1/Double(rate)
        func load(_ depth: Double) throws -> Double {
            let c = DentContact(position:field.body.points[h.vertex],normal:h.normal,depth:Float(depth))
            let solution = try field.reactions([c],angle:0,mesh:false)
            guard solution.active == 1 else { throw StudioError("The host lost its contact.") }
            return Double(solution.reactions[0].newtons)
        }
        let k = 1/Double(field.compliance[id])
        let target = 0.01, preload = k*target
        let drag = 2*dampingRatio*sqrt(k*mass)
        var x = 0.012, v = 0.0
        var pending = try load(x)
        let initial = 0.5*k*(x-target)*(x-target)
        var peak = initial, end = initial, growth = 0.0, lower = x, upper = x
        var completed = 0
        for step in 0..<(rate*600) {
            if step.isMultiple(of:1024) { try Task.checkCancellation() }
            let next = try load(x)
            v = (v+dt*(preload-pending)/mass)/(1+dt*drag/mass)
            x += dt*v
            pending = next
            let energy = 0.5*mass*v*v + 0.5*k*(x-target)*(x-target)
            guard energy.isFinite else { throw StudioError("Nonfinite host energy.") }
            peak = max(peak,energy)
            growth = max(growth,energy-end)
            end = energy
            lower = min(lower,x)
            upper = max(upper,x)
            completed += 1
            if peak > initial*(1+1e-6) || !(0.000001...0.02).contains(x) { break }
        }
        handle = id; frames = completed; rateHz = rate; massKg = mass
        dampingNsPerM = drag; stiffnessNPerM = k; preloadN = preload
        initialJoules = initial; peakJoules = peak; finalJoules = end
        peakStepGrowthJoules = growth; minDepth = lower; maxDepth = upper
        stable = completed == rate*600 && peak <= initial*(1+1e-6) && end <= initial
    }
}

enum DentForceStudy {
    struct Row: Encodable {
        let handle: Int
        let neighbour: Int?
        let depthMM, solvedN, referenceN, residual, relativeError: Double
        let minimumDeterminant: Float
        let withinLimit: Bool
    }
    struct Report: Encodable {
        let results: [Row]
        let passed, total: Int
        let hold, undampedControl, unstableControl: DentHold
    }

    static func run(_ p: Project,options: [String]) throws -> String {
        var mm = 10, index: Int?, vertex: Int?, vectors: URL?
        var args = options.makeIterator(), seen = Set<String>()
        while let key = args.next() {
            guard seen.insert(key).inserted else { throw StudioError(Engine.help) }
            if key == "--paired" || key == "--off-handle" || key == "--profile" { continue }
            guard let s = args.next() else { throw StudioError(Engine.help) }
            if key == "--vectors" {
                guard !FileManager.default.fileExists(atPath:s) else { throw StudioError("Use a new vectors file.") }
                vectors = URL(fileURLWithPath:s)
                continue
            }
            guard let value = Int(s) else { throw StudioError(Engine.help) }
            switch key {
            case "--depth-mm" where (1...20).contains(value): mm = value
            case "--handle" where value >= 0: index = value
            case "--vertex" where value >= 0: vertex = value
            default: throw StudioError(Engine.help)
            }
        }
        let offHandle = seen.contains("--off-handle")
        guard !seen.contains("--profile") || offHandle || vertex != nil else { throw StudioError("--profile requires --off-handle or --vertex.") }
        guard !(offHandle && vertex != nil), !(index != nil && vertex != nil),
              !((offHandle || vertex != nil) && seen.contains("--paired")) else {
            throw StudioError("Use --off-handle or --vertex separately from --paired.")
        }
        let (grid,_) = try Engine.cache.read(p,train:false)
        if let vertex,!grid.body.points.indices.contains(vertex) { throw StudioError("Invalid surface vertex.") }
        let field = try DentField(grid,p,reactions:true)
        if let index,!field.handles.indices.contains(index) { throw StudioError("Invalid contact handle.") }
        if offHandle || vertex != nil {
            return try AnchorStudy.run(grid:grid,project:p,field:field,depthMM:mm,
                                       handle:index,vertex:vertex,vectors:vectors,profile:seen.contains("--profile"))
        }
        let paired = seen.contains("--paired")
        guard !paired || field.handles.count > 1 else { throw StudioError("Select at least two handles.") }
        var rows = [Row]()
        var visited = Set<Int>()
        let depth = Float(mm)/1000
        for (i,h) in field.handles.enumerated() where index == nil || i == index {
            try Task.checkCancellation()
            var ids = [i]
            if paired {
                func distance(_ j: Int) -> Float {
                    simd_distance_squared(grid.body.points[h.vertex],grid.body.points[field.handles[j].vertex])
                }
                guard let j = field.handles.indices.filter({ $0 != i }).min(by:{ distance($0)<distance($1) }),
                      visited.insert(min(i,j)*field.handles.count+max(i,j)).inserted else { continue }
                ids.append(j)
            }
            let contacts = ids.map { id in
                let h = field.handles[id]
                return DentContact(position:grid.body.points[h.vertex],normal:h.normal,depth:depth)
            }
            let solved = try field.reactions(contacts,angle:Engine.radians(p),mesh:false)
            let ref = try HeldPointReference(grid,p,handle:h,depth:depth,
                                             neighbour:paired ? field.handles[ids[1]] : nil)
            for (slot,id) in ids.enumerated() {
                let force = Double(solved.reactions[slot].newtons)
                let target = slot == 0 ? ref.newtons : ref.neighbourNewtons
                let error = abs(force-target)/max(1e-9,abs(target))
                let valid = target > 0 && ref.residual <= 0.001 && ref.minimumDeterminant > 0
                rows.append(Row(handle:id,neighbour:paired ? ids[1-slot] : nil,depthMM:Double(mm),
                                solvedN:force,referenceN:target,residual:ref.residual,
                                relativeError:error,minimumDeterminant:ref.minimumDeterminant,
                                withinLimit:valid && error <= 0.2))
            }
        }
        let stiffest = index ?? field.compliance.indices.min { field.compliance[$0] < field.compliance[$1] }!
        let hold = try DentHold(field:field,id:stiffest)
        let undamped = try DentHold(field:field,id:stiffest,dampingRatio:0)
        let unstable = try DentHold(field:field,id:stiffest,rate:60,mass:0.05,dampingRatio:0)
        let report = Report(results:rows,passed:rows.filter(\.withinLimit).count,total:rows.count,
                            hold:hold,undampedControl:undamped,unstableControl:unstable)
        if let vectors { try writeVectors(p,to:vectors) }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(report),as:UTF8.self)
    }
}

extension DentForceStudy {
    /// Portable sample points, spanning changing joint transforms, one to
    /// eight simultaneous constraints, ties, occluded and rejected contacts.
    static func writeVectors(_ p: Project,to url: URL) throws {
        let (grid,fitted) = try Engine.cache.read(p,train:true)
        guard let fitted else { throw StudioError("Missing corrective model.") }
        let coupling = try DentCoupling(grid:grid,project:p)
        let handles = coupling.field.handles
        let body = grid.body
        var csv = "frame,count,angleRad,source,depthM,elapsedSeconds,handle,loadN,fx,fy,fz,dx,dy,dz,posedX,posedY,posedZ\n"
        for frame in 0..<96 {
            try Task.checkCancellation()
            let angle = Float(frame)*Float.pi/128
            let count = 1+frame%8
            var contacts = [DentContact](), sources = [Int](), elapsed = [Double]()
            for i in 0..<count {
                let duplicate = i == 1 && frame%3 == 0
                let id = duplicate ? sources[0] : (frame+i*11)%handles.count
                let h = handles[id]
                let invalid = i == 2 && frame%5 == 0
                let depth = duplicate && frame%2 == 0 ? contacts[0].depth : Float(1+(frame+3*i)%20)/1000
                sources.append(invalid ? -1 : id)
                contacts.append(DentContact(position:invalid ? body.pivot:body.points[h.vertex],
                                            normal:h.normal,depth:depth))
                elapsed.append(Double(frame%24)*0.00125)
            }
            let held = try coupling.apply(contacts,angle:angle)
            let tail = try coupling.release(held.reactions,seconds:elapsed)
            let combined = zip(fitted.predict(angle:angle),tail).map { $0+$1 }
            let posed = body.pose(angle:angle,dq:true,correction:combined)
            for i in 0..<count {
                let c = held.reactions[i], f = c.posedNewtons, v = handles[max(0,sources[i])].vertex
                let u = held.displacement[v], q = posed[v]
                let row = "\(frame),\(count),\(angle),\(sources[i]),\(contacts[i].depth),\(elapsed[i]),\(c.handle ?? -1),\(c.newtons)"
                csv += row+",\(f.x),\(f.y),\(f.z),\(u.x),\(u.y),\(u.z),\(q.x),\(q.y),\(q.z)\n"
            }
        }
        try Data(csv.utf8).write(to:url,options:.withoutOverwriting)
    }
}

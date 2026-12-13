import Foundation
import simd

/// Quarter of a fixed-base 2:2:1 block. Symmetry imposes zero
/// normal displacement on x=0 and y=0. On the other sides traction is zero.
/// Refine the two cells nearest the probe along each axis; interfaces conform.
extension Lattice {
    init(blockDivisions m: Int,widthMM: Int = 160) throws {
        guard [1,2,4,8,16].contains(m),[160,320].contains(widthMM) else {
            throw StudioError("Use 1, 2, 4, 8 or 16 contact subdivisions and a 160 or 320 mm block.")
        }
        let edge: Float = 0.01
        let n = widthMM/20-2+2*m, width = n+1
        func index(_ x:Int,_ y:Int,_ z:Int) -> Int { (z*width+y)*width+x }
        func at(_ i:Int) -> Float {
            i<=2*m ? Float(i)*edge/Float(m) : Float(2+i-2*m)*edge
        }
        var positions = [Point](), elements = [Tet](), surface = [SIMD3<Int>]()
        var volumes = [Float](repeating:0,count:width*width*width)
        for z in 0...n {
            for y in 0...n {
                for x in 0...n {
                    positions.append(Point(at(x),at(y),-at(z)))
                }
            }
        }
        for z in 0..<n {
            for y in 0..<n {
                for x in 0..<n {
                    let a = index(x,y,z), b = index(x,y,z+1)
                    let v = [a,a+1,a+width,a+width+1,b,b+1,b+width,b+width+1]
                    if z == 0 {
                        surface.append(SIMD3(v[0],v[1],v[3]))
                        surface.append(SIMD3(v[0],v[3],v[2]))
                    }
                    for (i,j) in [(1,3),(3,2),(2,6),(6,4),(4,5),(5,1)] {
                        let tet = Tet(SIMD4(a,v[i],v[j],v[7]),positions)
                        elements.append(tet)
                        for k in 0..<4 { volumes[tet.indices[k]] += tet.volume*0.25 }
                    }
                }
            }
        }
        body = Body(points:Array(positions.prefix(width*width)),weights:Array(repeating:0,count:width*width),
                    triangles:surface,pivot:.zero,joint:"Block",axis:Point(0,0,1))
        nodes = positions
        tets = elements
        weights = Array(repeating:0,count:positions.count)
        gains = Array(repeating:1,count:positions.count)
        mass = volumes
        spacing = edge/Float(m)
        bindings = (0..<(width*width)).map { [($0,Float(1))] }
    }
}

struct BlockIndentation: Encodable {
    let subdivisions, widthMM, quarterTetrahedra, iterations, activeQuarterNodes: Int
    let depthMM, surfaceCellMM, penaltyN, hertzN, relativeError, penetrationMM, relativeResidual: Double
    let withinLimit: Bool

    /// Full Neo-Hookean energy plus the ordinary frictionless surface penalty.
    /// The force prediction uses only elastic stresses and penetration.
    init(grid: Lattice,subdivisions: Int,depth: Float) throws {
        let young: Float = 30000, nu: Float = 0.35, radius: Float = 0.04
        let mu = young/(2*(1+nu)), bulk = mu+young*nu/((1+nu)*(1-2*nu))
        let sphere = ExternalCollider(name:"Ball",kind:.sphere,center:Point(0,0,radius-depth),radius:radius)
        let areas = grid.vertexAreas()
        var diagonal = [Float](repeating:0,count:grid.nodes.count)
        for t in grid.tets {
            let rows = t.inv.transpose.columns
            let root = rows.0+rows.1+rows.2
            let factor = t.volume*(mu+bulk/3)
            diagonal[t.indices.x] += factor*simd_length_squared(root)
            diagonal[t.indices.y] += factor*simd_length_squared(rows.0)
            diagonal[t.indices.z] += factor*simd_length_squared(rows.1)
            diagonal[t.indices.w] += factor*simd_length_squared(rows.2)
        }
        let base = grid.nodes.last!.z
        let mask = grid.nodes.map { x in x.z == base ? Point.zero : Point(x.x == 0 ? 0:1,x.y == 0 ? 0:1,1) }
        var u = [Point](repeating:.zero,count:grid.nodes.count)
        var trial = u, g = u, pre = u, last = u, direction = u
        var contact = ContactReport()
        var normalK = diagonal
        func evaluate(_ x: [Point]) -> Double {
            for i in g.indices { g[i] = .zero }
            let elastic = grid.releaseStress(x,mu:mu,bulk:bulk,gradient:&g,measure:true,preserveOrientation:true)
            let surface = grid.body.points.indices.map { grid.nodes[$0]+x[$0] }
            for i in surface.indices { normalK[i] = 0 }
            contact = grid.externalContact([sphere],areas,young:young,surface:surface,gradient:&g,diagonal:&normalK,
                                           preciseSpheres:true)
            for i in g.indices { g[i] *= mask[i] }
            return elastic+Double(contact.energyJoules)
        }

        var energy = evaluate(u), prior = 0.0
        var step: Float = 0.5
        var relative = Double.infinity
        var count = 0
        let intervals = Int((-base/0.01).rounded())+2*(subdivisions-1)
        let limit = max(1200,4*intervals*intervals)
        for iter in 0...limit {
            count = iter
            if iter.isMultiple(of:8) { try Task.checkCancellation() }
            var squared = 0.0, difference = 0.0, residual = 0.0
            for i in g.indices {
                var z = g[i]/diagonal[i]
                if i < areas.count && normalK[i] > 0 {
                    let normal = sphere.sample(grid.nodes[i]+u[i]).gradient
                    z -= normal*(simd_dot(normal,z)*normalK[i]/(normalK[i]+diagonal[i]))
                }
                pre[i] = z
                squared += Double(simd_dot(z,g[i]))
                difference += Double(simd_dot(z,g[i]-last[i]))
                residual += Double(simd_length_squared(g[i]))
            }
            let load = contact.reactionNewtons["Ball"]?.z ?? 0
            relative = sqrt(residual)/max(1e-9,Double(load))
            if relative < 0.001 || iter == limit { break }
            let beta = prior > 0 ? Float(max(0,min(1,difference/prior))) : 0
            var slope = 0.0
            for i in g.indices {
                direction[i] = beta*direction[i]-pre[i]
                slope += Double(simd_dot(g[i],direction[i]))
                last[i] = g[i]
            }
            if slope >= -0.1*squared {
                for i in g.indices { direction[i] = -pre[i] }
                slope = -squared
            }
            prior = squared
            step = min(2,max(0.0001,step*1.5))
            var next = Double.infinity
            for _ in 0..<25 {
                for i in g.indices { trial[i] = u[i]+step*direction[i] }
                next = evaluate(trial)
                if relative < 0.03 && next.isFinite {
                    // At the energy precision floor use the sign of the
                    // directional derivative to refine the line minimizer.
                    var slope1 = 0.0
                    for i in g.indices { slope1 += Double(simd_dot(direction[i],g[i])) }
                    if slope1 > 0.1*abs(slope) {
                        step *= Float(max(0.01,slope/(slope-slope1)))
                        continue
                    }
                    if next <= energy*(1+1e-6) { break }
                }
                if next <= energy*(1+2e-7)+0.0001*Double(step)*slope { break }
                step *= 0.5
            }
            guard next.isFinite,next <= energy*(1+1e-6) else { throw StudioError("Block line search failed.") }
            swap(&u,&trial)
            energy = next
        }
        iterations = count
        widthMM = Int((2000*grid.nodes.last!.x).rounded())
        self.subdivisions = subdivisions
        surfaceCellMM = 10/Double(subdivisions)
        quarterTetrahedra = grid.tets.count
        depthMM = Double(depth)*1000
        activeQuarterNodes = contact.activePairs
        relativeResidual = relative
        penetrationMM = 1000*Double(contact.maximumPenetrationMeters)
        penaltyN = Double(contact.reactionNewtons["Ball"]!.z)*4
        // Evaluate the independent target only after the nonlinear contact solve.
        hertzN = (4.0/3.0)*Double(young)/(1-Double(nu)*Double(nu))*sqrt(Double(radius))*pow(Double(depth),1.5)
        relativeError = abs(penaltyN/hertzN-1)
        withinLimit = relative < 0.001 && relativeError <= 0.15 && penetrationMM <= 1
    }

    static func run(_ args: [String]) throws -> String {
        guard args.count == 3 || args.count == 5,args[1] == "--subdivisions",let n = Int(args[2]),
              args.count == 3 || args[3] == "--width-mm" else { throw StudioError(Engine.help) }
        let width = args.count == 3 ? 160 : Int(args[4]) ?? 0
        let grid = try Lattice(blockDivisions:n,widthMM:width)
        let checks = try [1,2,3].map { try BlockIndentation(grid:grid,subdivisions:n,depth:Float($0)/1000) }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(checks),as:UTF8.self)
    }
}

import Foundation
import simd

/// Quarter of a fixed-base 2:2:1 block. Symmetry imposes zero
/// normal displacement on x=0 and y=0. On the other sides traction is zero.
/// Refine the two cells nearest the probe along each axis; interfaces conform.
extension Lattice {
    init(blockDivisions m: Int,widthMM: Int = 160, contactSplits: Int = 1, degree: Int = 1) throws {
        guard [1,2,4,8,16].contains(m),[160,320].contains(widthMM) else {
            throw StudioError("Use 1, 2, 4, 8 or 16 contact subdivisions and a 160 or 320 mm block.")
        }
        guard [1,2,4,8].contains(contactSplits) else {
            throw StudioError("Use 1, 2, 4 or 8 subintervals per contact edge.")
        }
        guard (1...2).contains(degree) else { throw StudioError("Use a linear or quadratic element.") }
        let edge: Float = 0.01
        let n = (widthMM/20-2+2*m)*degree, width = n+1
        func index(_ x:Int,_ y:Int,_ z:Int) -> Int { (z*width+y)*width+x }
        func at(_ i:Int) -> Float {
            i<=2*m*degree ? Float(i)*edge/Float(m*degree) : Float(2*degree+i-2*m*degree)*edge/Float(degree)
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
        for z in 0..<n where degree == 1 {
            for y in 0..<n {
                for x in 0..<n {
                    let a = index(x,y,z), b = index(x,y,z+1)
                    let v = [a,a+1,a+width,a+width+1,b,b+1,b+width,b+width+1]
                    for (i,j) in [(1,3),(3,2),(2,6),(6,4),(4,5),(5,1)] {
                        let tet = Tet(SIMD4(a,v[i],v[j],v[7]),positions)
                        elements.append(tet)
                        for k in 0..<4 { volumes[tet.indices[k]] += tet.volume*0.25 }
                    }
                }
            }
        }
        // Extra contact samples apply penalty forces through the same
        // face shape functions. They add no displacement unknowns.
        let samples = n*contactSplits+1
        let intervals = degree*contactSplits
        var points = [Point](), embedding = [[(Int,Float)]]()
        for y in 0..<samples {
            let j = min(n/degree-1,y/intervals)
            let v = BlockBricks.Basis(Float(y-j*intervals)/Float(intervals),degree:degree)
            for x in 0..<samples {
                let i = min(n/degree-1,x/intervals)
                let u = BlockBricks.Basis(Float(x-i*intervals)/Float(intervals),degree:degree)
                var row = [(Int,Float)]()
                for b in 0...degree {
                    for a in 0...degree {
                        let weight = u.values[a]*v.values[b]
                        if weight != 0 { row.append((index(i*degree+a,j*degree+b,0),weight)) }
                    }
                }
                let a = points.count
                points.append(row.reduce(Point.zero) { $0+positions[$1.0]*$1.1 })
                embedding.append(row)
                if x+1 < samples && y+1 < samples {
                    surface.append(SIMD3(a,a+1,a+samples+1))
                    surface.append(SIMD3(a,a+samples+1,a+samples))
                }
            }
        }
        body = Body(points:points,weights:Array(repeating:0,count:points.count),
                    triangles:surface,pivot:.zero,joint:"Block",axis:Point(0,0,1))
        nodes = positions
        tets = elements
        weights = Array(repeating:0,count:positions.count)
        gains = Array(repeating:1,count:positions.count)
        mass = volumes
        spacing = edge/Float(m)
        bindings = embedding
    }
}

/// Displacement interpolation over the same Cartesian cells as the
/// tetrahedral test. A quadratic cell adds mid-edge, face and centre nodes.
struct BlockBricks {
    struct Basis {
        let values, derivatives: [Float]
        init(_ t: Float, degree: Int) {
            if degree == 1 {
                values = [1-t,t]
                derivatives = [-1,1]
            } else {
                values = [(1-t)*(1-2*t),4*t*(1-t),t*(2*t-1)]
                derivatives = [4*t-3,4-8*t,4*t-1]
            }
        }
    }

    private struct Sample {
        let gradients: [Point]
        let weight: Float
    }
    private struct Cell {
        let vertices: [Int]
        let inverseSize: Point
        let volume: Float
    }
    private let cells: [Cell]
    private let samples: [Sample]
    var count: Int { cells.count }

    init(_ grid: Lattice, degree: Int = 1) {
        // Tensor Gauss rule on [0,1]^3. Retain the sign of the z derivative
        // because the block is numbered from the contact plane down.
        let h: Float = degree == 1 ? sqrt(1/3 as Float)/2 : sqrt(3/5 as Float)/2
        let rule: [(Float,Float)]
        if degree == 1 {
            rule = [(0.5-h,0.5),(0.5+h,0.5)]
        } else {
            let outer: Float = 5/18, centre: Float = 4/9
            rule = [(0.5-h,outer),(0.5,centre),(0.5+h,outer)]
        }
        var quadrature = [Sample]()
        for (z,wz) in rule {
            for (y,wy) in rule {
                for (x,wx) in rule {
                    let a = Basis(x,degree:degree), b = Basis(y,degree:degree), c = Basis(z,degree:degree)
                    var gradients = [Point]()
                    for k in 0...degree {
                        for j in 0...degree {
                            for i in 0...degree {
                                let dx = a.derivatives[i]*b.values[j]*c.values[k]
                                let dy = a.values[i]*b.derivatives[j]*c.values[k]
                                let dz = a.values[i]*b.values[j]*c.derivatives[k]
                                gradients.append(Point(dx,dy,dz))
                            }
                        }
                    }
                    quadrature.append(Sample(gradients:gradients,weight:wx*wy*wz))
                }
            }
        }
        samples = quadrature
        let side = Int(Double(grid.nodes.prefix { $0.z == 0 }.count).squareRoot())
        let plane = side*side
        let axis = stride(from:0,to:side-1,by:degree)
        var offsets = [Int]()
        for k in 0...degree {
            for j in 0...degree {
                for i in 0...degree { offsets.append(k*plane+j*side+i) }
            }
        }
        var elements = [Cell]()
        for z in axis {
            for y in axis {
                for x in axis {
                    let root = z*plane+y*side+x
                    let ids = offsets.map { $0+root }
                    let size = grid.nodes[ids.last!]-grid.nodes[root]
                    elements.append(Cell(vertices:ids,inverseSize:1/size,volume:abs(size.x*size.y*size.z)))
                }
            }
        }
        cells = elements
    }

    func precondition(_ diagonal: inout [Float], mu: Float, bulk: Float) {
        for cell in cells {
            for sample in samples {
                let scale = (mu+bulk/3)*cell.volume*sample.weight
                for k in cell.vertices.indices {
                    let g = sample.gradients[k]*cell.inverseSize
                    diagonal[cell.vertices[k]] += scale*simd_length_squared(g)
                }
            }
        }
    }

    func stress(_ u: [Point], mu: Float, bulk: Float, gradient: inout [Point]) -> Double {
        var energy = 0.0
        for cell in cells {
            let ids = cell.vertices, root = u[ids[0]]
            for sample in samples {
                let local = sample.gradients, weight = cell.volume*sample.weight
                var a = Point.zero, b = Point.zero, c = Point.zero
                for k in 1..<ids.count {
                    let offset = u[ids[k]]-root
                    a += offset*local[k].x
                    b += offset*local[k].y
                    c += offset*local[k].z
                }
                let du = Matrix(columns:(a*cell.inverseSize.x,b*cell.inverseSize.y,c*cell.inverseSize.z))
                guard let (stress,density) = Lattice.elasticResponse(du,mu:mu,bulk:bulk,measure:true,
                                                                     preserveOrientation:true) else { return .infinity }
                energy += Double(weight*density)
                for k in ids.indices { gradient[ids[k]] += (stress*(local[k]*cell.inverseSize))*weight }
            }
        }
        return energy
    }
}

struct BlockIndentation: Encodable {
    let subdivisions, widthMM, quarterTetrahedra, iterations, activeQuarterNodes: Int
    let depthMM, surfaceCellMM, penaltyN, hertzN, relativeError, penetrationMM, relativeResidual: Double
    let withinLimit: Bool
    let quarterBricks, contactSplits, brickDegree, quarterDisplacementNodes: Int?
    let contactSpacingMM, nodalSpacingMM: Double?

    /// Full Neo-Hookean energy plus the ordinary frictionless surface penalty.
    /// The force prediction uses only elastic stresses and penetration.
    init(grid: Lattice,subdivisions: Int,depth: Float, brickDegree: Int? = nil) throws {
        let young: Float = 30000, nu: Float = 0.35, radius: Float = 0.04
        let mu = young/(2*(1+nu)), bulk = mu+young*nu/((1+nu)*(1-2*nu))
        let sphere = ExternalCollider(name:"Ball",kind:.sphere,center:Point(0,0,radius-depth),radius:radius)
        let areas = grid.vertexAreas()
        let topCount = grid.nodes.prefix { $0.z == 0 }.count
        let intervals = Int((-grid.nodes.last!.z/0.01).rounded())+2*(subdivisions-1)
        let expected = intervals*(brickDegree ?? 1)+1
        guard topCount == expected*expected, brickDegree != nil || topCount == areas.count else {
            throw StudioError("Use matching interpolation for the element and its contact surface.")
        }
        var diagonal = [Float](repeating:0,count:grid.nodes.count)
        let bricks = brickDegree.map { BlockBricks(grid,degree:$0) }
        if let bricks {
            bricks.precondition(&diagonal,mu:mu,bulk:bulk)
        } else {
            for t in grid.tets {
                let rows = t.inv.transpose.columns
                let root = rows.0+rows.1+rows.2
                let factor = t.volume*(mu+bulk/3)
                diagonal[t.indices.x] += factor*simd_length_squared(root)
                diagonal[t.indices.y] += factor*simd_length_squared(rows.0)
                diagonal[t.indices.z] += factor*simd_length_squared(rows.1)
                diagonal[t.indices.w] += factor*simd_length_squared(rows.2)
            }
        }
        let base = grid.nodes.last!.z
        let mask = grid.nodes.map { x in x.z == base ? Point.zero : Point(x.x == 0 ? 0:1,x.y == 0 ? 0:1,1) }
        var u = [Point](repeating:.zero,count:grid.nodes.count)
        var trial = u, g = u, pre = u, last = u, direction = u
        var contact = ContactReport()
        var normalK = diagonal
        func evaluate(_ x: [Point]) -> Double {
            for i in g.indices { g[i] = .zero }
            let elastic = bricks?.stress(x,mu:mu,bulk:bulk,gradient:&g)
                ?? grid.releaseStress(x,mu:mu,bulk:bulk,gradient:&g,measure:true,preserveOrientation:true)
            let surface = grid.body.points.indices.map { i in
                grid.body.points[i]+grid.bindings[i].reduce(Point.zero) { $0+x[$1.0]*$1.1 }
            }
            for i in 0..<topCount { normalK[i] = 0 }
            contact = grid.externalContact([sphere],areas,young:young,surface:surface,gradient:&g,diagonal:&normalK,
                                           preciseSpheres:true)
            for i in g.indices { g[i] *= mask[i] }
            return elastic+Double(contact.energyJoules)
        }

        var energy = evaluate(u), prior = 0.0
        var step: Float = 0.5
        var relative = Double.infinity
        var count = 0
        let limit = max(1200,4*intervals*intervals)
        for iter in 0...limit {
            count = iter
            if iter.isMultiple(of:8) { try Task.checkCancellation() }
            var squared = 0.0, difference = 0.0, residual = 0.0
            for i in g.indices {
                var z = g[i]/diagonal[i]
                if i < topCount && normalK[i] > 0 {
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
        quarterTetrahedra = bricks == nil ? grid.tets.count : 0
        quarterBricks = bricks?.count
        self.brickDegree = brickDegree
        let splits = (Int(Double(areas.count).squareRoot())-1)/(expected-1)
        contactSplits = bricks == nil ? nil : splits
        nodalSpacingMM = brickDegree.map { 10/Double(subdivisions*$0) }
        contactSpacingMM = nodalSpacingMM.map { $0/Double(splits) }
        quarterDisplacementNodes = bricks == nil ? nil : grid.nodes.count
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

    static func run(_ arguments: [String]) throws -> String {
        var args = arguments
        var degree: Int?
        var splits = 1
        if args.count >= 2, ["--trilinear","--triquadratic"].contains(args[args.count-2]) {
            degree = args[args.count-2] == "--trilinear" ? 1 : 2
            splits = Int(args.removeLast()) ?? 0
            args.removeLast()
        }
        guard args.count == 3 || args.count == 5,args[1] == "--subdivisions",let n = Int(args[2]),
              args.count == 3 || args[3] == "--width-mm" else { throw StudioError(Engine.help) }
        let width = args.count == 3 ? 160 : Int(args[4]) ?? 0
        let grid = try Lattice(blockDivisions:n,widthMM:width,contactSplits:splits,degree:degree ?? 1)
        let checks = try [1,2,3].map { try BlockIndentation(grid:grid,subdivisions:n,depth:Float($0)/1000,brickDegree:degree) }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return String(decoding:try encoder.encode(checks),as:UTF8.self)
    }
}

import Foundation
import simd

/// The tensor-product mesh uses the same intervals on all three axes.
/// A local cubic axis shares its two inner spans with every transverse
/// slice. Neighbouring cells therefore always agree on the entire face.
private struct BlockAxis {
    struct Span {
        let start, degree: Int
    }
    let spans: [Span]
    let coordinates: [Float]

    init(cells: Int, subdivisions: Int, degree: Int) {
        let edge: Float = 0.01
        var spans = [Span](), coordinates = [Float]()
        for cell in 0..<cells {
            let order = degree == 3 && cell >= 2 ? 1 : degree
            spans.append(Span(start:coordinates.count,degree:order))
            for offset in 0..<order {
                let i = cell*order+offset
                let x = cell < 2*subdivisions
                    ? Float(i)*edge/Float(subdivisions*order)
                    : Float((2+cell-2*subdivisions)*order+offset)*edge/Float(order)
                coordinates.append(x)
            }
        }
        coordinates.append(Float(2+cells-2*subdivisions)*edge)
        self.spans = spans
        self.coordinates = coordinates
    }

    func surface(splits: Int) -> [(start: Int, weights: [Float])] {
        var samples = [(Int,[Float])]()
        for span in spans {
            let n = span.degree*splits
            for offset in 0..<n {
                let basis = BlockBricks.Basis(Float(offset)/Float(n),degree:span.degree)
                samples.append((span.start,basis.values))
            }
        }
        samples.append((coordinates.count-1,[1]))
        return samples
    }

    /// Audit the frozen displacement field at and between all possible
    /// contact samples. These distances never enter the contact energy.
    func auditPenetration(_ u: [Point], center: Point, radius: Float, splits: Int) throws -> Double {
        let samples = surface(splits:splits)
        let side = coordinates.count
        let origin = SIMD3<Double>(center)
        var minimumSquared = Double(radius)*Double(radius)
        for (row,v) in samples.enumerated() {
            if row.isMultiple(of:16) { try Task.checkCancellation() }
            for h in samples {
                var p = SIMD3<Double>.zero
                for b in v.weights.indices {
                    let y = v.start+b
                    for a in h.weights.indices {
                        let x = h.start+a
                        let rest = SIMD3<Double>(Double(coordinates[x]),Double(coordinates[y]),0)
                        let weight = Double(h.weights[a])*Double(v.weights[b])
                        p += (rest+SIMD3<Double>(u[y*side+x]))*weight
                    }
                }
                minimumSquared = min(minimumSquared,simd_length_squared(p-origin))
            }
        }
        return Double(radius)-sqrt(minimumSquared)
    }
}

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
        guard (1...3).contains(degree) else { throw StudioError("Use linear, quadratic or local cubic interpolation.") }
        let edge: Float = 0.01
        let axis = BlockAxis(cells:widthMM/20-2+2*m,subdivisions:m,degree:degree)
        let width = axis.coordinates.count, n = width-1
        func index(_ x:Int,_ y:Int,_ z:Int) -> Int { (z*width+y)*width+x }
        var positions = [Point](), elements = [Tet](), surface = [SIMD3<Int>]()
        var volumes = [Float](repeating:0,count:width*width*width)
        for z in axis.coordinates {
            for y in axis.coordinates {
                for x in axis.coordinates {
                    positions.append(Point(x,y,-z))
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
        let values = axis.surface(splits:contactSplits)
        let samples = values.count
        var points = [Point](), embedding = [[(Int,Float)]]()
        for (y,v) in values.enumerated() {
            for (x,u) in values.enumerated() {
                var row = [(Int,Float)]()
                for b in v.weights.indices {
                    for a in u.weights.indices {
                        let weight = u.weights[a]*v.weights[b]
                        if weight != 0 { row.append((index(u.start+a,v.start+b,0),weight)) }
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
            } else if degree == 2 {
                values = [(1-t)*(1-2*t),4*t*(1-t),t*(2*t-1)]
                derivatives = [4*t-3,4-8*t,4*t-1]
            } else {
                // Differentiate each Lagrange product without a division
                // by (t - knot). This also works exactly at a node.
                let knots: [Float] = [0,1/3,2/3,1]
                var basis = [Float](), slopes = [Float]()
                for i in knots.indices {
                    var value: Float = 1, slope: Float = 0
                    for j in knots.indices where i != j {
                        let span = knots[i]-knots[j], delta = t-knots[j]
                        slope = (slope*delta+value)/span
                        value = value*delta/span
                    }
                    basis.append(value)
                    slopes.append(slope)
                }
                values = basis
                derivatives = slopes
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
        let samples: [Sample]
    }
    private let cells: [Cell]
    var count: Int { cells.count }

    /// Gauss-Legendre rules on [0,1] with one more point than the degree.
    private static func rule(_ degree: Int) -> [(Float,Float)] {
        if degree == 1 {
            let h = sqrt(1/3 as Float)/2
            return [(0.5-h,0.5),(0.5+h,0.5)]
        } else if degree == 2 {
            let h = sqrt(3/5 as Float)/2
            let outer: Float = 5/18, centre: Float = 4/9
            return [(0.5-h,outer),(0.5,centre),(0.5+h,outer)]
        }
        let d = 2*sqrt(6/5 as Float)
        let a = sqrt((3+d)/7)/2, b = sqrt((3-d)/7)/2
        let outer = (18-sqrt(30 as Float))/72, inner = 0.5-outer
        return [(0.5-a,outer),(0.5-b,inner),(0.5+b,inner),(0.5+a,outer)]
    }

    private static func samples(_ order: SIMD3<Int>) -> [Sample] {
        var quadrature = [Sample]()
        for (z,wz) in rule(order.z) {
            for (y,wy) in rule(order.y) {
                for (x,wx) in rule(order.x) {
                    let a = Basis(x,degree:order.x), b = Basis(y,degree:order.y), c = Basis(z,degree:order.z)
                    var gradients = [Point]()
                    for k in 0...order.z {
                        for j in 0...order.y {
                            for i in 0...order.x {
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
        return quadrature
    }

    init(_ grid: Lattice, degree: Int = 1) {
        let m = Int((0.01/grid.spacing).rounded())
        let intervals = Int((-grid.nodes.last!.z/0.01).rounded())+2*(m-1)
        let layout = BlockAxis(cells:intervals,subdivisions:m,degree:degree)
        let side = layout.coordinates.count
        let plane = side*side
        // Each order combination shares one immutable rule across its cells.
        var tables = [SIMD3<Int>:(offsets:[Int],samples:[Sample])]()
        var elements = [Cell]()
        for z in layout.spans {
            for y in layout.spans {
                for x in layout.spans {
                    let order = SIMD3(x.degree,y.degree,z.degree)
                    if tables[order] == nil {
                        var offsets = [Int]()
                        for k in 0...z.degree {
                            for j in 0...y.degree {
                                for i in 0...x.degree { offsets.append(k*plane+j*side+i) }
                            }
                        }
                        tables[order] = (offsets,Self.samples(order))
                    }
                    let table = tables[order]!
                    let root = z.start*plane+y.start*side+x.start
                    let ids = table.offsets.map { $0+root }
                    // Retain the sign because z increases toward the probe.
                    let size = grid.nodes[ids.last!]-grid.nodes[root]
                    elements.append(Cell(vertices:ids,inverseSize:1/size,volume:abs(size.x*size.y*size.z),samples:table.samples))
                }
            }
        }
        cells = elements
    }

    func precondition(_ diagonal: inout [Float], mu: Float, bulk: Float) {
        for cell in cells {
            for sample in cell.samples {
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
            for sample in cell.samples {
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

public struct BlockIndentation: Encodable, Sendable {
    public let subdivisions, widthMM, quarterTetrahedra, iterations, activeQuarterNodes: Int
    public let depthMM, surfaceCellMM, penaltyN, hertzN, relativeError, penetrationMM, relativeResidual: Double
    public let withinLimit: Bool
    public let quarterBricks, contactSplits, brickDegree, quarterDisplacementNodes: Int?
    let cubicCellsPerAxis: Int?
    public let contactSpacingMM, nodalSpacingMM, auditSpacingMM, auditPenetrationMM: Double?

    public var maximumPenetrationMM: Double { max(penetrationMM,auditPenetrationMM ?? 0) }

    /// Full Neo-Hookean energy plus the ordinary frictionless surface penalty.
    /// The force prediction uses only elastic stresses and penetration.
    init(grid: Lattice,subdivisions: Int,depth: Float, brickDegree: Int? = nil) throws {
        let young: Float = 30000, nu: Float = 0.35, radius: Float = 0.04
        let mu = young/(2*(1+nu)), bulk = mu+young*nu/((1+nu)*(1-2*nu))
        let sphere = ExternalCollider(name:"Ball",kind:.sphere,center:Point(0,0,radius-depth),radius:radius)
        let areas = grid.vertexAreas()
        let topCount = grid.nodes.prefix { $0.z == 0 }.count
        guard [1,2,4,8,16].contains(subdivisions), (1...3).contains(brickDegree ?? 1),
              grid.spacing == 0.01/Float(subdivisions) else {
            throw StudioError("Use matching subdivisions and element order for the block.")
        }
        let intervals = Int((-grid.nodes.last!.z/0.01).rounded())+2*(subdivisions-1)
        let axis = BlockAxis(cells:intervals,subdivisions:subdivisions,degree:brickDegree ?? 1)
        let expected = axis.coordinates.count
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
        cubicCellsPerAxis = brickDegree == 3 ? 2 : nil
        let splits = (Int(Double(areas.count).squareRoot())-1)/(expected-1)
        contactSplits = bricks == nil ? nil : splits
        nodalSpacingMM = brickDegree.map { 10/Double(subdivisions*$0) }
        contactSpacingMM = nodalSpacingMM.map { $0/Double(splits) }
        quarterDisplacementNodes = bricks == nil ? nil : grid.nodes.count
        depthMM = Double(depth)*1000
        activeQuarterNodes = contact.activePairs
        relativeResidual = relative
        penetrationMM = 1000*Double(contact.maximumPenetrationMeters)
        if brickDegree == 3 {
            let auditSplits = 16
            auditSpacingMM = nodalSpacingMM.map { $0/Double(auditSplits) }
            auditPenetrationMM = try 1000*axis.auditPenetration(u,center:sphere.center,radius:radius,splits:auditSplits)
        } else {
            auditSpacingMM = nil
            auditPenetrationMM = nil
        }
        penaltyN = Double(contact.reactionNewtons["Ball"]!.z)*4
        // Evaluate the independent target only after the nonlinear contact solve.
        hertzN = (4.0/3.0)*Double(young)/(1-Double(nu)*Double(nu))*sqrt(Double(radius))*pow(Double(depth),1.5)
        relativeError = abs(penaltyN/hertzN-1)
        withinLimit = relative < 0.001 && relativeError <= 0.15 && penetrationMM <= 1 && (auditPenetrationMM ?? 0) <= 1
    }

    static func run(_ arguments: [String]) throws -> String {
        var args = arguments
        let extra = args.last == "--extra-depths"
        if extra { args.removeLast() }
        var element = BlockStudy.Element.tetrahedral
        var splits = 1
        if args.count >= 2, let choice = BlockStudy.Element(rawValue:args[args.count-2]),choice != .tetrahedral {
            element = choice
            splits = Int(args.removeLast()) ?? 0
            args.removeLast()
        }
        guard args.count == 3 || args.count == 5,args[1] == "--subdivisions",let n = Int(args[2]),
              args.count == 3 || args[3] == "--width-mm" else { throw StudioError(Engine.help) }
        let width = args.count == 3 ? 160 : Int(args[4]) ?? 0
        let study = try BlockStudy(widthMM:width,element:element,contactSplits:splits,subdivisions:n)
        let depths = extra ? BlockStudy.extraDepthsMM : BlockStudy.depthsMM
        let checks = try depths.map { try study.press(depthMM:$0) }
        return String(decoding:try BlockStudy.report(checks),as:UTF8.self)
    }
}

/// An isolated benchmark. It never reads a character or stores a calibrated
/// force in the project. Each press starts with the same undeformed block.
public struct BlockStudy: Sendable {
    public enum Element: String, CaseIterable, Sendable {
        case tetrahedral
        case trilinear = "--trilinear"
        case triquadratic = "--triquadratic"
        case localCubic = "--local-cubic"

        fileprivate var degree: Int? {
            switch self {
            case .tetrahedral: nil
            case .trilinear: 1
            case .triquadratic: 2
            case .localCubic: 3
            }
        }
    }

    public static let depthsMM: [Float] = [1,2,3]
    public static let extraDepthsMM: [Float] = [0.25,0.5,1.5,2.5,3.5,3.9]
    private let grid: Lattice
    private let subdivisions: Int
    private let element: Element

    public init(widthMM: Int, element: Element, contactSplits: Int, subdivisions: Int = 1) throws {
        guard element != .tetrahedral || contactSplits == 1 else {
            throw StudioError("Tetrahedral contact uses vertex sampling.")
        }
        self.element = element
        self.subdivisions = subdivisions
        grid = try Lattice(blockDivisions:subdivisions,widthMM:widthMM,
                           contactSplits:contactSplits,degree:element.degree ?? 1)
    }

    public func press(depthMM: Float) throws -> BlockIndentation {
        try Task.checkCancellation()
        guard Self.depthsMM.contains(depthMM) || Self.extraDepthsMM.contains(depthMM) else {
            throw StudioError("Select a depth from the standard or extra presses.")
        }
        return try BlockIndentation(grid:grid,subdivisions:subdivisions,depth:depthMM/1000,brickDegree:element.degree)
    }

    public static func report(_ checks: [BlockIndentation]) throws -> Data {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted,.sortedKeys]
        return try encoder.encode(checks)
    }
}

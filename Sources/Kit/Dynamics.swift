import Foundation

/// Optional recurrent correction in coefficient space. Gates are a seeded GRU
/// reservoir. Fit its readout to a damped inertial response of the elastic solves.
struct Dynamics: Sendable {
    static let width = 16
    static let inputs = 7
    static let rows = width + inputs + 1
    static let rate: Float = 60
    let gates: [Float]
    let readout: Regressor

    struct State {
        var memory = [Float](repeating:0,count:width)
        var last: Float?
        var velocity: Float = 0
    }

    static func step(angle: Float, state: inout State, gates: [Float]) -> [Float] {
        let speed = (angle - (state.last ?? angle)) * 10
        let acceleration = speed-state.velocity
        state.last = angle; state.velocity = speed
        let input = Correctives.features(angle) + [speed, acceleration]
        let raw = multiply(input + state.memory + [1],gates,rows:1,inner:rows,columns:3*width)
        var reset = state.memory
        for i in 0..<width { reset[i] /= 1+exp(-raw[i]) }
        let hidden = multiply(input + reset + [1],gates,rows:1,inner:rows,columns:3*width)
        for i in 0..<width {
            let z = 1 / (1+exp(-raw[i+width]))
            state.memory[i] = z * state.memory[i] + (1-z) * tanh(hidden[i+2*width])
        }
        return state.memory
    }

    init(targets: [[Float]]) throws {
        var seed: UInt64 = 654_031
        let gates: [Float] = (0..<(Self.rows * 3 * Self.width)).map { _ in
            seed = seed &* 6364136223846793005 &+ 1442695040888963407
            return (Float(seed >> 40) / 8_388_608 - 1) * 0.6
        }
        var x = [[Float]](), y = [[Float]]()
        for period in [48,90,180,300] {
            try Task.checkCancellation()
            var state = State()
            var q = targets.last!
            var velocity = [Float](repeating:0,count:q.count)
            for tick in 0..<(period*2) {
                let t = Float(tick) * 2 * .pi / Float(period)
                let s = 0.5 + 0.5*cos(t)
                let index = s * Float(targets.count-1)
                let i = max(0,min(targets.count-2,Int(index)))
                let blend = index - Float(i)
                var offset = velocity
                for j in q.indices {
                    let target = targets[i][j]*(1-blend) + targets[i+1][j]*blend
                    // Integrate a damped spring at 60 Hz using semi-implicit Euler.
                    velocity[j] = 0.7*velocity[j]+0.18*(target-q[j])
                    q[j] += velocity[j]
                    offset[j] = q[j]-target
                }
                x.append(Self.step(angle:s * 0.75 * .pi,state:&state,gates:gates))
                y.append(offset)
            }
        }
        self.gates = gates
        readout = Regressor(x:x,y:y,hidden:[],seed:0,ridge:0.001)
    }

    func offset(angle: Float, state: inout State) -> [Float] {
        readout(Self.step(angle:angle,state:&state,gates:gates))
    }
}

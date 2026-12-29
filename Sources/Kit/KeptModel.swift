import Foundation

extension Project {
    /// Names the corrective fit of these settings in `TrainedResults`. The mesh counts, its file name doesn't, and
    /// neither do contacts, probes and what only changes the view. Raise the number when the fit or `payload` changes.
    public func trainingKey() throws -> String {
        var inputs = SkinCache.modelKey(self)
        let mesh = inputs.input ?? Data()
        inputs.input = nil; inputs.inputName = nil; inputs.name = ""
        // Off and never touched are the same.
        for option in ["energy","dynamics","selfContact","guardedTraining"] where inputs[option] == 0 { inputs.values[option] = nil }
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        return try TrainedResults.key("nskin.correctives.1",[mesh,encoder.encode(inputs)])
    }
}

extension TrainedResults {
    /// Call it when an export that a person saved is in its place. Only these two hold the model itself.
    public func exported(_ project: Project, choice: String) {
        guard ["Model","Elastic"].contains(choice), let key = try? project.trainingKey() else { return }
        markExported(key)
    }

    func correctives(for project: Project, on lattice: Lattice) -> Correctives? {
        guard let key = try? project.trainingKey(), let bytes = payload(for:key) else { return nil }
        do { return try Correctives(payload:bytes,lattice:lattice) }
        catch {
            setAside(key:key)
            return nil
        }
    }
}

extension Regressor {
    init(widths: [Int], layers: [[Float]]) {
        self.widths = widths
        self.layers = layers
    }
}

extension Dynamics {
    init(gates: [Float], readout: Regressor) {
        self.gates = gates
        self.readout = readout
    }
}

extension Correctives {
    /// Every bit of the fit, for `TrainedResults` only. Games get the format in NSKIN_FORMAT.md.
    func payload() -> Data {
        var data = Data()
        data.integer(vertices); data.integer(Self.rank)
        data.floats(basis)
        data.network(predictor)
        data.integer(dynamics == nil ? 0 : 1)
        if let dynamics {
            data.floats(dynamics.gates)
            data.network(dynamics.readout)
        }
        data.integer(energyTraining == nil ? 0 : 1)
        if let energyTraining { data.floats([energyTraining.initial,energyTraining.final]) }
        data.integer(referenceQuality == nil ? 0 : 1)
        if let referenceQuality { data.double(referenceQuality.minimumRatio); data.double(referenceQuality.maximumResidual) }
        data.integer(latticePoses?.frames.first?.count ?? 0)
        for frame in latticePoses?.frames ?? [] { data.floats(frame.flatMap { [$0.x,$0.y,$0.z] }) }
        return data
    }

    init(payload: Data, lattice: Lattice) throws {
        var reader = PayloadReader(payload)
        vertices = try reader.integer()
        guard vertices == lattice.body.points.count, try reader.integer() == Self.rank else { throw PayloadReader.damaged }
        basis = try reader.floats(Self.rank*vertices*3)
        predictor = try reader.network(from:Self.features(0).count,to:Self.rank)
        if try reader.integer() == 1 {
            let gates = try reader.floats(Dynamics.rows*3*Dynamics.width)
            dynamics = try Dynamics(gates:gates,readout:reader.network(from:Dynamics.width,to:Self.rank))
        } else { dynamics = nil }
        if try reader.integer() == 1 {
            let loss = try reader.floats(2)
            energyTraining = (loss[0],loss[1])
        } else { energyTraining = nil }
        referenceQuality = try reader.integer() == 1 ? (reader.double(),reader.double()) : nil
        let nodes = try reader.integer()
        if nodes > 0 {
            guard nodes == lattice.nodes.count else { throw PayloadReader.damaged }
            let frames = try (0..<LatticePoses.count).map { _ in
                let raw = try reader.floats(nodes*3)
                return (0..<nodes).map { Point(raw[3*$0],raw[3*$0+1],raw[3*$0+2]) }
            }
            latticePoses = try LatticePoses(frames:frames,nodes:nodes)
        } else { latticePoses = nil }
        try reader.finish()
    }
}

import Foundation

/// A project stores up to twelve recent starts, including interrupted runs.
/// The settings snapshot excludes imported source bytes and previous history.
public struct TrainingRecord: Codable, Identifiable, Equatable, Sendable {
    fileprivate static let ordinaryLimit = 8 << 20
    fileprivate static let gridLimit = 32 << 20

    /// Preserve the previous aggregate budget, even for million-sample contacts.
    static func retained(_ records: [Self]) -> ArraySlice<Self> {
        var remaining = 12 * ordinaryLimit
        return records.prefix(12).prefix { record in
            guard record.settings.count <= remaining else { return false }
            remaining -= record.settings.count
            return true
        }
    }

    public enum Status: String, Codable, Sendable {
        case interrupted = "Interrupted"
        case cancelled = "Cancelled"
        case completed = "Completed"
        case failed = "Run failed"
    }
    public let id: UUID
    public let number: Int
    public let started: Date
    public let settings: Data
    public var samples: [Measurement]
    public var report: [String:Double]
    public var state: Status
    public var fraction: Double

    public init(project: Project) throws {
        id = UUID()
        number = (project.history.first?.number ?? 0) + 1
        started = Date()
        settings = try project.trainingSnapshot()
        samples = []
        report = [:]
        state = .interrupted
        fraction = 0
    }

    public func metricsJSONL() throws -> Data {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys,.withoutEscapingSlashes]
        var data = Data()
        for sample in samples {
            data.append(try encoder.encode(sample))
            data.append(10)
        }
        return data
    }

    public var valid: Bool {
        guard (0...1).contains(fraction), number > 0, number < 1_000_000_000,
              samples.count <= 1024, Set(samples.map(\.id)).count == samples.count,
              report.count <= 1024, settings.count <= Self.gridLimit else { return false }
        if settings.count < Self.ordinaryLimit { return true }
        // Older builds also stored indented JSON for every distance sample.
        guard let snapshot = try? Project.read(settings, runSettings: true) else { return false }
        return snapshot.fitsSnapshotBudget(settings.count)
    }
}

extension Project {
    public var history: [TrainingRecord] { trainingHistory ?? [] }

    public mutating func record(_ item: TrainingRecord) {
        var saved = history
        saved.removeAll { $0.id == item.id }
        saved.insert(item,at:0)
        trainingHistory = Array(TrainingRecord.retained(saved))
    }

    private var hasContactGrid: Bool { contactCases?.contains { $0.kind == .grid } == true }

    fileprivate func fitsSnapshotBudget(_ bytes: Int) -> Bool {
        if bytes < TrainingRecord.ordinaryLimit { return true }
        guard bytes <= TrainingRecord.gridLimit, hasContactGrid else { return false }
        var ordinary = self
        ordinary.contactCases = nil
        guard let size = try? ordinary.encoded().count else { return false }
        return size < TrainingRecord.ordinaryLimit
    }

    public func trainingSnapshot() throws -> Data {
        var source = self
        source.input = nil; source.inputName = nil; source.name = ""
        source.trainingHistory = nil

        let data: Data
        if source.hasContactGrid {
            try ExternalCollider.validate(source.colliders)
            let encoder = JSONEncoder()
            encoder.outputFormatting = [.sortedKeys, .withoutEscapingSlashes]
            data = try encoder.encode(source)
        } else {
            data = try source.encoded()
        }
        guard source.fitsSnapshotBudget(data.count) else { throw StudioError("Invalid run settings.") }
        return data
    }

    public func restoring(_ item: TrainingRecord) throws -> Project {
        var source = try Project.read(item.settings, runSettings: true)
        source.input = input; source.inputName = inputName; source.name = name
        source.allSkinPrimitives = allSkinPrimitives
        source.defaultSceneSkin = defaultSceneSkin
        source.trainingHistory = trainingHistory

        return source
    }

    public var withoutHistory: Project {
        var copy = self
        copy.trainingHistory = nil
        return copy
    }
}

import Foundation
import simd
import Testing
@testable import StudioKit

@Test func dentReleasePreviewComparesRealMeshesWithoutEditing() async throws {
    let full = ProcessInfo.processInfo.environment["SKIN_RELEASE_PREVIEW_FULL"] == "1"
    var source = Project()
    if !full {
        source["cell"] = 5
        source["iterations"] = 2
    }
    let data = try source.encoded()
    let project = source
    let result = try await Task.detached {
        try DentReleasePreview(project:project,handle:0,depthMM:10,drag:120)
    }.value
    #expect(try source.encoded() == data)
    #expect(try project.encoded() == data)
    #expect(result.frames.count == 145)
    let start = try #require(result.frames.first)
    let end = try #require(result.frames.last)
    #expect(start.id == 0 && start.milliseconds == 0 && end.milliseconds == 60)
    #expect(abs(start.integratedMM-10) < 0.001 && abs(start.fittedMM-10) < 0.001)
    #expect(result.frames.contains { $0.fittedMM < 0 })
    #expect(result.frames.contains { $0.integratedMM < 0 })
    #expect(result.maxErrorMM > 0)
    #expect(result.handleCount > 1)
    for frame in result.frames {
        for mesh in [frame.integratedMesh,frame.fittedMesh] {
            guard mesh.vertices.count > 432, mesh.vertices.count <= 3*(320+144),
                  mesh.vertices.allSatisfy({ v in
                      simd_length_squared(v.position).isFinite && simd_length_squared(v.normal).isFinite
                  }) else { throw StudioError("Invalid release surface at sample \(frame.id).") }
        }
    }
    #expect(start.integratedMesh.vertices.map(\.position) != end.integratedMesh.vertices.map(\.position))
    #expect(start.fittedMesh.vertices.map(\.position) != end.fittedMesh.vertices.map(\.position))
    #expect(result.frames[16].integratedMesh.vertices.map(\.position) != result.frames[16].fittedMesh.vertices.map(\.position))
    if full {
        #expect(result.handleCount == 77)
        let load = try #require(result.heldLoad)
        #expect(abs(load.predicted-94.589) < 0.05)
        #expect(abs(load.reference-99.412) < 0.1)
        #expect(load.relativeError < 0.2)
        #expect(load.relativeResidual <= 0.001 && load.minimumVolumeRatio > 0)
        #expect(abs(result.rmsErrorMM-0.255) < 0.001)
        #expect(abs(result.mode.frequencyHz-93.854) < 0.03)
        #expect(abs(result.mode.dampingRatio-0.23157) < 0.001)
        #expect(abs(result.maxErrorMM-3.690) < 0.01)
        let reference = try #require(result.integrated.settledSeconds)
        let fitted = try #require(result.fitted.settledSeconds)
        #expect(abs(reference-0.0183333) < 0.0001)
        #expect(abs(fitted-0.01875) < 0.0001)
        #expect(fitted <= 1.2*reference)
        print("Preview handle 0. \(result.mode.frequencyHz) Hz, \(result.mode.dampingRatio) damping, \(result.maxErrorMM) mm peak. Settling \(reference) s and \(fitted) s.")
    }
}

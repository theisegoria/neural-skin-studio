// Generate a standalone two-joint glTF for the point-load transfer checks.
// Run swift Examples/PointRig.swift > Taper.gltf on a little-endian host.
import Foundation
var positions = [Float](), weights = [Float](), triangles = [UInt16]()
let sections = 30, sides = 18
for ring in 0...sections {
    let t = 2*Float(ring)/Float(sections)-1
    let x = 0.19*t
    let radius = 0.046 - 0.012*t - 0.018*pow(abs(t),12)
    let w = max(0,min(1,0.5+x/0.18))
    let blend = w*w*(3-2*w)
    for j in 0..<sides {
        let theta = 2*Float.pi*Float(j)/Float(sides)
        let y = (1+0.15*t)*radius*sin(theta) + 0.009*t*t
        let z = 0.83*radius*cos(theta)
        positions += [x,y,z]
        weights += [1-blend,blend,0,0]
        if ring>0 {
            let a = (ring-1)*sides+j, b = (ring-1)*sides+(j+1)%sides
            triangles += [a,a+sides,b+sides,a,b+sides,b].map { UInt16($0) }
        }
    }
}
for j in 1..<(sides-1) {
    let n = sections*sides
    triangles += [0,j,j+1,n,n+j+1,n+j].map { UInt16($0) }
}
let count = positions.count/3
var payload = positions.withUnsafeBytes { Data($0) }
for _ in 0..<count { payload.append(contentsOf:[0,1,0,0]) }
weights.withUnsafeBytes { payload.append(contentsOf:$0) }
triangles.withUnsafeBytes { payload.append(contentsOf:$0) }
let axes = (0..<3).map { axis in stride(from:axis,to:positions.count,by:3).map {positions[$0]} }
let minimum = axes.map { $0.min()! }, maximum = axes.map { $0.max()! }
let rig="""
{"asset":{"version":"2.0"},"scenes":[{"nodes":[0,2]}],"scene":0,
"nodes":[{"children":[1]},{"name":"Hinge"},{"mesh":0,"skin":0}],
"buffers":[{"byteLength":\(payload.count),"uri":"data:application/octet-stream;base64,\(payload.base64EncodedString())"}],
"bufferViews":[{"buffer":0,"byteLength":\(12*count)},
{"buffer":0,"byteLength":\(4*count),"byteOffset":\(12*count)},
{"buffer":0,"byteLength":\(16*count),"byteOffset":\(16*count)},
{"buffer":0,"byteLength":\(2*triangles.count),"byteOffset":\(32*count)}],
"accessors":[{"bufferView":0,"type":"VEC3","count":\(count),"componentType":5126,"min":\(minimum),"max":\(maximum)},
{"bufferView":1,"type":"VEC4","count":\(count),"componentType":5121},
{"bufferView":2,"type":"VEC4","count":\(count),"componentType":5126},
{"bufferView":3,"type":"SCALAR","count":\(triangles.count),"componentType":5123}],
"skins":[{"joints":[0,1]}],"meshes":[{"primitives":[{"attributes":{"POSITION":0,"JOINTS_0":1,"WEIGHTS_0":2},"indices":3}]}]}
"""
print(rig)

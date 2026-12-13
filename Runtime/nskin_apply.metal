#include <metal_stdlib>
using namespace metal;

// Bind the model's rest and basis blocks as read-only buffers.
// pivotAngle.xyz is the pivot, pivotAngle.w is flexion in radians.
// axisCount.xyz is a unit vector, axisCount.w the number of vertices.
kernel void nskin_apply(const device float4 *rest [[buffer(0)]],
                        const device packed_float3 *basis [[buffer(1)]],
                        constant float *weights [[buffer(2)]],
                        constant float4 &pivotAngle [[buffer(3)]],
                        constant float4 &axisCount [[buffer(4)]],
                        device packed_float3 *output [[buffer(5)]],
                        uint id [[thread_position_in_grid]]) {
    const uint count = uint(axisCount.w);
    if (id >= count) return;
    float3 v = rest[id].xyz - pivotAngle.xyz;
    for (uint i = 0; i < 48; ++i) v += weights[i] * float3(basis[i * count + id]);
    const float w = rest[id].w;
    const float halfAngle = 0.5f * pivotAngle.w;
    float2 q = normalize(float2(1.0f - w + w*cos(halfAngle), w*sin(halfAngle)));
    float c = q.x*q.x - q.y*q.y;
    float s = 2.0f*q.x*q.y;
    float3 axis = axisCount.xyz;
    output[id] = packed_float3(pivotAngle.xyz + c*v + s*cross(axis,v) + (1-c)*dot(axis,v)*axis);
}

// Expand sparse contacts on the CPU with nskin_contacts_apply. Bind this kernel's
// output at slot 0 of nskin_apply, keeping the immutable source available for reset.
kernel void nskin_add_dents(const device float4 *rest [[buffer(0)]],
                            const device packed_float3 *dent [[buffer(1)]],
                            device float4 *adjusted [[buffer(2)]],
                            constant uint &count [[buffer(3)]],
                            uint id [[thread_position_in_grid]]) {
    if (id < count) adjusted[id] = float4(rest[id].xyz + float3(dent[id]), rest[id].w);
}

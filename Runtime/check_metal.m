// Standalone parity check. Run from the repository root with a trained model.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include "nskin_runtime.h"
#include <stdlib.h>
#include <stdio.h>

static int check(NSString *path) {
    NSData *bytes = [NSData dataWithContentsOfFile:path];
    nskin_model m;
    if (!bytes || !nskin_open(&m, bytes.bytes, bytes.length)) {
        fprintf(stderr,"Invalid or incomplete model\n"); return 2;
    }
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    if (!device) { fprintf(stderr,"No Metal device\n"); return 3; }
    NSError *error = nil;
    NSString *source = [NSString stringWithContentsOfFile:@"Runtime/nskin_apply.metal"
                                               encoding:NSUTF8StringEncoding error:&error];
    if (!source) { NSLog(@"%@", error); return 4; }
    id<MTLLibrary> library = [device newLibraryWithSource:source options:nil error:&error];
    if (!library) { NSLog(@"%@", error); return 5; }
    id<MTLFunction> fn = [library newFunctionWithName:@"nskin_apply"];
    if (!fn) return 6;
    id<MTLComputePipelineState> pipeline = [device newComputePipelineStateWithFunction:fn error:&error];
    if (!pipeline) { NSLog(@"%@", error); return 7; }
    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLBuffer> rest = [device newBufferWithBytes:m.rest length:16*m.count options:MTLResourceStorageModeShared];
    id<MTLBuffer> basis = [device newBufferWithBytes:m.basis length:48*12*m.count options:MTLResourceStorageModeShared];
    id<MTLBuffer> results = [device newBufferWithLength:12*m.count options:MTLResourceStorageModeShared];
    if (!queue || !rest || !basis || !results) return 8;
    float maxDelta = 0;
    float *cpu = malloc(12*m.count);
    if (!cpu) return 9;
    nskin_state state = {0};
    for (int i=0;i<=12;i++) {
        float angle = i*2.35619449f/12, weights[48];
        float params[4] = {m.pivot[0],m.pivot[1],m.pivot[2],angle};
        float axis[4] = {m.axis[0],m.axis[1],m.axis[2],(float)m.count};
        if (!nskin_motion_weights(&m,angle,&state,weights) || !nskin_apply(&m,angle,weights,cpu)) {
            free(cpu); return 10;
        }
        id<MTLCommandBuffer> command = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
        if (!encoder) { free(cpu); return 11; }
        [encoder setComputePipelineState:pipeline];
        [encoder setBuffer:rest offset:0 atIndex:0];
        [encoder setBuffer:basis offset:0 atIndex:1];
        [encoder setBytes:weights length:sizeof(weights) atIndex:2];
        [encoder setBytes:params length:sizeof(params) atIndex:3];
        [encoder setBytes:axis length:sizeof(axis) atIndex:4];
        [encoder setBuffer:results offset:0 atIndex:5];
        [encoder dispatchThreads:MTLSizeMake(m.count,1,1)
           threadsPerThreadgroup:MTLSizeMake(pipeline.threadExecutionWidth,1,1)];
        [encoder endEncoding];
        [command commit];
        [command waitUntilCompleted];
        if (command.status != MTLCommandBufferStatusCompleted) {
            NSLog(@"%@", command.error); free(cpu); return 12;
        }
        const float *gpu = results.contents;
        for (uint32_t v=0;v<3*m.count;v++) {
            float delta = fabsf(cpu[v]-gpu[v]);
            if (!isfinite(delta)) { free(cpu); return 13; }
            maxDelta = fmaxf(maxDelta,delta);
        }
    }
    free(cpu);
    printf("%s, %u vertices, 13 poses, max CPU/Metal delta %.8g m\n",device.name.UTF8String,m.count,maxDelta);
    return maxDelta > 1.e-5f;
}

int main(int argc, char **argv) {
    @autoreleasepool { return argc == 2 ? check([NSString stringWithUTF8String:argv[1]]) : 2; }
}

// Standalone parity check. Run from the repository root with a trained model.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include "nskin_elastic.h"
#include <stdlib.h>
#include <stdio.h>

static int check(NSString *path,FILE *patches,NSData *companion) {
    __attribute__((objc_precise_lifetime)) NSData *bytes = [NSData dataWithContentsOfFile:path];
    nskin_model m;
    if (!bytes || !nskin_open(&m, bytes.bytes, bytes.length)) {
        fprintf(stderr,"Invalid or incomplete model\n"); return 2;
    }
    nskin_elastic elastic;
    if (companion && !nskin_elastic_open(&elastic,bytes.bytes,bytes.length,companion.bytes,companion.length)) {
        fprintf(stderr,"Invalid or mismatched elastic table\n"); return 2;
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
    id<MTLBuffer> dents=nil, adjusted=nil;
    id<MTLComputePipelineState> dentPass=nil;
    double gpuSeconds=0;
    if (m.handles) {
        id<MTLFunction> function=[library newFunctionWithName:@"nskin_add_dents"];
        if (!function) return 14;
        dentPass=[device newComputePipelineStateWithFunction:function error:&error];
        dents=[device newBufferWithLength:12*m.count options:MTLResourceStorageModeShared];
        adjusted=[device newBufferWithLength:16*m.count options:MTLResourceStorageModeShared];
        if (!dents || !adjusted || !dentPass) return 15;
        nskin_contact input[8];
        unsigned n=m.handles<8 ? m.handles : 8;
        for (unsigned j=0;j<n;j++) {
            const unsigned char *h=m.handle+16*j;
            memcpy(input[j].position,m.rest+16*nskin_u32(h),12);
            memcpy(input[j].normal,h+4,12);
            input[j].depth=(j+1)*0.001f;
        }
        if (companion && !patches) {
            // Repeat the C99 eight-sphere workload at zero flexion. The
            // CPU solve runs once, outside the timed GPU command buffers.
            if (n!=8) return 16;
            float weights[NSKIN_RANK];
            NSMutableData *posed=[NSMutableData dataWithLength:12*m.count];
            if (!nskin_weights(&m,0,weights) || !nskin_apply(&m,0,weights,posed.mutableBytes)) return 16;
            const float *xyz=posed.bytes;
            nskin_elastic_probe probes[8]={0};
            for (unsigned j=0;j<n;j++) {
                unsigned v=nskin_u32(m.handle+16*j);
                probes[j].radius=0.035f;
                for (int k=0;k<3;k++) probes[j].center[k]=xyz[3*v+k]+0.025f*input[j].normal[k];
            }
            NSMutableData *storage=[NSMutableData dataWithLength:elastic.nodes*sizeof(nskin_elastic_node)];
            size_t capacity=nskin_elastic_pair_capacity(&elastic,8);
            NSMutableData *contacts=[NSMutableData dataWithLength:capacity*sizeof(nskin_elastic_pair)];
            NSMutableData *tets=[NSMutableData dataWithLength:elastic.elements*sizeof(uint32_t)];
            nskin_elastic_scratch work={storage.mutableBytes,contacts.mutableBytes,tets.mutableBytes,
                                       elastic.nodes,capacity,elastic.elements};
            nskin_contact_stats stats;
            if (!nskin_elastic_apply(&elastic,0,xyz,probes,n,work,dents.contents,&stats)) return 16;
            printf("Eight spheres at zero flexion, %u active handles\n",stats.active);
            if (stats.active!=8) return 16;
        } else if (!nskin_contacts_apply(&m,input,n,dents.contents,NULL)) return 16;
    }
    float maxDelta = 0;
    float spacing=0, swiftDelta=0;
    unsigned capacity=0;
    NSMutableData *bindings=nil,*nodes=nil,*pairs=nil,*base=nil;
    NSMutableData *elements=nil;
    int capsule=0;
    if (patches) {
        char tag[4];
        uint32_t vertices;
        if (fread(tag,4,1,patches)!=1 || fread(&vertices,4,1,patches)!=1 ||
            vertices!=m.count || fread(&spacing,4,1,patches)!=1) return 18;
        if (companion) {
            capsule=!memcmp(tag,"CDP2",4);
            if ((!capsule && memcmp(tag,"SDP2",4)) || spacing!=elastic.spacing) return 18;
            nodes=[NSMutableData dataWithLength:elastic.nodes*sizeof(nskin_elastic_node)];
            pairs=[NSMutableData dataWithLength:nskin_elastic_pair_capacity(&elastic,8)*sizeof(nskin_elastic_pair)];
            elements=[NSMutableData dataWithLength:elastic.elements*sizeof(uint32_t)];
        } else {
            if (memcmp(tag,"SDP1",4)) return 18;
            bindings=[NSMutableData dataWithLength:m.count*sizeof(nskin_binding)];
            capacity=nskin_patch_prepare(&m,spacing,bindings.mutableBytes);
            if (!capacity) return 19;
            nodes=[NSMutableData dataWithLength:capacity*sizeof(nskin_node)];
            pairs=[NSMutableData dataWithLength:8*m.count*sizeof(nskin_pair)];
        }
        base=[NSMutableData dataWithLength:12*m.count];
    }
    float *cpu = malloc(12*m.count);
    if (!cpu) return 9;
    nskin_state state = {0};
    const int frames=patches || companion?100:13;
    for (int i=0;i<frames;i++) {
        float angle = i*2.35619449f/12, weights[48];
        if (companion && !patches) angle=0;
        if (patches) {
            nskin_sphere spheres[8];
            nskin_elastic_probe probes[8]={0};
            uint32_t count;
            if (fread(&angle,4,1,patches)!=1 || fread(&count,4,1,patches)!=1 || count<1 || count>8) return 20;
            for (unsigned j=0;j<count;j++) {
                if (fread(spheres[j].center,4,3,patches)!=3 || fread(&spheres[j].radius,4,1,patches)!=1) return 21;
                memcpy(probes[j].center,spheres[j].center,12);
                probes[j].radius=spheres[j].radius;
                probes[j].capsule=capsule;
                if (capsule && fread(probes[j].end,4,3,patches)!=3) return 21;
            }
            if (fread(base.mutableBytes,12,m.count,patches)!=m.count) return 22;
            if (companion) {
                nskin_elastic_scratch work={nodes.mutableBytes,pairs.mutableBytes,elements.mutableBytes,
                                           elastic.nodes,nskin_elastic_pair_capacity(&elastic,8),elastic.elements};
                if (!nskin_elastic_apply(&elastic,angle,base.bytes,probes,count,work,dents.contents,NULL)) return 22;
            } else if (!nskin_spheres_apply(&m,angle,base.bytes,spheres,count,spacing,bindings.bytes,
                                            nodes.mutableBytes,capacity,pairs.mutableBytes,dents.contents,NULL)) return 22;
            const float *shift=dents.contents;
            for (unsigned v=0;v<3*m.count;v++) {
                float expected;
                if (fread(&expected,4,1,patches)!=1 || !isfinite(expected) || !isfinite(shift[v])) return 23;
                swiftDelta=fmaxf(swiftDelta,fabsf(expected-shift[v]));
            }
        }
        float params[4] = {m.pivot[0],m.pivot[1],m.pivot[2],angle};
        float axis[4] = {m.axis[0],m.axis[1],m.axis[2],(float)m.count};
        if (!nskin_motion_weights(&m,angle,&state,weights) || !nskin_apply_dented(&m,angle,weights,dents.contents,cpu)) {
            free(cpu); return 10;
        }
        id<MTLCommandBuffer> command = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
        if (!encoder) { free(cpu); return 11; }
        if (m.handles) {
            [encoder setComputePipelineState:dentPass];
            [encoder setBuffer:rest offset:0 atIndex:0];
            [encoder setBuffer:dents offset:0 atIndex:1];
            [encoder setBuffer:adjusted offset:0 atIndex:2];
            [encoder setBytes:&m.count length:4 atIndex:3];
            [encoder dispatchThreads:MTLSizeMake(m.count,1,1)
               threadsPerThreadgroup:MTLSizeMake(dentPass.threadExecutionWidth,1,1)];
            [encoder endEncoding];
            encoder=[command computeCommandEncoder];
            if (!encoder) return 17;
        }
        [encoder setComputePipelineState:pipeline];
        [encoder setBuffer:(m.handles ? adjusted:rest) offset:0 atIndex:0];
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
        if (i>0) gpuSeconds+=command.GPUEndTime-command.GPUStartTime;
        const float *gpu = results.contents;
        for (uint32_t v=0;v<3*m.count;v++) {
            float delta = fabsf(cpu[v]-gpu[v]);
            if (!isfinite(delta)) { free(cpu); return 13; }
            maxDelta = fmaxf(maxDelta,delta);
        }
    }
    free(cpu);
    if (patches && fgetc(patches)!=EOF) return 24;
    if (patches) printf("Max Swift/C %s displacement delta %.8g m\n",capsule?"capsule":"sphere",swiftDelta);
    if (m.handles) printf("Combined dent and skin GPU time %.3f us\n",gpuSeconds*1e6/(frames-1));
    printf("%s, %u vertices, %d poses, max CPU/Metal delta %.8g m\n",device.name.UTF8String,m.count,frames,maxDelta);
    return maxDelta > 1.e-5f || swiftDelta > 1.e-5f;
}

int main(int argc, char **argv) {
    @autoreleasepool {
        if (argc<2 || argc>4) return 2;
        __attribute__((objc_precise_lifetime)) NSData *companion=nil;
        if (argc==4) {
            companion=[NSData dataWithContentsOfFile:[NSString stringWithUTF8String:argv[2]]];
            if (!companion) return 2;
        }
        int eight=argc==4 && !strcmp(argv[3],"--eight");
        FILE *patches=argc>=3 && !eight?fopen(argv[argc-1],"rb"):NULL;
        if (argc>=3 && !eight && !patches) return 2;
        int result=check([NSString stringWithUTF8String:argv[1]],patches,companion);
        if (patches) fclose(patches);
        return result;
    }
}

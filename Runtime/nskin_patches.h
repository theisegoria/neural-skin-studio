/* Optional finite-area contacts for v3. C99, Apache-2.0. No dynamic allocation. */
#ifndef NSKIN_PATCHES_H
#define NSKIN_PATCHES_H
#include "nskin_runtime.h"

typedef struct nskin_sphere { float center[3],radius; } nskin_sphere;
/* A capsule is every point within radius of the segment from center to end. */
typedef struct nskin_capsule { float center[3],radius,end[3]; } nskin_capsule;
typedef struct nskin_binding { uint32_t id[8]; float weight[8]; } nskin_binding;
typedef struct nskin_node { float shift[3],sum[3],weight; unsigned touched; } nskin_node;
typedef struct nskin_pair { unsigned vertex,sphere; } nskin_pair;
/* A sphere or a capsule. span is the squared axis length, zero for a sphere. */
typedef struct nskin_probe { float center[3],radius,axis[3],span; } nskin_probe;

/* Once per model. Pass the original project cell spacing in metres and count
   binding records. Returns the required node capacity, or zero on failure.
   This compact host example uses a bounded dense index for the rest grid. */
static inline unsigned nskin_patch_prepare(const nskin_model *m,float spacing,nskin_binding *rows) {
    if (!m || !m->handles || !rows || !(spacing>=0.005f && spacing<=0.25f)) return 0;
    int lo[3]={1000000,1000000,1000000}, hi[3]={-1000000,-1000000,-1000000};
    for (unsigned i=0;i<m->count;i++) for (int k=0;k<3;k++) {
        float x=floorf(nskin_f32(m->rest+16*i+4*k)/spacing);
        if (!(fabsf(x)<=1000000)) return 0;
        if (lo[k]>(int)x) lo[k]=(int)x;
        if (hi[k]<(int)x) hi[k]=(int)x;
    }
    unsigned stride[3], n=1;
    for (int k=0;k<3;k++) {
        unsigned length=(unsigned)(hi[k]-lo[k]+2);
        if (length>1000000/n) return 0;
        stride[k]=n; n*=length;
    }
    for (unsigned i=0;i<m->count;i++) {
        float t[3];
        unsigned start=0;
        for (int k=0;k<3;k++) {
            float x=nskin_f32(m->rest+16*i+4*k)/spacing;
            start+=stride[k]*(unsigned)((int)floorf(x)-lo[k]);
            t[k]=x-floorf(x);
        }
        for (int c=0;c<8;c++) {
            unsigned id=start;
            float w=1;
            for (int k=0;k<3;k++) {
                if (c&(1<<k)) { id+=stride[k]; w*=t[k]; }
                else w*=1-t[k];
            }
            rows[i].id[c]=id; rows[i].weight[c]=w;
        }
    }
    return n;
}

static inline float nskin_patch_length(const float *x) {
    return sqrtf(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]);
}
static inline void nskin_patch_bound(float *x,float limit) {
    float d=nskin_patch_length(x);
    if (d>limit) for (int k=0;k<3;k++) x[k]*=limit/d;
}

/* Offset from the probe to a point: from the centre of a sphere, or from the
   nearest point of a capsule axis. A sphere takes no extra arithmetic. */
static inline void nskin_probe_offset(const nskin_probe *s,float *q) {
    if (!(s->span>0)) return;
    float t=(q[0]*s->axis[0]+q[1]*s->axis[1]+q[2]*s->axis[2])/s->span;
    t=fminf(1,fmaxf(0,t));
    for (int k=0;k<3;k++) q[k]-=s->axis[k]*t;
}

static inline int nskin_probes_apply(const nskin_model *m,float angle,const float *posed,
    const nskin_probe *spheres,unsigned count,float spacing,const nskin_binding *rows,
    nskin_node *nodes,unsigned capacity,nskin_pair *pairs,float *out,nskin_contact_stats *stats) {
    if (!m || !out || count>8 || !(angle>=0 && angle<=2.356195f)) return 0;
    if (!count) return nskin_contacts_apply(m,NULL,0,out,stats);
    if (!m->handles || !posed || posed==out || !spheres || !rows || !nodes || !pairs ||
        !capacity || capacity>1000000 || !(spacing>=0.005f && spacing<=0.25f)) return 0;
    memset(nodes,0,capacity*sizeof(*nodes));
    nskin_contact contacts[8];
    unsigned hits=0,np=0;
    for (unsigned j=0;j<count;j++) {
        const nskin_probe *s=spheres+j;
        if (!(s->radius>=0.00001f && s->radius<=100 && nskin_patch_length(s->center)<=2000)) return 0;
        unsigned begin=np;
        float best=0;
        nskin_contact choice={{0},{0},0};
        for (unsigned v=0;v<m->count;v++) {
            float q[3];
            for (int k=0;k<3;k++) q[k]=posed[3*v+k]-s->center[k];
            nskin_probe_offset(s,q);
            float d=nskin_patch_length(q);
            if (!isfinite(d)) return 0;
            if (d>=s->radius) continue;
            pairs[np].vertex=v; pairs[np++].sphere=j;
            float depth=s->radius-d;
            if (depth<=best) continue;
            nskin_contact world={{0},{0,-1,0},fminf(depth,0.02f)},local;
            if (d>1e-8f) for (int k=0;k<3;k++) world.normal[k]=-q[k]/d;
            if (!nskin_unpose_vertex(m,angle,v,&world,&local)) return 0;
            if (nskin_contact_handle(m,&local)>=0) { choice=local; best=depth; }
        }
        if (begin==np) continue;
        contacts[hits++]=choice;
        if (!best) { np=begin; continue; }
        for (unsigned p=begin;p<np;p++) {
            const nskin_binding *r=rows+pairs[p].vertex;
            for (int c=0;c<8;c++) {
                if (r->id[c]>=capacity) return 0;
                if (r->weight[c]>0) nodes[r->id[c]].touched=1;
            }
        }
    }
    if (!nskin_contacts_apply(m,contacts,hits,out,stats)) return 0;
    if (!np) return 1;
    for (int iteration=0;iteration<10;iteration++) {
        for (unsigned p=0;p<np;p++) {
            const nskin_probe *s=spheres+pairs[p].sphere;
            unsigned v=pairs[p].vertex;
            const nskin_binding *r=rows+v;
            float q[3];
            for (int k=0;k<3;k++) {
                q[k]=posed[3*v+k]-s->center[k];
                for (int c=0;c<8;c++) q[k]+=nodes[r->id[c]].shift[k]*r->weight[c];
            }
            nskin_probe_offset(s,q);
            float d=nskin_patch_length(q);
            if (d>=s->radius) continue;
            float depth=fminf(s->radius-d,0.02f);
            for (int c=0;c<8;c++) {
                nskin_node *node=nodes+r->id[c];
                node->weight+=r->weight[c];
                for (int k=0;k<3;k++)
                    node->sum[k]+=(d>1e-8f?q[k]/d:(k==1))*depth*r->weight[c];
            }
        }
        for (unsigned j=0;j<capacity;j++) if (nodes[j].touched) {
            nskin_node *node=nodes+j;
            float step[3];
            for (int k=0;k<3;k++) step[k]=(node->sum[k]-0.042f*node->shift[k])/(0.30f+node->weight);
            nskin_patch_bound(step,0.12f*spacing);
            for (int k=0;k<3;k++) { node->shift[k]+=step[k]; node->sum[k]=0; }
            nskin_patch_bound(node->shift,0.02f);
            node->weight=0;
        }
    }
    for (unsigned v=0;v<m->count;v++) {
        const nskin_binding *r=rows+v;
        nskin_contact world={{0},{0},0},local;
        float cover=0;
        for (int c=0;c<8;c++) {
            if (r->id[c]>=capacity) return 0;
            const nskin_node *node=nodes+r->id[c];
            if (!node->touched) continue;
            cover+=r->weight[c];
            for (int k=0;k<3;k++) world.normal[k]+=node->shift[k]*r->weight[c];
        }
        if (cover<=0) continue;
        if (!nskin_unpose_vertex(m,angle,v,&world,&local)) return 0;
        for (int k=0;k<3;k++) out[3*v+k]=fmaxf(0,1-cover)*out[3*v+k]+local.normal[k];
    }
    return 1;
}

/* Pass the unchanged bindings and spacing from prepare, its returned number
   of scratch nodes and count*m->count scratch pairs. posed and out are separate
   packed XYZ arrays. The output is a rest-space displacement for either skin pass. */
static inline int nskin_spheres_apply(const nskin_model *m,float angle,const float *posed,
    const nskin_sphere *spheres,unsigned count,float spacing,const nskin_binding *rows,
    nskin_node *nodes,unsigned capacity,nskin_pair *pairs,float *out,nskin_contact_stats *stats) {
    nskin_probe probes[8];
    if (count>8 || (count && !spheres)) return 0;
    for (unsigned j=0;j<count;j++) {
        memset(probes+j,0,sizeof(*probes));
        memcpy(probes[j].center,spheres[j].center,12);
        probes[j].radius=spheres[j].radius;
    }
    return nskin_probes_apply(m,angle,posed,probes,count,spacing,rows,nodes,capacity,pairs,out,stats);
}

/* The same call for capsules: one to eight, in posed metres. Each needs two
   end points at least a micrometre apart. Scratch sizes are those of the spheres. */
static inline int nskin_capsules_apply(const nskin_model *m,float angle,const float *posed,
    const nskin_capsule *capsules,unsigned count,float spacing,const nskin_binding *rows,
    nskin_node *nodes,unsigned capacity,nskin_pair *pairs,float *out,nskin_contact_stats *stats) {
    nskin_probe probes[8];
    if (count>8 || (count && !capsules)) return 0;
    for (unsigned j=0;j<count;j++) {
        memcpy(probes[j].center,capsules[j].center,12);
        probes[j].radius=capsules[j].radius;
        for (int k=0;k<3;k++) probes[j].axis[k]=capsules[j].end[k]-capsules[j].center[k];
        probes[j].span=probes[j].axis[0]*probes[j].axis[0]+probes[j].axis[1]*probes[j].axis[1]+
            probes[j].axis[2]*probes[j].axis[2];
        if (!(nskin_patch_length(capsules[j].end)<=2000) || !(probes[j].span>1e-12f)) return 0;
    }
    return nskin_probes_apply(m,angle,posed,probes,count,spacing,rows,nodes,capacity,pairs,out,stats);
}
#endif

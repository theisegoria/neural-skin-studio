/* Optional local elasticity for a paired NSKN v3/v4 model and NSKP v1–v3 table.
   Header-only C99, little-endian IEEE 754. Apache-2.0. Caller owns all storage. */
#ifndef NSKIN_ELASTIC_H
#define NSKIN_ELASTIC_H
#include "nskin_patches.h"

/* The nonlinear feedback amplifies small rounding differences near folds.
   Use explicit fmaf for the matrix products and cross products used by Swift
   SIMD. Keep other multiplies separate. Scope this to our functions. */
#if defined(__clang__)
#define NSKIN_ELASTIC_FP _Pragma("clang fp contract(off)")
#else
#define NSKIN_ELASTIC_FP
#endif

typedef struct nskin_elastic {
    nskin_model model;
    unsigned nodes, elements;
    float spacing, shear;
    const unsigned char *rows, *tether, *tets, *poses;
    unsigned check_folds;
} nskin_elastic;

typedef struct nskin_elastic_report {
    unsigned fold_risk, fold_checked, rest_fallback;
    float maximum_disagreement_m;
} nskin_elastic_report;

/* For v3, one additional row preserves a candidate across the second solve.
   Zero probes need no scratch. Counts above eight are invalid. */
static inline size_t nskin_elastic_pair_capacity(const nskin_elastic *a,unsigned probes) {
    return a && probes && probes<=8 ? (size_t)a->model.count*(probes+a->check_folds) : 0;
}

typedef struct nskin_elastic_node {
    float displacement[3], velocity[3], force[3], mass, stiffness, diagonal;
    unsigned ring;
    float unloaded[3], preload[3];
} nskin_elastic_node;
typedef struct nskin_elastic_pair {
    unsigned vertex;
    float offset[3], axis[3], span, radius, multiplier;
} nskin_elastic_pair;
typedef struct nskin_elastic_scratch {
    nskin_elastic_node *nodes;
    nskin_elastic_pair *pairs;
    uint32_t *elements;
    size_t node_capacity, pair_capacity, element_capacity;
} nskin_elastic_scratch;
/* Coordinates in posed metres. Set capsule to zero for a sphere, one for a
   capsule. In the latter case center and end are the two axis endpoints. */
typedef struct nskin_elastic_probe {
    float center[3], radius, end[3];
    unsigned capsule;
} nskin_elastic_probe;

static inline uint64_t nskin_elastic_hash(uint64_t hash,const unsigned char *p,size_t size) {
    for (size_t i=0;i<size;i++) hash=(hash^p[i])*UINT64_C(1099511628211);
    return hash;
}
static inline uint64_t nskin_elastic_u64(const unsigned char *p) {
    uint64_t x; memcpy(&x,p,8); return x;
}
static inline float nskin_elastic_dot(const float *a,const float *b) {
    NSKIN_ELASTIC_FP
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static inline float nskin_elastic_length(const float *v) {
    return sqrtf(nskin_elastic_dot(v,v));
}
static inline void nskin_elastic_bound(float *v,float limit) {
    float length=nskin_elastic_length(v);
    if (length>limit) for (int k=0;k<3;k++) v[k]*=limit/length;
}
static inline void nskin_elastic_cross(float *out,const float *a,const float *b) {
    out[0]=fmaf(a[1],b[2],-a[2]*b[1]);
    out[1]=fmaf(a[2],b[0],-a[0]*b[2]);
    out[2]=fmaf(a[0],b[1],-a[1]*b[0]);
}

/* Once per asset pair. Both byte arrays must remain alive and immutable.
   No pointer in out changes when validation fails. */
static inline int nskin_elastic_open(nskin_elastic *out,const void *model,size_t model_bytes,
                                      const void *table,size_t table_bytes) {
    const unsigned char *p=(const unsigned char *)table;
    if (!out || !model || !p || table_bytes<48 || memcmp(p,"NSKP",4) || model_bytes!=nskin_u32(p+28)) return 0;
    unsigned version=nskin_u32(p+4);
    if (version<1 || version>3) return 0;
    nskin_elastic a;
    if (!nskin_open(&a.model,model,model_bytes) || !a.model.handles || a.model.count!=nskin_u32(p+8)) return 0;
    a.nodes=nskin_u32(p+12); a.elements=nskin_u32(p+16);
    a.spacing=nskin_f32(p+20); a.shear=nskin_f32(p+24);
    if (a.nodes<4 || a.nodes>80000 || a.elements<6 || a.elements>60000 || a.elements%6 ||
        !(a.spacing>=0.005f && a.spacing<=0.25f && a.shear>=0.019f && a.shear<=0.801f) ||
        table_bytes!=48+64*a.model.count+(version>=2?208:4)*a.nodes+56*a.elements) return 0;
    const uint64_t seed=UINT64_C(14695981039346656037);
    if (nskin_elastic_hash(seed,(const unsigned char *)model,model_bytes)!=nskin_elastic_u64(p+32) ||
        nskin_elastic_hash(nskin_elastic_hash(seed,p,40),p+48,table_bytes-48)!=nskin_elastic_u64(p+40)) return 0;
    a.rows=p+48; a.tether=a.rows+64*a.model.count; a.tets=a.tether+4*a.nodes;
    a.poses=version>=2?a.tets+56*a.elements:NULL;
    a.check_folds=version==3;
    if (a.poses) for (size_t i=0;i<51*a.nodes;i++)
        if (!(fabsf(nskin_f32(a.poses+4*i))<=4096)) return 0;
    if (!(fabsf(nskin_elastic_dot(a.model.axis,a.model.axis)-1)<0.001f)) return 0;
    for (int k=0;k<3;k++) if (!isfinite(a.model.pivot[k])) return 0;
    for (unsigned i=0;i<a.model.count;i++) {
        const unsigned char *row=a.rows+64*i;
        float sum=0, skin=nskin_f32(a.model.rest+16*i+12);
        if (!(skin>=0 && skin<=1)) return 0;
        for (int k=0;k<3;k++) if (!isfinite(nskin_f32(a.model.rest+16*i+4*k))) return 0;
        for (unsigned k=0;k<8;k++) {
            unsigned node=nskin_u32(row+8*k);
            float w=nskin_f32(row+8*k+4);
            if (node>=a.nodes || !(w>=0 && w<=1)) return 0;
            for (unsigned j=0;j<k;j++) if (node==nskin_u32(row+8*j)) return 0;
            sum+=w;
        }
        if (fabsf(sum-1)>1e-5f) return 0;
    }
    for (unsigned i=0;i<a.nodes;i++) {
        float k=nskin_f32(a.tether+4*i);
        if (!(k>=0.079f && k<=2.081f)) return 0;
    }
    for (unsigned i=0;i<a.elements;i++) {
        const unsigned char *t=a.tets+56*i;
        float gain=nskin_f32(t+52), inv[9], cross[3];
        if (!(gain>=0.249f && gain<=4.001f)) return 0;
        for (int k=0;k<4;k++) {
            unsigned node=nskin_u32(t+4*k);
            if (node>=a.nodes) return 0;
            for (int j=0;j<k;j++) if (node==nskin_u32(t+4*j)) return 0;
        }
        for (int k=0;k<9;k++) {
            inv[k]=nskin_f32(t+16+4*k)*a.spacing;
            if (!(fabsf(inv[k])<=1.05f)) return 0;
        }
        nskin_elastic_cross(cross,inv+3,inv+6);
        if (fabsf(fabsf(nskin_elastic_dot(inv,cross))-1)>0.08f) return 0;
    }
    *out=a;
    return 1;
}

/* NSKP v1 uses I + grad(u) at rest. NSKP v2 uses the gradient of unloaded
   world coordinates plus u, and subtracts the unloaded forces once per pose. */
static inline void nskin_elastic_force(const nskin_elastic *a,const unsigned char *t, nskin_elastic_node *nodes) {
    NSKIN_ELASTIC_FP
    nskin_elastic_node *n[4];
    for (int k=0;k<4;k++) n[k]=nodes+nskin_u32(t+4*k);
    float inv[3][3], f[3][3], p[3][3];
    memcpy(inv,t+16,sizeof(inv));
    for (int j=0;j<3;j++) for (int k=0;k<3;k++) {
        float v=0;
        for (int i=0;i<3;i++) {
            float x=n[i+1]->displacement[k], origin=n[0]->displacement[k];
            if (a->poses) { x+=n[i+1]->unloaded[k]; origin+=n[0]->unloaded[k]; }
            v=fmaf(x-origin,inv[j][i],v);
        }
        f[j][k]=a->poses?v:v+(j==k);
    }
    for (int j=0;j<3;j++) nskin_elastic_cross(p[j],f[(j+1)%3],f[(j+2)%3]);
    float ratio=nskin_elastic_dot(f[0],p[0]),pressure=ratio-1-a->shear;
    float scale=nskin_f32(t+52)*a->spacing*a->spacing/6;
    if (a->poses && ratio<0.2f) {
        float compression=0.2f-ratio;
        pressure-=compression*fminf(8,125*compression);
        float weight=scale*fminf(16,250*compression);
        float gradients[4][3]={{0}};
        for (int k=0;k<3;k++) for (int i=0;i<3;i++) {
            float component=fmaf(p[2][k],inv[2][i],fmaf(p[1][k],inv[1][i],p[0][k]*inv[0][i]));
            gradients[i+1][k]=component;
            gradients[0][k]+=component;
        }
        for (int i=0;i<4;i++) n[i]->diagonal+=weight*nskin_elastic_dot(gradients[i],gradients[i]);
    }
    for (int j=0;j<3;j++) for (int k=0;k<3;k++) p[j][k]=a->shear*f[j][k]+pressure*p[j][k];
    for (int k=0;k<3;k++) {
        float sum=0;
        for (int i=0;i<3;i++) {
            float v=(fmaf(p[2][k],inv[2][i],fmaf(p[1][k],inv[1][i],p[0][k]*inv[0][i])))*scale;
            n[i+1]->force[k]-=v;
            sum+=v;
        }
        n[0]->force[k]+=sum;
    }
}

/* Two rings, expanding simultaneously so file order cannot change selection. */
static inline size_t nskin_elastic_rings(const nskin_elastic *a,nskin_elastic_scratch work) {
    size_t count=0;
    for (unsigned ring=1;ring<=2;ring++) {
        for (unsigned i=0;i<a->elements;i++) {
            const unsigned char *t=a->tets+56*i;
            uint32_t ids[4];
            memcpy(ids,t,16);
            unsigned active=0;
            for (int k=0;k<4;k++) {
                unsigned r=work.nodes[ids[k]].ring;
                if (r && r<=ring) active=1;
            }
            if (!active) continue;
            if (ring==2) work.elements[count++]=i;
            for (int k=0;k<4;k++) {
                nskin_elastic_node *n=work.nodes+ids[k];
                if (!n->ring) n->ring=ring+1;
                if (ring==2) {
                    n->mass+=1.f/24;
                    n->stiffness+=fmaxf(1,nskin_f32(t+52))/24;
                }
            }
        }
    }
    return count;
}

static inline int nskin_elastic_to_rest(const nskin_model *m,unsigned v,float angle,
                                        const float *in,float *out) {
    nskin_contact world={{0,0,0},{0,0,0},0},local;
    memcpy(world.normal,in,12);
    if (!nskin_unpose_vertex(m,angle,v,&world,&local)) return 0;
    memcpy(out,local.normal,12);
    return 1;
}

/* Fill the application-owned work arrays only for accepted probes. Locate
   the deepest eligible handle before applying each entire footprint. */
static inline int nskin_elastic_contacts(const nskin_elastic *a,float angle,const float *posed,
    const nskin_elastic_probe *probes,unsigned count,nskin_elastic_scratch work,size_t *pair_count,
    float *out,nskin_contact_stats *stats,unsigned *fold_mask) {
    NSKIN_ELASTIC_FP
    nskin_contact contacts[8];
    unsigned hits=0;
    size_t np=0;
    for (unsigned j=0;j<count;j++) {
        const nskin_elastic_probe *s=probes+j;
        if (!(s->radius>=1e-5f && s->radius<=100 && nskin_elastic_length(s->center)<=2000) || s->capsule>1) return 0;
        nskin_probe probe={{0,0,0},s->radius,{0,0,0},0};
        if (s->capsule) {
            for (int k=0;k<3;k++) probe.axis[k]=s->end[k]-s->center[k];
            probe.span=nskin_elastic_dot(probe.axis,probe.axis);
            if (!(nskin_elastic_length(s->end)<=2000 && probe.span>1e-12f)) return 0;
        }
        size_t begin=np;
        float best=0;
        float deepest=0;
        unsigned anchor=0;
        int covered=0;
        nskin_contact choice={{0,0,0},{0,0,0},0};
        for (unsigned v=0;v<a->model.count;v++) {
            float q[3],offset[3];
            for (int k=0;k<3;k++) q[k]=offset[k]=posed[3*v+k]-s->center[k];
            if (probe.span>0) {
                float t=fminf(1,fmaxf(0,nskin_elastic_dot(q,probe.axis)/probe.span));
                for (int k=0;k<3;k++) q[k]-=t*probe.axis[k];
            }
            float d=nskin_elastic_length(q);
            if (!isfinite(d)) return 0;
            if (d>=s->radius && (!a->poses || d-s->radius>=0.02f)) continue;
            nskin_elastic_pair *pair=work.pairs+np++;
            pair->vertex=v; pair->span=probe.span; pair->radius=s->radius; pair->multiplier=0;
            if (a->poses) {
                memcpy(pair->offset,offset,12);
                memcpy(pair->axis,probe.axis,12);
                /* Temporarily mark nearby constraints so they don't seed the rings. */
                if (d>=s->radius) { pair->multiplier=-1; continue; }
            } else if (!nskin_elastic_to_rest(&a->model,v,angle,offset,pair->offset) ||
                       !nskin_elastic_to_rest(&a->model,v,angle,probe.axis,pair->axis)) return 0;
            covered=1;
            float depth=s->radius-d;
            if (depth>deepest) { deepest=depth; anchor=v; }
            if (depth<=best) continue;
            nskin_contact world={{0,0,0},{0,-1,0},fminf(0.02f,depth)},local;
            if (d>1e-8f) for (int k=0;k<3;k++) world.normal[k]=-q[k]/d;
            if (!nskin_unpose_vertex(&a->model,angle,v,&world,&local)) return 0;
            if (nskin_contact_handle(&a->model,&local)>=0) { best=depth; choice=local; }
        }
        if (!covered) { np=begin; continue; }
        contacts[hits++]=choice;
        if (!best) { np=begin; continue; }
        for (size_t i=begin;i<np;i++) {
            if (work.pairs[i].multiplier<0) { work.pairs[i].multiplier=0; continue; }
            if (fold_mask && deepest>0.02f) {
                const unsigned char *x=a->model.rest+16*anchor;
                const unsigned char *y=a->model.rest+16*work.pairs[i].vertex;
                float delta[3];
                for (int k=0;k<3;k++) delta[k]=nskin_f32(x+4*k)-nskin_f32(y+4*k);
                if ((nskin_f32(x+12)-0.5f)*(nskin_f32(y+12)-0.5f)<0 &&
                    nskin_elastic_length(delta)>0.08f) *fold_mask|=1u<<j;
            }
            const unsigned char *row=a->rows+64*work.pairs[i].vertex;
            for (int k=0;k<8;k++) if (nskin_f32(row+8*k+4)>0) work.nodes[nskin_u32(row+8*k)].ring=1;
        }
    }
    *pair_count=np;
    return nskin_contacts_apply(&a->model,contacts,hits,out,stats);
}

static inline void nskin_elastic_pressure(const nskin_elastic *a,nskin_elastic_node *nodes,
                                         nskin_elastic_pair *p,unsigned iteration) {
    NSKIN_ELASTIC_FP
    float q[3];
    memcpy(q,p->offset,12);
    const unsigned char *row=a->rows+64*p->vertex;
    for (int k=0;k<8;k++) {
        const float *x=nodes[nskin_u32(row+8*k)].displacement;
        float w=nskin_f32(row+8*k+4);
        for (int j=0;j<3;j++) q[j]+=x[j]*w;
    }
    if (p->span>0) {
        float t=fminf(1,fmaxf(0,nskin_elastic_dot(q,p->axis)/p->span));
        for (int j=0;j<3;j++) q[j]-=p->axis[j]*t;
    }
    float distance=nskin_elastic_length(q),gap=p->radius-distance;
    float depth=fminf(0.02f,gap+p->multiplier);
    if (a->poses) {
        if (iteration>=23 && iteration%12==11) p->multiplier=fmaxf(0,p->multiplier+0.8f*gap);
    } else if (iteration>=11 && iteration%4==3) p->multiplier=fmaxf(0,p->multiplier+0.45f*gap);
    if (!(depth>0)) return;
    float penalty=a->poses?(0.2f+0.8f*fminf(1,iteration/48.f))*6:16;
    for (int j=0;j<3;j++) q[j]=(distance>1e-8f?q[j]/distance:(j==1))*depth;
    for (int k=0;k<8;k++) {
        nskin_elastic_node *node=nodes+nskin_u32(row+8*k);
        float w=penalty*nskin_f32(row+8*k+4);
        for (int j=0;j<3;j++) node->force[j]+=q[j]*w;
        node->diagonal+=w;
    }
}

static inline int nskin_elastic_solve(const nskin_elastic *a,float angle,const float *posed,
    const nskin_elastic_probe *probes,unsigned count,nskin_elastic_scratch work,
    float *out,nskin_contact_stats *stats,unsigned *fold_mask) {
    NSKIN_ELASTIC_FP
    if (!a || !a->rows || !out || count>8 || !(angle>=0 && angle<=2.356195f)) return 0;
    if (!count) return nskin_contacts_apply(&a->model,NULL,0,out,stats);
    if (!probes || !posed || posed==out || !work.nodes || !work.elements || !work.pairs ||
        work.node_capacity<a->nodes || work.pair_capacity<count*a->model.count ||
        work.element_capacity<a->elements) return 0;
    memset(work.nodes,0,a->nodes*sizeof(*work.nodes));
    size_t np=0;
    if (!nskin_elastic_contacts(a,angle,posed,probes,count,work,&np,out,stats,fold_mask)) return 0;
    if (!np) return 1;
    size_t active=nskin_elastic_rings(a,work);
    if (a->poses) {
        /* Float.pi is the closest Float below pi. */
        float u=fminf(16,angle*(16.f/(0.75f*3.1415925f)));
        unsigned left=u>=15?15:(unsigned)u;
        const unsigned char *frame=a->poses+left*a->nodes*12;
        for (unsigned i=0;i<a->nodes;i++) {
            nskin_elastic_node *n=work.nodes+i;
            if (!n->ring) continue;
            for (int k=0;k<3;k++) {
                float lo=nskin_f32(frame+12*i+4*k),hi=nskin_f32(frame+12*(i+a->nodes)+4*k);
                n->unloaded[k]=lo+(hi-lo)*(u-left);
            }
        }
        for (size_t j=0;j<active;j++) nskin_elastic_force(a,a->tets+56*work.elements[j],work.nodes);
        for (unsigned i=0;i<a->nodes;i++) {
            nskin_elastic_node *n=work.nodes+i;
            for (int k=0;k<3;k++) n->preload[k]=-n->force[k];
        }
    }
    unsigned steps=a->poses?96:40;
    for (unsigned step=0;step<steps;step++) {
        for (unsigned j=0;j<a->nodes;j++) {
            nskin_elastic_node *n=work.nodes+j;
            if (!n->ring) continue;
            if (!(n->mass>0)) return 0;
            float spring=n->mass*nskin_f32(a->tether+4*j);
            for (int k=0;k<3;k++) n->force[k]=n->preload[k]-n->displacement[k]*spring;
            n->diagonal=16*n->stiffness;
        }
        for (size_t j=0;j<active;j++) nskin_elastic_force(a,a->tets+56*work.elements[j],work.nodes);
        for (size_t j=0;j<np;j++) nskin_elastic_pressure(a,work.nodes,work.pairs+j,step);
        for (unsigned j=0;j<a->nodes;j++) {
            nskin_elastic_node *n=work.nodes+j;
            if (!n->ring) continue;
            for (int k=0;k<3;k++) {
                n->velocity[k]=n->force[k]/n->diagonal+0.65f*n->velocity[k];
                if (!isfinite(n->velocity[k])) return 0;
            }
            nskin_elastic_bound(n->velocity,0.12f*a->spacing);
            for (int k=0;k<3;k++) n->displacement[k]+=n->velocity[k];
            nskin_elastic_bound(n->displacement,a->poses?0.035f:0.027f);
        }
    }
    for (unsigned i=0;i<a->model.count;i++) {
        const unsigned char *row=a->rows+64*i;
        float u[3]={0,0,0},coverage=0;
        for (int j=0;j<8;j++) {
            nskin_elastic_node *n=work.nodes+nskin_u32(row+8*j);
            if (!n->ring) continue;
            float w=nskin_f32(row+8*j+4);
            for (int k=0;k<3;k++) u[k]+=n->displacement[k]*w;
            coverage+=w;
        }
        if (!a->poses && !(coverage>0)) continue;
        if (a->poses) {
            float local[3];
            if (!nskin_elastic_to_rest(&a->model,i,angle,u,local)) return 0;
            memcpy(u,local,12);
        }
        for (int k=0;k<3;k++) out[3*i+k]=u[k]+fmaxf(0,1-coverage)*out[3*i+k];
        nskin_elastic_bound(out+3*i,0.02f);
    }
    return 1;
}
static inline int nskin_elastic_conflict(const nskin_elastic *a,const float *posed,
    const nskin_elastic_probe *probes,unsigned count,unsigned mask,
    const nskin_elastic_pair *saved,const float *rest,nskin_elastic_report *report) {
    NSKIN_ELASTIC_FP
    int opposed=0;
    for (unsigned i=0;i<a->model.count;i++) {
        const float *u=saved[i].offset, *v=rest+3*i;
        for (unsigned j=0;j<count;j++) {
            if (!(mask&(1u<<j))) continue;
            const nskin_elastic_probe *p=probes+j;
            float q[3];
            for (int k=0;k<3;k++) q[k]=posed[3*i+k]-p->center[k];
            if (p->capsule) {
                float axis[3];
                for (int k=0;k<3;k++) axis[k]=p->end[k]-p->center[k];
                float t=fminf(1,fmaxf(0,nskin_elastic_dot(q,axis)/nskin_elastic_dot(axis,axis)));
                for (int k=0;k<3;k++) q[k]-=t*axis[k];
            }
            if (nskin_elastic_length(q)>=p->radius) continue;
            if (report) {
                float delta[3];
                for (int k=0;k<3;k++) delta[k]=u[k]-v[k];
                report->maximum_disagreement_m=fmaxf(report->maximum_disagreement_m,nskin_elastic_length(delta));
            }
            if (nskin_elastic_dot(u,v)<0 && nskin_elastic_length(u)>0.003f &&
                nskin_elastic_length(v)>0.003f) opposed=1;
            break;
        }
    }
    return opposed;
}

/* The v3 caller reserves one extra pair per vertex. Preserve the posed
   candidate there and reuse the remaining storage for the rest solve. */
static inline int nskin_elastic_apply_report(const nskin_elastic *a,float angle,const float *posed,
    const nskin_elastic_probe *probes,unsigned count,nskin_elastic_scratch work,
    float *out,nskin_contact_stats *stats,nskin_elastic_report *report) {
    if (report) memset(report,0,sizeof(*report));
    if (!a || count>8 || work.pair_capacity<nskin_elastic_pair_capacity(a,count)) return 0;
    unsigned mask=0;
    unsigned *watch=a->poses && (a->check_folds || report)?&mask:NULL;
    if (!nskin_elastic_solve(a,angle,posed,probes,count,work,out,stats,watch)) return 0;
    if (!mask) return 1;
    if (report) report->fold_risk=1;
    if (!a->check_folds) return 1;
    if (report) report->fold_checked=1;
    nskin_elastic_pair *saved=work.pairs+count*a->model.count;
    for (unsigned i=0;i<a->model.count;i++) memcpy(saved[i].offset,out+3*i,12);
    nskin_elastic alternative=*a;
    alternative.poses=NULL;
    alternative.check_folds=0;
    if (!nskin_elastic_solve(&alternative,angle,posed,probes,count,work,out,NULL,NULL)) return 0;
    if (nskin_elastic_conflict(a,posed,probes,count,mask,saved,out,report)) {
        if (report) report->rest_fallback=1;
        for (unsigned i=0;i<a->model.count;i++) nskin_elastic_bound(out+3*i,0.02f);
    } else {
        for (unsigned i=0;i<a->model.count;i++) memcpy(out+3*i,saved[i].offset,12);
    }
    return 1;
}

/* Both posed and out contain 3*model.count floats in separate arrays. Pass
   the undented posed surface. out receives REST-SPACE shifts for either the
   CPU or the Metal blend. No allocations. Disregard out on a zero return. */
static inline int nskin_elastic_apply(const nskin_elastic *a,float angle,const float *posed,
    const nskin_elastic_probe *probes,unsigned count,nskin_elastic_scratch work,
    float *out,nskin_contact_stats *stats) {
    return nskin_elastic_apply_report(a,angle,posed,probes,count,work,out,stats,NULL);
}
#undef NSKIN_ELASTIC_FP
#endif

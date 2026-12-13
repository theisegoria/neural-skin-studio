/* Neural Skin Studio. Header-only C99, little-endian IEEE 754. Apache-2.0.
   All memory belongs to the caller. Keep the file bytes alive while using the model. */
#ifndef NSKIN_RUNTIME_H
#define NSKIN_RUNTIME_H
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define NSKIN_RANK 48
typedef struct nskin_model {
    uint32_t count, triangles;
    uint32_t handles;
    float dent_radius;
    const unsigned char *handle, *offset, *samples, *matrix;
    float pivot[3], axis[3];
    const unsigned char *rest, *indices, *basis, *weights, *gates, *readout;
    /* v4 only. Triple per handle: m/N, Hz, damping ratio. */
    const unsigned char *modes;
    float drag_per_second;
} nskin_model;

static inline uint32_t nskin_u32(const unsigned char *p) {
    uint32_t v; memcpy(&v,p,4); return v;
}
static inline float nskin_f32(const unsigned char *p) {
    float v; memcpy(&v,p,4); return v;
}
static inline int nskin_open(nskin_model *out, const void *bytes, size_t length) {
    const unsigned char *p=(const unsigned char *)bytes;
    if (!out || !p || length<44 || memcmp(p,"NSKN",4) ||
        (nskin_u32(p+4)<1 || nskin_u32(p+4)>4) || nskin_u32(p+12)!=48) return 0;
    nskin_model m;
    memset(&m,0,sizeof(m));
    m.count=nskin_u32(p+8); m.triangles=nskin_u32(p+16);
    if (m.count<3 || m.count>50000 || m.triangles==0 || m.triangles>150000) return 0;
    size_t total=44 + 16*m.count + 12*m.triangles + 48*12*m.count + 24;
    size_t end=total+4*(6*128+129*128*2+129*48);
    m.gates=NULL; m.readout=NULL;
    if (nskin_u32(p+4)==2) {
        if (length!=end+4+4*48*(24+17) || memcmp(p+end,"GRU1",4)) return 0;
        m.gates=p+end+4; m.readout=m.gates+4*48*24;
    } else if (nskin_u32(p+4)>=3) {
        if (length<end+20 || memcmp(p+end,"DENT",4)) return 0;
        uint32_t g=nskin_u32(p+end+4), h=nskin_u32(p+end+8), n=nskin_u32(p+end+12);
        float radius=nskin_f32(p+end+16);
        if ((g && g!=7876) || !h || h>256 || n<h || n>h*m.count ||
            !(radius>0 && radius<=0.1f)) return 0;
        size_t stop=end+24+g+20*h+16*n+4*h*h;
        if (nskin_u32(p+4)==4) {
            if (length!=stop+16+12*h || memcmp(p+stop,"FRC1",4) ||
                nskin_u32(p+stop+4)!=12 || nskin_f32(p+stop+12)!=0.003f) return 0;
            m.drag_per_second=nskin_f32(p+stop+8);
            if (!(m.drag_per_second>=10 && m.drag_per_second<=2000)) return 0;
            m.modes=p+stop+16;
            for (uint32_t i=0;i<h;i++) {
                const unsigned char *r=m.modes+12*i;
                float compliance=nskin_f32(r), hz=nskin_f32(r+4), damping=nskin_f32(r+8);
                if (!(isfinite(compliance) && compliance>0 && hz>=0.25f && hz<=2000 &&
                      damping>=0.001f && damping<=8)) return 0;
            }
        } else if (length!=stop) return 0;
        if (g) {
            if (memcmp(p+end+20,"GRU1",4)) return 0;
            m.gates=p+end+24; m.readout=m.gates+4*48*24;
        }
        m.handles=h; m.dent_radius=radius;
        m.handle=p+end+20+g; m.offset=m.handle+16*h;
        m.samples=m.offset+4*(h+1); m.matrix=m.samples+16*n;
        if (nskin_u32(m.offset)!=0 || nskin_u32(m.offset+4*h)!=n) return 0;
        for (uint32_t i=0;i<h;i++) {
            uint32_t a=nskin_u32(m.offset+4*i), b=nskin_u32(m.offset+4*(i+1));
            if (a>=b || b>n || nskin_u32(m.handle+16*i)>=m.count) return 0;
            float norm=0;
            for (int k=0;k<3;k++) { float v=nskin_f32(m.handle+16*i+4+4*k); norm+=v*v; }
            if (!(fabsf(norm-1)<0.001f)) return 0;
            for (uint32_t j=a;j<b;j++) {
                uint32_t vertex=nskin_u32(m.samples+16*j);
                if (vertex>=m.count || (j>a && vertex<=nskin_u32(m.samples+16*(j-1)))) return 0;
                for (int k=1;k<4;k++) if (!isfinite(nskin_f32(m.samples+16*j+4*k))) return 0;
            }
        }
        for (uint32_t i=0;i<h*h;i++) if (!isfinite(nskin_f32(m.matrix+4*i))) return 0;
    } else if (length!=end) return 0;
    memcpy(m.pivot,p+20,12); memcpy(m.axis,p+32,12);
    m.rest=p+44; m.indices=m.rest+16*m.count;
    for (uint32_t i=0;i<3*m.triangles;i++) if (nskin_u32(m.indices+4*i)>=m.count) return 0;
    m.basis=m.indices+12*m.triangles;
    const unsigned char *header=m.basis+48*12*m.count;
    const uint32_t shape[6]={4,5,128,128,128,48};
    for (int i=0;i<6;i++) if (nskin_u32(header+4*i)!=shape[i]) return 0;
    m.weights=header+24;
    *out=m; return 1;
}
static inline int nskin_weights(const nskin_model *m,float angle,float *out) {
    if (!m || !out || !isfinite(angle) || angle<0 || angle>2.356195f) return 0;
    float a[128]={sinf(angle),cosf(angle),angle/3.14159265f,sinf(angle*2),cosf(angle*2)};
    float b[128];
    unsigned n=5;
    const unsigned char *w=m->weights;
    for (int layer=0;layer<4;layer++) {
        unsigned width=layer==3 ? 48:128;
        for (unsigned i=0;i<width;i++) {
            float value=nskin_f32(w+4*(n*width+i));
            for (unsigned j=0;j<n;j++) value+=a[j]*nskin_f32(w+4*(j*width+i));
            b[i]=layer==3 ? value:tanhf(value);
            if (!isfinite(b[i])) return 0;
        }
        memcpy(a,b,4*width);
        w+=4*(n+1)*width; n=width;
    }
    memcpy(out,a,48*4);
    return 1;
}
/* One zero-initialized state per animated instance. Sample at 60 Hz. */
typedef struct nskin_state {
    float memory[16], last, velocity;
    int initialized;
} nskin_state;
static inline int nskin_motion_weights(const nskin_model *m,float angle,nskin_state *state,float *out) {
    if (!state || !nskin_weights(m,angle,out)) return 0;
    if (!m->gates) return 1;
    float speed=state->initialized ? 10*(angle-state->last) : 0;
    float input[24]={sinf(angle),cosf(angle),angle/3.14159265f,sinf(angle*2),cosf(angle*2),
                     speed,speed-state->velocity};
    state->last=angle; state->velocity=speed; state->initialized=1;
    memcpy(input+7,state->memory,16*4);
    input[23]=1;
    float gate[48];
    for (int k=0;k<48;k++) {
        if (k==32) {
            for (int j=0;j<16;j++) input[7+j]/=1+expf(-gate[j]);
        }
        float v=0;
        for (int j=0;j<24;j++) v+=input[j]*nskin_f32(m->gates+4*(48*j+k));
        gate[k]=v;
    }
    for (int j=0;j<16;j++) {
        float z=1/(1+expf(-gate[16+j]));
        state->memory[j]=z*state->memory[j]+(1-z)*tanhf(gate[j+32]);
    }
    for (int k=0;k<48;k++) {
        float v=nskin_f32(m->readout+4*(48*16+k));
        for (int j=0;j<16;j++) v+=state->memory[j]*nskin_f32(m->readout+4*(48*j+k));
        out[k]+=v;
        if (!isfinite(out[k])) return 0;
    }
    return 1;
}
/* Input angles are radians. Output is a tightly packed XYZ array, length 3*count. */
static inline int nskin_apply_dented(const nskin_model *m,float angle,const float *coeff,const float *dent,float *xyz) {
    if (!m || !coeff || !xyz || !isfinite(angle) || angle<0 || angle>2.356195f) return 0;
    float sine=sinf(angle*0.5f), cosine=cosf(angle*0.5f);
    const float *axis=m->axis;
    for (uint32_t i=0;i<m->count;i++) {
        float v[3];
        for (int k=0;k<3;k++) {
            v[k]=nskin_f32(m->rest+16*i+4*k)-m->pivot[k];
            for (unsigned r=0;r<48;r++) v[k]+=coeff[r]*nskin_f32(m->basis+12*(r*m->count+i)+4*k);
            if (dent) v[k]+=dent[3*i+k];
        }
        float w=nskin_f32(m->rest+16*i+12);
        float y=sine*w, x=1-w+cosine*w;
        float denom=x*x+y*y;
        float c=(x*x-y*y)/denom, s=(2*x*y)/denom;
        float dot=axis[0]*v[0]+axis[1]*v[1]+axis[2]*v[2];
        for (int k=0;k<3;k++) {
            int j=(k+1)%3, l=(k+2)%3;
            float cross=axis[j]*v[l]-axis[l]*v[j];
            xyz[3*i+k]=m->pivot[k]+c*v[k]+s*cross+(1-c)*dot*axis[k];
            if (!isfinite(xyz[3*i+k])) return 0;
        }
    }
    return 1;
}
static inline int nskin_apply(const nskin_model *m,float angle,const float *coeff,float *xyz) {
    return nskin_apply_dented(m,angle,coeff,NULL,xyz);
}

/* Surface position and outward unit normal in rest space, depth in metres. */
typedef struct nskin_contact { float position[3], normal[3], depth; } nskin_contact;
typedef struct nskin_contact_stats { unsigned active, merged, rejected; } nskin_contact_stats;

/* Rotate a known posed vertex normal or displacement into the rest frame. */
static inline int nskin_unpose_vertex(const nskin_model *m,float angle,unsigned vertex,
                                      const nskin_contact *world,nskin_contact *rest) {
    if (!m || !world || !rest || vertex>=m->count || !(angle>=0 && angle<=2.356195f)) return 0;
    const float *axis=m->axis;
    float w=nskin_f32(m->rest+16*vertex+12);
    float y=-sinf(angle/2)*w, x=1-w+cosf(angle/2)*w;
    float norm=x*x+y*y, c=(x*x-y*y)/norm, s=2*x*y/norm;
    const float *v=world->normal;
    float dot=axis[0]*v[0]+axis[1]*v[1]+axis[2]*v[2];
    nskin_contact local;
    memcpy(local.position,m->rest+16*vertex,12);
    local.depth=world->depth;
    for (int k=0;k<3;k++) {
        int j=(k+1)%3, l=(k+2)%3;
        local.normal[k]=c*v[k]+s*(axis[j]*v[l]-axis[l]*v[j])+(1-c)*dot*axis[k];
        if (!isfinite(local.normal[k])) return 0;
    }
    *rest=local;
    return 1;
}

/* A host that already has the posed surface can select the closest vertex
   and rotate the outward contact normal back through the blended joint. */
static inline int nskin_contact_unpose(const nskin_model *m,float angle,const float *posed,
                                        const nskin_contact *world,nskin_contact *rest) {
    if (!m || !posed || !world || !rest || !isfinite(angle) || angle<0 || angle>2.356195f) return 0;
    unsigned vertex=0;
    float best=INFINITY;
    for (unsigned i=0;i<m->count;i++) {
        float d=0;
        for (int k=0;k<3;k++) { float t=posed[3*i+k]-world->position[k]; d+=t*t; }
        if (d<best) { best=d; vertex=i; }
    }
    if (!isfinite(best)) return 0;
    return nskin_unpose_vertex(m,angle,vertex,world,rest);
}

static inline int nskin_contact_handle(const nskin_model *m,const nskin_contact *c) {
    if (!m || !c) return -1;
    float near=0, best=m->dent_radius*m->dent_radius;
    for (int k=0;k<3;k++) { float t=c->position[k]-m->pivot[k]; near+=t*t; }
    int selected=-1;
    if (c->depth>0 && c->depth<=0.02f && near>=0.05f*0.05f) {
        for (uint32_t j=0;j<m->handles;j++) {
            const unsigned char *h=m->handle+16*j;
            const unsigned char *p=m->rest+16*nskin_u32(h);
            float dot=0, dd=0;
            for (int k=0;k<3;k++) {
                dot+=c->normal[k]*nskin_f32(h+4+4*k);
                float t=c->position[k]-nskin_f32(p+4*k);
                dd+=t*t;
            }
            if (dot>=0.5f && dd<best) { selected=(int)j; best=dd; }
        }
    }
    return selected;
}

static inline int nskin_solve_weights(const nskin_model *m,const uint32_t *id,unsigned n,float *d) {
    float a[8][8]={{0}};
    for (unsigned i=0;i<n;i++) for (unsigned j=0;j<n;j++)
        a[i][j]=nskin_f32(m->matrix+4*(id[i]*m->handles+id[j]));
    for (unsigned i=0;i<n;i++) {
        unsigned pivot=i;
        for (unsigned j=i+1;j<n;j++) if (fabsf(a[j][i])>fabsf(a[pivot][i])) pivot=j;
        if (!(fabsf(a[pivot][i])>=1.e-6f)) return 0;
        if (pivot!=i) {
            for (unsigned j=i;j<n;j++) { float v=a[pivot][j]; a[pivot][j]=a[i][j]; a[i][j]=v; }
            float v=d[pivot]; d[pivot]=d[i]; d[i]=v;
        }
        float scale=a[i][i];
        for (unsigned j=i;j<n;j++) a[i][j]/=scale;
        d[i]/=scale;
        for (unsigned j=0;j<n;j++) if (i!=j) {
            float factor=a[j][i];
            for (unsigned k=i;k<n;k++) a[j][k]-=factor*a[i][k];
            d[j]-=factor*d[i];
        }
    }
    return 1;
}

static inline int nskin_sum_fields(const nskin_model *m,const uint32_t *id,unsigned n,const float *d,float *out) {
    for (unsigned i=0;i<n;i++) {
        uint32_t start=nskin_u32(m->offset+4*id[i]), end=nskin_u32(m->offset+4*(id[i]+1));
        for (uint32_t j=start;j<end;j++) {
            const unsigned char *v=m->samples+16*j;
            uint32_t index=nskin_u32(v);
            for (int k=0;k<3;k++) {
                out[3*index+k]+=d[i]*nskin_f32(v+4+4*k);
                if (!isfinite(out[3*index+k])) return 0;
            }
        }
    }
    return 1;
}

/* Caller provides 3*count float displacement storage. Returns 0 for missing responses
   or a singular set. The coefficients are lengths, never calibrated forces. */
static inline int nskin_contacts_apply(const nskin_model *m,const nskin_contact *contacts,
                                       unsigned count,float *out,nskin_contact_stats *stats) {
    if (!m || !out || (count && !contacts) || count>8) return 0;
    memset(out,0,12*m->count);
    nskin_contact_stats s={0,0,0};
    if (stats) *stats=s;
    if (count && !m->handles) return 0;
    uint32_t id[8]={0};
    float d[8]={0};
    for (unsigned i=0;i<count;i++) {
        const nskin_contact *c=contacts+i;
        int selected=nskin_contact_handle(m,c);
        if (selected<0) { s.rejected++; continue; }
        unsigned j=0;
        while (j<s.active && id[j]!=(unsigned)selected) j++;
        if (j==s.active) { s.active++; id[j]=(uint32_t)selected; }
        else s.merged++;
        d[j]=fmaxf(d[j],c->depth);
    }
    if (stats) *stats=s;
    unsigned n=s.active;
    return nskin_solve_weights(m,id,n,d) && nskin_sum_fields(m,id,n,d,out);
}

/* Optional v4 result in input order. A rejected contact has handle -1.
   Deepest contacts at the same handle share its reaction. Heights in metres,
   forces in newtons, rotated into the current posed model axes. */
typedef struct nskin_reaction {
    int handle;
    float amplitude_m, newtons, posed_newtons[3];
} nskin_reaction;

/* Query the model's actual force and release coefficients. A host can inspect
   the spring stiffness (1 / meters_per_newton) before enabling delayed coupling. */
typedef struct nskin_response {
    float meters_per_newton, frequency_hz, damping_ratio;
} nskin_response;

static inline int nskin_handle_response(const nskin_model *m,uint32_t handle,nskin_response *out) {
    if (!m || !m->modes || handle>=m->handles || !out) return 0;
    const unsigned char *row=m->modes+12*handle;
    out->meters_per_newton=nskin_f32(row);
    out->frequency_hz=nskin_f32(row+4);
    out->damping_ratio=nskin_f32(row+8);
    return 1;
}

/* Active-set complementarity. For a passive constraint, deformation caused
   by the other handles must already satisfy its minimum requested depth. */
static inline int nskin_compressive_solve(const nskin_model *m,const uint32_t *id,
                                          const float *depth,unsigned n,float *amplitude) {
    if (!n) return 1;
    for (unsigned mask=(1u<<n)-1; mask; --mask) {
        uint32_t subset[8], index[8];
        float w[8], result[8]={0};
        unsigned count=0;
        for (unsigned j=0;j<n;j++) if (mask & (1u<<j)) {
            index[count]=j;
            subset[count]=id[j];
            w[count++]=depth[j];
        }
        if (!nskin_solve_weights(m,subset,count,w)) continue;
        int ok=1;
        for (unsigned j=0;j<count;j++) {
            if (!(w[j]>=0 && isfinite(w[j]))) ok=0;
            result[index[j]]=w[j];
        }
        for (unsigned i=0;i<n && ok;i++) {
            float residual=-depth[i];
            for (unsigned j=0;j<n;j++) residual+=nskin_f32(m->matrix+4*(id[i]*m->handles+id[j]))*result[j];
            if (!isfinite(residual) || residual < -1e-7f || (result[i]>0 && residual>1e-7f)) ok=0;
        }
        if (ok) { memcpy(amplitude,result,n*sizeof(float)); return 1; }
    }
    return 0;
}

/* Pass one nskin_reaction per input and optionally a 3*model.count float
   displacement buffer. Read outputs only on success. A v1-v3 model fails
   explicitly, even if its v3 visual dent data is available. */
static inline int nskin_contacts_apply_forces(const nskin_model *m,const nskin_contact *contacts,
                                              unsigned count,float angle,float *out,
                                              nskin_contact_stats *stats,nskin_reaction *forces) {
    if (!m || !m->modes || (count && (!contacts || !forces)) ||
        count>8 || !(angle>=0 && angle<=2.356195f)) return 0;
    nskin_contact_stats s={0,0,0};
    uint32_t id[8]={0},slot[8]={0},ties[8]={0};
    float depth[8]={0},amplitude[8]={0};
    for (unsigned i=0;i<count;i++) {
        const nskin_contact *c=contacts+i;
        float length2=0;
        for (unsigned k=0;k<3;k++) length2+=c->normal[k]*c->normal[k];
        int h=fabsf(length2-1)<0.001f ? nskin_contact_handle(m,c) : -1;
        memset(forces+i,0,sizeof(*forces));
        forces[i].handle=h;
        if (h<0) { ++s.rejected; continue; }
        unsigned j=0;
        while (j<s.active && id[j]!=(unsigned)h) ++j;
        if (j==s.active) { ++s.active; id[j]=(uint32_t)h; }
        else ++s.merged;
        slot[i]=j;
        if (c->depth>depth[j]) { depth[j]=c->depth; ties[j]=1; }
        else if (c->depth==depth[j]) ++ties[j];
    }
    if (!nskin_compressive_solve(m,id,depth,s.active,amplitude)) return 0;
    for (unsigned i=0;i<count;i++) {
        unsigned j=slot[i];
        if (forces[i].handle<0 || contacts[i].depth!=depth[j]) continue;
        uint32_t h=id[j], vertex=nskin_u32(m->handle+16*h);
        float w=nskin_f32(m->rest+16*vertex+12);
        float y=sinf(angle/2)*w, x=1-w+cosf(angle/2)*w;
        float q=x*x+y*y, c=(x*x-y*y)/q, srot=2*x*y/q;
        const float *v=contacts[i].normal,*axis=m->axis;
        float dot=axis[0]*v[0]+axis[1]*v[1]+axis[2]*v[2];
        float inv=1/sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
        forces[i].amplitude_m=amplitude[j]/(float)ties[j];
        nskin_response response;
        if (!nskin_handle_response(m,h,&response)) return 0;
        forces[i].newtons=forces[i].amplitude_m/response.meters_per_newton;
        for (int k=0;k<3;k++) {
            int a=(k+1)%3, b=(k+2)%3;
            float n=c*v[k]+srot*(axis[a]*v[b]-axis[b]*v[a])+(1-c)*dot*axis[k];
            forces[i].posed_newtons[k]=forces[i].newtons*(inv*n);
            if (!isfinite(forces[i].posed_newtons[k])) return 0;
        }
    }
    if (stats) *stats=s;
    if (!out) return 1;
    memset(out,0,12*m->count);
    return nskin_sum_fields(m,id,s.active,amplitude,out);
}

/* Offline --vertex calibration bound to this exact rig and material. The
   normal and compliance describe one isolated rest-space vertex. This is a
   force substitute, never an additional term in a coupled contact solve. */
typedef struct nskin_point_anchor {
    uint32_t vertex, handle;
    float normal[3], meters_per_newton;
    float force_8mm, force_16mm; /* Both zero for a linear site. */
} nskin_point_anchor;

static inline int nskin_point_force(const nskin_model *m, const nskin_point_anchor *site,
                                    float depth, float angle, float posed_newtons[3]) {
    if (!m || !m->modes || !site || !posed_newtons || site->vertex>=m->count ||
        site->handle>=m->handles || !(site->meters_per_newton>0) ||
        !isfinite(site->meters_per_newton) || !(angle>=0 && angle<=2.356195f) ||
        !(depth>=0 && depth<=0.02f)) return 0;
    nskin_contact input;
    float rotated[3];
    memcpy(input.position,m->rest+16*site->vertex,sizeof(input.position));
    memcpy(input.normal,site->normal,sizeof(input.normal));
    input.depth=0.003f; /* Eligibility does not depend on positive depth. */
    float norm2=0;
    for (int k=0;k<3;k++) norm2+=site->normal[k]*site->normal[k];
    if (!(fabsf(norm2-1)<0.001f) || nskin_contact_handle(m,&input)!=(int)site->handle) return 0;
    /* Forward skin rotation at the actual site, rather than at its handle. */
    const float w=nskin_f32(m->rest+16*site->vertex+12);
    const float y=sinf(angle/2)*w, x=1-w+cosf(angle/2)*w;
    const float q=x*x+y*y, c=(x*x-y*y)/q, s=2*x*y/q;
    const float *v=site->normal, *axis=m->axis;
    const float dot=axis[0]*v[0]+axis[1]*v[1]+axis[2]*v[2];
    float magnitude=depth/site->meters_per_newton;
    if (site->force_8mm!=0 || site->force_16mm!=0) {
        const float first=0.003f/site->meters_per_newton;
        if (!(site->force_8mm>first && site->force_16mm>site->force_8mm) ||
            !isfinite(site->force_16mm)) return 0;
        if (depth>0.008f)
            magnitude=site->force_8mm+(site->force_16mm-site->force_8mm)*((depth-0.008f)/0.008f);
        else if (depth>0.003f)
            magnitude=first+(site->force_8mm-first)*((depth-0.003f)/0.005f);
    }
    const float load=magnitude/sqrtf(norm2);
    for (int k=0;k<3;k++) {
        const int a=(k+1)%3,b=(k+2)%3;
        rotated[k]=load*(c*v[k]+s*(axis[a]*v[b]-axis[b]*v[a])+(1-c)*dot*axis[k]);
        if (!isfinite(rotated[k])) return 0;
    }
    memcpy(posed_newtons,rotated,sizeof(rotated));
    return 1;
}

/* One normal direction, constant principal axes during this step. Inputs are
   kg, diagonal kg m^2, metres from centre of mass and a unit vector. */
static inline int nskin_normal_mass(double mass,const double inertia[3],const double r[3],
                                    const double normal[3],double *effective_mass) {
    if (!inertia || !r || !normal || !effective_mass || !(mass>0) || !isfinite(mass)) return 0;
    double inverse=1/mass, norm2=0;
    for (int k=0;k<3;k++) {
        const int a=(k+1)%3,b=(k+2)%3;
        if (!(inertia[k]>0) || !isfinite(inertia[k]) || !isfinite(r[k])) return 0;
        double arm=r[a]*normal[b]-r[b]*normal[a];
        inverse+=arm*arm/inertia[k];
        norm2+=normal[k]*normal[k];
    }
    double result=1/inverse;
    if (!(fabs(norm2-1)<1e-5) || !(result>0) || !isfinite(result)) return 0;
    *effective_mass=result;
    return 1;
}

typedef struct nskin_normal_result {
    double depth_m, inward_m_per_s, reaction_n;
} nskin_normal_result;

/* Previous force and its original positive depth give a secant stiffness.
   Predict the end-of-step compression with backward Euler. This introduces
   numerical damping. Only for an isolated persistent contact, fixed site,
   normal and material. On separation drop the sample and use free motion.
   The returned force is outward, with a positive compressive magnitude.
   The input load excludes this contact. Do not apply its force twice. */
static inline int nskin_step_normal(double previous_n,double previous_m,
                                    double depth_m,double inward_m_per_s,
                                    double external_n,double mass_kg,double damping_ns_per_m,
                                    double seconds,nskin_normal_result *out) {
    if (!out || !(previous_n>0) || !isfinite(previous_n) ||
        !(previous_m>0 && previous_m<=0.02) || !(depth_m>0 && depth_m<=0.02) ||
        !isfinite(inward_m_per_s) || !isfinite(external_n) ||
        !(mass_kg>0) || !isfinite(mass_kg) || !(damping_ns_per_m>=0) ||
        !isfinite(damping_ns_per_m) || !(seconds>0) || !isfinite(seconds)) return 0;
    const double k=previous_n/previous_m;
    const double a=mass_kg+seconds*damping_ns_per_m;
    const double momentum=mass_kg*inward_m_per_s+seconds*external_n;
    const double denominator=a+seconds*seconds*k;
    if (!(k>0) || !isfinite(denominator) || !isfinite(momentum)) return 0;
    double speed=(momentum-seconds*k*depth_m)/denominator;
    double depth=depth_m+seconds*speed;
    if (depth<=0) {
        depth=0;
        speed=momentum/a;
    }
    const double load=depth*k;
    if (!isfinite(speed) || !(depth>=0 && depth<=0.02) || !isfinite(load)) return 0;
    out->depth_m=depth;
    out->inward_m_per_s=speed;
    out->reaction_n=load;
    return 1;
}
#endif

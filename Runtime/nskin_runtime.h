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
        (nskin_u32(p+4)<1 || nskin_u32(p+4)>3) || nskin_u32(p+12)!=48) return 0;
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
    } else if (nskin_u32(p+4)==3) {
        if (length<end+20 || memcmp(p+end,"DENT",4)) return 0;
        uint32_t g=nskin_u32(p+end+4), h=nskin_u32(p+end+8), n=nskin_u32(p+end+12);
        float radius=nskin_f32(p+end+16);
        if ((g && g!=7876) || !h || h>256 || n<h || n>h*m.count ||
            !(radius>0 && radius<=0.1f) || length!=end+24+g+20*h+16*n+4*h*h) return 0;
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
    float d[8]={0}, a[8][8]={{0}};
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
#endif

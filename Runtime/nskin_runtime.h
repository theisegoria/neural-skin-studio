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
        (nskin_u32(p+4)!=1 && nskin_u32(p+4)!=2) || nskin_u32(p+12)!=48) return 0;
    nskin_model m;
    m.count=nskin_u32(p+8); m.triangles=nskin_u32(p+16);
    if (m.count<3 || m.count>50000 || m.triangles==0 || m.triangles>150000) return 0;
    size_t total=44 + 16*m.count + 12*m.triangles + 48*12*m.count + 24;
    size_t end=total+4*(6*128+129*128*2+129*48);
    m.gates=NULL; m.readout=NULL;
    if (nskin_u32(p+4)==2) {
        if (length!=end+4+4*48*(24+17) || memcmp(p+end,"GRU1",4)) return 0;
        m.gates=p+end+4; m.readout=m.gates+4*48*24;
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
static inline int nskin_apply(const nskin_model *m,float angle,const float *coeff,float *xyz) {
    if (!m || !coeff || !xyz || !isfinite(angle) || angle<0 || angle>2.356195f) return 0;
    float sine=sinf(angle*0.5f), cosine=cosf(angle*0.5f);
    const float *axis=m->axis;
    for (uint32_t i=0;i<m->count;i++) {
        float v[3];
        for (int k=0;k<3;k++) {
            v[k]=nskin_f32(m->rest+16*i+4*k)-m->pivot[k];
            for (unsigned r=0;r<48;r++) v[k]+=coeff[r]*nskin_f32(m->basis+12*(r*m->count+i)+4*k);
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
#endif

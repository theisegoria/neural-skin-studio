/* Neural Skin Studio. C99, little-endian IEEE 754. Apache-2.0.
   Keep both immutable files alive while using this view. No allocation.
   Load an isolated calibrated vertex instead of a nearest-handle force.
   Never add it to a simultaneous contact solve or reuse it at another site. */
#ifndef NSKIN_ANCHORS_H
#define NSKIN_ANCHORS_H
#include "nskin_runtime.h"

typedef struct nskin_anchor_table {
    nskin_model model;
    const unsigned char *records;
    uint32_t count;
} nskin_anchor_table;

static inline uint64_t nskin_anchor_hash(const unsigned char *p, size_t len, uint64_t seed) {
    for (size_t i=0;i<len;i++) seed=(seed^p[i])*UINT64_C(1099511628211);
    return seed;
}
static inline void nskin_anchor_read(const unsigned char *p, nskin_point_anchor *site) {
    site->vertex=nskin_u32(p); site->handle=nskin_u32(p+4);
    for (int k=0;k<3;k++) site->normal[k]=nskin_f32(p+8+4*k);
    site->meters_per_newton=nskin_f32(p+20);
    site->force_8mm=nskin_f32(p+24); site->force_16mm=nskin_f32(p+28);
}

/* The two FNV-1a checks detect accidental swaps and corruption. They do not
   authenticate the files. Validate the schema and each site independently. */
static inline int nskin_anchors_open(nskin_anchor_table *out, const void *model_bytes, size_t model_len,
                                      const void *anchor_bytes, size_t anchor_len) {
    const unsigned char *a=(const unsigned char *)anchor_bytes;
    nskin_anchor_table view;
    if (!out || !a || anchor_len<32 || memcmp(a,"NSKA",4) || nskin_u32(a+4)!=1 ||
        nskin_u32(a+8)!=model_len || !nskin_open(&view.model,model_bytes,model_len) || !view.model.modes) return 0;
    view.count=nskin_u32(a+12);
    if (!view.count || view.count>view.model.handles || anchor_len!=32+36*view.count) return 0;
    view.records=a+32;
    const uint64_t seed=UINT64_C(14695981039346656037);
    uint64_t model_hash, table_hash;
    memcpy(&model_hash,a+16,8); memcpy(&table_hash,a+24,8);
    if (nskin_anchor_hash((const unsigned char *)model_bytes,model_len,seed)!=model_hash ||
        nskin_anchor_hash(view.records,anchor_len-32,nskin_anchor_hash(a,24,seed))!=table_hash) return 0;
    unsigned char handles[256]={0};
    uint32_t last=0;
    for (uint32_t i=0;i<view.count;i++) {
        const unsigned char *p=view.records+36*i;
        nskin_point_anchor site;
        nskin_anchor_read(p,&site);
        const uint32_t limit=nskin_u32(p+32);
        float check[3];
        if ((limit!=16 && limit!=20) || (i && site.vertex<=last) || site.handle>=view.model.handles ||
            handles[site.handle] || !(site.force_8mm>0) ||
            !nskin_point_force(&view.model,&site,(float)limit/1000,0,check)) return 0;
        handles[site.handle]=1;
        last=site.vertex;
    }
    *out=view;
    return 1;
}

/* Query an exact vertex. Missing vertices never inherit a neighbouring fit.
   Either output pointer may be NULL. The limit is 16 or 20 millimetres. */
static inline int nskin_anchors_find(const nskin_anchor_table *table, uint32_t vertex,
                                     nskin_point_anchor *out, uint32_t *max_depth_mm) {
    if (!table || !table->records || table->count>256) return 0;
    uint32_t lo=0, hi=table->count;
    while (lo<hi) {
        const uint32_t mid=lo+(hi-lo)/2;
        const unsigned char *p=table->records+36*mid;
        const uint32_t key=nskin_u32(p);
        if (key<vertex) lo=mid+1;
        else if (key>vertex) hi=mid;
        else {
            if (out) nskin_anchor_read(p,out);
            if (max_depth_mm) *max_depth_mm=nskin_u32(p+32);
            return 1;
        }
    }
    return 0;
}

/* Depth in metres, pose angle in radians, output in posed model axes (N).
   On failure leave the output untouched so the host can choose a fallback. */
static inline int nskin_anchors_force(const nskin_anchor_table *table, uint32_t vertex,
                                      float depth_m, float angle_rad, float posed_newtons[3]) {
    nskin_point_anchor site;
    uint32_t limit;
    if (!nskin_anchors_find(table,vertex,&site,&limit) || !(depth_m<=(float)limit/1000)) return 0;
    return nskin_point_force(&table->model,&site,depth_m,angle_rad,posed_newtons);
}
#endif

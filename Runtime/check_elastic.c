/* Swift/C99 consistency and recovery checks for the optional elastic host.
   Build with a C99 compiler, e.g. clang -std=c99 -O3 check_elastic.c -lm. */
#include "nskin_elastic.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"check failed at line %d: %s\n",__LINE__,#x); exit(1); } } while (0)

static unsigned char *load(const char *name,size_t *size) {
    FILE *file=fopen(name,"rb");
    CHECK(file && !fseek(file,0,SEEK_END));
    long length=ftell(file);
    CHECK(length>0 && length<128*1024*1024);
    rewind(file);
    *size=(size_t)length;
    unsigned char *p=(unsigned char *)malloc(*size);
    CHECK(p && fread(p,1,*size,file)==*size);
    fclose(file);
    return p;
}

static void check_reader(unsigned char *model,size_t n,unsigned char *table,size_t m) {
    nskin_elastic scratch;
    CHECK(!nskin_elastic_open(&scratch,model,n,table,m-1));
    CHECK(!nskin_elastic_open(&scratch,model,n-1,table,m));
    CHECK(!nskin_elastic_open(&scratch,NULL,n,table,m));
    table[m-1]^=1;
    CHECK(!nskin_elastic_open(&scratch,model,n,table,m));
    table[m-1]^=1;
    model[44]^=1;
    CHECK(!nskin_elastic_open(&scratch,model,n,table,m));
    model[44]^=1;
    /* Exercise range checks even after recomputing the table checksum. */
    uint64_t original=nskin_elastic_u64(table+40);
    size_t start=48+64*nskin_u32(table+8)+4*nskin_u32(table+12);
    size_t bad[]={4,48,52,start,start+16,start+52,start+56*nskin_u32(table+16),m-4,m-4};
    size_t count=nskin_u32(table+4)>=2?sizeof(bad)/sizeof(bad[0]):6;
    for (size_t j=0;j<count;j++) {
        uint32_t old=nskin_u32(table+bad[j]);
        memset(table+bad[j],255,4);
        if (j==8) { float extreme=4097; memcpy(table+bad[j],&extreme,4); }
        uint64_t h=nskin_elastic_hash(UINT64_C(14695981039346656037),table,40);
        h=nskin_elastic_hash(h,table+48,m-48);
        memcpy(table+40,&h,8);
        CHECK(!nskin_elastic_open(&scratch,model,n,table,m));
        memcpy(table+40,&original,8);
        memcpy(table+bad[j],&old,4);
    }
}

static void check_vectors(const nskin_elastic *a,nskin_elastic_scratch work,float *out,
                          float *posed,const char *name) {
    FILE *f=fopen(name,"rb");
    unsigned char header[12];
    CHECK(f && fread(header,1,12,f)==12);
    const unsigned n=a->model.count;
    int capsule=!memcmp(header,"CDP2",4);
    CHECK((capsule || !memcmp(header,"SDP2",4)) && nskin_u32(header+4)==n && nskin_f32(header+8)==a->spacing);
    float peak=0;
    unsigned checked=0,fallbacks=0;
    nskin_contact_stats stats;
    double sum=0;
    for (int frame=0;frame<100;frame++) {
        nskin_elastic_probe probes[8];
        float angle; uint32_t count;
        CHECK(fread(&angle,4,1,f)==1 && fread(&count,4,1,f)==1 && count>=1 && count<=8);
        memset(probes,0,sizeof(probes));
        for (uint32_t i=0;i<count;i++) {
            CHECK(fread(probes[i].center,4,3,f)==3 && fread(&probes[i].radius,4,1,f)==1);
            if (capsule) { CHECK(fread(probes[i].end,4,3,f)==3); probes[i].capsule=1; }
        }
        CHECK(fread(posed,12,n,f)==n);
        if (!frame) {
            nskin_elastic_scratch small=work;
            small.pair_capacity=nskin_elastic_pair_capacity(a,count)-1;
            CHECK(!nskin_elastic_apply(a,angle,posed,probes,count,small,out,&stats));
            small=work; small.element_capacity=a->elements-1;
            CHECK(!nskin_elastic_apply(a,angle,posed,probes,count,small,out,&stats));
            small=work; small.node_capacity=a->nodes-1;
            CHECK(!nskin_elastic_apply(a,angle,posed,probes,count,small,out,&stats));
            CHECK(!nskin_elastic_apply(a,angle,posed,probes,9,work,out,&stats));
            CHECK(!nskin_elastic_apply(a,angle,posed,probes,count,work,posed,&stats));
            CHECK(!nskin_elastic_apply(a,NAN,posed,probes,count,work,out,&stats));
            nskin_elastic_probe bad=probes[0]; bad.radius=NAN;
            CHECK(!nskin_elastic_apply(a,angle,posed,&bad,1,work,out,&stats));
            bad=probes[0]; bad.capsule=1; memcpy(bad.end,bad.center,12);
            CHECK(!nskin_elastic_apply(a,angle,posed,&bad,1,work,out,&stats));
        }
        clock_t begin=clock();
        nskin_elastic_report report;
        CHECK(nskin_elastic_apply_report(a,angle,posed,probes,count,work,out,&stats,&report));
        sum+=(double)(clock()-begin);
        checked+=report.fold_checked;
        fallbacks+=report.rest_fallback;
        CHECK(report.rest_fallback<=report.fold_checked && report.fold_checked<=a->check_folds);
        CHECK(report.fold_checked<=report.fold_risk && isfinite(report.maximum_disagreement_m));
        if (report.rest_fallback) CHECK(report.maximum_disagreement_m>0.003f);
        if (a->poses) for (unsigned v=0;v<n;v++) CHECK(nskin_patch_length(out+3*v)<=0.020001f);
        for (unsigned k=0;k<3*n;k++) {
            float expected;
            CHECK(fread(&expected,4,1,f)==1 && isfinite(expected) && isfinite(out[k]));
            peak=fmaxf(peak,fabsf(expected-out[k]));
        }
    }
    CHECK(fgetc(f)==EOF);
    fclose(f);
    printf("100 %s poses: peak Swift/C shift difference %.9g m, mean CPU %.2f us\n",
        capsule?"capsule":"sphere",peak,sum*10000/CLOCKS_PER_SEC);
    if (a->check_folds) printf("Fold comparisons %u, rest fallbacks %u\n",checked,fallbacks);
    CHECK(peak<=0.00001f);
}

static void check_eight(const nskin_elastic *a,nskin_elastic_scratch work,float *out,float *posed) {
    nskin_contact_stats stats;
    nskin_elastic_probe probes[8];
    float coefficients[NSKIN_RANK];
    CHECK(nskin_weights(&a->model,0,coefficients) && nskin_apply(&a->model,0,coefficients,posed));
    unsigned count=a->model.handles<8?a->model.handles:8;
    memset(probes,0,sizeof(probes));
    for (unsigned i=0;i<count;i++) {
        const unsigned char *handle=a->model.handle+16*i;
        unsigned v=nskin_u32(handle);
        probes[i].radius=0.035f;
        for (int j=0;j<3;j++) probes[i].center[j]=posed[3*v+j]+0.025f*nskin_f32(handle+4+4*j);
    }
    CHECK(nskin_elastic_apply(a,0,posed,probes,count,work,out,&stats));
    CHECK(stats.active>0);
    nskin_sphere spheres[8];
    for (unsigned j=0;j<count;j++) {
        memcpy(spheres[j].center,probes[j].center,12);
        spheres[j].radius=probes[j].radius;
    }
    nskin_binding *rows=(nskin_binding *)malloc(a->model.count*sizeof(*rows));
    unsigned capacity=nskin_patch_prepare(&a->model,a->spacing,rows);
    nskin_node *nodes=(nskin_node *)calloc(capacity,sizeof(*nodes));
    nskin_pair *pairs=(nskin_pair *)calloc(work.pair_capacity,sizeof(*pairs));
    CHECK(rows && capacity && nodes && pairs);
    clock_t start=clock();
    float checksum=0;
    for (int k=0;k<100;k++) {
        CHECK(nskin_spheres_apply(&a->model,0,posed,spheres,count,a->spacing,rows,nodes,capacity,pairs,out,&stats));
        checksum+=out[3*nskin_u32(a->model.handle+16*(k%count))+k%3];
    }
    printf("%u spheres, fast footprint %.2f us/solve, checksum %.9g\n",
           count,(clock()-start)*10000.0/CLOCKS_PER_SEC,checksum);
    free(rows); free(nodes); free(pairs);
    start=clock();
    checksum=0;
    for (int k=0;k<100;k++) {
        CHECK(nskin_elastic_apply(a,0,posed,probes,count,work,out,&stats));
        checksum+=out[3*nskin_u32(a->model.handle+16*(k%count))+k%3];
    }
    printf("%u spheres, %u active handles, %.2f us/solve, checksum %.9g\n",
           count,stats.active,(clock()-start)*10000.0/CLOCKS_PER_SEC,checksum);
    probes[1]=probes[0];
    CHECK(nskin_elastic_apply(a,0,posed,probes,2,work,out,&stats) && stats.merged==1);
    probes[1].capsule=1; memcpy(probes[1].end,probes[1].center,12); probes[1].end[0]+=0.01f;
    CHECK(nskin_elastic_apply(a,0,posed,probes,2,work,out,&stats));
    for (unsigned k=0;k<3*a->model.count;k++) CHECK(isfinite(out[k]));
    /* A zero-count call does not need a workspace or a pose. It must
       clear a previous frame's shifts and make skinning bit-identical. */
    nskin_elastic_scratch empty={NULL,NULL,NULL,0,0,0};
    CHECK(nskin_elastic_apply(a,0,NULL,NULL,0,empty,out,&stats));
    CHECK(!stats.active && !stats.merged && !stats.rejected);
    for (unsigned k=0;k<3*a->model.count;k++) CHECK(out[k]==0);
    float *untouched=(float *)malloc(12*a->model.count);
    CHECK(untouched && nskin_apply_dented(&a->model,0,coefficients,out,untouched));
    CHECK(!memcmp(untouched,posed,12*a->model.count));
    if (a->poses) {
        /* A nearby but separated sphere must not wake the contact solve. */
        unsigned highest=0;
        for (unsigned v=1;v<a->model.count;v++) if (posed[3*v+1]>posed[3*highest+1]) highest=v;
        nskin_elastic_probe nearby={{0,0,0},0.025f,{0,0,0},0};
        memcpy(nearby.center,posed+3*highest,12);
        nearby.center[1]+=0.03f;
        CHECK(nskin_elastic_apply(a,0,posed,&nearby,1,work,out,&stats));
        CHECK(!stats.active && !stats.merged && !stats.rejected);
        for (unsigned k=0;k<3*a->model.count;k++) CHECK(out[k]==0);
    }
    free(untouched);
    puts("Zero contacts: zero shifts, empty scratch and bit-identical skinning");
}

int main(int argc,char **argv) {
    if (argc<3) { fprintf(stderr,"Pass model, elastic table and optional SDP2/CDP2 vectors.\n"); return 2; }
    size_t n,m;
    unsigned char *model=load(argv[1],&n),*table=load(argv[2],&m);
    nskin_elastic a;
    CHECK(nskin_elastic_open(&a,model,n,table,m));
    check_reader(model,n,table,m);
    nskin_elastic_scratch w;
    w.node_capacity=a.nodes; w.element_capacity=a.elements; w.pair_capacity=nskin_elastic_pair_capacity(&a,8);
    CHECK(!nskin_elastic_pair_capacity(&a,0) && !nskin_elastic_pair_capacity(&a,9));
    CHECK(w.pair_capacity==a.model.count*(8+a.check_folds));
    w.nodes=(nskin_elastic_node *)calloc(a.nodes,sizeof(*w.nodes));
    w.pairs=(nskin_elastic_pair *)calloc(w.pair_capacity,sizeof(*w.pairs));
    w.elements=(uint32_t *)calloc(a.elements,sizeof(*w.elements));
    float *out=(float *)malloc(a.model.count*12),*posed=(float *)malloc(a.model.count*12);
    CHECK(w.nodes && w.elements && w.pairs && out && posed);
    printf("%u nodes, %u elements, %zu table bytes, %zu scratch bytes\n",a.nodes,a.elements,m,
           w.node_capacity*sizeof(*w.nodes)+w.pair_capacity*sizeof(*w.pairs)+w.element_capacity*sizeof(*w.elements));
    check_eight(&a,w,out,posed);
    for (int k=3;k<argc;k++) check_vectors(&a,w,out,posed,argv[k]);
    CHECK(nskin_elastic_apply(&a,0,NULL,NULL,0,w,out,NULL));
    for (unsigned i=0;i<a.model.count*3;i++) CHECK(out[i]==0);
    free(out); free(posed); free(w.nodes); free(w.pairs); free(w.elements); free(table); free(model);
    return 0;
}

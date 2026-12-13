// Compare pre-skin displacement against the Swift check-dents vectors.
#include "nskin_patches.h"
#include <stdio.h>
#include <stdlib.h>

static int check_patches(FILE *f,const nskin_model *m,float *xyz) {
    char tag[4];
    float spacing,peak=0;
    uint32_t vertices;
    if (fread(tag,4,1,f)!=1 || (memcmp(tag,"SDP1",4) && memcmp(tag,"CDP1",4)) || fread(&vertices,4,1,f)!=1 ||
        vertices!=m->count || fread(&spacing,4,1,f)!=1) return 16;
    int capsule=!memcmp(tag,"CDP1",4);
    nskin_binding *rows=malloc(vertices*sizeof(*rows));
    unsigned count=nskin_patch_prepare(m,spacing,rows);
    if (!count) return 17;
    nskin_node *nodes=malloc(count*sizeof(*nodes));
    nskin_pair *pairs=malloc(8*vertices*sizeof(*pairs));
    float *posed=malloc(12*vertices);
    if (!nodes || !pairs || !posed) return 18;
    nskin_contact_stats stats;
    if (!nskin_spheres_apply(m,0,NULL,NULL,0,spacing,rows,nodes,count,pairs,xyz,&stats)) return 19;
    for (unsigned i=0;i<3*vertices;i++) if (xyz[i]!=0) return 20;
    for (int frame=0;frame<100;frame++) {
        nskin_sphere spheres[8];
        nskin_capsule capsules[8];
        uint32_t n;
        float angle;
        if (fread(&angle,4,1,f)!=1 || fread(&n,4,1,f)!=1 || n<1 || n>8) return 21;
        for (unsigned j=0;j<n;j++) {
            if (fread(spheres[j].center,4,3,f)!=3 || fread(&spheres[j].radius,4,1,f)!=1) return 22;
            memcpy(capsules[j].center,spheres[j].center,12);
            capsules[j].radius=spheres[j].radius;
            if (capsule && fread(capsules[j].end,4,3,f)!=3) return 22;
        }
        if (fread(posed,12,vertices,f)!=vertices) return 23;
        if (capsule ? !nskin_capsules_apply(m,angle,posed,capsules,n,spacing,rows,nodes,count,pairs,xyz,&stats)
                    : !nskin_spheres_apply(m,angle,posed,spheres,n,spacing,rows,nodes,count,pairs,xyz,&stats)) return 23;
        for (unsigned i=0;i<3*vertices;i++) {
            float expected;
            if (fread(&expected,4,1,f)!=1 || !isfinite(expected) || !isfinite(xyz[i])) return 24;
            peak=fmaxf(peak,fabsf(expected-xyz[i]));
        }
    }
    if (fgetc(f)!=EOF) return 25;
    if (capsule) {
        /* A capsule with coincident ends and a missing list are refused. */
        nskin_capsule flat={{0,0,0},0.03f,{0,0,0}};
        if (nskin_capsules_apply(m,0,posed,&flat,1,spacing,rows,nodes,count,pairs,xyz,&stats) ||
            nskin_capsules_apply(m,0,posed,NULL,1,spacing,rows,nodes,count,pairs,xyz,&stats)) return 26;
    }
    printf("100 %s poses, %u vertices, peak Swift/C displacement delta %.9g m\n",
           capsule?"capsule":"sphere",vertices,peak);
    free(posed); free(pairs); free(nodes); free(rows);
    return peak>1e-5f;
}

int main(int argc,char **argv) {
    if (argc<3 || argc>5) return 2;
    FILE *f=fopen(argv[1],"rb");
    if (!f || fseek(f,0,SEEK_END)) return 3;
    long size=ftell(f); rewind(f);
    if (size<=0) return 4;
    unsigned char *data=(unsigned char *)malloc((size_t)size);
    if (!data || fread(data,1,(size_t)size,f)!=(size_t)size) return 5;
    fclose(f);
    nskin_model m;
    if (!nskin_open(&m,data,(size_t)size) || !m.handles || nskin_open(&m,data,(size_t)size-1)) return 6;
    nskin_contact input[8];
    unsigned count=m.handles<8?m.handles:8;
    for (unsigned i=0;i<count;i++) {
        const unsigned char *h=m.handle+16*i;
        memcpy(input[i].position,m.rest+16*nskin_u32(h),12);
        memcpy(input[i].normal,h+4,12);
        input[i].depth=(i+1)*0.001f;
    }
    float *xyz=(float *)malloc(12*m.count);
    nskin_contact_stats stats;
    if (!xyz || !nskin_contacts_apply(&m,NULL,0,xyz,&stats)) return 7;
    for (unsigned i=0;i<3*m.count;i++) if (xyz[i]!=0) return 8;
    float coeff[48]={0};
    nskin_contact converted;
    if (!nskin_apply(&m,0,coeff,xyz) || !nskin_contact_unpose(&m,0,xyz,input,&converted)) return 14;
    for (unsigned k=0;k<3;k++) {
        if (converted.position[k]!=input[0].position[k] || converted.normal[k]!=input[0].normal[k]) return 15;
    }
    nskin_contact repeated[2]={input[0],input[0]};
    if (!nskin_contacts_apply(&m,repeated,2,xyz,&stats) || stats.merged!=1) return 9;
    if (!nskin_contacts_apply(&m,input,count,xyz,&stats) || stats.active!=count) return 10;
    f=fopen(argv[2],"rb");
    if (!f) return 11;
    float peak=0;
    for (unsigned i=0;i<3*m.count;i++) {
        float expected;
        if (fread(&expected,4,1,f)!=1 || !isfinite(expected)) return 12;
        peak=fmaxf(peak,fabsf(expected-xyz[i]));
    }
    if (fgetc(f)!=EOF) return 13;
    fclose(f);
    printf("%u handles, %u contacts, peak displacement delta %.9g m\n",m.handles,count,peak);
    /* Each further file holds sphere (SDP1) or capsule (CDP1) poses. */
    for (int file=3;file<argc;file++) {
        f=fopen(argv[file],"rb");
        if (!f) return 11;
        int status=check_patches(f,&m,xyz);
        fclose(f);
        if (status) return status;
    }
    free(xyz); free(data);
    return peak>1.e-5f;
}

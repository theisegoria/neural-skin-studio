// Compare pre-skin displacement against the Swift check-dents vectors.
#include "nskin_runtime.h"
#include <stdio.h>
#include <stdlib.h>
int main(int argc,char **argv) {
    if (argc!=3) return 2;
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
    free(xyz); free(data);
    return peak>1.e-5f;
}

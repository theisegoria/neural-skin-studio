/* Verify exported point loads and failure semantics. C99 or C++17. */
#include "nskin_anchors.h"
#include <stdio.h>
#include <stdlib.h>

#define REQUIRE(test) do { if (!(test)) { \
    fprintf(stderr,"check_anchors:%d failed %s\n",__LINE__,#test); exit(1); } } while (0)

static unsigned char *load_file(const char *path, size_t *len) {
    FILE *f=fopen(path,"rb");
    REQUIRE(f && !fseek(f,0,SEEK_END));
    long n=ftell(f);
    REQUIRE(n>0 && !fseek(f,0,SEEK_SET));
    *len=(size_t)n;
    unsigned char *p=(unsigned char *)malloc(*len);
    REQUIRE(p && fread(p,1,*len,f)==*len && !fclose(f));
    return p;
}
static void digest(unsigned char *table, size_t len) {
    uint64_t seed=nskin_anchor_hash(table,24,UINT64_C(14695981039346656037));
    uint64_t hash=nskin_anchor_hash(table+32,len-32,seed);
    memcpy(table+24,&hash,8);
}
static void set_u32(unsigned char *p, uint32_t value) { memcpy(p,&value,4); }

int main(int argc,char **argv) {
    REQUIRE(argc==4);
    size_t ml, al;
    unsigned char *m=load_file(argv[1],&ml), *a=load_file(argv[2],&al);
    nskin_anchor_table table, other;
    REQUIRE(nskin_anchors_open(&table,m,ml,a,al));
    REQUIRE(!nskin_anchors_open(NULL,m,ml,a,al) && !nskin_anchors_open(&other,NULL,ml,a,al));
    REQUIRE(!nskin_anchors_open(&other,m,ml-1,a,al) && !nskin_anchors_open(&other,m,ml,a,al-1));
    REQUIRE(!nskin_anchors_open(&other,m,ml,NULL,al) && !nskin_anchors_open(&other,m,ml,a,31));
    unsigned char *bad=(unsigned char *)malloc(al);
    REQUIRE(bad);
    memcpy(bad,a,al); bad[al-1]^=1;
    REQUIRE(!nskin_anchors_open(&other,m,ml,bad,al));
    /* Change valid v4 drag without changing file length or sample count. */
    const size_t drag=(size_t)(table.model.modes-m)-8;
    float saved=nskin_f32(m+drag), replacement=saved==200 ? 150.0f : 200.0f;
    memcpy(m+drag,&replacement,4);
    nskin_model changed;
    REQUIRE(nskin_open(&changed,m,ml) && !nskin_anchors_open(&other,m,ml,a,al));
    memcpy(m+drag,&saved,4);
    /* Recompute valid checksums after each semantic corruption. */
    const uint32_t attacks[][2]={{4,2},{12,0},{12,257},{32,UINT32_MAX},{36,UINT32_MAX},
                                 {40,0x7fc00000},{52,0},{52,0x7fc00000},{56,0},{60,0},{64,18}};
    for (size_t i=0;i<sizeof(attacks)/sizeof(attacks[0]);i++) {
        memcpy(bad,a,al); set_u32(bad+attacks[i][0],attacks[i][1]); digest(bad,al);
        REQUIRE(!nskin_anchors_open(&other,m,ml,bad,al));
    }
    if (table.count>1) {
        memcpy(bad,a,al); memcpy(bad+68,bad+32,36); digest(bad,al);
        REQUIRE(!nskin_anchors_open(&other,m,ml,bad,al));
        memcpy(bad,a,al); memcpy(bad+32,a+68,36); memcpy(bad+68,a+32,36); digest(bad,al);
        REQUIRE(!nskin_anchors_open(&other,m,ml,bad,al));
    }
    const uint32_t first=nskin_u32(a+32);
    uint32_t missing=0;
    while (nskin_anchors_find(&table,missing,NULL,NULL)) ++missing;
    float out[3]={-1,-2,-3};
    REQUIRE(!nskin_anchors_force(&table,missing,0.01f,0,out));
    REQUIRE(!nskin_anchors_force(&table,first,0.01f,NAN,out));
    REQUIRE(!nskin_anchors_force(&table,first,0.01f,2.4f,out));
    REQUIRE(!nskin_anchors_force(&table,first,-0.001f,0,out));
    REQUIRE(!nskin_anchors_force(&table,first,NAN,0,out));
    REQUIRE(!nskin_anchors_force(&table,first,0,0,NULL));
    memcpy(bad,a,al); set_u32(bad+64,16); digest(bad,al);
    REQUIRE(nskin_anchors_open(&other,m,ml,bad,al));
    REQUIRE(!nskin_anchors_force(&other,first,nextafterf(0.016f,1),0,out));
    REQUIRE(out[0]==-1 && out[1]==-2 && out[2]==-3);
    REQUIRE(nskin_anchors_force(&other,first,0.016f,0,out));
    unsigned expected=0;
    for (uint32_t i=0;i<table.count;i++) {
        const unsigned char *record=table.records+36*i;
        uint32_t cap;
        nskin_point_anchor site;
        REQUIRE(nskin_anchors_find(&table,nskin_u32(record),&site,&cap));
        REQUIRE(site.vertex==nskin_u32(record) && cap==nskin_u32(record+32));
        REQUIRE(!nskin_anchors_force(&table,site.vertex,nextafterf((float)cap/1000,1),0,out));
        expected+=cap==20 ? 40 : 32;
    }
    FILE *csv=fopen(argv[3],"r");
    char line[512];
    REQUIRE(csv && fgets(line,sizeof(line),csv) && !strcmp(line,"vertex,depthM,angleRad,fx,fy,fz\n"));
    unsigned samples=0;
    float worst=0;
    while (fgets(line,sizeof(line),csv)) {
        unsigned vertex;
        float depth,angle,ref[3];
        REQUIRE(sscanf(line,"%u,%f,%f,%f,%f,%f",&vertex,&depth,&angle,&ref[0],&ref[1],&ref[2])==6);
        REQUIRE(nskin_anchors_force(&table,vertex,depth,angle,out));
        for (int k=0;k<3;k++) {
            float difference=fabsf(ref[k]-out[k]);
            REQUIRE(difference<=0.0002f+0.00001f*fabsf(ref[k]));
            if (difference>worst) worst=difference;
        }
        ++samples;
    }
    REQUIRE(!ferror(csv) && !fclose(csv) && samples==expected && samples>0);
    printf("Verified %u vectors across %u sites. Max component difference %.9g N.\n",samples,table.count,worst);
    free(bad); free(a); free(m);
    return 0;
}

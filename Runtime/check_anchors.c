/* Verify exported point loads and failure semantics. C99 or C++17. */
#include "nskin_pose.h"
#include "point_contact_example.h"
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

static nskin_anchor_match rejected(const nskin_anchor_pose *frame, const nskin_contact *contact,
                                    float tolerance, nskin_anchor_status expected) {
    float out[3]={-1,-2,-3};
    nskin_anchor_match match;
    REQUIRE(!nskin_anchors_resolve(frame,contact,tolerance,&match,out));
    REQUIRE(match.status==expected && out[0]==-1 && out[1]==-2 && out[2]==-3);
    return match;
}

/* Independent orientation control for the closed example meshes. Recompute
   area-weighted normals from posed triangles instead of rotating rest normals. */
static void mesh_normals(const nskin_model *m,const float *xyz,float *normals) {
    memset(normals,0,3*m->count*sizeof(float));
    double volume=0;
    for (uint32_t t=0;t<m->triangles;t++) {
        const unsigned char *tri=m->indices+12*t;
        const uint32_t a=3*nskin_u32(tri),b=3*nskin_u32(tri+4),c=3*nskin_u32(tri+8);
        for (unsigned k=0;k<3;k++) {
            const unsigned j=(k+1)%3,l=(k+2)%3;
            float n=(xyz[b+j]-xyz[a+j])*(xyz[c+l]-xyz[a+l])-(xyz[b+l]-xyz[a+l])*(xyz[c+j]-xyz[a+j]);
            normals[a+k]+=n; normals[b+k]+=n; normals[c+k]+=n;
            volume+=n*xyz[a+k];
        }
    }
    for (uint32_t i=0;i<m->count;i++) {
        float *v=normals+3*i;
        float length=sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
        if (length>0) for (unsigned k=0;k<3;k++) v[k]*=(volume<0 ? -1.0f : 1.0f)/length;
    }
}

static void check_poses(const nskin_anchor_table *table,const char *path,point_contact_player *sample) {
    FILE *csv=fopen(path,"r");
    char line[512];
    REQUIRE(csv && fgets(line,sizeof(line),csv) &&
            !strcmp(line,"tick,angleRad,vertex,x,y,z,nx,ny,nz,depthM,fx,fy,fz,other,otherX,otherY,otherZ\n"));
    const size_t count=3*table->model.count;
    float *xyz=(float *)malloc(count*sizeof(float));
    float *host=(float *)malloc(count*sizeof(float));
    float *normals=(float *)malloc(count*sizeof(float));
    REQUIRE(xyz && host && normals);
    nskin_state state;
    memset(&state,0,sizeof(state));
    nskin_anchor_pose frame, invalid;
    REQUIRE(!nskin_anchors_pose(&invalid,table,0,&state,xyz,count-1) && !invalid.xyz);
    if (table->model.gates) REQUIRE(!nskin_anchors_pose(&invalid,table,0,NULL,xyz,count));
    unsigned n=0, controls=0, ambiguous=0, oblique=0, degenerate=0;
    float worst_load=0;
    double worst_position=0, closest=INFINITY;
    while (fgets(line,sizeof(line),csv)) {
        unsigned tick, site;
        int other;
        float angle, ref[3], neighbour[3];
        nskin_contact c;
        REQUIRE(sscanf(line,"%u,%f,%u,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f",
                &tick,&angle,&site,&c.position[0],&c.position[1],&c.position[2],
                &c.normal[0],&c.normal[1],&c.normal[2],&c.depth,&ref[0],&ref[1],&ref[2],
                &other,&neighbour[0],&neighbour[1],&neighbour[2])==17);
        REQUIRE(tick==n/table->count && site<table->model.count);
        if (!(n%table->count)) {
            nskin_state prior=state;
            REQUIRE(!nskin_anchors_pose(&invalid,table,NAN,&state,xyz,count));
            REQUIRE(!memcmp(&state,&prior,sizeof(state)) && !invalid.xyz);
            REQUIRE(nskin_anchors_pose(&frame,table,angle,&state,xyz,count));
            REQUIRE(point_contact_begin(sample,angle,host,count) && !memcmp(xyz,host,count*sizeof(float)));
            mesh_normals(&table->model,host,normals);
        }
        nskin_anchor_match match;
        float force[3];
        REQUIRE(frame.angle_rad==angle);
        REQUIRE(nskin_anchors_resolve(&frame,&c,0.00001f,&match,force));
        REQUIRE(match.status==NSKIN_ANCHOR_MATCH && match.vertex==site && match.normal_cosine>0.99999f);
        REQUIRE(match.handle<table->model.handles && match.second_vertex!=site);
        if (match.distance_m>worst_position) worst_position=match.distance_m;
        if (match.second_distance_m<closest) closest=match.second_distance_m;
        for (unsigned k=0;k<3;k++) {
            float delta=fabsf(force[k]-ref[k]);
            REQUIRE(delta<=0.0002f+0.00001f*fabsf(ref[k]));
            if (delta>worst_load) worst_load=delta;
        }
        memcpy(c.position,xyz+3*site,sizeof(c.position));
        REQUIRE(nskin_anchors_resolve(&frame,&c,0,&match,force) && match.distance_m==0);
        float load[3];
        REQUIRE(point_contact_sample(sample,c.position,c.normal,c.depth,&match,load));
        REQUIRE(!memcmp(force,load,sizeof(load)) && match.vertex==site);
        if (match.second_distance_m<=0.001f) {
            rejected(&frame,&c,0.001f,NSKIN_ANCHOR_AMBIGUOUS);
            ++ambiguous;
        }
        nskin_contact test=c;
        memcpy(test.normal,normals+3*site,sizeof(test.normal));
        nskin_anchor_match surface;
        if (!nskin_anchors_resolve(&frame,&test,0,&surface,load)) {
            if (surface.status==NSKIN_ANCHOR_BAD_NORMAL) ++degenerate;
            else {
                REQUIRE(surface.status==NSKIN_ANCHOR_OBLIQUE && surface.normal_cosine<0.98f);
                ++oblique;
            }
        } else REQUIRE(surface.status==NSKIN_ANCHOR_MATCH && surface.normal_cosine>=0.98f);
        test=c;
        test.depth=nextafterf((float)match.max_depth_mm/1000,1);
        rejected(&frame,&test,0,NSKIN_ANCHOR_DEPTH_LIMIT);
        test=c;
        for (unsigned k=0;k<3;k++) test.position[k]+=test.normal[k];
        rejected(&frame,&test,0.001f,NSKIN_ANCHOR_TOO_FAR);
        test=c;
        for (unsigned k=0;k<3;k++) test.normal[k]=-test.normal[k];
        REQUIRE(rejected(&frame,&test,0,NSKIN_ANCHOR_OBLIQUE).normal_cosine < -0.99999f);
        if (other>=0) {
            REQUIRE((unsigned)other<table->model.count);
            test=c;
            memcpy(test.position,neighbour,sizeof(neighbour));
            REQUIRE(rejected(&frame,&test,0.00001f,NSKIN_ANCHOR_UNTRAINED).vertex==(unsigned)other);
            ++controls;
        }
        if (!n) {
            rejected(NULL,&c,0,NSKIN_ANCHOR_INVALID);
            rejected(&frame,NULL,0,NSKIN_ANCHOR_INVALID);
            rejected(&frame,&c,0.002f,NSKIN_ANCHOR_INVALID);
            rejected(&frame,&c,-0.001f,NSKIN_ANCHOR_INVALID);
            rejected(&frame,&c,NAN,NSKIN_ANCHOR_INVALID);
            REQUIRE(!nskin_anchors_resolve(&frame,&c,0,NULL,force));
            REQUIRE(!nskin_anchors_resolve(&frame,&c,0,&match,NULL));
            test=c; test.normal[0]=NAN;
            rejected(&frame,&test,0,NSKIN_ANCHOR_BAD_NORMAL);
            test=c; test.position[0]=NAN;
            rejected(&frame,&test,0,NSKIN_ANCHOR_INVALID);
            test=c; test.depth=NAN;
            rejected(&frame,&test,0,NSKIN_ANCHOR_INVALID);
            test=c; test.depth=-0.01f;
            rejected(&frame,&test,0,NSKIN_ANCHOR_DEPTH_LIMIT);
            /* Corrupt a private test copy. A duplicate exact vertex must
               reject even with zero tolerance and a familiar normal. */
            float *copy=(float *)malloc(count*sizeof(float));
            REQUIRE(copy);
            memcpy(copy,xyz,count*sizeof(float));
            float *duplicate=copy+3*(site==0 ? 1 : 0);
            memcpy(duplicate,c.position,sizeof(c.position));
            invalid=frame; invalid.xyz=copy;
            rejected(&invalid,&c,0,NSKIN_ANCHOR_AMBIGUOUS);
            duplicate[0]=NAN;
            rejected(&invalid,&c,0,NSKIN_ANCHOR_INVALID);
            free(copy);
        }
        ++n;
    }
    REQUIRE(n==28*table->count && !ferror(csv) && !fclose(csv));
    printf("Resolved %u poses, rejected %u untrained and %u ambiguous at 1 mm. "
           "Max delta %.9g m, %.9g N. Closest competitor %.6g mm.\n",
           n,controls,ambiguous,worst_position,worst_load,1000*closest);
    printf("Posed mesh normals: %u accepted, %u oblique, %u degenerate.\n",n-oblique-degenerate,oblique,degenerate);
    free(normals); free(host); free(xyz);
}

int main(int argc,char **argv) {
    REQUIRE(argc==4 || argc==5);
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
    if (argc==5) {
        point_contact_player example;
        REQUIRE(point_contact_open(&example,m,ml,a,al));
        check_poses(&table,argv[4],&example);
    }
    free(bad); free(a); free(m);
    return 0;
}

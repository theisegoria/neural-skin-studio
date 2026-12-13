/* Offline C99 demonstration of delayed normal coupling on one loaded point.
   No display, device, process-wide state or allocator inside the step loop. */
#include "nskin_runtime.h"
#include <stdio.h>
#include <stdlib.h>

static int query(const nskin_model *m,unsigned id,double depth,double *load) {
    const unsigned char *h=m->handle+16*id;
    nskin_contact c;
    nskin_reaction r;
    memcpy(c.position,m->rest+16*nskin_u32(h),12);
    memcpy(c.normal,h+4,12);
    c.depth=(float)depth;
    if (!nskin_contacts_apply_forces(m,&c,1,0,NULL,NULL,&r) || r.handle!=(int)id) return 0;
    *load=r.newtons;
    return 1;
}

static int hold(const nskin_model *m,unsigned id,const char *label,unsigned rate,double mass,
                int corrected,int damped,int expected_stable) {
    nskin_response site;
    if (!nskin_handle_response(m,id,&site)) return 0;
    const double k=1.0/site.meters_per_newton, target=.010, h=1.0/rate;
    const double preload=k*target, drag=damped ? 2*sqrt(k*mass) : 0;
    double x=.012, v=0, pending, sampled=x;
    if (!query(m,id,x,&pending)) return 0;
    const double initial=.5*k*(x-target)*(x-target);
    double energy=initial, peak=initial, lo=x, hi=x, largest_growth=0;
    unsigned limit=rate*600, steps=0;
    while (steps<limit) {
        /* Capture n now but use only n-1 during this step. */
        double next, sample=x;
        if (!query(m,id,x,&next)) return 0;
        if (corrected) {
            nskin_normal_result result;
            if (!nskin_step_normal(pending,sampled,x,v,preload,mass,drag,h,&result)) return 0;
            x=result.depth_m;
            v=result.inward_m_per_s;
            if (result.reaction_n<0) return 0;
        } else {
            v=(v+h*(preload-pending)/mass)/(1+h*drag/mass);
            x+=h*v;
        }
        pending=next;
        sampled=sample;
        ++steps;
        double updated=.5*mass*v*v+.5*k*(x-target)*(x-target);
        if (!isfinite(updated)) return 0;
        largest_growth=fmax(largest_growth,updated-energy);
        energy=updated;
        peak=fmax(peak,energy);
        lo=fmin(lo,x);
        hi=fmax(hi,x);
        if (energy>initial*(1+1e-6) || x<.000001 || x>.02) break;
    }
    int stable=steps==limit && peak<=initial*(1+1e-6) && energy<=initial && lo>=.000001 && hi<=.02;
    printf("%s handle=%u rate=%u mass=%.9g steps=%u firstJ=%.12g peakJ=%.12g lastJ=%.12g "
           "largestStepIncreaseJ=%.4g rangeMM=%.9g..%.9g stable=%d\n",
           label,id,rate,mass,steps,initial,peak,energy,largest_growth,lo*1000,hi*1000,stable);
    return stable==expected_stable && (stable || peak>initial*(1+1e-6));
}

static int cases(const nskin_model *m) {
    /* M=2 kg, cuboid sides 20, 10, 8 cm. The principal Y axis is the
       normal, with an 8 cm transverse lever arm. Hold orientation fixed. */
    double normal[3]={0,1,0}, lever[3]={.08,-.05,0};
    double inertia[3]={2*(.01+.0064)/12,2*(.04+.0064)/12,2*(.04+.01)/12}, effective;
    if (!nskin_normal_mass(2,inertia,lever,normal,&effective) ||
        fabs(effective-1/(.5+.0064/inertia[2]))>1e-10 || !(effective<2)) return 0;
    unsigned id=0;
    double minimum=INFINITY;
    for (uint32_t i=0;i<m->handles;i++) {
        nskin_response s;
        if (!nskin_handle_response(m,i,&s)) return 0;
        if (s.meters_per_newton<minimum) { id=i; minimum=s.meters_per_newton; }
    }
    if (!hold(m,id,"damped",240,2,0,1,1) ||
        !hold(m,id,"lagged",240,2,0,0,0) ||
        !hold(m,id,"light-lagged",60,.05,0,0,0) ||
        !hold(m,id,"implicit",240,2,1,0,1) ||
        !hold(m,id,"light-implicit",60,.05,1,0,1) ||
        !hold(m,id,"off-centre-implicit",240,effective,1,0,1)) return 0;
    nskin_normal_result out={1,2,3};
    if (nskin_step_normal(100,0,.01,0,100,2,0,.01,&out) ||
        nskin_step_normal(NAN,.01,.01,0,100,2,0,.01,&out) ||
        nskin_step_normal(100,.01,.01,0,100,0,0,.01,&out) ||
        nskin_step_normal(100,.01,.01,0,100,2,-1,.01,&out) ||
        nskin_step_normal(100,.01,.01,0,100,2,0,0,&out) ||
        nskin_step_normal(100,.01,.01,50,100,2,0,.01,&out) ||
        out.depth_m!=1 || out.inward_m_per_s!=2 || out.reaction_n!=3) return 0;
    if (!nskin_step_normal(100,.01,.01,-5,0,2,0,.01,&out) ||
        out.depth_m!=0 || out.reaction_n!=0 || out.inward_m_per_s!=-5) return 0;
    inertia[1]=0;
    return !nskin_normal_mass(2,inertia,lever,normal,&effective);
}

/* Consume the diagnostic CSV only with its exact matching model. */
static int anchors(const nskin_model *m,FILE *f) {
    char row[512];
    if (!fgets(row,sizeof(row),f) || strcmp(row,"vertex,handle,nx,ny,nz,metersPerNewton,"
        "force8MM,force16MM,depthM,angleRad,nearestN,selectedN,fx,fy,fz\n")!=0) return 0;
    unsigned count=0;
    double peak=0;
    while (fgets(row,sizeof(row),f)) {
        nskin_point_anchor site;
        float depth,angle,old,selected,expected[3],actual[3];
        char extra;
        if (sscanf(row,"%u,%u,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f %c",
                &site.vertex,&site.handle,site.normal,site.normal+1,site.normal+2,
                &site.meters_per_newton,&site.force_8mm,&site.force_16mm,&depth,&angle,
                &old,&selected,expected,expected+1,expected+2,&extra)!=15 ||
            !isfinite(old) || !isfinite(selected) || !(selected>0) ||
            !nskin_point_force(m,&site,depth,angle,actual)) return 0;
        nskin_contact c;
        nskin_reaction r;
        memcpy(c.position,m->rest+16*site.vertex,12);
        memcpy(c.normal,site.normal,12);
        c.depth=depth;
        if (!nskin_contacts_apply_forces(m,&c,1,angle,NULL,NULL,&r) ||
            r.handle!=(int)site.handle) return 0;
        double sum=0;
        for (int j=0;j<3;j++) {
            if (!isfinite(expected[j])) return 0;
            peak=fmax(peak,fabs((double)actual[j]-expected[j]));
            sum+=(double)actual[j]*actual[j];
        }
        peak=fmax(peak,fabs((double)old-r.newtons));
        peak=fmax(peak,fabs(sqrt(sum)-selected));
        if (!nskin_point_force(m,&site,0,angle,actual) || actual[0]!=0 || actual[1]!=0 || actual[2]!=0 ||
            nskin_point_force(m,&site,.021f,angle,actual)) return 0;
        site.force_8mm=1;
        site.force_16mm=1;
        if (nskin_point_force(m,&site,depth,angle,actual)) return 0;
        site.force_8mm=site.force_16mm=0;
        site.vertex=m->count;
        if (nskin_point_force(m,&site,depth,angle,actual)) return 0;
        ++count;
    }
    printf("sites=%u maxSwiftToCNewtons=%.9g\n",count,peak);
    return count>0 && !ferror(f) && peak<=.001;
}

int main(int argc,char **argv) {
    if (argc<2) {
        fprintf(stderr,"usage: check-host Dents.nskinmodel [sites.csv ...]\n");
        return 2;
    }
    FILE *f=fopen(argv[1],"rb");
    if (!f) return 3;
    if (fseek(f,0,SEEK_END)!=0) { fclose(f); return 4; }
    long size=ftell(f);
    rewind(f);
    if (size<=0) { fclose(f); return 5; }
    unsigned char *data=(unsigned char *)malloc((size_t)size);
    nskin_model model;
    int ok=data && fread(data,1,(size_t)size,f)==(size_t)size && nskin_open(&model,data,(size_t)size)
        && model.modes && model.handles;
    fclose(f);
    if (ok) ok=cases(&model);
    for (int i=2;ok && i<argc;i++) {
        FILE *csv=fopen(argv[i],"r");
        ok=csv && anchors(&model,csv);
        if (csv) fclose(csv);
    }
    free(data);
    if (!ok) fprintf(stderr,"Host check failed. Use the documented arm v4 fixture and its matching vectors.\n");
    return ok ? 0 : 6;
}

/* Offline C99 checks for nskin_host.h on the documented v4 arm fixture: several
   bodies on neighbouring handles, a hinged body with two feet, and a point that
   slides around the limb while its normal turns. No display, device or allocation
   inside a step loop. Prints one line per check and exits nonzero on a failure. */
#include "nskin_host.h"
#include <stdio.h>
#include <stdlib.h>

#define PI 3.14159265358979323846

static void handle_site(const nskin_model *m,unsigned id,double point[3],double normal[3]) {
    const unsigned char *h=m->handle+16*id;
    const unsigned char *p=m->rest+16*nskin_u32(h);
    for (int k=0;k<3;k++) { point[k]=nskin_f32(p+4*k); normal[k]=nskin_f32(h+4+4*k); }
}

static nskin_contact contact_at(const double point[3],const double normal[3],double depth) {
    nskin_contact c;
    for (int k=0;k<3;k++) { c.position[k]=(float)point[k]; c.normal[k]=(float)normal[k]; }
    c.depth=(float)depth;
    return c;
}

static unsigned stiffest(const nskin_model *m) {
    unsigned id=0;
    double least=INFINITY;
    for (uint32_t i=0;i<m->handles;i++) {
        const double c=nskin_f32(m->modes+12*i);
        if (c<least) { least=c; id=i; }
    }
    return id;
}

static unsigned neighbour(const nskin_model *m,unsigned id) {
    double a[3],n[3],b[3],best=INFINITY;
    unsigned other=id;
    handle_site(m,id,a,n);
    for (uint32_t j=0;j<m->handles;j++) {
        if (j==id) continue;
        handle_site(m,j,b,n);
        const double d=(a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2]);
        if (d<best) { best=d; other=j; }
    }
    return other;
}

/* The symmetric handle compliance must be positive definite for the energy to exist. */
static int matrix(const nskin_model *m) {
    const unsigned n=m->handles;
    double *l=(double *)calloc((size_t)n*n,sizeof(double));
    if (!l) return 0;
    double skew=0, cross=0;
    int ok=1;
    for (unsigned i=0;i<n && ok;i++) for (unsigned j=0;j<=i;j++) {
        double value=nskin_handle_compliance(m,i,j);
        if (i!=j) {
            const double ci=nskin_f32(m->modes+12*i), cj=nskin_f32(m->modes+12*j);
            const double one=nskin_f32(m->matrix+4*(i*n+j))*cj, two=nskin_f32(m->matrix+4*(j*n+i))*ci;
            skew=fmax(skew,fabs(one-two)/sqrt(ci*cj));
            cross=fmax(cross,fabs(value)/sqrt(ci*cj));
        }
        for (unsigned k=0;k<j;k++) value-=l[i*n+k]*l[j*n+k];
        if (i==j) {
            if (!(value>0)) { ok=0; break; }
            l[i*n+i]=sqrt(value);
        } else l[i*n+j]=value/l[j*n+j];
    }
    free(l);
    printf("matrix handles=%u positiveDefinite=%d largestCrossRatio=%.6g largestAsymmetryRatio=%.6g\n",
           n,ok,cross,skew);
    return ok;
}

/* With no inertia the step is the static solve. Compare with the existing API. */
static int statics(const nskin_model *m) {
    const double zero[4]={0,0,0,0};
    double worst_single=0, worst_pair=0, worst_vector=0;
    unsigned pairs=0;
    for (uint32_t i=0;i<m->handles;i++) {
        double p[3],n[3],q[3],o[3];
        handle_site(m,i,p,n);
        for (int pass=0;pass<2;pass++) {
            const float angle=pass ? 1.2f : 0;
            nskin_contact c=contact_at(p,n,0.010);
            nskin_reaction r;
            nskin_host_step s;
            double energy;
            if (!nskin_contacts_apply_forces(m,&c,1,angle,NULL,NULL,&r) || r.handle!=(int)i ||
                !nskin_step_contacts(m,&c,zero,zero,1,angle,1.0/60,&s) || s.handle!=(int)i ||
                !nskin_contact_energy(m,&c,1,&energy)) return 0;
            worst_single=fmax(worst_single,fabs(s.newtons/r.newtons-1));
            if (fabs(energy-0.5*s.newtons*c.depth)>1e-12 || fabs(s.depth_m-c.depth)>1e-15) return 0;
            for (int k=0;k<3;k++)
                worst_vector=fmax(worst_vector,fabs(s.posed_newtons[k]-r.posed_newtons[k]));
        }
        const unsigned j=neighbour(m,i);
        if (j<i) continue;
        handle_site(m,j,q,o);
        nskin_contact both[2]={contact_at(p,n,0.010),contact_at(q,o,0.010)};
        nskin_reaction r[2];
        nskin_host_step s[2];
        if (!nskin_contacts_apply_forces(m,both,2,0,NULL,NULL,r) ||
            !nskin_step_contacts(m,both,zero,zero,2,0,1.0/60,s)) return 0;
        for (int k=0;k<2;k++) {
            if (r[k].newtons>0) worst_pair=fmax(worst_pair,fabs(s[k].newtons/r[k].newtons-1));
            else if (s[k].newtons>0.05*s[1-k].newtons) return 0;
        }
        ++pairs;
    }
    printf("statics handles=%u pairs=%u singleRelative=%.6g posedNewtons=%.6g pairRelative=%.6g\n",
           m->handles,pairs,worst_single,worst_vector,worst_pair);
    return worst_single<=1e-6 && worst_vector<=1e-4 && worst_pair<=0.03;
}

/* One contact on one mass is the existing single-contact helper with k = 1/compliance. */
static int reduction(const nskin_model *m,unsigned id) {
    double p[3],n[3],worst=0;
    handle_site(m,id,p,n);
    const double c=nskin_f32(m->modes+12*id);
    for (int i=0;i<200;i++) {
        const double depth=0.001+0.018*(i%20)/20.0, speed=-0.4+0.8*((i*7)%13)/13.0;
        const double mass=0.05+2*(i%5), load=80.0*((i*3)%7)/7.0, h=i%2 ? 1.0/60 : 1.0/240;
        nskin_contact input=contact_at(p,n,depth);
        const double x=input.depth, inverse=1/mass, free_speed=speed+h*load/mass;
        nskin_normal_result old;
        nskin_host_step now;
        const int a=nskin_step_normal(x/c,x,x,speed,load,mass,0,h,&old);
        const int b=nskin_step_contacts(m,&input,&free_speed,&inverse,1,0,h,&now);
        if (a!=b) {
            /* The older helper also refuses depths the new one reports as separation. */
            if (a || !b || now.depth_m>0) return 0;
            continue;
        }
        if (!a) continue;
        if (old.depth_m==0) { if (now.newtons!=0 || now.depth_m>1e-15) return 0; continue; }
        worst=fmax(worst,fabs(now.depth_m-old.depth_m)/0.02);
        worst=fmax(worst,fabs(now.newtons-old.reaction_n)/(fabs(old.reaction_n)+1));
        worst=fmax(worst,fabs(now.inward_m_per_s-old.inward_m_per_s));
    }
    printf("reduction handle=%u largestDifference=%.6g\n",id,worst);
    return worst<=1e-9;
}

/* Walk between two handles. The blended compliance has no step, its slope matches
   a finite difference, and the ends are the stored values. */
static int blend(const nskin_model *m,unsigned a,unsigned b) {
    double p[3],q[3],n[3],o[3];
    handle_site(m,a,p,n);
    handle_site(m,b,q,o);
    const int steps=4000;
    double previous=0, nearest_before=0, jump=0, nearest_jump=0, slope_error=0, low=INFINITY, high=0;
    for (int i=0;i<=steps;i++) {
        const double t=(double)i/steps;
        double x[3],v[3],length=0;
        for (int k=0;k<3;k++) { x[k]=p[k]+t*(q[k]-p[k]); v[k]=n[k]+t*(o[k]-n[k]); length+=v[k]*v[k]; }
        for (int k=0;k<3;k++) v[k]/=sqrt(length);
        nskin_contact c=contact_at(x,v,0.010);
        nskin_site s;
        if (!nskin_site_blend(m,&c,&s)) return 0;
        double sum=0;
        for (unsigned k=0;k<s.count;k++) sum+=s.weight[k];
        if (fabs(sum-1)>1e-12) return 0;
        const double nearest=nskin_f32(m->modes+12*(unsigned)s.nearest);
        low=fmin(low,s.meters_per_newton); high=fmax(high,s.meters_per_newton);
        if (i) {
            jump=fmax(jump,fabs(s.meters_per_newton-previous));
            nearest_jump=fmax(nearest_jump,fabs(nearest-nearest_before));
        }
        if (i>0 && i<steps && i%40==0) {
            /* Central difference along the walk at a fixed normal. */
            const double e=1e-5;
            double length2=0,direction[3],predicted=0;
            for (int k=0;k<3;k++) length2+=(q[k]-p[k])*(q[k]-p[k]);
            nskin_contact plus=c, minus=c;
            nskin_site up,down;
            for (int k=0;k<3;k++) {
                direction[k]=(q[k]-p[k])/sqrt(length2);
                plus.position[k]=(float)(x[k]+e*direction[k]);
                minus.position[k]=(float)(x[k]-e*direction[k]);
                predicted+=s.slope_m_per_n[k]*direction[k];
            }
            if (!nskin_site_blend(m,&plus,&up) || !nskin_site_blend(m,&minus,&down)) return 0;
            double span=0;
            for (int k=0;k<3;k++) span+=((double)plus.position[k]-minus.position[k])*direction[k];
            const double measured=(up.meters_per_newton-down.meters_per_newton)/span;
            slope_error=fmax(slope_error,fabs(measured-predicted));
        }
        previous=s.meters_per_newton;
        nearest_before=nearest;
        if ((i==0 && (s.nearest!=(int)a || s.meters_per_newton!=nskin_f32(m->modes+12*a))) ||
            (i==steps && (s.nearest!=(int)b || s.meters_per_newton!=nskin_f32(m->modes+12*b)))) return 0;
    }
    const double ca=nskin_f32(m->modes+12*a), cb=nskin_f32(m->modes+12*b);
    printf("blend handles=%u,%u endsMPerN=%.6g,%.6g rangeMPerN=%.6g..%.6g largestStepMPerN=%.6g "
           "nearestHandleStepMPerN=%.6g slopeError=%.6g\n",a,b,ca,cb,low,high,jump,nearest_jump,slope_error);
    const double scale=fmax(ca,cb);
    return jump<=0.01*scale && slope_error<=0.02*scale/0.03;
}

/* Two bodies press neighbouring handles. Each feels the other through the skin. */
static int two_bodies(const nskin_model *m,unsigned a,unsigned b,const char *label,unsigned rate,
                      double mass_a,double mass_b,int implicit,int expected_stable) {
    double p[3],q[3],n[3],o[3];
    handle_site(m,a,p,n);
    handle_site(m,b,q,o);
    const double h=1.0/rate, mass[2]={mass_a,mass_b}, target=0.010;
    const double inverse[4]={1/mass_a,0,0,1/mass_b}, none[4]={0,0,0,0};
    nskin_contact c[2]={contact_at(p,n,target),contact_at(q,o,target)};
    nskin_host_step s[2];
    double preload[2], rest_energy;
    if (!nskin_step_contacts(m,c,none,none,2,0,h,s) || !nskin_contact_energy(m,c,2,&rest_energy)) return 0;
    for (int k=0;k<2;k++) { preload[k]=s[k].newtons; if (!(preload[k]>0)) return 0; }
    double x[2]={0.012,0.008}, v[2]={0,0}, pending[2]={0,0};
    double initial=0, energy=0, peak=0, lo=INFINITY, hi=0, growth=0;
    const unsigned limit=rate*600;
    unsigned steps=0;
    int lost=0;
    for (;;) {
        double stored;
        c[0]=contact_at(p,n,x[0]);
        c[1]=contact_at(q,o,x[1]);
        if (!nskin_contact_energy(m,c,2,&stored)) return 0;
        /* Preload potential relative to the 10 mm equilibrium. */
        double updated=stored-rest_energy;
        for (int k=0;k<2;k++) updated+=0.5*mass[k]*v[k]*v[k]-preload[k]*(x[k]-target);
        if (!isfinite(updated)) return 0;
        if (!steps) initial=energy=peak=updated;
        growth=fmax(growth,updated-energy);
        energy=updated;
        peak=fmax(peak,energy);
        for (int k=0;k<2;k++) { lo=fmin(lo,x[k]); hi=fmax(hi,x[k]); }
        if (steps==limit || energy>initial*(1+1e-6)) break;
        if (implicit) {
            double speed[2];
            for (int k=0;k<2;k++) speed[k]=v[k]+h*preload[k]/mass[k];
            if (!nskin_step_contacts(m,c,speed,inverse,2,0,h,s)) { lost=1; break; }
            for (int k=0;k<2;k++) { v[k]=s[k].inward_m_per_s; x[k]=s[k].depth_m; }
        } else {
            /* The uncorrected host: sample now, apply one step late. */
            nskin_reaction r[2];
            if (!nskin_contacts_apply_forces(m,c,2,0,NULL,NULL,r)) { lost=1; break; }
            for (int k=0;k<2;k++) {
                v[k]+=h*(preload[k]-(steps ? pending[k] : r[k].newtons))/mass[k];
                x[k]+=h*v[k];
                pending[k]=r[k].newtons;
            }
        }
        ++steps;
        if (!(x[0]>1e-6 && x[1]>1e-6 && x[0]<=0.02 && x[1]<=0.02)) { lost=1; break; }
    }
    const int stable=!lost && steps==limit && peak<=initial*(1+1e-6) && energy<=initial;
    printf("%s handles=%u,%u rate=%u masses=%.9g,%.9g steps=%u firstJ=%.12g peakJ=%.12g lastJ=%.12g "
           "largestStepIncreaseJ=%.4g rangeMM=%.9g..%.9g stable=%d\n",label,a,b,rate,mass_a,mass_b,
           steps,initial,peak,energy,growth,lo*1000,hi*1000,stable);
    return stable==expected_stable;
}

static void rotate(const double axis[3],double angle,const double v[3],double out[3]) {
    const double c=cos(angle), s=sin(angle), dot=axis[0]*v[0]+axis[1]*v[1]+axis[2]*v[2];
    for (int k=0;k<3;k++) {
        const int a=(k+1)%3, b=(k+2)%3;
        out[k]=c*v[k]+s*(axis[a]*v[b]-axis[b]*v[a])+(1-c)*dot*axis[k];
    }
}

/* One body turning about a fixed hinge, with two feet on neighbouring handles. Its
   levers turn every step and one foot unloads as the other digs in. The feet rest on
   the tangent planes at the two handles. */
static int hinged(const nskin_model *m,unsigned a,unsigned b,const char *label,unsigned rate,
                  double inertia) {
    double point[2][3],normal[2][3],mean[3],axis[3],hinge[3],lever[2][3],length=0;
    handle_site(m,a,point[0],normal[0]);
    handle_site(m,b,point[1],normal[1]);
    for (int k=0;k<3;k++) { mean[k]=normal[0][k]+normal[1][k]; length+=mean[k]*mean[k]; }
    for (int k=0;k<3;k++) mean[k]/=sqrt(length);
    length=0;
    for (int k=0;k<3;k++) {
        const int i=(k+1)%3, j=(k+2)%3;
        axis[k]=(point[1][i]-point[0][i])*mean[j]-(point[1][j]-point[0][j])*mean[i];
        length+=axis[k]*axis[k];
    }
    if (!(length>1e-10)) return 0;
    const double target=0.010, h=1.0/rate;
    for (int k=0;k<3;k++) {
        axis[k]/=sqrt(length);
        hinge[k]=0.5*(point[0][k]+point[1][k])-target*mean[k]+0.04*mean[k];
    }
    for (int f=0;f<2;f++) for (int k=0;k<3;k++) lever[f][k]=point[f][k]-target*normal[f][k]-hinge[k];
    nskin_host_body body;
    memset(&body,0,sizeof(body));
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) body.inverse_inertia[3*i+j]=axis[i]*axis[j]/inertia;
    const double none[4]={0,0,0,0};
    double theta=0, omega=0, torque=0, initial=0, energy=0, peak=0, growth=0, lo=INFINITY, hi=0;
    double swing=0, slid=0, level=0;
    const unsigned limit=rate*600;
    unsigned steps=0, released=0;
    int lost=0, started=0;
    for (;;) {
        nskin_contact c[2];
        nskin_host_arm arm[2];
        nskin_host_step s[2];
        double depth[2], gear[2], stored;
        for (int f=0;f<2;f++) {
            double r[3], site[3], travel=0;
            rotate(axis,theta,lever[f],r);
            depth[f]=0;
            for (int k=0;k<3;k++) depth[f]+=(point[f][k]-hinge[k]-r[k])*normal[f][k];
            for (int k=0;k<3;k++) {
                site[k]=hinge[k]+r[k]+depth[f]*normal[f][k];
                travel+=(site[k]-point[f][k])*(site[k]-point[f][k]);
                arm[f].lever[k]=r[k];
                arm[f].normal[k]=normal[f][k];
            }
            arm[f].body=0;
            slid=fmax(slid,sqrt(travel));
            gear[f]=0;
            for (int k=0;k<3;k++) {
                const int i=(k+1)%3, j=(k+2)%3;
                gear[f]+=(r[i]*normal[f][j]-r[j]*normal[f][i])*axis[k];
            }
            c[f]=contact_at(site,normal[f],depth[f]);
            lo=fmin(lo,depth[f]); hi=fmax(hi,depth[f]);
        }
        if (!(depth[0]>1e-6 && depth[1]>1e-6 && depth[0]<=0.02 && depth[1]<=0.02)) { lost=1; break; }
        if (!started) {
            /* Balance the feet at 10 mm, then start with the first foot near 12 mm. */
            if (!nskin_step_contacts(m,c,none,none,2,0,h,s) || !nskin_contact_energy(m,c,2,&level)) return 0;
            torque=-(s[0].newtons*gear[0]+s[1].newtons*gear[1]);
            if (!(fabs(gear[0])>1e-4) || !(gear[0]*gear[1]<0)) return 0;
            theta=-0.002/gear[0];
            started=1;
            continue;
        }
        if (!nskin_contact_energy(m,c,2,&stored)) return 0;
        /* Relative to the balanced 10 mm hold. */
        const double updated=stored-level+0.5*inertia*omega*omega-torque*theta;
        if (!isfinite(updated)) return 0;
        if (!steps) initial=energy=peak=updated;
        growth=fmax(growth,updated-energy);
        energy=updated;
        peak=fmax(peak,energy);
        swing=fmax(swing,fabs(theta));
        if (steps==limit) break;
        double mass[4], speed[2];
        const double spun=omega+h*torque/inertia;
        if (!nskin_contact_mass(&body,1,arm,2,mass)) return 0;
        for (int f=0;f<2;f++) speed[f]=-spun*gear[f];
        if (!nskin_step_contacts(m,c,speed,mass,2,0,h,s)) { lost=1; break; }
        double push=0;
        for (int f=0;f<2;f++) {
            if (s[f].newtons==0) ++released;
            const double *force=s[f].posed_newtons;
            for (int k=0;k<3;k++) {
                const int i=(k+1)%3, j=(k+2)%3;
                push+=(arm[f].lever[i]*force[j]-arm[f].lever[j]*force[i])*axis[k];
            }
        }
        omega=spun+h*push/inertia;
        theta+=h*omega;
        ++steps;
    }
    const int stable=!lost && steps==limit && energy<=initial;
    printf("%s handles=%u,%u rate=%u inertiaKgM2=%.9g steps=%u firstJ=%.12g peakJ=%.12g lastJ=%.12g "
           "largestStepIncreaseJ=%.4g rangeMM=%.9g..%.9g swingDeg=%.6g "
           "siteTravelMM=%.6g releasedSteps=%u stable=%d\n",label,a,b,rate,inertia,steps,initial,peak,
           energy,growth,lo*1000,hi*1000,swing*180/PI,slid*1000,released,stable);
    return stable && peak<=initial*(1+1e-6);
}

/* A point circles the forearm on a host cylinder. Its site crosses many handles and
   its normal turns through 360 degrees each lap. The cylinder is the host's
   collision geometry. The model supplies the stiffness under it. Energies are
   relative to the 10 mm hold at the starting site.
   mode 0  nskin_step_contacts, as documented.
   mode 1  control: the single-contact helper with the nearest handle's stiffness.
   mode 2  control: mode 0 plus an explicit tangential force from the stiffness slope. */
typedef struct lap_result {
    double first, early, late, peak, last, lo, hi, laps, momentum, jump;
    unsigned steps, handles;
    int lost;
} lap_result;

static int lap(const nskin_model *m,double along,double radius,unsigned rate,double mass,
               double tangential,int mode,lap_result *out) {
    const double h=1.0/rate, target=0.010, zero=0;
    double y=0, z=radius-0.012, vy=tangential, vz=0, preload=0, level=0, turned=0, before_n=0;
    unsigned char *seen=(unsigned char *)calloc(m->handles,1);
    if (!seen) return 0;
    lap_result r={0,0,0,0,0,INFINITY,0,0,0,0,0,0,0};
    const unsigned limit=rate*600;
    const double spin=mass*(y*vz-z*vy);
    for (;;) {
        const double reach=sqrt(y*y+z*z), n[3]={0,y/reach,z/reach};
        const double site[3]={along,radius*n[1],radius*n[2]}, depth=radius-reach;
        nskin_contact c=contact_at(site,n,depth);
        nskin_host_step s;
        nskin_site blend;
        double stored;
        if (!(depth>1e-6 && depth<=0.02) || !nskin_contact_energy(m,&c,1,&stored) ||
            !nskin_site_blend(m,&c,&blend)) { r.lost=1; break; }
        if (!r.steps) {
            nskin_contact rest=contact_at(site,n,target);
            if (!nskin_step_contacts(m,&rest,&zero,&zero,1,0,h,&s) ||
                !nskin_contact_energy(m,&rest,1,&level)) { free(seen); return 0; }
            preload=s.newtons;
            level+=preload*(radius-target);
        }
        const double energy=stored+0.5*mass*(vy*vy+vz*vz)+preload*reach-level;
        if (!r.steps) r.first=r.peak=energy;
        r.peak=fmax(r.peak,energy);
        if (r.steps<=rate*60) r.early=fmax(r.early,energy);
        if (r.steps+rate*60>=limit) r.late=r.steps+rate*60==limit ? energy : fmax(r.late,energy);
        r.last=energy;
        r.lo=fmin(r.lo,depth); r.hi=fmax(r.hi,depth);
        r.momentum=fmax(r.momentum,fabs(mass*(y*vz-z*vy)/spin-1));
        if (r.steps==limit) break;
        const double fy=vy-h*preload*n[1]/mass, fz=vz-h*preload*n[2]/mass;
        const double speed=-(fy*n[1]+fz*n[2]), inverse=1/mass;
        double push[3]={0,0,0};
        if (mode==1) {
            nskin_reaction sample;
            nskin_normal_result old;
            if (!nskin_contacts_apply_forces(m,&c,1,0,NULL,NULL,&sample) || sample.handle<0 ||
                !nskin_step_normal(sample.newtons,c.depth,c.depth,-(vy*n[1]+vz*n[2]),preload,mass,0,h,&old)) {
                r.lost=1; break;
            }
            s.handle=sample.handle;
            s.newtons=old.reaction_n;
            for (int k=0;k<3;k++) push[k]=old.reaction_n*n[k];
        } else {
            if (!nskin_step_contacts(m,&c,&speed,&inverse,1,0,h,&s) || s.handle<0) { r.lost=1; break; }
            for (int k=0;k<3;k++) push[k]=s.posed_newtons[k];
            if (mode==2) {
                /* Surface gradient of the stored energy. The site travels
                   radius/reach times as far as the point. */
                double along_normal=0;
                for (int k=0;k<3;k++) along_normal+=blend.slope_m_per_n[k]*n[k];
                for (int k=1;k<3;k++)
                    push[k]+=radius/reach*0.5*s.newtons*s.newtons*(blend.slope_m_per_n[k]-along_normal*n[k]);
            }
        }
        if (r.steps) r.jump=fmax(r.jump,fabs(s.newtons-before_n));
        before_n=s.newtons;
        if (!seen[s.handle]) { seen[s.handle]=1; ++r.handles; }
        vy=fy+h*push[1]/mass;
        vz=fz+h*push[2]/mass;
        const double before=atan2(y,z);
        y+=h*vy; z+=h*vz;
        double step=atan2(y,z)-before;
        if (step>PI) step-=2*PI;
        if (step<-PI) step+=2*PI;
        turned+=step;
        ++r.steps;
    }
    free(seen);
    r.laps=fabs(turned)/(2*PI);
    *out=r;
    return 1;
}

/* Find a ring whose whole circumference the handles cover. */
static int ring(const nskin_model *m,double *along,double *radius) {
    for (int i=0;i<=40;i++) {
        const double x=-0.16+0.002*i;
        double sum=0;
        unsigned count=0;
        for (uint32_t v=0;v<m->count;v++) {
            const unsigned char *p=m->rest+16*v;
            if (fabs(nskin_f32(p)-x)>0.008) continue;
            sum+=sqrt((double)nskin_f32(p+4)*nskin_f32(p+4)+(double)nskin_f32(p+8)*nskin_f32(p+8));
            ++count;
        }
        if (count<8) continue;
        const double r=sum/count;
        int covered=1;
        for (int k=0;k<7200 && covered;k++) {
            const double angle=2*PI*k/7200, n[3]={0,sin(angle),cos(angle)};
            const double site[3]={x,r*n[1],r*n[2]};
            nskin_contact c=contact_at(site,n,0.010);
            nskin_site s;
            covered=nskin_site_blend(m,&c,&s);
        }
        if (covered) { *along=x; *radius=r; return 1; }
    }
    return 0;
}

static int sliding(const nskin_model *m) {
    static const char *const names[3]={"slide","slide-nearest-handle","slide-explicit-tangent"};
    double along,radius;
    if (!ring(m,&along,&radius)) return 0;
    printf("ring alongM=%.6g radiusM=%.6g\n",along,radius);
    int ok=1;
    unsigned diverged=0;
    const unsigned rates[2]={240,60};
    const double masses[2]={0.5,0.05};
    for (int i=0;i<2;i++) for (int j=0;j<2;j++) for (int mode=0;mode<3;mode++) {
        lap_result r;
        if (!lap(m,along,radius,rates[i],masses[j],0.2,mode,&r)) return 0;
        const int complete=!r.lost && r.steps==rates[i]*600;
        printf("%s rate=%u mass=%.9g steps=%u laps=%.6g handles=%u firstJ=%.9g firstMinutePeakJ=%.9g "
               "lastMinutePeakJ=%.9g peakJ=%.9g lastJ=%.9g rangeMM=%.9g..%.9g largestForceStepN=%.6g "
               "momentumDrift=%.3g complete=%d\n",names[mode],rates[i],masses[j],r.steps,r.laps,
               r.handles,r.first,r.early,r.late,r.peak,r.last,r.lo*1000,r.hi*1000,r.jump,r.momentum,complete);
        /* The stored energy rises and falls with the stiffness under the point, so
           the total is not monotone. Require that its peak does not climb. */
        if (mode==0 && !(complete && r.laps>=100 && r.handles>=6 && r.momentum<=1e-3 &&
                         r.late<=r.early*1.001 && r.lo>=0.001 && r.hi<=0.02)) ok=0;
        if (mode==2 && !complete) ++diverged;
    }
    printf("slide-explicit-tangent diverged=%u of 4\n",diverged);
    return ok && diverged>0;
}

static int refusals(const nskin_model *m,unsigned id) {
    double p[3],n[3];
    handle_site(m,id,p,n);
    nskin_contact c=contact_at(p,n,0.010);
    const double zero=0, one=1, far[3]={p[0]+10,p[1],p[2]}, tilted[3]={2*n[0],2*n[1],2*n[2]};
    const double negative=-1, fast=10, bad=NAN;
    nskin_host_step s, keep;
    nskin_site site;
    memset(&s,0x5a,sizeof(s));
    keep=s;
    nskin_contact away=contact_at(far,n,0.010), deep=contact_at(p,n,0.021), skew=contact_at(p,tilted,0.010);
    nskin_host_body body={1,{1,0,0,0,1,0,0,0,1}};
    nskin_host_arm arm={0,{0,0,0},{0,1,0}}, wrong=arm, loose=arm;
    double mass;
    wrong.body=1;
    loose.normal[1]=2;
    if (nskin_step_contacts(NULL,&c,&zero,&one,1,0,0.01,&s) ||
        nskin_step_contacts(m,&c,&zero,&one,0,0,0.01,&s) ||
        nskin_step_contacts(m,&c,&zero,&one,9,0,0.01,&s) ||
        nskin_step_contacts(m,&c,&zero,&one,1,0,0,&s) ||
        nskin_step_contacts(m,&c,&zero,&one,1,3,0.01,&s) ||
        nskin_step_contacts(m,&c,&bad,&one,1,0,0.01,&s) ||
        nskin_step_contacts(m,&c,&zero,&bad,1,0,0.01,&s) ||
        nskin_step_contacts(m,&c,&zero,&negative,1,0,1,&s) ||
        nskin_step_contacts(m,&c,&fast,&one,1,0,0.01,&s) ||
        memcmp(&s,&keep,sizeof(s)) || nskin_site_blend(m,&away,&site) ||
        nskin_site_blend(m,&deep,&site) || nskin_site_blend(m,&skew,&site) ||
        nskin_contact_mass(&body,1,&wrong,1,&mass) || nskin_contact_mass(&body,1,&loose,1,&mass) ||
        nskin_contact_mass(&body,1,&arm,9,&mass) || !nskin_contact_mass(&body,1,&arm,1,&mass) ||
        mass!=1) return 0;
    /* A rejected input moves freely and takes no load. A leaving one is released. */
    const nskin_contact mixed[2]={away,c};
    const double speeds[2]={0.5,-5}, masses[4]={1,0,0,1};
    nskin_host_step two[2];
    if (!nskin_step_contacts(m,mixed,speeds,masses,2,0,0.01,two) || two[0].handle!=-1 ||
        two[0].newtons!=0 || two[0].inward_m_per_s!=0.5 || two[1].handle!=(int)id ||
        two[1].newtons!=0 || two[1].inward_m_per_s!=-5 || !(two[1].depth_m<0)) return 0;
    printf("refusals passed\n");
    return 1;
}

/* Print the blended static load at each fixed site of the off-handle study, for
   comparison with its nonlinear reference. Same CSV as check_host.c reads. */
static int sites(const nskin_model *m,FILE *f) {
    char row[512];
    if (!fgets(row,sizeof(row),f) || strcmp(row,"vertex,handle,nx,ny,nz,metersPerNewton,"
        "force8MM,force16MM,depthM,angleRad,nearestN,selectedN,fx,fy,fz\n")!=0) return 0;
    unsigned count=0;
    while (fgets(row,sizeof(row),f)) {
        unsigned vertex,handle;
        float n[3],skip[3],depth,angle,nearest;
        if (sscanf(row,"%u,%u,%f,%f,%f,%f,%f,%f,%f,%f,%f",&vertex,&handle,n,n+1,n+2,skip,skip+1,skip+2,
                   &depth,&angle,&nearest)!=11 || vertex>=m->count) return 0;
        nskin_contact c;
        nskin_host_step s;
        const double zero=0;
        memcpy(c.position,m->rest+16*vertex,12);
        memcpy(c.normal,n,12);
        c.depth=depth;
        if (!nskin_step_contacts(m,&c,&zero,&zero,1,angle,1.0/60,&s) || s.handle!=(int)handle) return 0;
        printf("site vertex=%u depthM=%.9g blendedN=%.9g nearestN=%.9g\n",vertex,depth,s.newtons,nearest);
        ++count;
    }
    return count>0 && !ferror(f);
}

/* Deterministic values in [0,1) for the friction draws. */
static double draw(uint64_t *state) {
    *state=*state*6364136223846793005ULL+1442695040888963407ULL;
    return (double)(*state>>11)/9007199254740992.0;
}

static void cross(const double a[3],const double b[3],double out[3]) {
    for (int k=0;k<3;k++) { const int i=(k+1)%3, j=(k+2)%3; out[k]=a[i]*b[j]-a[j]*b[i]; }
}

/* Friction alone: exact one-contact answers, then random bodies, levers and loads.
   Every draw must stay inside the Coulomb limit, act along the tangent plane only,
   report the slip the impulses really leave, and take kinetic energy out or leave it. */
static int friction_cases(void) {
    nskin_host_body block={0.5,{0,0,0,0,0,0,0,0,0}};
    nskin_host_arm arm={0,{0,0,0},{0,1,0}};
    nskin_host_step pressed;
    nskin_host_friction f;
    memset(&pressed,0,sizeof(pressed));
    pressed.newtons=10;
    /* 2 kg, 10 N, coefficient 0.5, 1/100 s: the limit is 0.05 N s, or 0.025 m/s. */
    double fast[3]={1,0.3,0}, slow[3]={0.012,-7,0.016};
    if (!nskin_step_friction(&block,1,&arm,&pressed,fast,1,0.5,0.01,&f) || !f.sliding ||
        fabs(f.slip_m_per_s[0]-0.975)>1e-12 || fabs(f.slip_m_per_s[1])>1e-12 || fabs(f.slip_m_per_s[2])>1e-12 ||
        fabs(f.posed_newton_seconds[0]+0.05)>1e-12 || fabs(f.posed_newton_seconds[1])>1e-12) return 0;
    if (!nskin_step_friction(&block,1,&arm,&pressed,slow,1,0.5,0.01,&f) || f.sliding ||
        fabs(f.slip_m_per_s[0])>1e-14 || fabs(f.slip_m_per_s[2])>1e-14 ||
        fabs(f.posed_newton_seconds[0]+0.024)>1e-14 || fabs(f.posed_newton_seconds[2]+0.032)>1e-14) return 0;
    /* No load, no coefficient or a rejected contact give no impulse. */
    pressed.newtons=0;
    if (!nskin_step_friction(&block,1,&arm,&pressed,fast,1,0.5,0.01,&f) || f.sliding ||
        f.posed_newton_seconds[0]!=0 || f.slip_m_per_s[0]!=1) return 0;
    pressed.newtons=10;
    if (!nskin_step_friction(&block,1,&arm,&pressed,fast,1,0,0.01,&f) || f.posed_newton_seconds[0]!=0) return 0;
    pressed.handle=-1;
    if (!nskin_step_friction(&block,1,&arm,&pressed,fast,1,0.5,0.01,&f) || f.posed_newton_seconds[0]!=0) return 0;
    pressed.handle=0;
    /* A body the host moves takes the full limit against its slip. */
    nskin_host_body driven={0,{0,0,0,0,0,0,0,0,0}};
    if (!nskin_step_friction(&driven,1,&arm,&pressed,fast,1,0.5,0.01,&f) || !f.sliding ||
        fabs(f.posed_newton_seconds[0]+0.05)>1e-15 || f.slip_m_per_s[0]!=1) return 0;
    /* Refusals leave the output alone. */
    nskin_host_friction kept={{1,2,3},{4,5,6},7};
    nskin_host_arm bad=arm;
    bad.normal[1]=2;
    double wild[3]={NAN,0,0};
    pressed.newtons=-1;
    int refused=!nskin_step_friction(&block,1,&arm,&pressed,fast,1,0.5,0.01,&kept);
    pressed.newtons=10;
    refused=refused && !nskin_step_friction(&block,1,&bad,&pressed,fast,1,0.5,0.01,&kept) &&
        !nskin_step_friction(&block,0,&arm,&pressed,fast,1,0.5,0.01,&kept) &&
        !nskin_step_friction(&block,1,&arm,&pressed,wild,1,0.5,0.01,&kept) &&
        !nskin_step_friction(&block,1,&arm,&pressed,fast,1,-0.1,0.01,&kept) &&
        !nskin_step_friction(&block,1,&arm,&pressed,fast,1,0.5,0,&kept) &&
        !nskin_step_friction(&block,1,&arm,&pressed,fast,0,0.5,0.01,&kept) &&
        !nskin_step_friction(&block,1,&arm,&pressed,fast,9,0.5,0.01,&kept) &&
        !nskin_step_friction(NULL,1,&arm,&pressed,fast,1,0.5,0.01,&kept);
    if (!refused || kept.posed_newton_seconds[0]!=1 || kept.slip_m_per_s[2]!=6 || kept.sliding!=7) return 0;

    uint64_t seed=761;
    unsigned draws=0, sliding=0, holding=0;
    double worst_gain=-INFINITY, worst_limit=0, worst_normal=0, worst_slip=0, largest_held=0;
    for (unsigned trial=0;trial<20000;trial++) {
        const unsigned bodies=1+(unsigned)(draw(&seed)*3), count=1+(unsigned)(draw(&seed)*8);
        nskin_host_body body[3];
        nskin_host_arm arms[NSKIN_HOST_CONTACTS];
        nskin_host_step load[NSKIN_HOST_CONTACTS];
        nskin_host_friction out[NSKIN_HOST_CONTACTS];
        double mass[3], inertia[3][3], linear[3][3], angular[3][3], velocity[3*NSKIN_HOST_CONTACTS];
        memset(load,0,sizeof(load));
        for (unsigned b=0;b<bodies;b++) {
            /* Principal axes along the model axes. Every fourth body is moved by the host. */
            const int free_body=draw(&seed)>0.25;
            mass[b]=0.05+20*draw(&seed);
            memset(body+b,0,sizeof(body[b]));
            body[b].inverse_mass=free_body ? 1/mass[b] : 0;
            for (int k=0;k<3;k++) {
                inertia[b][k]=mass[b]*(0.0004+0.02*draw(&seed));
                body[b].inverse_inertia[4*k]=free_body ? 1/inertia[b][k] : 0;
                linear[b][k]=2*draw(&seed)-1;
                angular[b][k]=6*draw(&seed)-3;
            }
            if (!free_body) mass[b]=0;
        }
        const double coefficient=1.5*draw(&seed), h=1.0/(30+970*draw(&seed));
        for (unsigned i=0;i<count;i++) {
            double length=0;
            arms[i].body=(unsigned)(draw(&seed)*bodies);
            for (int k=0;k<3;k++) {
                arms[i].lever[k]=0.3*draw(&seed)-0.15;
                arms[i].normal[k]=2*draw(&seed)-1;
                length+=arms[i].normal[k]*arms[i].normal[k];
            }
            length=sqrt(length);
            if (!(length>0.05)) { arms[i].normal[0]=1; arms[i].normal[1]=arms[i].normal[2]=0; length=1; }
            for (int k=0;k<3;k++) arms[i].normal[k]/=length;
            load[i].newtons=draw(&seed)<0.15 ? 0 : 200*draw(&seed)*draw(&seed);
            double spin[3];
            cross(angular[arms[i].body],arms[i].lever,spin);
            for (int k=0;k<3;k++) velocity[3*i+k]=linear[arms[i].body][k]+spin[k];
        }
        if (!nskin_step_friction(body,bodies,arms,load,velocity,count,coefficient,h,out)) return 0;
        /* Apply the impulses to the free bodies and compare the kinetic energy. */
        double before=0, after=0, work=0, moved[3][3], turned[3][3];
        memcpy(moved,linear,sizeof(moved));
        memcpy(turned,angular,sizeof(turned));
        for (unsigned b=0;b<bodies;b++) for (int k=0;k<3;k++)
            before+=0.5*mass[b]*linear[b][k]*linear[b][k]+(mass[b]>0 ? 0.5*inertia[b][k]*angular[b][k]*angular[b][k] : 0);
        for (unsigned i=0;i<count;i++) {
            const double *p=out[i].posed_newton_seconds, *d=arms[i].normal;
            const unsigned b=arms[i].body;
            double torque[3];
            cross(arms[i].lever,p,torque);
            const double size=sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]), limit=coefficient*load[i].newtons*h;
            worst_limit=fmax(worst_limit,size-limit*(1+1e-12));
            worst_normal=fmax(worst_normal,fabs(p[0]*d[0]+p[1]*d[1]+p[2]*d[2])/(size+1e-300));
            for (int k=0;k<3;k++) {
                moved[b][k]+=body[b].inverse_mass*p[k];
                turned[b][k]+=body[b].inverse_inertia[4*k]*torque[k];
                if (mass[b]==0) work+=p[k]*velocity[3*i+k];
            }
            if (out[i].sliding) ++sliding; else if (size>0) ++holding;
        }
        for (unsigned b=0;b<bodies;b++) for (int k=0;k<3;k++)
            after+=0.5*mass[b]*moved[b][k]*moved[b][k]+(mass[b]>0 ? 0.5*inertia[b][k]*turned[b][k]*turned[b][k] : 0);
        worst_gain=fmax(worst_gain,fmax((after-before)/(before+1e-12),work));
        for (unsigned i=0;i<count;i++) {
            const unsigned b=arms[i].body;
            const double *d=arms[i].normal, *p=out[i].posed_newton_seconds;
            double spin[3], point[3], along=0, left=0;
            cross(turned[b],arms[i].lever,spin);
            for (int k=0;k<3;k++) { point[k]=moved[b][k]+spin[k]; along+=point[k]*d[k]; }
            for (int k=0;k<3;k++) {
                const double tangential=point[k]-along*d[k];
                worst_slip=fmax(worst_slip,fabs(tangential-out[i].slip_m_per_s[k]));
                left+=tangential*tangential;
            }
            /* A lone contact that holds on a free body has stopped. */
            if (count==1 && !out[i].sliding && mass[b]>0 && p[0]*p[0]+p[1]*p[1]+p[2]*p[2]>0)
                largest_held=fmax(largest_held,sqrt(left));
        }
        ++draws;
    }
    const int ok=worst_gain<=1e-12 && worst_limit<=0 && worst_normal<=1e-12 && worst_slip<=1e-9 &&
                 largest_held<=1e-9 && sliding>1000 && holding>1000;
    printf("friction-draws count=%u sliding=%u holding=%u largestEnergyGain=%.3g overLimitNs=%.3g "
           "normalPart=%.3g slipErrorMps=%.3g heldSlipMps=%.3g ok=%d\n",draws,sliding,holding,
           worst_gain,worst_limit,worst_normal,worst_slip,largest_held,ok);
    return ok;
}

/* One rigid body rests two feet on neighbouring handles and is thrown sideways while
   it bounces and spins. The normal step and the friction step alternate. Kinetic plus
   skin plus preload energy must never rise, in either half step, and the body must
   come to rest on its feet. Orientation is held fixed, as in the hinged check. */
static int friction_hold(const nskin_model *m,unsigned a,unsigned b,const char *label,unsigned rate,
                         double mass,double coefficient,double thrown,int slides) {
    double p[2][3], d[2][3];
    handle_site(m,a,p[0],d[0]);
    handle_site(m,b,p[1],d[1]);
    const double h=1.0/rate, target=0.010, none[4]={0,0,0,0};
    nskin_contact c[2]={contact_at(p[0],d[0],target),contact_at(p[1],d[1],target)};
    nskin_host_step s[2];
    double rest_energy, preload[2];
    if (!nskin_step_contacts(m,c,none,none,2,0,h,s) || !nskin_contact_energy(m,c,2,&rest_energy)) return 0;
    /* Centre of mass 6 cm above the midpoint of the feet, along their mean normal. */
    double centre[3], mean[3], length=0;
    for (int k=0;k<3;k++) { mean[k]=d[0][k]+d[1][k]; length+=mean[k]*mean[k]; }
    length=sqrt(length);
    if (!(length>1)) return 0;
    for (int k=0;k<3;k++) { mean[k]/=length; centre[k]=0.5*(p[0][k]+p[1][k])+0.06*mean[k]; }
    const double inertia[3]={mass*0.0016,mass*0.0025,mass*0.0012};
    nskin_host_body body;
    nskin_host_arm arms[2];
    memset(&body,0,sizeof(body));
    body.inverse_mass=1/mass;
    for (int k=0;k<3;k++) body.inverse_inertia[4*k]=1/inertia[k];
    double force[3]={0,0,0}, moment[3]={0,0,0};
    for (int i=0;i<2;i++) {
        arms[i].body=0;
        preload[i]=s[i].newtons;
        if (!(preload[i]>0)) return 0;
        for (int k=0;k<3;k++) { arms[i].lever[k]=p[i][k]-centre[k]; arms[i].normal[k]=d[i][k]; }
        /* The constant outside force and moment that balance the two 10 mm reactions. */
        double turn[3];
        cross(arms[i].lever,d[i],turn);
        for (int k=0;k<3;k++) { force[k]-=preload[i]*d[i][k]; moment[k]-=preload[i]*turn[k]; }
    }
    double inverse[4];
    if (!nskin_contact_mass(&body,1,arms,2,inverse)) return 0;
    /* Thrown along the limb and across it, turning, and 2 mm out of balance. */
    double v[3], w[3]={1,-0.7,1.2}, x[2]={0.012,0.0085}, moved[3]={0,0,0}, turned[3]={0,0,0};
    double side[3], along[3];
    cross(mean,d[0],side);
    cross(mean,side,along);
    for (int k=0;k<3;k++) v[k]=thrown*(0.8*side[k]+0.5*along[k]);
    double initial=0, energy=0, peak=0, normal_growth=0, friction_growth=0, lo=INFINITY, hi=0, last_speed=0;
    const unsigned limit=rate*20;
    unsigned steps=0, slid=0;
    int lost=0;
    for (;;) {
        for (int half=0;half<2;half++) {
            double stored, updated;
            c[0]=contact_at(p[0],d[0],x[0]);
            c[1]=contact_at(p[1],d[1],x[1]);
            if (!nskin_contact_energy(m,c,2,&stored)) return 0;
            updated=stored-rest_energy;
            for (int k=0;k<3;k++)
                updated+=0.5*mass*v[k]*v[k]+0.5*inertia[k]*w[k]*w[k]-force[k]*moved[k]-moment[k]*turned[k];
            if (!isfinite(updated)) return 0;
            if (!steps && !half) initial=energy=peak=updated;
            if (half) normal_growth=fmax(normal_growth,updated-energy);
            else friction_growth=fmax(friction_growth,updated-energy);
            energy=updated;
            peak=fmax(peak,energy);
            if (half || steps==limit) break;
            /* Normal half step: outside loads, then the implicit reactions. */
            double speed[2];
            for (int k=0;k<3;k++) { v[k]+=h*force[k]/mass; w[k]+=h*moment[k]/inertia[k]; }
            for (int i=0;i<2;i++) {
                double spin[3];
                cross(w,arms[i].lever,spin);
                speed[i]=0;
                for (int k=0;k<3;k++) speed[i]-=(v[k]+spin[k])*d[i][k];
            }
            if (!nskin_step_contacts(m,c,speed,inverse,2,0,h,s)) { lost=1; break; }
            for (int i=0;i<2;i++) {
                double turn[3];
                cross(arms[i].lever,s[i].posed_newtons,turn);
                for (int k=0;k<3;k++) { v[k]+=h*s[i].posed_newtons[k]/mass; w[k]+=h*turn[k]/inertia[k]; }
                x[i]=s[i].depth_m;
            }
            for (int k=0;k<3;k++) { moved[k]+=h*v[k]; turned[k]+=h*w[k]; }
        }
        if (lost || steps==limit) break;
        /* Friction half step: velocities only. */
        double velocity[6];
        nskin_host_friction f[2];
        for (int i=0;i<2;i++) {
            double spin[3];
            cross(w,arms[i].lever,spin);
            for (int k=0;k<3;k++) velocity[3*i+k]=v[k]+spin[k];
        }
        if (!nskin_step_friction(&body,1,arms,s,velocity,2,coefficient,h,f)) { lost=1; break; }
        for (int i=0;i<2;i++) {
            double turn[3];
            cross(arms[i].lever,f[i].posed_newton_seconds,turn);
            for (int k=0;k<3;k++) { v[k]+=f[i].posed_newton_seconds[k]/mass; w[k]+=turn[k]/inertia[k]; }
            slid+=(unsigned)f[i].sliding;
        }
        ++steps;
        for (int i=0;i<2;i++) { lo=fmin(lo,x[i]); hi=fmax(hi,x[i]); }
        if (!(x[0]>1e-6 && x[1]>1e-6 && x[0]<=0.02 && x[1]<=0.02) || energy>initial*(1+1e-6)) { lost=1; break; }
    }
    /* Speed of the faster foot. A turn about the line through both feet is not resisted. */
    for (int i=0;i<2;i++) {
        double spin[3], size=0;
        cross(w,arms[i].lever,spin);
        for (int k=0;k<3;k++) size+=(v[k]+spin[k])*(v[k]+spin[k]);
        last_speed=fmax(last_speed,sqrt(size));
    }
    /* The normal half step is held to the limit of the other checks, whose depths pass
       through single precision. The friction half step changes velocities only. */
    const int stable=!lost && steps==limit && friction_growth<=1e-12*initial &&
                     peak<=initial*(1+1e-6) && energy<=initial && last_speed<1e-3 &&
                     (slid>0)==(slides!=0);
    printf("%s handles=%u,%u rate=%u mass=%.9g coefficient=%.9g thrownMps=%.9g steps=%u slidingSteps=%u firstJ=%.12g lastJ=%.12g "
           "normalIncreaseJ=%.4g frictionIncreaseJ=%.4g rangeMM=%.9g..%.9g lastSpeedMps=%.3g stable=%d\n",
           label,a,b,rate,mass,coefficient,thrown*sqrt(0.89),steps,slid,initial,energy,normal_growth,friction_growth,
           lo*1000,hi*1000,last_speed,stable);
    return stable;
}

int main(int argc,char **argv) {
    if (argc<2) {
        fprintf(stderr,"usage: check-contacts Dents.nskinmodel [sites.csv ...]\n");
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
        && model.modes && model.handles>=2;
    fclose(f);
    if (ok) {
        const unsigned a=stiffest(&model), b=neighbour(&model,a);
        ok=matrix(&model) && statics(&model) && reduction(&model,a) && blend(&model,a,b) &&
           refusals(&model,a) &&
           two_bodies(&model,a,b,"two-bodies",240,2,2,1,1) &&
           two_bodies(&model,a,b,"two-bodies-light",60,0.05,2,1,1) &&
           two_bodies(&model,a,b,"two-bodies-lagged",60,0.05,2,0,0) &&
           hinged(&model,a,b,"hinged",240,0.005) &&
           hinged(&model,a,b,"hinged-light",60,0.000125) &&
           sliding(&model) && friction_cases() &&
           friction_hold(&model,a,b,"friction",240,2,0.5,1,0) &&
           friction_hold(&model,a,b,"friction-slow-steps",30,2,0.5,1,0) &&
           friction_hold(&model,a,b,"friction-light",60,0.05,0.5,1,0) &&
           friction_hold(&model,a,b,"friction-rough",240,2,5,1,0) &&
           friction_hold(&model,a,b,"friction-rough-light",30,0.05,5,1,0) &&
           friction_hold(&model,a,b,"friction-smooth",1000,2,0.05,1,1) &&
           friction_hold(&model,a,b,"friction-thrown",240,2,0.2,4,1) &&
           friction_hold(&model,a,b,"friction-thrown-slow-steps",30,2,0.2,4,1) &&
           friction_hold(&model,a,b,"friction-thrown-heavy",60,20,0.2,2,1) &&
           friction_hold(&model,a,b,"friction-thrown-smooth",1000,2,0.02,4,1);
    }
    for (int i=2;ok && i<argc;i++) {
        FILE *csv=fopen(argv[i],"r");
        ok=csv && sites(&model,csv);
        if (csv) fclose(csv);
    }
    free(data);
    if (!ok) fprintf(stderr,"Contact host check failed. Use the documented arm v4 fixture.\n");
    return ok ? 0 : 6;
}

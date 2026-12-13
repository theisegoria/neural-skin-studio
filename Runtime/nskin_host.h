/* Neural Skin Studio. Header-only C99 host coupling for several normal contacts.
   Apache-2.0. Needs a v4 model opened with nskin_runtime.h. No allocation, no state.

   nskin_step_contacts advances up to eight frictionless contacts between the skin
   and any rigid bodies by one step. Each call takes the sites, normals and depths
   as they are now, so a contact may slide, turn or change body between calls. */
#ifndef NSKIN_HOST_H
#define NSKIN_HOST_H
#include "nskin_runtime.h"

#define NSKIN_HOST_CONTACTS 8
#define NSKIN_SITE_HANDLES 16

/* Compliance at a rest-space site, blended over the handles within the dent radius
   so that it has no step where the nearest handle changes. At a handle it is exactly
   that handle's stored compliance. weight sums to one. slope is the derivative of
   each weight with respect to the rest position, per metre, and slope_m_per_n that
   of the compliance. The step below does not use the slopes. They let a host see how
   fast stiffness changes under a sliding contact. */
typedef struct nskin_site {
    int nearest;
    unsigned count;
    uint32_t handle[NSKIN_SITE_HANDLES];
    double weight[NSKIN_SITE_HANDLES], slope[NSKIN_SITE_HANDLES][3];
    double meters_per_newton, slope_m_per_n[3];
} nskin_site;

/* Returns 0 for a contact the static solver would reject, and for unusable input. */
static inline int nskin_site_blend(const nskin_model *m,const nskin_contact *c,nskin_site *out) {
    if (!m || !m->modes || !c || !out) return 0;
    double norm2=0;
    for (int k=0;k<3;k++) {
        if (!isfinite(c->position[k]) || !isfinite(c->normal[k])) return 0;
        norm2+=(double)c->normal[k]*c->normal[k];
    }
    if (!(fabs(norm2-1)<0.001)) return 0;
    nskin_site s;
    memset(&s,0,sizeof(s));
    s.nearest=nskin_contact_handle(m,c);
    if (s.nearest<0) return 0;
    const double radius=m->dent_radius;
    double total=0, sum[3]={0,0,0}, raw[NSKIN_SITE_HANDLES], grad[NSKIN_SITE_HANDLES][3];
    for (uint32_t j=0;j<m->handles;j++) {
        const unsigned char *h=m->handle+16*j;
        const unsigned char *p=m->rest+16*nskin_u32(h);
        double dot=0, dd=0, v[3];
        for (int k=0;k<3;k++) {
            dot+=(double)c->normal[k]*nskin_f32(h+4+4*k);
            v[k]=(double)c->position[k]-nskin_f32(p+4*k);
            dd+=v[k]*v[k];
        }
        const double d=sqrt(dd);
        if ((int)j!=s.nearest && !(dot>0.5 && d<radius)) continue;
        if (d<=1e-7*radius) {
            /* On a handle: its own compliance, and a flat blend around it. */
            s.count=1; s.handle[0]=j; s.weight[0]=1;
            memset(s.slope,0,sizeof(s.slope));
            total=0;
            break;
        }
        /* Fade a handle out as its normal turns from 41 to 60 degrees away. */
        double face=(dot-0.5)/0.25;
        face=face>=1 ? 1 : face*face*(3-2*face);
        if ((int)j==s.nearest && !(face>0)) face=1e-12;
        const double reach=1/d-1/radius;
        if (!(reach>0) || !(face>0)) continue;
        if (s.count==NSKIN_SITE_HANDLES) return 0;
        raw[s.count]=reach*reach*face;
        for (int k=0;k<3;k++) {
            grad[s.count][k]=-2*reach*face*v[k]/(dd*d);
            sum[k]+=grad[s.count][k];
        }
        total+=raw[s.count];
        s.handle[s.count++]=j;
    }
    if (!s.count) return 0;
    if (total>0) {
        for (unsigned i=0;i<s.count;i++) {
            s.weight[i]=raw[i]/total;
            for (int k=0;k<3;k++) s.slope[i][k]=(grad[i][k]-s.weight[i]*sum[k])/total;
        }
    }
    for (unsigned i=0;i<s.count;i++) {
        const double compliance=nskin_f32(m->modes+12*s.handle[i]);
        s.meters_per_newton+=s.weight[i]*compliance;
        for (int k=0;k<3;k++) s.slope_m_per_n[k]+=s.slope[i][k]*compliance;
    }
    if (!(s.meters_per_newton>0) || !isfinite(s.meters_per_newton)) return 0;
    for (int k=0;k<3;k++) if (!isfinite(s.slope_m_per_n[k])) return 0;
    *out=s;
    return 1;
}

/* Symmetric handle compliance in m/N: the stored cross response scaled by the
   loaded handle's compliance, averaged over both directions. */
static inline double nskin_handle_compliance(const nskin_model *m,uint32_t a,uint32_t b) {
    const double ca=nskin_f32(m->modes+12*a), cb=nskin_f32(m->modes+12*b);
    if (a==b) return ca;
    return 0.5*(nskin_f32(m->matrix+4*(a*m->handles+b))*cb+
                nskin_f32(m->matrix+4*(b*m->handles+a))*ca);
}

/* A rigid body in the posed model axes for this step. A zero inverse mass and a
   zero inverse inertia describe a body the host moves itself. The inverse inertia
   is the symmetric world-axis tensor, row-major, in 1/(kg m^2). */
typedef struct nskin_host_body { double inverse_mass, inverse_inertia[9]; } nskin_host_body;

/* Where a contact acts on its body: lever from the centre of mass in metres and the
   outward unit skin normal, both in the posed model axes. */
typedef struct nskin_host_arm { unsigned body; double lever[3], normal[3]; } nskin_host_arm;

/* Fill the count*count row-major inverse effective mass in 1/kg. Entry (i,j) is the
   inward normal speed contact i loses per unit normal impulse at contact j. Contacts
   on different bodies do not couple here. They still couple through the skin. */
static inline int nskin_contact_mass(const nskin_host_body *bodies,unsigned body_count,
                                     const nskin_host_arm *arms,unsigned count,double *inverse_mass) {
    if (!bodies || !arms || !inverse_mass || !count || count>NSKIN_HOST_CONTACTS) return 0;
    double turn[NSKIN_HOST_CONTACTS][3], spun[NSKIN_HOST_CONTACTS][3];
    for (unsigned i=0;i<count;i++) {
        if (arms[i].body>=body_count) return 0;
        const nskin_host_body *b=bodies+arms[i].body;
        const double *r=arms[i].lever, *n=arms[i].normal;
        double norm2=0;
        if (!(b->inverse_mass>=0) || !isfinite(b->inverse_mass)) return 0;
        for (int k=0;k<9;k++) if (!isfinite(b->inverse_inertia[k])) return 0;
        for (int k=0;k<3;k++) {
            const int a=(k+1)%3, c=(k+2)%3;
            if (!isfinite(r[k]) || !isfinite(n[k])) return 0;
            turn[i][k]=r[a]*n[c]-r[c]*n[a];
            norm2+=n[k]*n[k];
        }
        if (!(fabs(norm2-1)<1e-5)) return 0;
        for (int k=0;k<3;k++)
            spun[i][k]=b->inverse_inertia[3*k]*turn[i][0]+b->inverse_inertia[3*k+1]*turn[i][1]+
                       b->inverse_inertia[3*k+2]*turn[i][2];
    }
    for (unsigned i=0;i<count;i++) for (unsigned j=0;j<count;j++) {
        double value=0;
        if (arms[i].body==arms[j].body) {
            const double *a=arms[i].normal, *b=arms[j].normal;
            value=bodies[arms[i].body].inverse_mass*(a[0]*b[0]+a[1]*b[1]+a[2]*b[2])+
                  turn[i][0]*spun[j][0]+turn[i][1]*spun[j][1]+turn[i][2]*spun[j][2];
        }
        if (!isfinite(value)) return 0;
        inverse_mass[i*count+j]=value;
    }
    return 1;
}

/* Result for one input, in input order. A rejected input has handle -1, zero force
   and free motion. depth_m at or below zero means the contact has separated. */
typedef struct nskin_host_step {
    int handle;
    double depth_m, inward_m_per_s, newtons;
    /* Normal reaction on the body in posed model axes. There is no tangential part. */
    double posed_newtons[3];
} nskin_host_step;

/* Solve a*x=b for a symmetric positive definite a of order n<=8. */
static inline int nskin_host_cholesky(const double *a,const double *b,unsigned n,double *x) {
    double l[NSKIN_HOST_CONTACTS][NSKIN_HOST_CONTACTS];
    for (unsigned i=0;i<n;i++) for (unsigned j=0;j<=i;j++) {
        double value=a[i*n+j];
        for (unsigned k=0;k<j;k++) value-=l[i][k]*l[j][k];
        if (i==j) {
            if (!(value>1e-12*fabs(a[i*n+i])) || !isfinite(value)) return 0;
            l[i][i]=sqrt(value);
        } else l[i][j]=value/l[j][j];
    }
    for (unsigned i=0;i<n;i++) {
        double value=b[i];
        for (unsigned k=0;k<i;k++) value-=l[i][k]*x[k];
        x[i]=value/l[i][i];
    }
    for (unsigned i=n;i-->0;) {
        double value=x[i];
        for (unsigned k=i+1;k<n;k++) value-=l[k][i]*x[k];
        x[i]=value/l[i][i];
        if (!isfinite(x[i])) return 0;
    }
    return 1;
}

/* One backward Euler step in the contact normals.

   contacts              rest-space site, outward unit normal and current depth, as for
                         nskin_contacts_apply_forces. Depth above zero, at most 0.02 m.
   free_inward_m_per_s   each contact's inward normal speed after the host has applied
                         every force except these reactions for this step.
   inverse_mass          count*count matrix from nskin_contact_mass, or the host's own.
   seconds               the step.

   The end-of-step loads F solve (S + h*h*A) F = depth + h*free speed with F >= 0,
   where S is the symmetric skin compliance at the current sites and A the inverse
   mass. A contact that would pull is released for the step. Apply posed_newtons at
   each contact point over the step and nothing else for these contacts. The result
   is valid only when the call returns 1. It returns 0 when a predicted depth leaves
   0.02 m, when the matrices are not positive definite, and for unusable input. */
static inline int nskin_step_contacts(const nskin_model *m,const nskin_contact *contacts,
                                      const double *free_inward_m_per_s,const double *inverse_mass,
                                      unsigned count,float angle,double seconds,nskin_host_step *out) {
    if (!m || !m->modes || !contacts || !free_inward_m_per_s || !inverse_mass || !out ||
        !count || count>NSKIN_HOST_CONTACTS || !(angle>=0 && angle<=2.356195f) ||
        !(seconds>0) || !isfinite(seconds)) return 0;
    nskin_site site[NSKIN_HOST_CONTACTS];
    nskin_host_step result[NSKIN_HOST_CONTACTS];
    unsigned map[NSKIN_HOST_CONTACTS], n=0;
    memset(result,0,sizeof(result));
    for (unsigned i=0;i<count;i++) {
        const double depth=contacts[i].depth, speed=free_inward_m_per_s[i];
        if (!isfinite(speed) || !isfinite(depth)) return 0;
        for (unsigned j=0;j<count;j++) if (!isfinite(inverse_mass[i*count+j])) return 0;
        result[i].handle=-1;
        result[i].depth_m=depth+seconds*speed;
        result[i].inward_m_per_s=speed;
        if (!nskin_site_blend(m,contacts+i,site+n)) continue;
        result[i].handle=site[n].nearest;
        map[n++]=i;
    }
    double system[NSKIN_HOST_CONTACTS*NSKIN_HOST_CONTACTS], skin[NSKIN_HOST_CONTACTS*NSKIN_HOST_CONTACTS];
    double target[NSKIN_HOST_CONTACTS], load[NSKIN_HOST_CONTACTS]={0};
    for (unsigned i=0;i<n;i++) {
        target[i]=contacts[map[i]].depth+seconds*free_inward_m_per_s[map[i]];
        for (unsigned j=0;j<n;j++) {
            double value=0;
            if (i==j) value=site[i].meters_per_newton;
            else for (unsigned a=0;a<site[i].count;a++) for (unsigned b=0;b<site[j].count;b++)
                value+=site[i].weight[a]*site[j].weight[b]*
                       nskin_handle_compliance(m,site[i].handle[a],site[j].handle[b]);
            const double mass=0.5*(inverse_mass[map[i]*count+map[j]]+inverse_mass[map[j]*count+map[i]]);
            skin[i*n+j]=value;
            system[i*n+j]=value+seconds*seconds*mass;
        }
    }
    int solved=n==0;
    for (unsigned mask=n ? (1u<<n)-1 : 0; mask && !solved; --mask) {
        unsigned index[NSKIN_HOST_CONTACTS], size=0;
        double a[NSKIN_HOST_CONTACTS*NSKIN_HOST_CONTACTS], b[NSKIN_HOST_CONTACTS], x[NSKIN_HOST_CONTACTS];
        for (unsigned i=0;i<n;i++) if (mask & (1u<<i)) index[size++]=i;
        for (unsigned i=0;i<size;i++) {
            b[i]=target[index[i]];
            for (unsigned j=0;j<size;j++) a[i*size+j]=system[index[i]*n+index[j]];
        }
        if (!nskin_host_cholesky(a,b,size,x)) {
            if (mask==(1u<<n)-1) return 0; /* The full system must be positive definite. */
            continue;
        }
        double trial[NSKIN_HOST_CONTACTS]={0};
        int ok=1;
        for (unsigned i=0;i<size;i++) {
            if (!(x[i]>=0)) ok=0;
            trial[index[i]]=x[i];
        }
        for (unsigned i=0;i<n && ok;i++) {
            if (mask & (1u<<i)) continue;
            double gap=-target[i];
            for (unsigned j=0;j<n;j++) gap+=system[i*n+j]*trial[j];
            if (!(gap>=-1e-12*(fabs(target[i])+1e-6))) ok=0;
        }
        if (ok) { memcpy(load,trial,sizeof(load)); solved=1; }
    }
    /* No loaded subset fits: every contact is leaving. */
    if (!solved) for (unsigned i=0;i<n;i++) if (target[i]>0) return 0;
    for (unsigned i=0;i<n;i++) {
        nskin_host_step *r=result+map[i];
        double lost=0;
        for (unsigned j=0;j<n;j++) lost+=(system[i*n+j]-skin[i*n+j])*load[j];
        r->depth_m=target[i]-lost;
        r->inward_m_per_s=free_inward_m_per_s[map[i]]-lost/seconds;
        r->newtons=load[i];
        if (!isfinite(r->depth_m) || !(r->depth_m<=0.02) || !isfinite(r->inward_m_per_s)) return 0;
        /* The same blended joint rotation nskin_contacts_apply_forces uses. */
        const float *normal=contacts[map[i]].normal, *axis=m->axis;
        const uint32_t vertex=nskin_u32(m->handle+16*(uint32_t)site[i].nearest);
        const double w=nskin_f32(m->rest+16*vertex+12);
        const double y=sin(angle/2.0)*w, x=1-w+cos(angle/2.0)*w;
        const double q=x*x+y*y, c=(x*x-y*y)/q, s=2*x*y/q;
        const double dot=(double)axis[0]*normal[0]+(double)axis[1]*normal[1]+(double)axis[2]*normal[2];
        for (int k=0;k<3;k++) {
            const int a=(k+1)%3, b=(k+2)%3;
            r->posed_newtons[k]=load[i]*(c*normal[k]+s*(axis[a]*normal[b]-axis[b]*normal[a])+(1-c)*dot*axis[k]);
            if (!isfinite(r->posed_newtons[k])) return 0;
        }
    }
    memcpy(out,result,count*sizeof(*out));
    return 1;
}

/* Elastic energy in joules the skin stores when these contacts are held at their
   depths: half the sum of load times depth over the loaded contacts. A host can add
   its own kinetic and external terms to watch the total. */
static inline int nskin_contact_energy(const nskin_model *m,const nskin_contact *contacts,
                                       unsigned count,double *joules) {
    static const double still[NSKIN_HOST_CONTACTS*NSKIN_HOST_CONTACTS]={0};
    nskin_host_step held[NSKIN_HOST_CONTACTS];
    if (!joules || !nskin_step_contacts(m,contacts,still,still,count,0,1,held)) return 0;
    double sum=0;
    for (unsigned i=0;i<count;i++) sum+=0.5*held[i].newtons*contacts[i].depth;
    if (!isfinite(sum)) return 0;
    *joules=sum;
    return 1;
}
#endif

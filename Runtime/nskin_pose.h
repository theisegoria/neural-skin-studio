/* Neural Skin Studio. Apache-2.0. C99 and C++.
   For isolated point loads at known vertices on an undented, learned pose.
   Keep both paired files and the XYZ buffer alive and unchanged for the
   lifetime of the frame. Allocate one motion state per animated instance. */
#ifndef NSKIN_POSE_H
#define NSKIN_POSE_H
#include "nskin_anchors.h"

typedef struct nskin_anchor_pose {
    nskin_anchor_table anchors;
    const float *xyz;
    size_t xyz_count;
    float angle_rad;
} nskin_anchor_pose;

/* Build once per frame, then reuse for rendering and any number of lookups.
   xyz_count is exactly 3*model.count floats. For a model with temporal data,
   supply a zero-initialized state and advance at 60 Hz. Failure invalidates
   out, leaves motion untouched and may partially write the scratch buffer. */
static inline int nskin_anchors_pose(nskin_anchor_pose *out, const nskin_anchor_table *table,
                                     float angle_rad, nskin_state *motion, float *xyz, size_t xyz_count) {
    if (!out) return 0;
    memset(out,0,sizeof(*out));
    if (!table || !table->records || !table->count || !xyz || xyz_count!=3*table->model.count ||
        !(angle_rad>=0 && angle_rad<=2.356195f)) return 0;
    const nskin_model *m=&table->model;
    float weights[NSKIN_RANK];
    nskin_state next;
    if (m->gates) {
        if (!motion) return 0;
        next=*motion;
        if (!nskin_motion_weights(m,angle_rad,&next,weights)) return 0;
    } else if (!nskin_weights(m,angle_rad,weights)) return 0;
    if (!nskin_apply(m,angle_rad,weights,xyz)) return 0;
    out->anchors=*table;
    out->xyz=xyz;
    out->xyz_count=xyz_count;
    out->angle_rad=angle_rad;
    if (m->gates) *motion=next;
    return 1;
}

typedef enum nskin_anchor_status {
    NSKIN_ANCHOR_INVALID=0,
    NSKIN_ANCHOR_BAD_NORMAL,
    NSKIN_ANCHOR_TOO_FAR,
    NSKIN_ANCHOR_AMBIGUOUS,
    NSKIN_ANCHOR_UNTRAINED,
    NSKIN_ANCHOR_DEPTH_LIMIT,
    NSKIN_ANCHOR_OBLIQUE,
    NSKIN_ANCHOR_MATCH
} nskin_anchor_status;

/* On rejection, vertex and distance still describe the nearest mesh
   vertex when known. UINT32_MAX, NAN and a zero limit mean unavailable. */
typedef struct nskin_anchor_match {
    nskin_anchor_status status;
    uint32_t vertex, second_vertex, handle, max_depth_mm;
    double distance_m, second_distance_m;
    float normal_cosine;
} nskin_anchor_match;

/* Contact position and outward unit normal are in posed model axes. Depth
   is in metres, separate from the undented surface position. Request exact
   matching with tolerance_m=0. A caller may allow numerical position noise
   up to 1 mm. A second vertex within that same radius is always ambiguous.
   Never search just the trained sites. A closer untrained vertex must fail.
   Returns 1 only on success. Failure leaves posed_newtons unchanged. */
static inline int nskin_anchors_resolve(const nskin_anchor_pose *pose, const nskin_contact *contact,
                                        float tolerance_m, nskin_anchor_match *match, float posed_newtons[3]) {
    if (!match) return 0;
    match->status=NSKIN_ANCHOR_INVALID;
    match->vertex=match->second_vertex=match->handle=UINT32_MAX;
    match->max_depth_mm=0;
    match->distance_m=match->second_distance_m=NAN;
    match->normal_cosine=NAN;
    if (!pose || !contact || !posed_newtons || !pose->xyz || !pose->anchors.records ||
        !(pose->angle_rad>=0 && pose->angle_rad<=2.356195f) ||
        !(tolerance_m>=0 && tolerance_m<=0.001f) || !isfinite(contact->depth)) return 0;
    const nskin_model *m=&pose->anchors.model;
    if (m->count<3 || m->count>50000 || pose->xyz_count!=3*m->count) return 0;
    float norm2=0;
    for (unsigned k=0;k<3;k++) {
        if (!isfinite(contact->position[k])) return 0;
        norm2+=contact->normal[k]*contact->normal[k];
    }
    if (!(fabsf(norm2-1)<0.001f)) { match->status=NSKIN_ANCHOR_BAD_NORMAL; return 0; }
    double nearest=INFINITY, second=INFINITY;
    uint32_t vertex=UINT32_MAX, runner=UINT32_MAX;
    for (uint32_t i=0;i<m->count;i++) {
        double dd=0;
        for (unsigned k=0;k<3;k++) {
            const double delta=(double)pose->xyz[3*i+k]-contact->position[k];
            dd+=delta*delta;
        }
        if (!isfinite(dd)) return 0;
        if (dd<nearest) {
            runner=vertex; second=nearest;
            vertex=i; nearest=dd;
        } else if (dd<second) {
            runner=i; second=dd;
        }
    }
    match->vertex=vertex; match->second_vertex=runner;
    match->distance_m=sqrt(nearest); match->second_distance_m=sqrt(second);
    const double radius2=(double)tolerance_m*tolerance_m;
    if (nearest>radius2) { match->status=NSKIN_ANCHOR_TOO_FAR; return 0; }
    if (second<=radius2) { match->status=NSKIN_ANCHOR_AMBIGUOUS; return 0; }
    nskin_point_anchor site;
    if (!nskin_anchors_find(&pose->anchors,vertex,&site,&match->max_depth_mm)) {
        match->status=NSKIN_ANCHOR_UNTRAINED; return 0;
    }
    match->handle=site.handle;
    nskin_contact rest;
    if (!nskin_unpose_vertex(m,pose->angle_rad,vertex,contact,&rest)) return 0;
    float dot=0, unit2=0;
    for (unsigned k=0;k<3;k++) {
        dot+=rest.normal[k]*site.normal[k];
        unit2+=site.normal[k]*site.normal[k];
    }
    const float cosine=dot/sqrtf(norm2*unit2);
    if (!isfinite(cosine)) return 0;
    match->normal_cosine=fminf(1,fmaxf(-1,cosine));
    if (!(contact->depth>=0 && contact->depth<=(float)match->max_depth_mm/1000)) {
        match->status=NSKIN_ANCHOR_DEPTH_LIMIT; return 0;
    }
    /* A direction mismatch of 0.2 between two unit vectors gives cos=0.98.
       This is a separate orientation test, not a bound on total force error. */
    if (match->normal_cosine<0.98f) { match->status=NSKIN_ANCHOR_OBLIQUE; return 0; }
    if (!nskin_point_force(m,&site,contact->depth,pose->angle_rad,posed_newtons)) return 0;
    match->status=NSKIN_ANCHOR_MATCH;
    return 1;
}
#endif

/* Small C99 game-side example. Include Runtime on the compiler search path.
   The host owns the paired files, scratch positions and collision detection.
   Open once per instance. Call begin once per frame, then sample the surface
   used for that frame. A rejected sample produces no replacement force. */
#ifndef EXAMPLE_POINT_CONTACT_H
#define EXAMPLE_POINT_CONTACT_H
#include "nskin_pose.h"

typedef struct point_contact_player {
    nskin_anchor_table sites;
    nskin_state history;
    nskin_anchor_pose frame;
} point_contact_player;

static inline int point_contact_open(point_contact_player *player,
                                      const void *model, size_t model_size,
                                      const void *sites, size_t sites_size) {
    if (!player) return 0;
    memset(player,0,sizeof(*player));
    return nskin_anchors_open(&player->sites,model,model_size,sites,sites_size);
}

/* Provide 3*player->sites.model.count floats. The renderer and collider can
   read this same XYZ buffer until the next tick. Temporal models use 60 Hz. */
static inline int point_contact_begin(point_contact_player *player, float angle_rad,
                                       float *xyz, size_t float_count) {
    return player && nskin_anchors_pose(&player->frame,&player->sites,angle_rad,
                                        &player->history,xyz,float_count);
}

/* Pass the point on the undented skin and its outward unit normal in model
   axes. Supply penetration separately. Check the return value before using
   the force. See detail->status if a sample fails. */
static inline int point_contact_sample(const point_contact_player *player,
                                        const float point[3], const float outward[3],
                                        float depth_m, nskin_anchor_match *detail, float force_n[3]) {
    if (!player || !point || !outward) return nskin_anchors_resolve(NULL,NULL,0,detail,force_n);
    nskin_contact hit;
    memcpy(hit.position,point,sizeof(hit.position));
    memcpy(hit.normal,outward,sizeof(hit.normal));
    hit.depth=depth_m;
    return nskin_anchors_resolve(&player->frame,&hit,0,detail,force_n);
}
#endif

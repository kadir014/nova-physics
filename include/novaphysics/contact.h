/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_CONTACT_H
#define NOVAPHYSICS_CONTACT_H

#include "novaphysics/internal.h"
#include "novaphysics/vector.h"
#include "novaphysics/shape.h"
#include "novaphysics/body.h"


/**
 * @file contact.h
 * 
 * @brief Collision and contact information.
 */


/**
 * @brief Solver related information for collision.
 */
typedef struct {
    nv_float normal_impulse; /**< Accumulated normal impulse magnitude. */
    nv_float tangent_impulse; /**< Accumulated tangent impulse magnitude. */
    nv_float mass_normal; /**< Normal effective mass. */
    nv_float mass_tangent; /**< Tangent effective mass. */
    nv_float velocity_bias; /**< Restitution bias. */
    nv_float position_bias; /**< Baumgarte position correction bias. */
    nv_float friction; /**< Mixed riction coefficient. */
} nvContactSolverInfo;

static const nvContactSolverInfo nvContactSolverInfo_zero = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};


/**
 * @brief Contact point that persists across frames.
 */
typedef struct {
    nvVector2 anchor_a; /**< Location of point relative to body A position. */
    nvVector2 anchor_b; /**< Location of point relative to body B position. */
    nv_float separation; /**< Depth of the contact point in reference body. */
    nv_uint64 id; /**< Contact point feature ID. */
    nv_bool is_persisted; /**< Did this contact point persist from last frame? */
    nv_bool remove_invoked; /**< Did event listener invoke this point for removed? */
    nvContactSolverInfo solver_info; /**< Solver related information. */
} nvContact;


/**
 * @brief Collision manifold information structure that persists across frames.
 */
typedef struct {
    nvVector2 normal; /**< Normal axis of collision. */
    nvContact contacts[2]; /**< Contact points. */
    nv_uint32 contact_count; /**< Number of contact points. */
    nvShape *shape_a; /**< First shape. */
    nvShape *shape_b; /**< Second shape. */
    nvRigidBody *body_a; /**< First body. */
    nvRigidBody *body_b; /**< Second body. */
    nv_uint64 id; /**< Unique key ID (combination of shape IDs). */
} nvPersistentContactPair;

/**
 * @brief Is this current contact pair actually penetrating?
 * 
 * @param pcp Persistent contact pair
 * @return nv_bool 
 */
nv_bool nvPersistentContactPair_penetrating(nvPersistentContactPair *pcp);

static inline nv_uint64 nvPersistentContactPair_make_id(
    nvPersistentContactPair *pcp
) {
    nv_uint32 a_id = pcp->shape_a->id;
    nv_uint32 b_id = pcp->shape_b->id;

    // Commutativity
    if (a_id > b_id) {
        nv_uint32 tmp = a_id;
        a_id = b_id;
        b_id = tmp;
    }

    return nv_pair_u32_to_u64(a_id, b_id);
}

/**
 * @brief Persistent contact pair hasher.
 */
static inline nv_uint64 nvPersistentContactPair_hasher(void *item) {
    nvPersistentContactPair *pcp = (nvPersistentContactPair *)item;

    // The unique pair alone is not enough, need to spread it to hash space properly

    return nv_hash_u64_to_u64(pcp->id);
}

/**
 * @brief Persisten contact pair comparer.
 */
static inline nv_bool nvPersistentContactPair_comparer(void *a, void *b) {
    nvPersistentContactPair *pcp_a = (nvPersistentContactPair *)a;
    nvPersistentContactPair *pcp_b = (nvPersistentContactPair *)b;

    nv_uint32 a0 = pcp_a->shape_a->id;
    nv_uint32 a1 = pcp_a->shape_b->id;
    nv_uint32 b0 = pcp_b->shape_a->id;
    nv_uint32 b1 = pcp_b->shape_b->id;

    // Commutativity
    if (a0 > a1) {
        nv_uint32 tmp = a0;
        a0 = a1;
        a1 = tmp;
    }
    if (b0 > b1) {
        nv_uint32 tmp = b0;
        b0 = b1;
        b1 = tmp;
    }

    // It's enough to provide shape equality, same two shapes can not exist in a 
    // different contact pair.
    return a0 == b0 && a1 == b1;
}

/**
 * @brief Remove contact and invoke removal event.
 * 
 * @note Make sure to reset the iteration index if you call this while
 * iterating over contacts hashmap.
 * 
 * @param space Space.
 * @param pcp Contact to remove from space.
 */
void nvPersistentContactPair_remove(
    struct nvSpace *space,
    nvPersistentContactPair *pcp
);


/**
 * @brief Contact lifecycle event information.
 */
typedef struct {
    nvRigidBody *body_a; /**< Body A. */
    nvRigidBody *body_b; /**< Body B. */
    nvShape *shape_a; /**< Shape A. */
    nvShape *shape_b; /**< Shape B. */
    nvVector2 normal; /**< Collision normal. */
    nv_float penetration; /**< Contact point penetration depth. */
    nvVector2 position; /**< Contact point position in world space. */
    nvVector2 normal_impulse; /**< Impulse applied for non-penetration. */
    nvVector2 friction_impulse; /**< Impulse applied for friction. */
    nv_uint64 id; /**< Contact feature ID. */
} nvContactEvent;

typedef void (*nvContactListenerCallback)(
    struct nvSpace *space,
    nvContactEvent event,
    void *user_arg
);

/**
 * @brief Contact lifecycle event listener.
 */
typedef struct {
    nvContactListenerCallback on_contact_added; /**< This function is called the first frame where a contact point is detected.
                                                     Since it's not solved yet, impulse information is zeros. */
    nvContactListenerCallback on_contact_persisted; /**< This function is called every frame when a contact point persisted from the previous frame. */
    nvContactListenerCallback on_contact_removed; /**< This function is called the first frame when a contact point was removed,
                                                       for example because of the collision separating. */
} nvContactListener;


typedef nv_bool (*nvSolverListenerCallback)(
    struct nvSpace *space,
    nvPersistentContactPair *pcp,
    void *user_arg
);

/**
 * @brief Solver event listener.
 */
typedef struct {
    nvSolverListenerCallback presolve; /**< This function is called before the space starts solving constraints.
                                            
                                            Returning false rejects collision resolution for this contact pair
                                            during the current simulation step.
                                            The contact pair remains active and can generate subsequent contact
                                            lifecycle events (It's not removed). */
    nvSolverListenerCallback postsolve; /**< This function is called after the space finishes solving constraints. */
} nvSolverListener;


#endif
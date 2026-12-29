/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/internal.h"
#include "novaphysics/narrowphase.h"
#include "novaphysics/space.h"
#include "novaphysics/math.h"
#include "novaphysics/contact.h"
#include "novaphysics/collision.h"


/**
 * @file narrowphase.c
 * 
 * @brief Narrow-phase.
 */


static inline void generate_contact_pair(
    nvPersistentContactPair *pcp,
    nvRigidBody *body_a,
    nvRigidBody *body_b,
    nvShape *shape_a,
    nvShape *shape_b,
    nv_bool early_out
) {
    NV_TRACY_ZONE_START;

    nvTransform xform_a = {body_a->origin, body_a->angle};
    nvTransform xform_b = {body_b->origin, body_b->angle};
    pcp->contact_count = 0;

    // Early outing is not always present because if a contact persisted, the
    // AABBs might somehow not align, but the contact needs to be still tracked.
    // Use early outing only for first-frame contacts.
    if (early_out) {
        nvAABB aabb_a = nvShape_get_aabb(shape_a, xform_a);
        nvAABB aabb_b = nvShape_get_aabb(shape_b, xform_b);
        if (!nv_collide_aabb_x_aabb(aabb_a, aabb_b)) {
            NV_TRACY_ZONE_END;
            return;
        }
    }

    nvPersistentContactPair new_pcp;
    if (shape_a->type == nvShapeType_POLYGON && shape_b->type == nvShapeType_POLYGON) {
        new_pcp = nv_collide_polygon_x_polygon(
            shape_a,
            xform_a,
            shape_b,
            xform_b
        );
    }
    else if (shape_a->type == nvShapeType_CIRCLE && shape_b->type == nvShapeType_CIRCLE) {
        new_pcp = nv_collide_circle_x_circle(
            shape_a,
            xform_a,
            shape_b,
            xform_b
        );
    }
    else if (shape_a->type == nvShapeType_CIRCLE && shape_b->type == nvShapeType_POLYGON) {
        new_pcp = nv_collide_polygon_x_circle(
            shape_b,
            xform_b,
            shape_a,
            xform_a,
            true
        );
    }
    else if (shape_a->type == nvShapeType_POLYGON && shape_b->type == nvShapeType_CIRCLE) {
        new_pcp = nv_collide_polygon_x_circle(
            shape_a,
            xform_a,
            shape_b,
            xform_b,
            false
        );
    }
    else {
        // TODO: Error?
        NV_TRACY_ZONE_END;
        return;
    }

    // Only merge contact info, no ID or shape info
    pcp->contact_count = new_pcp.contact_count;
    if (new_pcp.contact_count > 0) {
        pcp->contacts[0] = new_pcp.contacts[0];
    }
    if (new_pcp.contact_count == 2) {
        pcp->contacts[1] = new_pcp.contacts[1];
    }
    pcp->normal = new_pcp.normal;

    NV_TRACY_ZONE_END;
}

/**
 * First part of narrowphase.
 * 
 * Loop over broadphase pairs, generate contact point information and collect
 * narrowphase candidates.
 */
static void nv_narrow_phase_range(void *arg) {
    NV_TRACY_ZONE_START;

    nvNarrowPhaseRange *range = arg;
    nvSpace *space = range->space;
    size_t begin = range->begin;
    size_t end = range->end;
    nvArray *candidates = range->candidates;

    nvPersistentContactPair key; // uninitialized on purpose, only key members are read

    for (size_t i = begin; i < end; i++) {
        nvBroadPhasePair *pair = NV_ARRAY_PTR_AT(space->broadphase_pairs, i, nvBroadPhasePair);

        nvBVHProxy *proxy_a = pair->a;
        nvBVHProxy *proxy_b = pair->b;

        nvRigidBody *body_a = proxy_a->body;
        nvRigidBody *body_b = proxy_b->body;

        if (!body_a || !body_b) continue;

        nvShape *shape_a = proxy_a->shape;
        nvShape *shape_b = proxy_b->shape;

        nvVector2 com_a = nvRigidBody_get_rotated_local_com(body_a);
        nvVector2 com_b = nvRigidBody_get_rotated_local_com(body_b);

        key.shape_a = shape_a;
        key.shape_b = shape_b;
        key.id = nvPersistentContactPair_make_id(&key);
        nvPersistentContactPair *old_pcp = nvHashMap_get(space->contacts, &key);
        nv_bool had_old = old_pcp != NULL;

        nvNarrowPhaseCandidate cand = {0};
        cand.had_old = had_old;

        cand.pcp.body_a = body_a;
        cand.pcp.body_b = body_b;
        cand.pcp.shape_a = shape_a;
        cand.pcp.shape_b = shape_b;
        cand.pcp.id = key.id;

        generate_contact_pair(&cand.pcp, body_a, body_b, shape_a, shape_b, !had_old);

        if (!had_old && cand.pcp.contact_count == 0) {
            continue;
        }

        for (size_t c = 0; c < cand.pcp.contact_count; c++) {
            nvContact *contact = &cand.pcp.contacts[c];
            contact->anchor_a = nvVector2_sub(contact->anchor_a, com_a);
            contact->anchor_b = nvVector2_sub(contact->anchor_b, com_b);
        }

        nvArray_add(candidates, &cand);
    }

    NV_TRACY_ZONE_END;
}

/**
 * Second part of narrowphase.
 * 
 * Loop over candidates, check them against the current persisten contacts hashmap,
 * update if present, commit if not. Also queue contact lifecycle events.
 */
static void nv_narrow_phase_commit(nvSpace *space, nvArray *candidates) {
    NV_TRACY_ZONE_START;

    nvPersistentContactPair key; // uninitialized on purpose, only key members are read

    for (size_t i = 0; i < candidates->size; i++) {
        nvNarrowPhaseCandidate *cand = NV_ARRAY_PTR_AT(candidates, i, nvNarrowPhaseCandidate);

        nvPersistentContactPair pcp = cand->pcp;
        nvRigidBody *body_a = pcp.body_a;
        nvRigidBody *body_b = pcp.body_b;
        nvShape *shape_a = pcp.shape_a;
        nvShape *shape_b = pcp.shape_b;

        key.shape_a = pcp.shape_a;
        key.shape_b = pcp.shape_b;
        key.id = pcp.id;

        // Contact already exists, check the collision and update the contact info
        if (cand->had_old) {
            // We must rehash, because the hasmhap might have get resized between
            // narrow_phase_range and narrow_phase_commit
            nvPersistentContactPair *old_pcp = nvHashMap_get(space->contacts, &key);

            // Match contact solver info for warm-starting
            for (size_t c = 0; c < pcp.contact_count; c++) {
                nvContact *contact = &pcp.contacts[c];

                for (size_t old_c = 0; old_c < old_pcp->contact_count; old_c++) {
                    nvContact old_contact = old_pcp->contacts[old_c];

                    if (old_contact.id == contact->id) {
                        contact->is_persisted = true;
                        contact->remove_invoked = old_contact.remove_invoked;
                        contact->solver_info = old_contact.solver_info;

                        if (space->contact_listener) {
                            nvVector2 normal_impulse = nvVector2_mul(
                                pcp.normal, contact->solver_info.normal_impulse
                            );
                            nvVector2 friction_impulse = nvVector2_mul(
                                nvVector2_perpr(pcp.normal), contact->solver_info.tangent_impulse
                            );

                            nvContactEvent event = {
                                .body_a = body_a,
                                .body_b = body_b,
                                .shape_a = shape_a,
                                .shape_b = shape_b,
                                .normal = pcp.normal,
                                .penetration = contact->separation,
                                .position = nvVector2_add(body_a->position, contact->anchor_a),
                                .normal_impulse = normal_impulse,
                                .friction_impulse = friction_impulse,
                                .id = contact->id
                            };

                            if (contact->separation < 0.0f) {
                                if (space->contact_listener->on_contact_persisted) {
                                    nvSpaceQueuedContactEvent queued_event = {
                                        .callback = space->contact_listener->on_contact_persisted,
                                        .event = event
                                    };
                                    nvArray_add(space->queued_contact_events, &queued_event);
                                }
                                contact->remove_invoked = false;
                            }
                            else if (!contact->remove_invoked) {
                                if (space->contact_listener->on_contact_removed) {
                                    nvSpaceQueuedContactEvent queued_event = {
                                        .callback = space->contact_listener->on_contact_removed,
                                        .event = event
                                    };
                                    nvArray_add(space->queued_contact_events, &queued_event);
                                }
                                contact->remove_invoked = true;
                            }
                        }
                    }
                }
            }

            // All the contacts are now removed but old pair had contacts
            // So call removed event callbacks
            if (pcp.contact_count == 0 && old_pcp->contact_count > 0) {
                for (size_t old_c = 0; old_c < old_pcp->contact_count; old_c++) {
                    nvContact *contact = &old_pcp->contacts[old_c];

                    nvVector2 normal_impulse = nvVector2_mul(
                        old_pcp->normal, contact->solver_info.normal_impulse
                    );
                    nvVector2 friction_impulse = nvVector2_mul(
                        nvVector2_perpr(old_pcp->normal), contact->solver_info.tangent_impulse
                    );

                    nvContactEvent event = {
                        .body_a = body_a,
                        .body_b = body_b,
                        .shape_a = shape_a,
                        .shape_b = shape_b,
                        .normal = old_pcp->normal,
                        .penetration = contact->separation,
                        .position = nvVector2_add(body_a->position, contact->anchor_a),
                        .normal_impulse = normal_impulse,
                        .friction_impulse = friction_impulse,
                        .id = contact->id
                    };

                    if (space->contact_listener && !contact->remove_invoked) {
                        if (space->contact_listener->on_contact_removed) {
                            nvSpaceQueuedContactEvent queued_event = {
                                .callback = space->contact_listener->on_contact_removed,
                                .event = event
                            };
                            nvArray_add(space->queued_contact_events, &queued_event);
                        }
                        contact->remove_invoked = true;
                    }
                }
            }

            *old_pcp = pcp;
        }
        // Contact doesn't exist, register the new contact info
        else {
            if (pcp.contact_count == 0) {
                continue;
            }

            nvHashMap_set(space->contacts, &pcp);

            // Event after hashmap set so the event can remove the contact just after
            for (size_t c = 0; c < pcp.contact_count; c++) {
                nvContact *contact = &pcp.contacts[c];

                if (
                    space->contact_listener &&
                    space->contact_listener->on_contact_added &&
                    contact->separation < 0.0f
                ) {
                    nvVector2 normal_impulse = nvVector2_mul(
                        pcp.normal, contact->solver_info.normal_impulse
                    );
                    nvVector2 friction_impulse = nvVector2_mul(
                        nvVector2_perpr(pcp.normal), contact->solver_info.tangent_impulse
                    );

                    nvContactEvent event = {
                        .body_a = body_a,
                        .body_b = body_b,
                        .shape_a = shape_a,
                        .shape_b = shape_b,
                        .normal = pcp.normal,
                        .penetration = contact->separation,
                        .position = nvVector2_add(body_a->position, contact->anchor_a),
                        .normal_impulse = normal_impulse,
                        .friction_impulse = friction_impulse,
                        .id = contact->id
                    };

                    nvSpaceQueuedContactEvent queued_event = {
                        .callback = space->contact_listener->on_contact_added,
                        .event = event
                    };
                    nvArray_add(space->queued_contact_events, &queued_event);
                }
            }
        }
    }

    NV_TRACY_ZONE_END;
}

void nv_narrow_phase(nvSpace *space) {
    NV_TRACY_ZONE_START;

    size_t n_range = space->broadphase_pairs->size;
    if (n_range == 0) {
        NV_TRACY_ZONE_END;
        return;
    }

    nvPrecisionTimer timer;

    for (size_t i = 0; i < space->nph_scratch.worker_candidates->size; i++) {
        nvArray *cand_arr = space->nph_scratch.worker_candidates->data[i];
        nvArray_clear(cand_arr);
    }

    /* Serial brach */

    if (
        !space->multithreading ||
        space->worker_count <= 1 ||
        n_range < NV_PARALLEL_NPH_THRESHOLD
    ) {
        NV_PROFILER_START(timer);

        nvArray *candidates = space->nph_scratch.worker_candidates->data[0];

        nvNarrowPhaseRange range = {
            .space = space,
            .begin = 0,
            .end = n_range,
            .candidates = candidates
        };

        nv_narrow_phase_range(&range);
        NV_PROFILER_STOP(timer, space->profiler.narrowphase_contact);

        NV_PROFILER_START(timer);
        nv_narrow_phase_commit(space, candidates);
        NV_PROFILER_STOP(timer, space->profiler.narrowphase_commit);

        NV_TRACY_ZONE_END;
        return;
    }


    /* Parallel branch */

    NV_PROFILER_START(timer);

    size_t workers = space->worker_count;
    size_t chunk_width = n_range / workers;

    nvNarrowPhaseRange *ranges = space->nph_scratch.ranges;
    nvArray **worker_candidates = (nvArray **)space->nph_scratch.worker_candidates->data;

    for (size_t i = 0; i < workers; i++) {
        size_t begin = chunk_width * i;
        size_t end = (i == workers - 1) ? n_range : (begin + chunk_width);

        ranges[i] = (nvNarrowPhaseRange){
            .space = space,
            .begin = begin,
            .end = end,
            .candidates = worker_candidates[i]
        };
        nvScheduler_submit(space->scheduler, nv_narrow_phase_range, &ranges[i]);
    }

    nvScheduler_wait_idle(space->scheduler);

    NV_PROFILER_STOP(timer, space->profiler.narrowphase_contact);


    NV_PROFILER_START(timer);

        for (size_t i = 0; i < workers; i++) {
            nv_narrow_phase_commit(space, worker_candidates[i]);
        }

    NV_PROFILER_STOP(timer, space->profiler.narrowphase_commit);

    NV_TRACY_ZONE_END;
}
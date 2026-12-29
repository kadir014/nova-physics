/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include <stdlib.h>
#include "novaphysics/internal.h"
#include "novaphysics/body.h"
#include "novaphysics/core/refarray.h"
#include "novaphysics/math.h"
#include "novaphysics/aabb.h"
#include "novaphysics/constants.h"
#include "novaphysics/space.h"


/**
 * @file body.c
 *
 * @brief Rigid body implementation.
 */


// Skip non-dynamic bodies
#define _NV_ONLY_DYNAMIC {if ((body)->type != nvRigidBodyType_DYNAMIC) return;}
#define _NV_ONLY_DYNAMIC0 {if ((body)->type != nvRigidBodyType_DYNAMIC) return 0;}


nvRigidBody *nvRigidBody_new(nvRigidBodyInitializer init) {
    nvRigidBody *body = NV_NEW(nvRigidBody);
    NV_MEM_CHECK(body);

    body->user_data = init.user_data;

    body->space = NULL;

    body->type = init.type;

    body->shapes = nvRefArray_new();
    if (!body->shapes) {
        NV_FREE(body);
        return NULL;
    }

    body->origin = init.position;
    body->position = init.position;
    body->angle = init.angle;

    body->linear_velocity = init.linear_velocity;
    body->angular_velocity = init.angular_velocity;

    body->linear_damping_scale = 1.0f;
    body->angular_damping_scale = 1.0f;

    body->force = nvVector2_zero;
    body->torque = 0.0f;

    body->gravity_scale = 1.0f;
    body->com = nvVector2_zero;
    body->rotated_com_cache = nvVector2_zero;

    body->material = init.material;

    body->collision_filter = nvCollisionFilter_default;

    body->cache_aabb = false;
    body->cached_aabb = (nvAABB){0.0f, 0.0f, 0.0f, 0.0f};

    // To-be-initialized by space
    body->id = 0;
    body->mass = 0.0f;
    body->invmass = 0.0f;
    body->inertia = 0.0f;
    body->invinertia = 0.0f;

    return body;
}

void nvRigidBody_free(nvRigidBody *body) {
    if (!body) return;

    for (size_t i = 0; i < body->shapes->size; i++) {
        nvShape_free(body->shapes->data[i]);
    }
    nvRefArray_free(body->shapes);

    NV_FREE(body);
}

static int nvRigidBody_accumulate_mass(nvRigidBody *body) {
    body->mass = 0.0f;
    body->invmass = 0.0f;
    body->inertia = 0.0f;
    body->invinertia = 0.0f;

    _NV_ONLY_DYNAMIC0;

    // Accumulate mass information from shapes

    nvVector2 local_com = nvVector2_zero;
    for (size_t i = 0; i < body->shapes->size; i++) {
        nvShape *shape = body->shapes->data[i];

        nvShapeMassInfo mass_info = nvShape_calculate_mass(shape, body->material.density);

        body->mass += mass_info.mass;
        body->inertia += mass_info.inertia;
        local_com = nvVector2_add(local_com, nvVector2_mul(mass_info.center, mass_info.mass));
    }

    if (body->mass == 0.0f) {
        nv_set_error("Dynamic bodies can't have 0 mass.");
        return 1;
    }

    // Calculate center of mass and center the inertia

    body->invmass = 1.0f / body->mass;
    local_com = nvVector2_mul(local_com, body->invmass);

    body->inertia -= body->mass * nvVector2_dot(local_com, local_com);

    if (body->inertia <= 0.0f) {
        nv_set_error("Invalid mass.");
        return 1;
    }
    body->invinertia = 1.0f / body->inertia;

    body->com = local_com;
    body->rotated_com_cached = false; // update the cached value here
    body->position = nvVector2_add(nvRigidBody_get_rotated_local_com(body), body->origin);

    return 0;
}

void nvRigidBody_set_user_data(nvRigidBody *body, void *data) {
    body->user_data = data;
}

void *nvRigidBody_get_user_data(const nvRigidBody *body) {
    return body->user_data;
}

nvSpace *nvRigidBody_get_space(const nvRigidBody *body) {
    return body->space;
}

nv_uint32 nvRigidBody_get_id(const nvRigidBody *body) {
    if (!body) return 0;
    return body->id;
}

int nvRigidBody_set_type(nvRigidBody *body, nvRigidBodyType type) {
    nvRigidBodyType old_type = body->type;
    body->type = type;

    // If the body was static from start the mass info might have not been calculated
    if (old_type == nvRigidBodyType_STATIC && type == nvRigidBodyType_DYNAMIC)
        return nvRigidBody_accumulate_mass(body);

    return 0;
}

nvRigidBodyType nvRigidBody_get_type(const nvRigidBody *body) {
    return body->type;
}

void nvRigidBody_set_position(nvRigidBody *body, nvVector2 new_position) {
    body->position = new_position;
    body->origin = nvVector2_add(nvVector2_rotate(body->com, body->angle), body->position);
    body->cache_aabb = false;

    nvShape *shape = NULL;
    size_t shape_i = 0;
    while (nvRigidBody_iter_shapes(body, &shape, &shape_i)) {
        shape->aabb_cache = false;
        shape->xform_cache = false;
    }
}

nvVector2 nvRigidBody_get_position(const nvRigidBody *body) {
    return body->position;
}

void nvRigidBody_set_angle(nvRigidBody *body, nv_float new_angle) {
    body->angle = new_angle;
    body->origin = nvVector2_add(nvVector2_rotate(body->com, body->angle), body->position);
    body->cache_aabb = false;

    nvShape *shape = NULL;
    size_t shape_i = 0;
    while (nvRigidBody_iter_shapes(body, &shape, &shape_i)) {
        shape->aabb_cache = false;
        shape->xform_cache = false;
    }
}

nv_float nvRigidBody_get_angle(const nvRigidBody *body) {
    return body->angle;
}

void nvRigidBody_set_linear_velocity(nvRigidBody *body, nvVector2 new_velocity) {
    body->linear_velocity = new_velocity;
}

nvVector2 nvRigidBody_get_linear_velocity(const nvRigidBody *body) {
    return body->linear_velocity;
}

void nvRigidBody_set_angular_velocity(nvRigidBody *body, nv_float new_velocity) {
    body->angular_velocity = new_velocity;
}

nv_float nvRigidBody_get_angular_velocity(const nvRigidBody *body) {
    return body->angular_velocity;
}

void nvRigidBody_set_linear_damping_scale(nvRigidBody *body, nv_float scale) {
    body->linear_damping_scale = scale;
}

nv_float nvRigidBody_get_linear_damping_scale(const nvRigidBody *body) {
    return body->linear_damping_scale;
}

void nvRigidBody_set_angular_damping_scale(nvRigidBody *body, nv_float scale) {
    body->angular_damping_scale = scale;
}

nv_float nvRigidBody_get_angular_damping_scale(const nvRigidBody *body) {
    return body->angular_damping_scale;
}

void nvRigidBody_set_gravity_scale(nvRigidBody *body, nv_float scale) {
    body->gravity_scale = scale;
}

nv_float nvRigidBody_get_gravity_scale(const nvRigidBody *body) {
    return body->gravity_scale;
}

void nvRigidBody_set_material(nvRigidBody *body, nvMaterial material) {
    body->material = material;
    nvRigidBody_accumulate_mass(body);
}

nvMaterial nvRigidBody_get_material(const nvRigidBody *body) {
    return body->material;
}

int nvRigidBody_set_mass(nvRigidBody *body, nv_float mass) {
    _NV_ONLY_DYNAMIC0;

    if (mass == 0.0f) {
        nv_set_error("Can't set mass of a dynamic body to 0. Use a static body instead.");
        return 1;
    }

    if (!isfinite(mass) || mass < 0.0f) {
        nv_set_error("Invalid mass.");
        return 1;
    }

    body->mass = mass;
    body->invmass = 1.0f / body->mass;

    // TODO: Recalculate inertia from shapes with updated mass?

    return 0;
}

nv_float nvRigidBody_get_mass(const nvRigidBody *body) {
    return body->mass;
}

void nvRigidBody_set_inertia(nvRigidBody *body, nv_float inertia) {
    _NV_ONLY_DYNAMIC;

    if (!isfinite(inertia)) return;

    if (inertia == 0.0f) {
        body->inertia = 0.0f;
        body->invinertia = 0.0f;
    }
    else {
        body->inertia = inertia;
        body->invinertia = 1.0f / inertia;
    }
}

nv_float nvRigidBody_get_inertia(const nvRigidBody *body) {
    return body->inertia;
}

void nvRigidBody_set_collision_filter(nvRigidBody *body, nvCollisionFilter filter) {
    body->collision_filter = filter;
}

nvCollisionFilter nvRigidBody_get_collision_filter(const nvRigidBody *body) {
    return body->collision_filter;
}

static int nvRigidBody_add_proxy(nvRigidBody *body, nvShape *shape) {
    if (!body->space) return 0;
    nvSpace *space = body->space;

    nvBVHProxy proxy = {
        .aabb = nvShape_get_aabb(shape, nvRigidBody_get_local_transform(body)),
        .centroid = nvVector2_zero,
        .body = body,
        .shape = shape
    };

    if (nvArray_add(space->proxies, &proxy))
        return 1;

    // Reset caches in case the shape was added in an event or mid-step.
    shape->aabb_cache = false;
    shape->xform_cache = false;

    if (nvSpace_resize_bvh(space))
        return 1;

    return 0;
}

static int nvRigidBody_remove_proxy(nvRigidBody *body, nvShape *shape) {
    if (!body->space) return 0;
    nvSpace *space = body->space;

    for (size_t i = space->proxies->size; i-- > 0;) {
        nvBVHProxy *proxy = NV_ARRAY_PTR_AT(space->proxies, i, nvBVHProxy);

        if (proxy->body->id == body->id && proxy->shape->id == shape->id) {
            if (!nvArray_pop(space->proxies, i))
                return 1;
        }
    }

    if (nvSpace_resize_bvh(space))
        return 1;

    return 0;

}

int nvRigidBody_add_shape(nvRigidBody *body, nvShape *shape) {
    for (size_t i = 0; i < body->shapes->size; i++) {
        nvShape *shape_b = body->shapes->data[i];

        if (shape->id == shape_b->id) {
            nv_set_error("Can't add same shape to same body more than once.");
            return 4;
        }
    }

    if (nvRigidBody_add_proxy(body, shape)) return 3;

    if (nvRefArray_add(body->shapes, shape)) {
        nvRigidBody_remove_proxy(body, shape);
        return 1;
    }

    if (nvRigidBody_accumulate_mass(body)) return 2;

    body->cache_aabb = false;

    return 0;
}

int nvRigidBody_add_shape_rebuild(nvRigidBody *body, nvShape *shape) {
    int ret = nvRigidBody_add_shape(body, shape);
    if (ret != 0) return ret;

    if (body->space) {
        nv_broadphase_build_BVH(body->space);
    }

    return 0;
}

int nvRigidBody_remove_shape(nvRigidBody *body, nvShape *shape) {
    // Remove contacts before removing the actual shape from body.
    if (body->space) {
        nvSpace *space = body->space;

        void *contact_v;
        size_t contact_i = 0;
        while (nvHashMap_iter(space->contacts, &contact_i, &contact_v)) {
            nvPersistentContactPair *pcp = contact_v;

            for (size_t i = 0; i < body->shapes->size; i++) {
                nvShape *shape = body->shapes->data[i];

                if (
                    (pcp->body_a->id == body->id && shape->id == pcp->shape_a->id) ||
                    (pcp->body_b->id == body->id && shape->id == pcp->shape_b->id)
                ) {
                    nvPersistentContactPair_remove(space, pcp);

                    // Hashmap altered, reset iteration index
                    contact_i = 0;
                    break;
                }
            }
        }
    }

    if (nvRefArray_remove(body->shapes, shape) == NV_INVALID_INDEX_Z) return 1;

    if (nvRigidBody_accumulate_mass(body)) return 2;

    if (nvRigidBody_remove_proxy(body, shape)) return 3;

    body->cache_aabb = false;

    if (body->space) {
        nv_broadphase_BVH(body->space);
        // TODO: Same TODO as nvSpace_remove_rigidbody, should broadphase_finalize be here?
    }

    return 0;
}

nv_bool nvRigidBody_iter_shapes(nvRigidBody *body, nvShape **shape, size_t *index) {
    if (!body || !shape || !index) {
        return false;
    }

    if (body->shapes->size == 0) {
        *shape = NULL;
        *index = 0;
        return false;
    }

    if (*index >= body->shapes->size) {
        return false;
    }

    *shape = body->shapes->data[(*index)++];

    return true;
}

void nvRigidBody_apply_force(nvRigidBody *body, nvVector2 force) {
    _NV_ONLY_DYNAMIC;

    body->force = nvVector2_add(body->force, force);
}

void nvRigidBody_apply_force_at(
    nvRigidBody *body,
    nvVector2 force,
    nvVector2 position
) {
    _NV_ONLY_DYNAMIC;

    body->force = nvVector2_add(body->force, force);
    body->torque += nvVector2_cross(position, force);
}

void nvRigidBody_apply_torque(nvRigidBody *body, nv_float torque) {
    _NV_ONLY_DYNAMIC;

    body->torque += torque;
}

void nvRigidBody_apply_impulse(
    nvRigidBody *body,
    nvVector2 impulse,
    nvVector2 position
) {
    _NV_ONLY_DYNAMIC;

    /*
        v -= J * (1/M)
        w -= rᴾ ⨯ J * (1/I)
    */

    body->linear_velocity = nvVector2_add(
        body->linear_velocity, nvVector2_mul(impulse, body->invmass));

    body->angular_velocity += nvVector2_cross(position, impulse) * body->invinertia;
}

void nvRigidBody_reset_velocities(nvRigidBody *body) {
    nvRigidBody_set_linear_velocity(body, nvVector2_zero);
    nvRigidBody_set_angular_velocity(body, 0.0f);
    body->force = nvVector2_zero;
    body->torque = 0.0;
}

nv_float nvRigidBody_get_linear_kinetic_energy(const nvRigidBody *body) {
    // 1/2 * M * v²
    return 0.5f * body->mass * nvVector2_len2(body->linear_velocity);
}

nv_float nvRigidBody_get_rotational_kinetic_energy(const nvRigidBody *body) {
    // 1/2 * I * ω²
    return 0.5f * body->inertia * (body->angular_velocity * body->angular_velocity);
}

nv_float nvRigidBody_get_total_kinetic_energy(const nvRigidBody *body) {
    // Ktotal = Klin + Krot = 1/2 * M * v² + 1/2 * I * ω²
    return (
        0.5f * body->mass * nvVector2_len2(body->linear_velocity) +
        0.5f * body->inertia * (body->angular_velocity * body->angular_velocity)
    );

}

nvTransform nvRigidBody_get_local_transform(const nvRigidBody *body) {
    return (nvTransform){body->origin, body->angle};
}

void nvRigidBody_integrate_accelerations(
    nvRigidBody *body,
    nvVector2 gravity,
    nv_float dt
) {
    if (body->type == nvRigidBodyType_STATIC) {
        nvRigidBody_reset_velocities(body);
        return;
    }
    NV_TRACY_ZONE_START;

    // Semi-Implicit Euler Integration

    /*
        Integrate linear acceleration

        a = F * (1/M) + g
        v = a * Δt
    */
    nvVector2 linear_acceleration = nvVector2_add(
        nvVector2_mul(body->force, body->invmass),
        nvVector2_mul(gravity, body->gravity_scale)
    );

    body->linear_velocity = nvVector2_add(
        body->linear_velocity, nvVector2_mul(linear_acceleration, dt)
    );

    /*
        Integrate angular acceleration

        α = T * (1/I)
        ω = α * Δt
    */
    nv_float angular_acceleration = body->torque * body->invinertia;
    body->angular_velocity += angular_acceleration * dt;

    // Reset force accumulators
    body->force = nvVector2_zero;
    body->torque = 0.0f;

    /*
        Apply damping

        v(t + Δt) = v(t) * exp(-c * Δt)

        Pade approximation idea from Box2D
        exp(-c * Δt) ~= 1 / (1 + c * Δt)
    */
    nv_float vc = body->linear_damping_scale * body->space->settings.linear_damping;
    nv_float ac = body->angular_damping_scale * body->space->settings.angular_damping;
    nv_float kv = 1.0f / (1.0f + vc * dt);
    nv_float ka = 1.0f / (1.0f + ac * dt);
    body->linear_velocity = nvVector2_mul(body->linear_velocity, kv);
    body->angular_velocity *= ka;

    NV_TRACY_ZONE_END;
}

void nvRigidBody_integrate_velocities(nvRigidBody *body, nv_float dt) {
    if (body->type == nvRigidBodyType_STATIC) {
        nvRigidBody_reset_velocities(body);
        return;
    }
    NV_TRACY_ZONE_START;

    // Semi-Implicit Euler Integration

    /*
        Integrate linear velocity

        x = v * Δt
    */
    body->position = nvVector2_add(body->position, nvVector2_mul(body->linear_velocity, dt));

    /*
        Integrate angular velocity

        θ = ω * Δt
    */
    body->angle += body->angular_velocity * dt;

    NV_TRACY_ZONE_END;
}

size_t nvRigidBody_total_memory_used(nvRigidBody *body) {
    size_t size = 0;
    if (!body) return size;

    // nvRigidBody
    size += sizeof(nvRigidBody);

    // nvRigidBody->shapes
    size += nvRefArray_total_memory_used(body->shapes);

    // Each shape
    nvShape *shape;
    size_t shape_iter = 0;
    while (nvRigidBody_iter_shapes(body, &shape, &shape_iter)) {
        size += nvShape_total_memory_used(shape);
    }

    return size;
}
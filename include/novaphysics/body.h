/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_BODY_H
#define NOVAPHYSICS_BODY_H

#include "novaphysics/internal.h"
#include "novaphysics/core/refarray.h"
#include "novaphysics/vector.h"
#include "novaphysics/aabb.h"
#include "novaphysics/material.h"
#include "novaphysics/math.h"
#include "novaphysics/shape.h"


/**
 * @file body.h
 * 
 * @brief Rigid body implementation.
 */


/**
 * @brief Rigid body type enumerator.
 */
typedef enum {
    nvRigidBodyType_STATIC, /**< Static bodies do not get affected or moved by any force in the simulation.
                            They behave like they have infinite mass.
                            Generally all terrain and ground objects are static bodies in games. */

    nvRigidBodyType_DYNAMIC /**< Dynamic bodies interact with all the other objects in the space and
                            are effected by all forces, gravity and collisions in the simulation.
                            Their mass is calculated automatically from the collision shapes, and unless you know what you're doing,
                            it's not recommended to change their mass manually.
                            
                            However, if you want a dynamic body that can't rotate,
                            you can set it's inertia to 0. */
} nvRigidBodyType;


/**
 * @brief Rigid body struct.
 * 
 * A rigid body is a non deformable object with mass in space. It can be affected
 * by various forces and constraints depending on its type.
 * 
 * Few things to consider to keep the simulation accurate and stable:
 *  - If you want to move bodies in space, applying forces may be a better solution
 *    than changing velocities directly. Changing transforms (positions and angles)
 *    basically means teleporting them around so you should avoid it unless you
 *    know what you are doing.
 *  - In order to not lose floating point precision, it's best to not variate
 *    sizes of dynamic bodies too much and choose good scales. Please read
 *    :doc:`gettings_started/units.rst` for a thorough explanation.
 */
typedef struct {
    /*
        Private members
    */
    nv_bool cache_aabb;
    nvAABB cached_aabb;

    // Accumulated forces
    nvVector2 force;
    nv_float torque;

    // Inverse masses
    nv_float invmass;
    nv_float invinertia;

    nvVector2 origin; /**< Origin for body's local space. */
    nvVector2 com; /**< Center of mass in local space.. */
    nvVector2 rotated_com_cache;
    nv_bool rotated_com_cached;

    /*
        Public members (setters & getters)
    */
    void *user_data;

    struct nvSpace *space;

    nv_uint32 id;

    nvRigidBodyType type;

    nvRefArray *shapes;

    nvVector2 position;
    nv_float angle;

    nvVector2 linear_velocity;
    nv_float angular_velocity;

    nv_float linear_damping_scale;
    nv_float angular_damping_scale;

    nv_float gravity_scale;
    
    nvMaterial material;

    nv_float mass;
    nv_float inertia;

    nvCollisionFilter collision_filter;
} nvRigidBody;


/**
 * @brief Rigid body initializer information.
 * 
 * This struct holds basic information for initializing bodies and can be reused
 * for multiple bodies.
 */
typedef struct {
    nvRigidBodyType type;
    nvVector2 position;
    nv_float angle;
    nvVector2 linear_velocity;
    nv_float angular_velocity;
    nvMaterial material;
    void *user_data;
} nvRigidBodyInitializer;

static const nvRigidBodyInitializer nvRigidBodyInitializer_default = {
    // It sucks that MSVC doesn't allow designated initializers here
    nvRigidBodyType_STATIC,
    {0.0f, 0.0f},
    0.0f,
    {0.0f, 0.0f},
    0.0f,
    {1.0f, 0.1f, 0.4f},
    NULL
};


/**
 * @brief Create a new body.
 * 
 * When you add the rigid body to a space, space is responsible for the memory management.
 * When you call @ref nvSpace_free it releases all resources it has.
 * But if you removed the body or never added it in the first place, you have to
 * manage the memory.
 * Same thing applies to shapes, if you didn't attach a shape to a body you have to
 * free it yourself.
 * 
 * @param init Initializer info
 * @return `NULL` on error. Use @ref nv_get_error to get more information.
 */
nvRigidBody *nvRigidBody_new(nvRigidBodyInitializer init);

/**
 * @brief Free body.
 * 
 * It's safe to pass `NULL` to this function.
 * 
 * This also frees all shapes bound to this body.
 * 
 * @param body Body to free
 */
void nvRigidBody_free(nvRigidBody *body);

/**
 * @brief Set user data.
 * 
 * @param body Body
 * @param data Void pointer to user data
 */
void nvRigidBody_set_user_data(nvRigidBody *body, void *data);

/**
 * @brief Get user data.
 * 
 * @param body Body
 * @return void *
 */
void *nvRigidBody_get_user_data(const nvRigidBody *body);

/**
 * @brief Get the space instance body belongs to.
 * 
 * @param body Body
 * @return nvSpace *
 */
struct nvSpace *nvRigidBody_get_space(const nvRigidBody *body);

/**
 * @brief Get unique identity number of the body.
 * 
 * Return 0 if NULL is passed.
 * 
 * @param body 
 * @return nv_uint32
 */
nv_uint32 nvRigidBody_get_id(const nvRigidBody *body);

/**
 * @brief Set motion type of the body.
 * 
 * Returns non-zero on error. Use @ref nv_get_error to get more information.
 * 
 * @param body Body
 * @param type Type
 */
int nvRigidBody_set_type(nvRigidBody *body, nvRigidBodyType type);

/**
 * @brief Get motion type of the body.
 * 
 * @param body Body
 * @return nvRigidBodyType 
 */
nvRigidBodyType nvRigidBody_get_type(const nvRigidBody *body);

/**
 * @brief Set position (center of mass) of body in space.
 * 
 * @param body Body
 * @param new_position New position vector 
 */
void nvRigidBody_set_position(nvRigidBody *body, nvVector2 new_position);

/**
 * @brief Get position (center of mass) of body in space.
 * 
 * @param body Body
 * @return nvVector2 Position vector
 */
nvVector2 nvRigidBody_get_position(const nvRigidBody *body);

/**
 * @brief Set angle (rotation) of body in radians.
 * 
 * If you want to rotate dynamic bodies in a physically accurate manner, applying
 * torques should be the preferred approach.
 * See @ref nvRigidBody_apply_torque
 * 
 * @param body 
 * @param new_angle 
 */
void nvRigidBody_set_angle(nvRigidBody *body, nv_float new_angle);

/**
 * @brief Get angle (rotation) of body in radians.
 * 
 * @param body 
 * @return nv_float 
 */
nv_float nvRigidBody_get_angle(const nvRigidBody *body);

/**
 * @brief Set linear velocity of body.
 * 
 * @param body Body
 * @param new_position New velocity vector
 */
void nvRigidBody_set_linear_velocity(nvRigidBody *body, nvVector2 new_velocity);

/**
 * @brief Get linear velocity of body.
 * 
 * @param body Body
 * @return nvVector2 Velocity vector 
 */
nvVector2 nvRigidBody_get_linear_velocity(const nvRigidBody *body);

/**
 * @brief Set angular velocity of body.
 * 
 * If you want to rotate dynamic bodies in a physically accurate manner, applying
 * torques should be the preferred approach.
 * See @ref nvRigidBody_apply_torque
 * 
 * @param body Body
 * @param new_velocity New velocity 
 */
void nvRigidBody_set_angular_velocity(nvRigidBody *body, nv_float new_velocity);

/**
 * @brief Get angular velocity of body.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_angular_velocity(const nvRigidBody *body);

/**
 * @brief Set body's linear velocity damping factor.
 * 
 * The default value 1.0 (100%) means the velocity damping applied to body is not affected.
 * 
 * @param body Body
 * @param scale Scaling factor
 */
void nvRigidBody_set_linear_damping_scale(nvRigidBody *body, nv_float scale);

/**
 * @brief Get body's linear velocity damping factor.
 * 
 * The default value 1.0 (100%) means the velocity damping applied to body is not affected.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_linear_damping_scale(const nvRigidBody *body);

/**
 * @brief Set body's angular velocity damping factor.
 * 
 * The default value 1.0 (100%) means the velocity damping applied to body is not affected.
 * 
 * @param body Body
 * @param scale Scaling factor
 */
void nvRigidBody_set_angular_damping_scale(nvRigidBody *body, nv_float scale);

/**
 * @brief Get body's angular velocity damping factor.
 * 
 * The default value 1.0 (100%) means the velocity damping applied to body is not affected.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_angular_damping_scale(const nvRigidBody *body);

/**
 * @brief Set gravity scaling factor of body.
 * 
 * The default value 1.0 (100%) means the global gravity applied to body is not affected.
 * 
 * @param body Body
 * @param scale Scaling factor
 */
void nvRigidBody_set_gravity_scale(nvRigidBody *body, nv_float scale);

/**
 * @brief get gravity scaling factor of body.
 * 
 * The default value 1.0 (100%) means the global gravity applied to body is not affected.
 * 
 * @param body Body
 * @return nv_float
 */
nv_float nvRigidBody_get_gravity_scale(const nvRigidBody *body);

/**
 * @brief Set material of body.
 * 
 * @param body Body
 * @param material Material
 */
void nvRigidBody_set_material(nvRigidBody *body, nvMaterial material);

/**
 * @brief Get material of body
 * 
 * @param body Body
 * @return nvMaterial 
 */
nvMaterial nvRigidBody_get_material(const nvRigidBody *body);

/**
 * @brief Set mass of the body.
 * 
 * Ideally you wouldn't need to set mass manually because it is calculated as
 * you add shapes to the body.
 * 
 * Returns non-zero on error. Use @ref nv_get_error to get more information.
 * 
 * @note Currently this doesn't change inertia with the new mass, so use at your own risk.
 * 
 * @param body Body
 * @param mass Mass
 * @return int Status
 */
int nvRigidBody_set_mass(nvRigidBody *body, nv_float mass);

/**
 * @brief Get mass of the body.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_mass(const nvRigidBody *body);

/**
 * @brief Set inertia of the body.
 * 
 * If you want to disable rotation you can set inertia to 0.
 * 
 * @param body Body
 * @param inertia Moment of inertia
 */
void nvRigidBody_set_inertia(nvRigidBody *body, nv_float inertia);

/**
 * @brief Get inertia of the body.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_inertia(const nvRigidBody *body);

/**
 * @brief Set collision filter of body.
 * 
 * @param body Body.
 * @param filter Collision filter.
 */
void nvRigidBody_set_collision_filter(nvRigidBody *body, nvCollisionFilter filter);

/**
 * @brief Get collision filter of body.
 * 
 * @param body Body.
 * @param filter Collision filter.
 * @return nvCollisionFilter
 */
nvCollisionFilter nvRigidBody_get_collision_filter(const nvRigidBody *body);

/**
 * @brief Add a shape to the body.
 * 
 * @param body Body
 * @param shape Shape
 * @return Non-zero on error. Use @ref nv_get_error to get more information.
 */
int nvRigidBody_add_shape(nvRigidBody *body, nvShape *shape);

/**
 * @brief Add a shape to the body, then immediately rebuild the collision tree.
 * 
 * This is a SLOW process, you generally don't want this
 * if you're only initializing a scene.
 * 
 * You can consider using this if you're adding a new shape from an
 * event callback and you want changes to reflect immediately
 * without waiting for the next simulation step, or if the simulation is paused.
 * 
 * @param body Body
 * @param shape Shape
 * @return Non-zero on error. Use @ref nv_get_error to get more information. 
 */
int nvRigidBody_add_shape_rebuild(nvRigidBody *body, nvShape *shape);

/**
 * @brief Remove a shape from the body.
 * 
 * @param body Body
 * @param shape Shape
 * @return Non-zero on error. Use @ref nv_get_error to get more information.
 */
int nvRigidBody_remove_shape(nvRigidBody *body, nvShape *shape);

/**
 * @brief Iterate over this rigid body's shapes.
 * 
 * Make sure to reset the index if you alter the shapes in any way while iterating.
 * 
 * @param body Body
 * @param cons Pointer to shape
 * @param index Pointer to iteration index
 * @return nv_bool 
 */
nv_bool nvRigidBody_iter_shapes(nvRigidBody *body, nvShape **shape, size_t *index);

/**
 * @brief Apply force to body at its center of mass.
 * 
 * @param body Body to apply force on
 * @param force Force
 */
void nvRigidBody_apply_force(nvRigidBody *body, nvVector2 force);

/**
 * @brief Apply force to body at some local point.
 * 
 * @param body Body to apply force on
 * @param force Force
 * @param position Local point to apply force at
 */
void nvRigidBody_apply_force_at(
    nvRigidBody *body,
    nvVector2 force,
    nvVector2 position
);

/**
 * @brief Apply torque to body.
 * 
 * @param body Body to apply torque on
 * @param torque Torque
 */
void nvRigidBody_apply_torque(nvRigidBody *body, nv_float torque);

/**
 * @brief Apply impulse to body at some local point.
 * 
 * An impulse is a sudden change of velocity.
 * Reason of this function existing is mainly for internal use.
 * 
 * @param body Body to apply impulse on
 * @param impulse Impulse
 * @param position Local point to apply impulse at
 */
void nvRigidBody_apply_impulse(
    nvRigidBody *body,
    nvVector2 impulse,
    nvVector2 position
);

/**
 * @brief Set all velocities and forces of the body to 0.
 * 
 * @param body Body
 */
void nvRigidBody_reset_velocities(nvRigidBody *body);

/**
 * @brief Get linear kinetic energy of the body in joules.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_linear_kinetic_energy(const nvRigidBody *body);

/**
 * @brief Get rotational kinetic energy of the body in joules.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_rotational_kinetic_energy(const nvRigidBody *body);

/**
 * @brief Get total (linear + rotational) kinetic energy of the body in joules.
 * 
 * @param body Body
 * @return nv_float 
 */
nv_float nvRigidBody_get_total_kinetic_energy(const nvRigidBody *body);

/**
 * @brief Get transform for body's local space relative to world.
 * 
 * Translation of this transform is not the center of mass, it's the origin of
 * shape local space. This function is useful for transforming shapes.
 * 
 * @param body Body
 * @return nvTransform 
 */
nvTransform nvRigidBody_get_local_transform(const nvRigidBody *body);

/**
 * @brief Get & cache rotated local center of mass.
 * 
 * This function is mainly for internal purposes.
 * 
 * @param body Body
 * @return nvVector2 
 */
static inline nvVector2 nvRigidBody_get_rotated_local_com(nvRigidBody *body) {
    if (body->rotated_com_cached) {
        return body->rotated_com_cache;
    }

    body->rotated_com_cache = nvVector2_rotate(body->com, body->angle);
    body->rotated_com_cached = true;
    return body->rotated_com_cache;
}

/**
 * @brief Integrate linear & angular accelerations.
 * 
 * @param body Body
 * @param dt Time step size (delta time)
 */
void nvRigidBody_integrate_accelerations(
    nvRigidBody *body,
    nvVector2 gravity,
    nv_float dt
);

/**
 * @brief Integrate linear & angular velocities.
 * 
 * @param body Body
 * @param dt Time step size (delta time)
 */
void nvRigidBody_integrate_velocities(nvRigidBody *body, nv_float dt);

/**
 * @brief Get the total amount of memory used by this rigid body.
 * 
 * It also counts the memory of shapes owned by this body. 
 * 
 * @param body Rigid body.
 * @return Number of bytes allocated.
 */
size_t nvRigidBody_total_memory_used(nvRigidBody *body);

/**
 * @brief Get AABB (Axis-Aligned Bounding Box) of the body.
 * 
 * @param body Body
 * @return nvAABB 
 */
static inline nvAABB nvRigidBody_get_aabb(nvRigidBody *body) {
    NV_TRACY_ZONE_START;

    if (body->cache_aabb) {
        NV_TRACY_ZONE_END;
        return body->cached_aabb;
    }

    if (body->shapes->size == 0) {
        // Do not cache yet?
        // body->cached_aabb = (nvAABB){0.0f, 0.0f, 0.0f, 0.0f};
        NV_TRACY_ZONE_END;
        return (nvAABB){0.0f, 0.0f, 0.0f, 0.0f};
    }

    nvTransform xform = nvRigidBody_get_local_transform(body);
    nvAABB total_aabb = nvShape_get_aabb(body->shapes->data[0], xform);
    for (size_t i = 1; i < body->shapes->size; i++) {
        total_aabb = nvAABB_merge(total_aabb, nvShape_get_aabb(body->shapes->data[i], xform));
    }

    body->cache_aabb = true;
    body->cached_aabb = total_aabb;

    NV_TRACY_ZONE_END;
    return total_aabb;
}


#endif
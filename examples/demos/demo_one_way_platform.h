/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


nv_bool OneWayPlatform_presolve_callback(
    nvSpace *space,
    nvPersistentContactPair *pcp,
    void *user_arg
) {
    // Skip dynamic - dynamic collisions
    if (
        nvRigidBody_get_type(pcp->body_a) == nvRigidBodyType_DYNAMIC &&
        nvRigidBody_get_type(pcp->body_b) == nvRigidBodyType_DYNAMIC
    )
        return true;

    // Get the player and platform
    nvRigidBody *player;
    nvRigidBody *platform;
    if (nvRigidBody_get_type(pcp->body_a) == nvRigidBodyType_STATIC) {
        platform = pcp->body_a;
        player = pcp->body_b;
    }
    else {
        platform = pcp->body_b;
        player = pcp->body_a;
    }
    
    // This is not the player and platform pair we want
    if (
        nvRigidBody_get_collision_filter(player).mask != 0b10 ||
        nvRigidBody_get_collision_filter(platform).category != 0b10
    )
        return true;

    // Now that we finally validated the bodies, we can implement passthrough dynamic

    // Only allow collision to be resolved when the player is moving down
    if (nvRigidBody_get_linear_velocity(player).y > 0.0f)
        return true;
    else
        return false;
}

void OneWayPlatform_setup(ExampleContext *example) {
    nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
    body_init.position = NV_VECTOR2(64.0f, 30.0f);
    nvRigidBody *ground = nvRigidBody_new(body_init);
    nvShape *ground_shape = nvBoxShape_new(90.0f, 5.0f, nvVector2_zero);
    nvRigidBody_add_shape(ground, ground_shape);
    nvSpace_add_rigidbody(example->space, ground);


    body_init.position = NV_VECTOR2(64.0f, 10.0f);
    nvRigidBody *platform = nvRigidBody_new(body_init);
    nvRigidBody_add_shape(platform, nvBoxShape_new(20.0f, 1.0f, nvVector2_zero));
    nvSpace_add_rigidbody(example->space, platform);

    nvCollisionFilter filter = nvRigidBody_get_collision_filter(platform);
    filter.category = 0b10;
    nvRigidBody_set_collision_filter(platform, filter);


    body_init.type = nvRigidBodyType_DYNAMIC;
    body_init.position = NV_VECTOR2(64.0f, 26.0f);
    nvRigidBody *box = nvRigidBody_new(body_init);
    nvRigidBody_add_shape(box, nvBoxShape_new(2.0, 2.0f, nvVector2_zero));
    nvSpace_add_rigidbody(example->space, box);

    filter = nvRigidBody_get_collision_filter(box);
    filter.mask = 0b10;
    nvRigidBody_set_collision_filter(box, filter);


    nvSolverListener listener = {
        .presolve=OneWayPlatform_presolve_callback,
        .postsolve=NULL
    };

    nvSpace_set_solver_listener(example->space, listener, NULL);
}

void OneWayPlatform_update(ExampleContext *example) {}
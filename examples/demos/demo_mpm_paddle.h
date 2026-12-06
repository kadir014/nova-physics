/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


void MPMPaddle_setup(ExampleContext *example) {
    nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
    body_init.type = nvRigidBodyType_DYNAMIC;
    body_init.position = NV_VECTOR2(50.0f, 50.0f);
    nvRigidBody *body = nvRigidBody_new(body_init);

    nvShape *shape = nvRectShape_new(75.0f, 2.0f, nvVector2_zero);
    nvRigidBody_add_shape(body, shape);

    nvSpace_add_rigidbody(example->space, body);


    nvHingeConstraintInitializer cons_init = nvHingeConstraintInitializer_default;
    cons_init.a = NULL;
    cons_init.b = body;
    cons_init.anchor = NV_VECTOR2(50.0f, 50.0f);
    cons_init.enable_limits = false;
    nvConstraint *hinge_cons = nvHingeConstraint_new(cons_init);
    nvSpace_add_constraint(example->space, hinge_cons);


    #ifdef NV_MPM_EXTENSION
        for (int y = 0; y < 30; y++) {
            for (int x = 0; x < 50; x++) {
                nvMPMSpace_add_fluid_particle(
                    example->mpm,
                    NV_VECTOR2(
                        (nv_float)x * (example->mpm->cell_size * 0.5f) + 15.0f,
                        (nv_float)y * (example->mpm->cell_size * 0.5f) + 4.0f
                    ),
                    nvVector2_zero,
                    1.0f * example->mpm->cell_size * example->mpm->cell_size,
                    4.0f, // rest density
                    0.0f, // viscosity
                    200.0f, // tait stiffness
                    7.0f, // tait power
                    1.0f, // affine conservation
                    false,
                    0
                );
            }
        }
        nvMPMSolver_calculate_volume(example->mpm);
    #endif
}

void MPMPaddle_update(ExampleContext *example) {
    if (example->space->bodies->size == 0) return;
    nvRigidBody *paddle = example->space->bodies->data[0];

    nv_float w = nvRigidBody_get_angular_velocity(paddle);
    if (w < 3.0f) {
        nv_float remaining = 3.0 - w;
        nvRigidBody_set_angular_velocity(paddle, w + remaining);
    }
}
/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


void MPMUTube_setup(ExampleContext *example) {
    nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
    body_init.type = nvRigidBodyType_STATIC;
    body_init.position = NV_VECTOR2(50.0f, 50.0f);
    body_init.material.friction = 0.0f;
    nvRigidBody *utube = nvRigidBody_new(body_init);

    nv_float width = 85.0f;
    nv_float height = 100.0f;
    nv_float thickness = 5.0f;
    nv_float gap = 5.0f;
    nvRigidBody_add_shape(utube, nvBoxShape_new(width, thickness, NV_VECTOR2(0.0f, height*0.5f-thickness*0.5f)));
    nvRigidBody_add_shape(utube, nvBoxShape_new(thickness, height, NV_VECTOR2(-width*0.5f+thickness*0.5f, 0.0f)));
    nvRigidBody_add_shape(utube, nvBoxShape_new(thickness, height, NV_VECTOR2(width*0.5f-thickness*0.5f, 0.0f)));
    nvRigidBody_add_shape(utube, nvBoxShape_new(thickness, height-thickness-gap, NV_VECTOR2(0.0f, -thickness*0.5f-gap*0.5f)));

    nvSpace_add_rigidbody(example->space, utube);


    body_init.type = nvRigidBodyType_DYNAMIC;
    body_init.position = NV_VECTOR2((width - thickness * 3.0f) * 0.5f - thickness, 50.0f-height*0.5f+thickness*0.5f);
    nvRigidBody *lid = nvRigidBody_new(body_init);
    nvRigidBody_set_gravity_scale(lid, 0.0f);
    nvRigidBody_add_shape(lid, nvBoxShape_new((width - thickness * 3.0f) * 0.5f, thickness * 3.0f, nvVector2_zero));
    nvRigidBody_set_inertia(lid, 0.0f);
    nvSpace_add_rigidbody(example->space, lid);


    #ifdef NV_MPM_EXTENSION
        for (int y = 150; y > 0; y--) {
            for (int x = 0; x < 70; x++) {
                nv_float rand_offset = 0.075f;

                // 2.0 -> h * 1
                // 4.0 -> h * 0.5
                // h = spacing
                nv_float density = 4.0f;
                nv_float h = example->mpm->cell_size / (density * 0.5f);

                nvMPMSpace_add_fluid_particle(
                    example->mpm,
                    NV_VECTOR2(
                        50.0f - width * 0.5f + thickness + (nv_float)x * h,
                        50.0f + height * 0.5f - thickness - (nv_float)y * h
                    ),
                    nvVector2_zero,
                    1.0f * example->mpm->cell_size * example->mpm->cell_size,
                    density, // rest density
                    0.0f, // viscosity
                    600.0f, // tait stiffness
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

void MPMUTube_update(ExampleContext *example) {}
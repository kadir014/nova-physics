/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


nv_bool SolverEvents_presolve_callback(
    nvSpace *space,
    nvPersistentContactPair *pcp,
    void *user_arg
) {
    printf(
        "Presolve callback for Shape#%u & Shape#%u, has %u contact points.\n",
        (unsigned int)pcp->shape_a->id,
        (unsigned int)pcp->shape_b->id,
        (unsigned int)pcp->contact_count
    );

    // Do not reject this contact pair
    return true;
}

nv_bool SolverEvents_postsolve_callback(
    nvSpace *space,
    nvPersistentContactPair *pcp,
    void *user_arg
) {
    printf(
        "Postsolve callback for Shape#%u & Shape#%u, has %u contact points.\n",
        (unsigned int)pcp->shape_a->id,
        (unsigned int)pcp->shape_b->id,
        (unsigned int)pcp->contact_count
    );

    // Get the dynamic one from the pair
    nvRigidBody *body =
        nvRigidBody_get_type(pcp->body_a) == nvRigidBodyType_STATIC ?
        pcp->body_b :
        pcp->body_a;

    // Jump
    nvRigidBody_apply_force(body, NV_VECTOR2(0.0f, -1000.0f));

    // Postsolve callback return doesn't have any effect on the simulation
    return true;
}

void SolverEvents_setup(ExampleContext *example) {
    nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
    body_init.position = NV_VECTOR2(64.0f, 30.0f);
    nvRigidBody *void_ground = nvRigidBody_new(body_init);

    nvShape *ground_shape = nvBoxShape_new(30.0f, 2.0f, nvVector2_zero);
    nvRigidBody_add_shape(void_ground, ground_shape);

    nvSpace_add_rigidbody(example->space, void_ground);


    body_init.type = nvRigidBodyType_DYNAMIC;
    body_init.position = NV_VECTOR2(64.0f, 25.0f);
    nvRigidBody *box = nvRigidBody_new(body_init);

    nvRigidBody_add_shape(box, nvBoxShape_new(2.0, 2.0f, nvVector2_zero));

    nvSpace_add_rigidbody(example->space, box);


    nvSolverListener listener = {
        .presolve=SolverEvents_presolve_callback,
        .postsolve=SolverEvents_postsolve_callback
    };

    nvSpace_set_solver_listener(example->space, listener, NULL);
}

void SolverEvents_update(ExampleContext *example) {}
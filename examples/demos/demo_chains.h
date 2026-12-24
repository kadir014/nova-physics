/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


void Chains_setup(ExampleContext *example) {
    /*
        A rope with segments connected with angle-limited hinges.
    */
    {
        nv_float segment_width = 1.0f;
        nv_float segment_height = 3.0f;
        size_t n_segments = 10;

        nv_float hinge_lower_limit = -NV_PI * 0.25f;
        nv_float hinge_upper_limit = NV_PI * 0.25f;

        nv_float start_x = 50.0f;
        nv_float start_y = 6.0f;

        // Connect first ever segment to world

        nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
        body_init.type = nvRigidBodyType_DYNAMIC;
        body_init.position = NV_VECTOR2(start_x, start_y);
        nvRigidBody *segment = nvRigidBody_new(body_init);
        nvRigidBody_add_shape(segment, nvRectShape_new(segment_width, segment_height, nvVector2_zero));
        nvSpace_add_rigidbody(example->space, segment);

        nvHingeConstraintInitializer cons_init = nvHingeConstraintInitializer_default;
        cons_init.a = NULL;
        cons_init.b = segment;
        cons_init.anchor = NV_VECTOR2(start_x, start_y - segment_height * 0.5f);
        cons_init.enable_limits = true;
        cons_init.lower_limit = hinge_lower_limit;
        cons_init.upper_limit = hinge_upper_limit;
        nvConstraint *hinge_cons = nvHingeConstraint_new(cons_init);
        nvSpace_add_constraint(example->space, hinge_cons);

        nvRigidBody *prev_segment = segment;
        for (size_t segment_i = 0; segment_i < n_segments; segment_i++) {
            nv_float pos = start_y + (nv_float)(segment_i + 1) * segment_height;
            
            nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
            body_init.type = nvRigidBodyType_DYNAMIC;
            body_init.position = NV_VECTOR2(start_x, pos);
            nvRigidBody *segment = nvRigidBody_new(body_init);
            nvRigidBody_add_shape(segment, nvRectShape_new(segment_width, segment_height, nvVector2_zero));
            nvSpace_add_rigidbody(example->space, segment);

            nvHingeConstraintInitializer cons_init = nvHingeConstraintInitializer_default;
            cons_init.a = prev_segment;
            cons_init.b = segment;
            cons_init.anchor = NV_VECTOR2(start_x, pos - segment_height * 0.5f);
            cons_init.enable_limits = true;
            cons_init.lower_limit = hinge_lower_limit;
            cons_init.upper_limit = hinge_upper_limit;
            nvConstraint *hinge_cons = nvHingeConstraint_new(cons_init);
            nvSpace_add_constraint(example->space, hinge_cons);

            nvConstraint_set_ignore_collision(hinge_cons, true);

            prev_segment = segment;
        }

        nvRigidBody_apply_force(prev_segment, NV_VECTOR2(-1000.0f, 0.0f));
    }

    /*
        A chain with nodes connected with springs (distance constraint with soft parameters).
    */
    {
        nv_float node_radius = 1.0f;
        size_t n_nodes = 10;
        nv_float link_length = 3.0f;

        nv_float spring_hertz = 7.5f;
        nv_float spring_damping = 0.05f;

        nv_float start_x = 80.0f;
        nv_float start_y = 6.0f;

        // Connect first ever segment to world

        nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
        body_init.type = nvRigidBodyType_DYNAMIC;
        body_init.position = NV_VECTOR2(start_x, start_y);
        nvRigidBody *node = nvRigidBody_new(body_init);
        nvRigidBody_add_shape(node, nvCircleShape_new(nvVector2_zero, node_radius));
        nvSpace_add_rigidbody(example->space, node);

        nvDistanceConstraintInitializer cons_init = nvDistanceConstraintInitializer_default;
        cons_init.a = NULL;
        cons_init.b = node;
        cons_init.anchor_a = NV_VECTOR2(start_x, start_y);
        cons_init.anchor_b = nvVector2_zero;
        cons_init.length = link_length;
        cons_init.soft.enabled = true;
        cons_init.soft.hertz = spring_hertz;
        cons_init.soft.damping = spring_damping;
        nvConstraint *dist_cons = nvDistanceConstraint_new(cons_init);
        nvSpace_add_constraint(example->space, dist_cons);

        nvRigidBody *prev_node = node;
        for (size_t node_i = 0; node_i < n_nodes; node_i++) {
            nv_float pos = start_y + (nv_float)(node_i + 1) * link_length * 1.0f;
            
            nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
            body_init.type = nvRigidBodyType_DYNAMIC;
            body_init.position = NV_VECTOR2(start_x, pos);
            nvRigidBody *node = nvRigidBody_new(body_init);
            nvRigidBody_add_shape(node, nvCircleShape_new(nvVector2_zero, node_radius));
            nvSpace_add_rigidbody(example->space, node);

            nvDistanceConstraintInitializer cons_init = nvDistanceConstraintInitializer_default;
            cons_init.a = prev_node;
            cons_init.b = node;
            cons_init.anchor_a = nvVector2_zero;
            cons_init.anchor_b = nvVector2_zero;
            cons_init.length = link_length;
            cons_init.soft.enabled = true;
            cons_init.soft.hertz = spring_hertz;
            cons_init.soft.damping = spring_damping;
            nvConstraint *dist_cons = nvDistanceConstraint_new(cons_init);
            nvSpace_add_constraint(example->space, dist_cons);

            nvConstraint_set_ignore_collision(dist_cons, true);

            prev_node = node;
        }

        nvRigidBody_apply_force(prev_node, NV_VECTOR2(-1000.0f, 0.0f));
    }

    /*
        A chain with nodes connected with sliding links (distance constraint with limits).
    */
    {
        nv_float node_radius = 1.0f;
        size_t n_nodes = 10;

        nv_float lower_length = 1.0f;
        nv_float upper_length = 4.0f;

        nv_float start_x = 110.0f;
        nv_float start_y = 6.0f;

        // Connect first ever segment to world

        nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
        body_init.type = nvRigidBodyType_DYNAMIC;
        body_init.position = NV_VECTOR2(start_x, start_y);
        nvRigidBody *node = nvRigidBody_new(body_init);
        nvRigidBody_add_shape(node, nvCircleShape_new(nvVector2_zero, node_radius));
        nvSpace_add_rigidbody(example->space, node);

        nvDistanceConstraintInitializer cons_init = nvDistanceConstraintInitializer_default;
        cons_init.a = NULL;
        cons_init.b = node;
        cons_init.anchor_a = NV_VECTOR2(start_x, start_y);
        cons_init.anchor_b = nvVector2_zero;
        cons_init.enable_limits = true;
        cons_init.lower_length = lower_length;
        cons_init.upper_length = upper_length;
        nvConstraint *dist_cons = nvDistanceConstraint_new(cons_init);
        nvSpace_add_constraint(example->space, dist_cons);

        nvRigidBody *prev_node = node;
        for (size_t node_i = 0; node_i < n_nodes; node_i++) {
            nv_float pos = start_y + (nv_float)(node_i + 1) * lower_length * 1.0f;
            
            nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
            body_init.type = nvRigidBodyType_DYNAMIC;
            body_init.position = NV_VECTOR2(start_x, pos);
            nvRigidBody *node = nvRigidBody_new(body_init);
            nvRigidBody_add_shape(node, nvCircleShape_new(nvVector2_zero, node_radius));
            nvSpace_add_rigidbody(example->space, node);

            nvDistanceConstraintInitializer cons_init = nvDistanceConstraintInitializer_default;
            cons_init.a = prev_node;
            cons_init.b = node;
            cons_init.anchor_a = nvVector2_zero;
            cons_init.anchor_b = nvVector2_zero;
            cons_init.enable_limits = true;
            cons_init.lower_length = lower_length;
            cons_init.upper_length = upper_length;
            nvConstraint *dist_cons = nvDistanceConstraint_new(cons_init);
            nvSpace_add_constraint(example->space, dist_cons);

            nvConstraint_set_ignore_collision(dist_cons, true);

            prev_node = node;
        }

        nvRigidBody_apply_force(prev_node, NV_VECTOR2(-1000.0f, 0.0f));
    }
}

void Chains_update(ExampleContext *example) {}
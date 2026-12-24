/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "../common.h"


nvConstraint *HingeMotorServo_mouse_servo = NULL;
nv_float HingeMotorServo_servo_hertz = 2.0f;
nv_float HingeMotorServo_servo_damping = 1.0f;
nv_float HingeMotorServo_motor_speed = 5.0f;
nv_float HingeMotorServo_motor_max_torque = 7500.0f;


void HingeMotorServo_setup(ExampleContext *example) {
    /*
        A simple arrow shaped body that uses hinge constraint servo to rotate towards the mouse.
    */
    {
        nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
        body_init.type = nvRigidBodyType_DYNAMIC;
        body_init.position = NV_VECTOR2(20.0f, 20.0f);
        nvRigidBody *body = nvRigidBody_new(body_init);

        nvShape *bar = nvRectShape_new(10.0f, 2.0f, nvVector2_zero);
        nvRigidBody_add_shape(body, bar);

        nvShape *head = nvNGonShape_new(3, 3.0f, NV_VECTOR2(6.5f, 0.0f));
        nvRigidBody_add_shape(body, head);

        nvSpace_add_rigidbody(example->space, body);


        nvHingeConstraintInitializer cons_init = nvHingeConstraintInitializer_default;
        cons_init.a = NULL;
        cons_init.b = body;
        cons_init.anchor = NV_VECTOR2(20.0f - 10.0f * 0.5, 20.0f);
        cons_init.enable_servo = true;
        // Target angle will be set in `update` function below.
        cons_init.servo_soft.enabled = true;
        cons_init.servo_soft.hertz = HingeMotorServo_servo_hertz;
        cons_init.servo_soft.damping = HingeMotorServo_servo_damping;
        nvConstraint *hinge_cons = nvHingeConstraint_new(cons_init);
        nvSpace_add_constraint(example->space, hinge_cons);

        // Set global for update function to reach
        HingeMotorServo_mouse_servo = hinge_cons;
    }

    /*
        A brick that uses hinge constraint motor to rotate at a constant rate.
    */
    {
        nvRigidBodyInitializer body_init = nvRigidBodyInitializer_default;
        body_init.type = nvRigidBodyType_DYNAMIC;
        body_init.position = NV_VECTOR2(40.0f, 20.0f);
        nvRigidBody *body = nvRigidBody_new(body_init);

        nvShape *bar = nvRectShape_new(10.0f, 2.0f, nvVector2_zero);
        nvRigidBody_add_shape(body, bar);

        nvSpace_add_rigidbody(example->space, body);


        nvHingeConstraintInitializer cons_init = nvHingeConstraintInitializer_default;
        cons_init.a = NULL;
        cons_init.b = body;
        cons_init.anchor = NV_VECTOR2(40.0f - 10.0f * 0.5, 20.0f);
        cons_init.enable_motor = true;
        cons_init.motor_target_speed = HingeMotorServo_motor_speed;
        cons_init.motor_max_torque = HingeMotorServo_motor_max_torque;
        nvConstraint *hinge_cons = nvHingeConstraint_new(cons_init);
        nvSpace_add_constraint(example->space, hinge_cons);
    }
}

void HingeMotorServo_update(ExampleContext *example) {
    nvConstraint *mouse_servo = HingeMotorServo_mouse_servo;

    nvVector2 anchor = nvHingeConstraint_get_anchor(mouse_servo);
    nvVector2 delta = nvVector2_sub(example->before_zoom, anchor);
    nv_float raw_target = nv_atan2(delta.y, delta.x);
    nv_float current_angle = nvHingeConstraint_get_angle(mouse_servo);

    // TODO: Perhaps make the shortest angle difference an implementation in hinge constraint?

    // Shortest delta in [-PI, PI)
    nv_float diff = nv_fmod(raw_target - current_angle + NV_PI, NV_TAU);
    if (diff < 0.0) diff += NV_TAU;
    diff -= NV_PI;

    nv_float continuous_target = current_angle + diff;

    nvHingeConstraint_set_servo_target_angle(mouse_servo, continuous_target);


    char display_buf[32];
    const float ratio[] = {0.35f, 0.52f, 0.13f};
    nv_bool changed = false;

    nk_layout_row_dynamic(example->ui_ctx, 16, 1);
    nk_label(example->ui_ctx, "Servo settings", NK_TEXT_LEFT);
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Hertz", NK_TEXT_LEFT);

        if (nk_slider_float(example->ui_ctx, 0.1f, &HingeMotorServo_servo_hertz, 30.0f, 0.1f))
            changed = true;
        
        sprintf(display_buf, "%3.1f", HingeMotorServo_servo_hertz);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Damping", NK_TEXT_LEFT);
    
        if (nk_slider_float(example->ui_ctx, 0.0f, &HingeMotorServo_servo_damping, 5.0f, 0.1f))
            changed = true;
        
        sprintf(display_buf, "%3.1f", HingeMotorServo_servo_damping);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }

    nk_layout_row_dynamic(example->ui_ctx, 10, 1);
    nk_spacing(example->ui_ctx, 1);

    nk_layout_row_dynamic(example->ui_ctx, 16, 1);
    nk_label(example->ui_ctx, "Motor settings", NK_TEXT_LEFT);
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Speed", NK_TEXT_LEFT);

        if (nk_slider_float(example->ui_ctx, -10.0f, &HingeMotorServo_motor_speed, 10.0f, 0.1f))
            changed = true;
        
        sprintf(display_buf, "%3.1f", HingeMotorServo_motor_speed);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }
    {
        nk_layout_row(example->ui_ctx, NK_DYNAMIC, 16, 3, ratio);

        nk_label(example->ui_ctx, "Max Torque", NK_TEXT_LEFT);

        if (nk_slider_float(example->ui_ctx, 0.0f, &HingeMotorServo_motor_max_torque, 10000.0f, 10.0f))
            changed = true;
        
        sprintf(display_buf, "%3.1f", HingeMotorServo_motor_max_torque);
        nk_label(example->ui_ctx, display_buf, NK_TEXT_LEFT);
    }

    if (changed) {
        ExampleContext_reset(example);
    }
}
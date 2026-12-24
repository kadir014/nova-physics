/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/constraints/hinge_constraint.h"
#include "novaphysics/space.h"


/**
 * @file constraints/hinge_constraint.c
 * 
 * @brief Hinge constraint solver.
 */


nvConstraint *nvHingeConstraint_new(nvHingeConstraintInitializer init) {
    nvConstraint *cons = NV_NEW(nvConstraint);
    NV_MEM_CHECK(cons);

    if (!init.a && !init.b) {
        nv_set_error("Both bodies can't be NULL.");
        NV_FREE(cons);
        return NULL;
    }

    cons->a = init.a;
    cons->b = init.b;
    cons->type = nvConstraintType_HINGE;
    cons->ignore_collision = false;

    cons->def = NV_NEW(nvHingeConstraint);
    if (!cons->def) {
        nv_set_error("Failed to allocate memory.");
        NV_FREE(cons);
        return NULL; 
    }
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;

    hinge_cons->anchor = init.anchor;
    hinge_cons->enable_limits = init.enable_limits;
    hinge_cons->lower_limit = init.lower_limit;
    hinge_cons->upper_limit = init.upper_limit;
    hinge_cons->max_force = init.max_force;
    hinge_cons->angle = 0.0f;
    hinge_cons->enable_servo = init.enable_servo;
    hinge_cons->servo_target_angle = init.servo_target_angle;
    hinge_cons->servo_max_torque = init.servo_max_torque;
    hinge_cons->servo_soft = init.servo_soft;
    hinge_cons->enable_motor = init.enable_motor;
    hinge_cons->motor_target_speed = init.motor_target_speed;
    hinge_cons->motor_max_torque = init.motor_max_torque;

    nv_float angle_a, angle_b;
    if (init.a) {
        hinge_cons->anchor_a = nvVector2_sub(init.anchor, init.a->position);
        angle_a = init.a->angle;
    }
    else {
        hinge_cons->anchor_a = init.anchor;
        angle_a = 0.0f;
    }
    if (init.b) {
        hinge_cons->anchor_b = nvVector2_sub(init.anchor, init.b->position);
        angle_b = init.b->angle;
    }
    else {
        hinge_cons->anchor_b = init.anchor;
        angle_b = 0.0f;
    }

    hinge_cons->reference_angle = angle_b - angle_a;
    hinge_cons->lower_impulse = 0.0f;
    hinge_cons->upper_impulse = 0.0f;
    hinge_cons->lower_bias = 0.0f;
    hinge_cons->upper_bias = 0.0f;
    hinge_cons->axial_mass = 0.0f;

    hinge_cons->xanchor_a = nvVector2_zero;
    hinge_cons->xanchor_b = nvVector2_zero;
    hinge_cons->bias = nvVector2_zero;
    hinge_cons->mass_xx = 0.0f;
    hinge_cons->mass_xy = 0.0f;
    hinge_cons->mass_yy = 0.0f;
    hinge_cons->impulse = nvVector2_zero;
    hinge_cons->max_impulse = 0.0f;

    hinge_cons->motor_impulse = 0.0f;
    hinge_cons->motor_max_impulse = 0.0f;

    hinge_cons->servo_bias = 0.0f;
    hinge_cons->servo_impulse = 0.0f;
    hinge_cons->servo_max_impulse = 0.0f;
    hinge_cons->servo_bias_rate = 1.0f;
    hinge_cons->servo_mass_coeff = 1.0f;
    hinge_cons->servo_impulse_coeff = 0.0f;

    return cons;
}

nvRigidBody *nvHingeConstraint_get_body_a(const nvConstraint *cons) {
    return cons->a;
}

nvRigidBody *nvHingeConstraint_get_body_b(const nvConstraint *cons) {
    return cons->b;
}

void nvHingeConstraint_set_anchor(nvConstraint *cons, nvVector2 anchor) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->anchor = anchor;

    if (cons->a) {
        hinge_cons->anchor_a = nvVector2_sub(hinge_cons->anchor, cons->a->position);
    }
    else {
        hinge_cons->anchor_a = hinge_cons->anchor;
    }
    if (cons->b) {
        hinge_cons->anchor_b = nvVector2_sub(hinge_cons->anchor, cons->b->position);
    }
    else {
        hinge_cons->anchor_b = hinge_cons->anchor;
    }
}

nvVector2 nvHingeConstraint_get_anchor(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->anchor;
}

void nvHingeConstraint_set_limits(nvConstraint *cons, nv_bool limits) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->enable_limits = limits;
}

nv_bool nvHingeConstraint_get_limits(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->enable_limits;
}

void nvHingeConstraint_set_upper_limit(nvConstraint *cons, nv_float upper_limit) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->upper_limit = upper_limit;
}

nv_float nvHingeConstraint_get_upper_limit(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->upper_limit;
}

void nvHingeConstraint_set_lower_limit(nvConstraint *cons, nv_float lower_limit) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->lower_limit = lower_limit;
}

nv_float nvHingeConstraint_get_lower_limit(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->lower_limit;
}

void nvHingeConstraint_set_max_force(nvConstraint *cons, nv_float max_force) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->max_force = max_force;
}

nv_float nvHingeConstraint_get_max_force(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->max_force;
}

nv_float nvHingeConstraint_get_angle(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->angle;
}

void nvHingeConstraint_set_motor(nvConstraint *cons, nv_bool motor) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->enable_motor = motor;
}

nv_bool nvHingeConstraint_get_motor(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->enable_motor;
}

void nvHingeConstraint_set_motor_target_speed(nvConstraint *cons, nv_float target_speed) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->motor_target_speed = target_speed;
}

nv_float nvHingeConstraint_get_motor_target_speed(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->motor_target_speed;
}

void nvHingeConstraint_set_motor_max_torque(nvConstraint *cons, nv_float max_torque) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->motor_max_torque = max_torque;
}

nv_float nvHingeConstraint_get_motor_max_torque(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->motor_max_torque;
}

void nvHingeConstraint_set_servo(nvConstraint *cons, nv_bool servo) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->enable_servo = true;
}

nv_bool nvHingeConstraint_get_servo(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->enable_servo;
}

void nvHingeConstraint_set_servo_target_angle(nvConstraint *cons, nv_float target_angle) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->servo_target_angle = target_angle;
}

nv_float nvHingeConstraint_get_servo_target_angle(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->servo_target_angle;
}

void nvHingeConstraint_set_servo_max_torque(nvConstraint *cons, nv_float max_torque) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->servo_max_torque = max_torque;
}

nv_float nvHingeConstraint_get_servo_max_torque(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->servo_max_torque;
}

void nvHingeConstraint_set_servo_soft_parameters(nvConstraint *cons, nvSoftParameters soft) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    hinge_cons->servo_soft = soft;
}

nvSoftParameters nvHingeConstraint_get_servo_soft_parameters(const nvConstraint *cons) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    return hinge_cons->servo_soft;
}

void nvHingeConstraint_presolve(
    nvConstraint *cons,
    nv_float dt,
    nv_float inv_dt,
    nv_float baumgarte
) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    nvRigidBody *a = cons->a;
    nvRigidBody *b = cons->b;

    // Transformed anchor points
    nvVector2 rpa, rpb;
    nv_float invmass_a, invmass_b, invinertia_a, invinertia_b;

    // If a body is NULL count them as static bodies

    if (!a) {
        hinge_cons->xanchor_a = nvVector2_zero;
        rpa = hinge_cons->anchor_a;
        invmass_a = invinertia_a = 0.0f;
    } else {
        hinge_cons->xanchor_a = nvVector2_rotate(hinge_cons->anchor_a, a->angle);
        rpa = nvVector2_add(hinge_cons->xanchor_a, a->position);
        invmass_a = a->invmass;
        invinertia_a = a->invinertia;
    }

    if (!b) {
        hinge_cons->xanchor_b = nvVector2_zero;
        rpb = hinge_cons->anchor_b;
        invmass_b = invinertia_b = 0.0f;
    } else {
        hinge_cons->xanchor_b = nvVector2_rotate(hinge_cons->anchor_b, b->angle);
        rpb = nvVector2_add(hinge_cons->xanchor_b, b->position);
        invmass_b = b->invmass;
        invinertia_b = b->invinertia;
    }

    // If delta is 0 point constraint is ensured
    nvVector2 delta = nvVector2_sub(rpb, rpa);

    // Baumgarte position correction bias
    hinge_cons->bias = nvVector2_mul(delta, baumgarte * inv_dt);

    // Point constraint effective mass
    // Build symmetric 2x2 matrix K = J * M^-1 * J^T
    // TODO: K helpers if I want more constraints with 2 DOF in the future?
    nv_float ra_x = hinge_cons->xanchor_a.x;
    nv_float ra_y = hinge_cons->xanchor_a.y;
    nv_float rb_x = hinge_cons->xanchor_b.x;
    nv_float rb_y = hinge_cons->xanchor_b.y;
    nv_float k_xx = invmass_a + invmass_b + invinertia_a * ra_y * ra_y + invinertia_b * rb_y * rb_y;
    nv_float k_xy = -invinertia_a * ra_x * ra_y - invinertia_b * rb_x * rb_y;
    nv_float k_yy = invmass_a + invmass_b + invinertia_a * ra_x * ra_x + invinertia_b * rb_x * rb_x;

    // Invert K
    nv_float det = k_xx * k_yy - k_xy * k_xy;
    if (det > 0.0f) {
        nv_float inv_det = 1.0f / det;
        hinge_cons->mass_xx = k_yy * inv_det;
        hinge_cons->mass_xy = -k_xy * inv_det;
        hinge_cons->mass_yy = k_xx * inv_det;
    } else {
        hinge_cons->mass_xx = 0.0f;
        hinge_cons->mass_xy = 0.0f;
        hinge_cons->mass_yy = 0.0f;
    }

    hinge_cons->max_impulse = hinge_cons->max_force * dt;

    hinge_cons->axial_mass = 0.0f;
    if (invinertia_a + invinertia_b > NV_FLOAT_TOLERANCE) {
        hinge_cons->axial_mass = 1.0f / (invinertia_a + invinertia_b);
    }

    nv_float angle_a, angle_b;
    if (a) angle_a = a->angle;
    else angle_a = 0.0f;
    if (b) angle_b = b->angle;
    else angle_b = 0.0f;

    hinge_cons->angle = angle_b - angle_a - hinge_cons->reference_angle;

    // Angular limit constraints
    // C = θb - θa - θr - θl
    // Cdot = wb - wa
    // Jacobian = [1, -1]

    nv_float lower_c = hinge_cons->angle - hinge_cons->lower_limit;
    hinge_cons->lower_bias = NV_MAX(lower_c, 0.0f) * baumgarte * inv_dt;

    nv_float upper_c = hinge_cons->upper_limit - hinge_cons->angle;
    hinge_cons->upper_bias = NV_MAX(upper_c, 0.0f) * baumgarte * inv_dt;

    if (hinge_cons->enable_servo) {
        // Servo (position motor constraint)
        // α = Servo target angle
        // C = θb - θa - θr - α
        // Cdot = wb - wa
        // TODO: Jacobian = ...
        nv_float servo_error = hinge_cons->angle - hinge_cons->servo_target_angle;
        hinge_cons->servo_max_impulse = hinge_cons->servo_max_torque * dt;

        nv_calc_soft_formulation(
            hinge_cons->servo_soft,
            dt,
            &hinge_cons->servo_bias_rate,
            &hinge_cons->servo_mass_coeff,
            &hinge_cons->servo_impulse_coeff
        );

        if (hinge_cons->servo_soft.enabled) {
            hinge_cons->servo_bias = servo_error;
        }
        else {
            hinge_cons->servo_bias = servo_error * baumgarte * inv_dt;
        }
    }

    if (hinge_cons->enable_motor) {
        // Motor (velocity motor constraint)
        // wt = target motor velocity
        // Cdot = wb - wa - wt
        // TODO: Jacobian
        hinge_cons->motor_max_impulse = hinge_cons->motor_max_torque * dt;
    }
}

void nvHingeConstraint_warmstart(nvConstraint *cons, nv_bool warmstart) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;

    if (warmstart) {
        nvRigidBody *a = cons->a;
        nvRigidBody *b = cons->b;

        nvVector2 impulse = hinge_cons->impulse;
        nv_float axial_impulse = hinge_cons->lower_impulse - hinge_cons->upper_impulse;

        if (hinge_cons->enable_servo) {
            axial_impulse += hinge_cons->servo_impulse;
        }

        if (hinge_cons->enable_motor) {
            axial_impulse += hinge_cons->motor_impulse;
        }

        if (a) {
            nvRigidBody_apply_impulse(a, nvVector2_neg(impulse), hinge_cons->xanchor_a);
            a->angular_velocity -= a->invinertia * axial_impulse;
        } 
        if (b) {
            nvRigidBody_apply_impulse(b, impulse, hinge_cons->xanchor_b);
            b->angular_velocity += b->invinertia * axial_impulse;
        }
    }
    else {
        hinge_cons->impulse = nvVector2_zero;
        hinge_cons->upper_impulse = 0.0f;
        hinge_cons->lower_impulse = 0.0f;
        hinge_cons->servo_impulse = 0.0f;
        hinge_cons->motor_impulse = 0.0f;
    }
}

void nvHingeConstraint_solve(nvConstraint *cons, nv_float inv_dt) {
    nvHingeConstraint *hinge_cons = (nvHingeConstraint *)cons->def;
    nvRigidBody *a = cons->a;
    nvRigidBody *b = cons->b;

    // Solver precedence: Servo < Motor < Limits < Point-to-point

    if (hinge_cons->enable_servo) {
        nv_float wa, wb;

        if (a) wa = a->angular_velocity;
        else wa = 0.0f;
        if (b) wb = b->angular_velocity;
        else wb = 0.0f;

        nv_float cdot = wb - wa;
        nv_float lambda = (cdot + hinge_cons->servo_bias * hinge_cons->servo_bias_rate);
        lambda *= hinge_cons->axial_mass * -hinge_cons->servo_mass_coeff;
        lambda -= hinge_cons->servo_impulse_coeff * hinge_cons->servo_impulse;

        nv_float limit = hinge_cons->servo_max_impulse;
        nv_float lambda0 = hinge_cons->servo_impulse;
        hinge_cons->servo_impulse = nv_fclamp(lambda0 + lambda, -limit, limit);
        lambda = hinge_cons->servo_impulse - lambda0;

        if (a) a->angular_velocity -= lambda * a->invinertia;
        if (b) b->angular_velocity += lambda * b->invinertia;
    }

    if (hinge_cons->enable_motor) {
        nv_float wa, wb;

        if (a) wa = a->angular_velocity;
        else wa = 0.0f;
        if (b) wb = b->angular_velocity;
        else wb = 0.0f;

        nv_float cdot = wb - wa - hinge_cons->motor_target_speed;
        nv_float lambda = cdot * -hinge_cons->axial_mass;
        
        nv_float limit = hinge_cons->motor_max_impulse;
        nv_float lambda0 = hinge_cons->motor_impulse;
        hinge_cons->motor_impulse = nv_fclamp(lambda0 + lambda, -limit, limit);
        lambda = hinge_cons->motor_impulse - lambda0;

        if (a) a->angular_velocity -= lambda * a->invinertia;
        if (b) b->angular_velocity += lambda * b->invinertia;
    }

    // Solve angular limits
    if (hinge_cons->enable_limits) {
        nv_float cdot, wa, wb, lambda, lambda0;

        if (a) wa = a->angular_velocity;
        else wa = 0.0f;
        if (b) wb = b->angular_velocity;
        else wb = 0.0f;

        // TODO: Calculate angular limit errors in presolve?

        // Solve lower limit
        cdot = wb - wa;
        lambda = (cdot + hinge_cons->lower_bias) * -hinge_cons->axial_mass;

        // Accumulate lower impulse
        lambda0 = hinge_cons->lower_impulse;
        hinge_cons->lower_impulse = NV_MAX(hinge_cons->lower_impulse + lambda, 0.0f);
        lambda = hinge_cons->lower_impulse - lambda0;

        // Apply lower impulse
        if (a) a->angular_velocity -= lambda * a->invinertia;
        if (b) b->angular_velocity += lambda * b->invinertia;

        // Solve upper limit
        cdot = wa - wb;
        lambda = (cdot + hinge_cons->upper_bias) * -hinge_cons->axial_mass;

        // Accumulate upper impulse
        lambda0 = hinge_cons->upper_impulse;
        hinge_cons->upper_impulse = NV_MAX(hinge_cons->upper_impulse + lambda, 0.0f);
        lambda = hinge_cons->upper_impulse - lambda0;

        // Apply upper impulse
        if (a) a->angular_velocity += lambda * a->invinertia;
        if (b) b->angular_velocity -= lambda * b->invinertia;
    }

    // Solve point-to-point constraint

    nvVector2 linear_velocity_a, linear_velocity_b;
    nv_float angular_velocity_a, angular_velocity_b;

    if (!a) {
        linear_velocity_a = nvVector2_zero;
        angular_velocity_a = 0.0f;
    } else {
        linear_velocity_a = a->linear_velocity;
        angular_velocity_a = a->angular_velocity;
    }

    if (!b) {
        linear_velocity_b = nvVector2_zero;
        angular_velocity_b = 0.0f;
    } else {
        linear_velocity_b = b->linear_velocity;
        angular_velocity_b = b->angular_velocity;
    }

    nvVector2 rv = nv_calc_relative_velocity(
        linear_velocity_a, angular_velocity_a, hinge_cons->xanchor_a,
        linear_velocity_b, angular_velocity_b, hinge_cons->xanchor_b
    );

    // impulse magnitude for 2D point-to-point constraint
    // lambda = K^-1 * -(rv + bias)

    // rhs = -(rv + bias)
    nv_float rhs_x = -(rv.x + hinge_cons->bias.x);
    nv_float rhs_y = -(rv.y + hinge_cons->bias.y);

    // multiply by 2d K matrix
    nvVector2 lambda = {
        hinge_cons->mass_xx * rhs_x + hinge_cons->mass_xy * rhs_y,
        hinge_cons->mass_xy * rhs_x + hinge_cons->mass_yy * rhs_y
    };

    // Accumulate impulse
    nvVector2 lambda0 = hinge_cons->impulse;
    nvVector2 new_lambda = nvVector2_add(lambda0, lambda);

    nv_float limit = hinge_cons->max_impulse;
    nv_float new_lambda_len2 = nvVector2_len2(new_lambda);
    // clamp(x, -limit, limit) by scaling it down under limits
    if (new_lambda_len2 > limit * limit) {
        nv_float scale = limit / nv_sqrt(new_lambda_len2);
        new_lambda.x *= scale;
        new_lambda.y *= scale;
    }

    hinge_cons->impulse = new_lambda;
    lambda = nvVector2_sub(new_lambda, lambda0);

    // Apply point-to-point constraint impulse
    if (a) nvRigidBody_apply_impulse(a, nvVector2_neg(lambda), hinge_cons->xanchor_a);
    if (b) nvRigidBody_apply_impulse(b, lambda, hinge_cons->xanchor_b);
}
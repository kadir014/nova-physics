/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_HINGE_CONSTRAINT_H
#define NOVAPHYSICS_HINGE_CONSTRAINT_H

#include "novaphysics/internal.h"
#include "novaphysics/constraints/constraint.h"


/**
 * @file constraints/hinge_constraint.h
 * 
 * @brief Hinge constraint solver.
 */


/**
 * @brief Hinge constraint definition.
 * 
 * A hinge, also known as revolute or point, constraint allows the
 * bodies to rotate around a common point.
 */
typedef struct {
    /*
        Private members
    */
    nvVector2 anchor_a; /**< Anchor local to body A. */
    nvVector2 anchor_b; /**< Anchor local to body B. */
    nvVector2 xanchor_a; /**< Anchor A transformed with body's rotation. */
    nvVector2 xanchor_b; /**< Anchor B transformed with body's rotation. */

    nv_float upper_impulse; /**< Accumulated upper limit impulse. */
    nv_float lower_impulse; /**< Accumulated lower limit impulse. */
    nv_float upper_bias; /**< Upper angle limit constraint correction bias. */
    nv_float lower_bias;/**< Lower angle limit constraint correction bias. */
    nv_float reference_angle; /**< Reference angle for the constraint. */
    nv_float axial_mass; /**< Axial effective mass. */

    nvVector2 bias; /**< Point-to-point constraint position correction bias. */
    nv_float mass_xx; /**< Point-to-point constraint effective mass matrix[0, 0]. */
    nv_float mass_xy; /**< Point-to-point constraint effective mass matrix[0, 1]. */
    nv_float mass_yy; /**< Point-to-point constraint effective mass matrix[1, 1]. */
    nvVector2 impulse; /**< Accumulated point-to-point constraint impulse. */

    nv_float max_impulse; /**< Max force * dt for the point-to-point constraint. */

    nv_float motor_impulse; /**< Accumulated motor impulse. */
    nv_float motor_max_impulse; /**< Max torque * dt for the motor constraint. */

    nv_float servo_bias; /**< Servo constraint position correction bias. */
    nv_float servo_impulse; /**< Accumulated servo impulse. */
    nv_float servo_max_impulse; /**< Max torque * dt for the servo constraint. */
    nv_float servo_bias_rate;
    nv_float servo_mass_coeff;
    nv_float servo_impulse_coeff;

    /*
        Public members (setters & getters)
    */
    nvVector2 anchor;

    nv_float max_force;

    nv_bool enable_limits;
    nv_float upper_limit;
    nv_float lower_limit;
    nv_float angle;

    nv_bool enable_motor;
    nv_float motor_target_speed;
    nv_float motor_max_torque;

    nv_bool enable_servo;
    nv_float servo_target_angle;
    nv_float servo_max_torque;
    nvSoftParameters servo_soft;
} nvHingeConstraint;


/**
 * @brief Hinge constraint initializer information.
 * 
 * This struct holds basic information for initializing and can be reused
 * for multiple constraints if the bodies are changed.
 */
typedef struct {
    nvRigidBody *a; /**< Body A. */
    nvRigidBody *b; /**< Body B. */
    nvVector2 anchor; /**< Anchor point in world space. */

    nv_bool enable_limits; /**< Whether to enable angular limits or not. */
    nv_float upper_limit; /**< Upper angle limit. */
    nv_float lower_limit; /**< Lower angle limit. */

    nv_float max_force; /**< Maximum force allowed to solve the point-to-point constraint. */

    nv_bool enable_motor; /**< Whether to enable motor or not. */
    nv_float motor_target_speed; /**< Target speed for the motor. */
    nv_float motor_max_torque; /**< Maximum torque allowed to solve the motor. */

    nv_bool enable_servo; /**< Whether to enable servo or not. */
    nv_float servo_target_angle; /**< Target angle for the servo. */
    nv_float servo_max_torque; /**< Maximum torque allowed to solve the servo. */
    nvSoftParameters servo_soft; /**< Soft (spring) behavior for servo. */
} nvHingeConstraintInitializer;

static const nvHingeConstraintInitializer nvHingeConstraintInitializer_default = {
    NULL,
    NULL,
    {0.0f, 0.0f},

    false,
    NV_HALF_PI,
    -NV_HALF_PI,

    NV_INF,

    false,
    0.0f,
    10000.0f,

    false,
    NV_QTR_PI,
    NV_INF,
    {
        true,
        3.0f,
        0.25f
    }
};


/**
 * @brief Create a new hinge constraint.
 * 
 * Leave one of the body parameters as `NULL` to link the body to world.
 * Don't forget to change the anchor point to be in world space as well.
 * 
 * Returns `NULL` on error. Use @ref nv_get_error to get more information.
 * 
 * @param init Initializer info
 * @return nvConstraint * 
 */
nvConstraint *nvHingeConstraint_new(nvHingeConstraintInitializer init);

/**
 * @brief Get body A of the constraint.
 * 
 * @param cons Constraint
 * @return nvRigidBody * 
 */
nvRigidBody *nvHingeConstraint_get_body_a(const nvConstraint *cons);

/**
 * @brief Get body B of the constraint.
 * 
 * @param cons Constraint
 * @return nvRigidBody * 
 */
nvRigidBody *nvHingeConstraint_get_body_b(const nvConstraint *cons);

/**
 * @brief Set anchor of the hinge constraint in world space.
 * 
 * @param cons Constraint
 * @param anchor Anchor point in world space
 */
void nvHingeConstraint_set_anchor(nvConstraint *cons, nvVector2 anchor);

/**
 * @brief Get anchor of the hinge constraint in world space.
 * 
 * @param cons Constraint
 * @return nvVector2
 */
nvVector2 nvHingeConstraint_get_anchor(const nvConstraint *cons);

/**
 * @brief Enable/disable angular limits.
 * 
 * @param cons Constraint
 * @param limits Bool
 */
void nvHingeConstraint_set_limits(nvConstraint *cons, nv_bool limits);

/**
 * @brief Get whether angular limits is enabled or not.
 * 
 * @param cons Constraint
 * @return nv_bool 
 */
nv_bool nvHingeConstraint_get_limits(const nvConstraint *cons);

/**
 * @brief Set upper angular limit.
 * 
 * @param cons Constraint
 * @param upper_limit Upper limit
 */
void nvHingeConstraint_set_upper_limit(nvConstraint *cons, nv_float upper_limit);

/**
 * @brief Get upper angular limit.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_upper_limit(const nvConstraint *cons);

/**
 * @brief Set lower angular limit.
 * 
 * @param cons Constraint
 * @param lower_limit Lower limit
 */
void nvHingeConstraint_set_lower_limit(nvConstraint *cons, nv_float lower_limit);

/**
 * @brief Get lower angular limit.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_lower_limit(const nvConstraint *cons);

/**
 * @brief Set max force used to solve the constraint.
 * 
 * @param cons Constraint
 * @param max_force Max force
 */
void nvHingeConstraint_set_max_force(nvConstraint *cons, nv_float max_force);

/**
 * @brief Get max force used to solve the constraint.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_max_force(const nvConstraint *cons);

/**
 * @brief Get the current angle of the hinge constraint frame.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_angle(const nvConstraint *cons);

/**
 * @brief Enable/disable the motor.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_motor(nvConstraint *cons, nv_bool motor);

/**
 * @brief Get whether the motor is enabled or disabled.
 * 
 * @param cons Constraint
 * @return nv_bool 
 */
nv_bool nvHingeConstraint_get_motor(const nvConstraint *cons);

/**
 * @brief Set the target speed in rad/t for the motor.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_motor_target_speed(nvConstraint *cons, nv_float target_speed);

/**
 * @brief Get the target speed in rad/t for the motor.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_motor_target_speed(const nvConstraint *cons);

/**
 * @brief Set maximum torque limit for the motor.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_motor_max_torque(nvConstraint *cons, nv_float max_torque);

/**
 * @brief Get maximum torque limit for the motor.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_motor_max_torque(const nvConstraint *cons);

/**
 * @brief Enable/disable the servo.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_servo(nvConstraint *cons, nv_bool servo);

/**
 * @brief Get whether the servo is enabled or disabled.
 * 
 * @param cons Constraint
 * @return nv_bool 
 */
nv_bool nvHingeConstraint_get_servo(const nvConstraint *cons);

/**
 * @brief Set the target angle in radians for the servo.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_servo_target_angle(nvConstraint *cons, nv_float target_angle);

/**
 * @brief Get the target angle in radians for the servo.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_servo_target_angle(const nvConstraint *cons);

/**
 * @brief Set maximum torque limit for the servo.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_servo_max_torque(nvConstraint *cons, nv_float max_torque);

/**
 * @brief Get maximum torque limit for the servo.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nv_float nvHingeConstraint_get_servo_max_torque(const nvConstraint *cons);

/**
 * @brief Set soft (spring) behavior of the servo.
 * 
 * @param cons Constraint
 */
void nvHingeConstraint_set_servo_soft_parameters(nvConstraint *cons, nvSoftParameters soft);

/**
 * @brief Get soft (spring) behavior of the servo.
 * 
 * @param cons Constraint
 * @return nv_float 
 */
nvSoftParameters nvHingeConstraint_get_servo_soft_parameters(const nvConstraint *cons);


/**
 * @brief Prepare for solving.
 * 
 * @param space Space
 * @param cons Constraint
 * @param inv_dt Inverse delta time
 */
void nvHingeConstraint_presolve(
    nvConstraint *cons,
    nv_float dt,
    nv_float inv_dt,
    nv_float baumgarte
);

/**
 * @brief Apply accumulated impulses from last frame.
 * 
 * @param space Space
 * @param cons Constraint
 */
void nvHingeConstraint_warmstart(nvConstraint *cons, nv_bool warmstart);

/**
 * @brief Solve hinge constraint.
 * 
 * @param cons Constraint
 * @param inv_dt Inverse delta time
 */
void nvHingeConstraint_solve(nvConstraint *cons, nv_float inv_dt);


#endif
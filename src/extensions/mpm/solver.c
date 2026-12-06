/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/extensions/mpm/solver.h"
#include "novaphysics/math.h"
#include "novaphysics/space.h"
#include "novaphysics/collision.h"
#include "novaphysics/broadphase.h"


static inline void quadratic_kernel(
    nvVector2 cell_diff,
    nvVector2 weights[3]
) {
    weights[0] = nvVector2_mul(nvVector2_pow(nvVector2_sub(NV_VECTOR2(0.5f, 0.5f), cell_diff), 2.0f), 0.5f);
    weights[1] = nvVector2_sub(NV_VECTOR2(0.75f, 0.75f), nvVector2_pow(cell_diff, 2.0f));
    weights[2] = nvVector2_mul(nvVector2_pow(nvVector2_add(NV_VECTOR2(0.5f, 0.5f), cell_diff), 2.0f), 0.5f);
}

static inline nvVector2 cell_center_world(
    const nvMPMSpace *space,
    size_t x,
    size_t y
) {
    return nvMPMSpace_grid_to_world(
        space, NV_VECTOR2((nv_float)x + 0.5f, (nv_float)y + 0.5f)
    );
}

static inline nvVector2 coupling_body_velocity_at(
    nvRigidBody *body,
    nvVector2 anchor
) {
    return nvVector2_add(
        body->linear_velocity,
        nvVector2_mul(nvVector2_perp(anchor), body->angular_velocity)
    );
}

static inline nv_bool is_particle_valid(nvMPMSpace *space, size_t i) {
    float degen_velocity = 1e8f;
    nv_bool is_velocity_degen = (
        nvVector2_len2(space->particles.velocity[i]) > degen_velocity * degen_velocity
    );

    //nv_float Fdot = nvMatrix2_determinant(space->particles.F[i]);
    //nv_bool is_detF_degen = Fdot < 0.0f && Fdot > 20.0f;

    return (
        !is_velocity_degen &&
        //!is_detF_degen &&
        nvVector2_is_valid(space->particles.position[i]) &&
        nvVector2_is_valid(space->particles.velocity[i]) &&
        nvMatrix2_is_valid(space->particles.C[i]) &&
        nvMatrix2_is_valid(space->particles.F[i]) &&
        isfinite(space->particles.mass[i]) &&
        space->particles.mass[i] > 0.0f &&
        isfinite(space->particles.volume0[i]) &&
        space->particles.volume0[i] >= 0.0f
    );
}


void nvMPMSolver_P2G_scatter(nvMPMSpace *space) {
    for (size_t i = 0; i < space->n_particles; i++) {
        nvVector2 grid_position = nvMPMSpace_world_to_grid(space, space->particles.position[i]);
        nv_uint32 cell_idx_x = (nv_uint32)grid_position.x;
        nv_uint32 cell_idx_y = (nv_uint32)grid_position.y;
        nvVector2 cell_diff = nvVector2_sub(
            nvVector2_sub(grid_position, NV_VECTOR2((nv_float)cell_idx_x, (nv_float)cell_idx_y)),
            NV_VECTOR2(0.5f, 0.5f)
        );

        nvVector2 weights[3];
        quadratic_kernel(cell_diff, weights);

        nvMatrix2 C = space->particles.C[i];

        // 3x3 neighboring cells
        for (size_t gx = 0; gx < 3; gx++) {
            for (size_t gy = 0; gy < 3; gy++) {
                nv_float weight = weights[gx].x * weights[gy].y;

                nvVector2 nb_cell_pos = NV_VECTOR2(
                    (nv_float)(cell_idx_x + gx - 1),
                    (nv_float)(cell_idx_y + gy - 1)
                );
                if (
                    nb_cell_pos.x < 0.0f ||
                    nb_cell_pos.y < 0.0f ||
                    nb_cell_pos.x > (nv_float)space->grid_width - 1.0f ||
                    nb_cell_pos.y > (nv_float)space->grid_height - 1.0f
                ) {
                    continue;
                }
                nvVector2 nb_cell_dist = nvVector2_sub(
                    cell_center_world(space, (size_t)nb_cell_pos.x, (size_t)nb_cell_pos.y),
                    space->particles.position[i]
                );
                nv_uint32 nb_cell_idx = (nv_uint32)nb_cell_pos.y * space->grid_width + (nv_uint32)nb_cell_pos.x;

                nvVector2 Q = nvMatrix2_mulv(C, nb_cell_dist);

                nv_float weighted_mass = space->particles.mass[i] * weight;
                space->cells.mass[nb_cell_idx] += weighted_mass;

                space->cells.velocity[nb_cell_idx] = nvVector2_add(
                    space->cells.velocity[nb_cell_idx],
                    nvVector2_mul(nvVector2_add(space->particles.velocity[i], Q), weighted_mass)
                );
            }
        }
    }
}

void nvMPMSolver_P2G_material(nvMPMSpace *space) {
    for (size_t i = 0; i < space->n_particles; i++) {
        nvVector2 grid_position = nvMPMSpace_world_to_grid(space, space->particles.position[i]);
        nv_uint32 cell_idx_x = (nv_uint32)grid_position.x;
        nv_uint32 cell_idx_y = (nv_uint32)grid_position.y;
        nvVector2 cell_diff = nvVector2_sub(
            nvVector2_sub(grid_position, NV_VECTOR2((nv_float)cell_idx_x, (nv_float)cell_idx_y)),
            NV_VECTOR2(0.5f, 0.5f)
        );

        nvVector2 weights[3];
        quadratic_kernel(cell_diff, weights);

        // find a better name for this
        nvMatrix2 eq_16_term_0 = nvMatrix2_zero;

        // Elastic        
        if (space->particles.material[i] == nvMPMMaterial_ELASTIC) {
            nvMatrix2 F = space->particles.F[i];

            nv_float J = nvMatrix2_determinant(F);
            nv_float volume = space->particles.volume0[i] * J;

            // Useful matrices for Neo-Hookean model
            nvMatrix2 F_T = nvMatrix2_transpose(F);
            nvMatrix2 F_inv_T = nvMatrix2_inverse(F_T);
            nvMatrix2 F_minus_F_inv_T = nvMatrix2_sub(F, F_inv_T);

            nv_float J_log = nv_log(J);
            nvMatrix2 P_term_0 = nvMatrix2_muls(F_minus_F_inv_T, space->particles.elastic_mu[i]);
            nvMatrix2 P_term_1 = nvMatrix2_muls(F_inv_T, space->particles.elastic_lambda[i] * J_log);
            nvMatrix2 P = nvMatrix2_add(P_term_0, P_term_1);

            // Cauchy stress
            nvMatrix2 stress = nvMatrix2_zero;
            if (nv_fabs(J) > NV_FLOAT_TOLERANCE) {
                stress = nvMatrix2_muls(nvMatrix2_mulm(P, F_T), 1.0f / J);
            }

            eq_16_term_0 = nvMatrix2_muls(stress, -volume * 4.0f / (space->cell_size * space->cell_size));
            eq_16_term_0 = nvMatrix2_muls(eq_16_term_0, space->dt);
        }
        // Fluid
        else if (space->particles.material[i] == nvMPMMaterial_FLUID) {
            // estimating particle volume by summing up neighbourhood's weighted mass contribution
            // MPM course, equation 152
            nv_float density = 0.0f;

            for (size_t gx = 0; gx < 3; gx++) {
                for (size_t gy = 0; gy < 3; gy++) {
                    nv_float weight = weights[gx].x * weights[gy].y;

                    nvVector2 nb_cell_pos = NV_VECTOR2(
                        (nv_float)(cell_idx_x + gx - 1),
                        (nv_float)(cell_idx_y + gy - 1)
                    );
                    if (
                        nb_cell_pos.x < 0.0f ||
                        nb_cell_pos.y < 0.0f ||
                        nb_cell_pos.x > (nv_float)space->grid_width - 1.0f ||
                        nb_cell_pos.y > (nv_float)space->grid_height - 1.0f
                    ) {
                        continue;
                    }
                    nv_uint32 nb_cell_idx = (nv_uint32)nb_cell_pos.y * space->grid_width + (nv_uint32)nb_cell_pos.x;

                    density += space->cells.mass[nb_cell_idx] * weight;
                }
            }

            density /= space->cell_size * space->cell_size;
            density = NV_MAX(density, NV_FLOAT_TOLERANCE);
            nv_float volume = space->particles.mass[i] / density;

            /*
                Constitutive equation for isotropic fluid: 
                stress = -pressure * I + viscosity * (velocity_gradient + velocity_gradient_transposed)

                Tait equation of state for pressure
            */
            nv_float pressure = nv_pow(density / space->particles.rest_density[i], space->particles.tait_power[i]) - 1.0f;
            pressure *= space->particles.tait_stiffness[i];

            // Negative pressure is clamped in Nial's article
            if (pressure < -0.1f) pressure = -0.1f;

            nvMatrix2 stress = NV_MATRIX2(
                -pressure, 0,
                0,         -pressure
            );

            // velocity gradient - CPIC eq. 17, where deriv of quadratic polynomial is linear
            nvMatrix2 dudv = space->particles.C[i];
            nvMatrix2 strain = dudv;

            nv_float trace = strain.m[2] + strain.m[1];
            strain.m[1] = trace;
            strain.m[2] = trace;

            nvMatrix2 viscosity_term = nvMatrix2_muls(strain, space->particles.viscosity[i]);
            stress = nvMatrix2_add(stress, viscosity_term);

            eq_16_term_0 = nvMatrix2_muls(stress, -volume * 4.0f / (space->cell_size * space->cell_size));
            eq_16_term_0 = nvMatrix2_muls(eq_16_term_0, space->dt);
        }

        // 3x3 neighboring cells
        for (size_t gx = 0; gx < 3; gx++) {
            for (size_t gy = 0; gy < 3; gy++) {
                nv_float weight = weights[gx].x * weights[gy].y;

                nvVector2 nb_cell_pos = NV_VECTOR2(
                    (nv_float)(cell_idx_x + gx - 1),
                    (nv_float)(cell_idx_y + gy - 1)
                );
                if (
                    nb_cell_pos.x < 0.0f ||
                    nb_cell_pos.y < 0.0f ||
                    nb_cell_pos.x > (nv_float)space->grid_width - 1.0f ||
                    nb_cell_pos.y > (nv_float)space->grid_height - 1.0f
                ) {
                    continue;
                }
                nvVector2 nb_cell_dist = nvVector2_sub(
                    cell_center_world(space, (size_t)nb_cell_pos.x, (size_t)nb_cell_pos.y),
                    space->particles.position[i]
                );
                nv_uint32 nb_cell_idx = (nv_uint32)nb_cell_pos.y * space->grid_width + (nv_uint32)nb_cell_pos.x;

                // Fused force + momentum contribution from MLS-MPM
                nvVector2 momentum = nvMatrix2_mulv(
                    nvMatrix2_muls(eq_16_term_0, weight), nb_cell_dist
                );
                space->cells.velocity[nb_cell_idx] = nvVector2_add(
                    space->cells.velocity[nb_cell_idx], momentum
                );

                /*
                    IMPORTANT: cell velocity currently refers to momentum (v * m), not velocity.
                               It is reverted back to velocity in grid update step.
                */
            }
        }
    }
}

void nvMPMSolver_grid_velocity(nvMPMSpace *space) {
    for (size_t i = 0; i < space->grid_width * space->grid_height; i++) {
        if (space->cells.mass[i] <= 0.0f) {
            continue;
        }

        // Convert momentum back to velocity (and apply external forces)
        space->cells.velocity[i] = nvVector2_div(space->cells.velocity[i], space->cells.mass[i]);
        nvVector2 external = space->gravity;
        space->cells.velocity[i] = nvVector2_add(
            space->cells.velocity[i],
            nvVector2_mul(external, space->dt)
        );

        // Boundary conditions
        // TODO: Generalize into a normal & tangent projection for sloped boundaries
        nv_float boundary_friction = 1.0f;
        size_t x = i % space->grid_width;
        size_t y = (size_t)((float)i / (float)space->grid_width);
        size_t center_x = space->grid_width / 2;
        size_t center_y = space->grid_height / 2;
        size_t thickness = 3;
        if (x < thickness || x > space->grid_width - thickness - 1) {
            float normal = (x < center_x) ? 1.0f : -1.0f;

            if (space->cells.velocity[i].x * normal < 0.0f) {
                space->cells.velocity[i].y *= boundary_friction;
                space->cells.velocity[i].x = 0.0f;
            }
        }
        if (y < thickness || y > space->grid_height - thickness - 1) {
            float normal = (y < center_y) ? 1.0f : -1.0f;

            if (space->cells.velocity[i].y * normal < 0.0f) {
                space->cells.velocity[i].x *= boundary_friction;
                space->cells.velocity[i].y = 0.0f;
            }
        }

        // Degenerate velocities
        // TODO: Make constant or find a better method
        // float degen = 400.0f;
        // if (nvVector2_dot(space->cells.velocity[i], space->cells.velocity[i]) > degen * degen) {
        //     space->cells.velocity[i] = nvVector2_zero;
        // }

        // TODO: how to handle invalid grid cells here 
        // if (
        //     !isfinite(space->cells.mass[i]) ||
        //     !nvVector2_is_valid(space->cells.velocity[i])
        // ) {
        //     space->cells.mass[i] = 0.0f;
        //     space->cells.velocity[i] = nvVector2_zero;
        // }
    }
}

void nvMPMSolver_finalize_grid(nvMPMSpace *space) {
    // TODO: Somehow eliminate / fix non-finite cell state

    for (size_t i = 0; i < space->n_particles; i++) {
        if (!space->particles.is_static[i]) continue;

        nvVector2 grid_position = nvMPMSpace_world_to_grid(space, space->particles.position[i]);
        nv_uint32 cell_idx_x = (nv_uint32)grid_position.x;
        nv_uint32 cell_idx_y = (nv_uint32)grid_position.y;
        nvVector2 cell_diff = nvVector2_sub(
            nvVector2_sub(grid_position, NV_VECTOR2((nv_float)cell_idx_x, (nv_float)cell_idx_y)),
            NV_VECTOR2(0.5f, 0.5f)
        );

        nvVector2 weights[3];
        quadratic_kernel(cell_diff, weights);

        // 3x3 neighboring cells
        for (size_t gx = 0; gx < 3; gx++) {
            for (size_t gy = 0; gy < 3; gy++) {
                nvVector2 nb_cell_pos = NV_VECTOR2(
                    (nv_float)(cell_idx_x + gx - 1),
                    (nv_float)(cell_idx_y + gy - 1)
                );
                if (
                    nb_cell_pos.x < 0.0f ||
                    nb_cell_pos.y < 0.0f ||
                    nb_cell_pos.x > (nv_float)space->grid_width - 1.0f ||
                    nb_cell_pos.y > (nv_float)space->grid_height - 1.0f
                ) {
                    continue;
                }
                nv_uint32 nb_cell_idx = (nv_uint32)nb_cell_pos.y * space->grid_width + (nv_uint32)nb_cell_pos.x;

                nv_float weight = weights[gx].x * weights[gy].y;

                if (weight > 0.0f) {
                    space->cells.velocity[nb_cell_idx] = nvVector2_zero;
                }
            }
        }
    }
}

void nvMPMSolver_two_way_coupling(nvMPMSpace *mpm_space, nvSpace *rigid_space) {
    nvMPMSpace *mpm = mpm_space;
    nvSpace *rigid = rigid_space;
    if (!mpm || !rigid || !rigid->proxies) return;

    /*
        TODO: Make these tuning knobs space settings!
    
        margin:
            Thickness of the boundary band around bodies, in cells.
            Nodes closer than this to a surface get constrained.
            Larger = fewer leaks, bigger visual gap.
        sticky_depth:
            Nodes deeper than this inside a body are glued to it
            (the surface normal is unreliable that deep).
        friction_scale:
            Multiplies the body's friction coefficient. Use 0 for
            slippery water, 1 for the body's own friction.
    */
    const nv_float margin = 1.25f * mpm->cell_size;
    const nv_float sticky_depth = -1.0f * mpm->cell_size;
    const nv_float friction_scale = 1.0f;

    const int grid_w = (int)mpm->grid_width;
    const int grid_h = (int)mpm->grid_height;

    // Nodes are tested as small circles, which gives us a distance query
    // against any shape without needing SDFs.
    nvShape node_shape = {0};
    node_shape.type = nvShapeType_CIRCLE;
    node_shape.circle.center = nvVector2_zero;
    node_shape.circle.radius = margin;

    for (size_t proxy_i = 0; proxy_i < rigid->proxies->size; proxy_i++) {
        nvBVHProxy *proxy = NV_ARRAY_PTR_AT(rigid->proxies, proxy_i, nvBVHProxy);
        if (!proxy || !proxy->body || !proxy->shape) continue;

        if (
            proxy->shape->type != nvShapeType_CIRCLE &&
            proxy->shape->type != nvShapeType_POLYGON
        ) {
            continue;
        }

        nvRigidBody *body = proxy->body;
        nvAABB aabb = proxy->aabb;

        // Body is completely outside of the grid
        nv_float grid_min_x = mpm->grid_origin.x;
        nv_float grid_min_y = mpm->grid_origin.y;
        nv_float grid_max_x = grid_min_x + (nv_float)grid_w * mpm->cell_size;
        nv_float grid_max_y = grid_min_y + (nv_float)grid_h * mpm->cell_size;
        if (
            aabb.max_x + margin < grid_min_x || aabb.min_x - margin > grid_max_x ||
            aabb.max_y + margin < grid_min_y || aabb.min_y - margin > grid_max_y
        ) {
            continue;
        }

        // Range of cells whose centers (x + 0.5, y + 0.5) can be within the margin of this shape
        nv_float max_x_f = (nv_float)(grid_w - 1);
        nv_float max_y_f = (nv_float)(grid_h - 1);
        int x0 = (int)nv_fclamp(nv_floor((aabb.min_x - margin - grid_min_x) / mpm->cell_size - 0.5f), 0.0f, max_x_f);
        int x1 = (int)nv_fclamp(nv_floor((aabb.max_x + margin - grid_min_x) / mpm->cell_size - 0.5f), 0.0f, max_x_f);
        int y0 = (int)nv_fclamp(nv_floor((aabb.min_y - margin - grid_min_y) / mpm->cell_size - 0.5f), 0.0f, max_y_f);
        int y1 = (int)nv_fclamp(nv_floor((aabb.max_y + margin - grid_min_y) / mpm->cell_size - 0.5f), 0.0f, max_y_f);

        nvTransform body_xform = nvRigidBody_get_local_transform(body);
        nv_float friction = NV_MAX(body->material.friction, 0.0f) * friction_scale;

        for (int y = y0; y <= y1; y++) {
            for (int x = x0; x <= x1; x++) {
                size_t node_i = (size_t)y * mpm->grid_width + (size_t)x;

                nv_float node_mass = mpm->cells.mass[node_i];
                if (node_mass <= NV_FLOAT_TOLERANCE) continue;

                // Nodes live at cell centers
                nvVector2 node_position = cell_center_world(mpm, (size_t)x, (size_t)y);

                nvPersistentContactPair pair = {0};
                node_shape.xform_cache = false;
                node_shape.aabb_cache = false;

                if (proxy->shape->type == nvShapeType_CIRCLE) {
                    pair = nv_collide_circle_x_circle(
                        proxy->shape, body_xform, &node_shape,
                        (nvTransform){node_position, 0.0f}
                    );
                }
                else {
                    pair = nv_collide_polygon_x_circle(
                        proxy->shape, body_xform, &node_shape,
                        (nvTransform){node_position, 0.0f}, false
                    );
                }
                if (pair.contact_count == 0) continue;

                // ther will alywas only be one contact with circle collision
                nvContact *contact = &pair.contacts[0];
                nvVector2 normal = pair.normal; // body -> node (outward from body)
                nvVector2 anchor = contact->anchor_a;

                // Signed distance from node center to the surface.
                // separation = distance - margin (node circle radius)
                nv_float signed_dist = (contact->separation + margin) * 1.0f;
                nv_bool sticky = signed_dist < sticky_depth;

                nvVector2 body_velocity = coupling_body_velocity_at(body, anchor);
                nvVector2 relative_velocity = nvVector2_sub(
                    mpm->cells.velocity[node_i], body_velocity
                );
                nv_float normal_velocity = nvVector2_dot(relative_velocity, normal);

                nv_float cross_n = nvVector2_cross(anchor, normal);
                nv_float inv_mass_n =
                    1.0f / node_mass +
                    body->invmass +
                    cross_n * cross_n * body->invinertia;
                if (inv_mass_n <= NV_FLOAT_TOLERANCE) continue;

                nv_float depth_ = -signed_dist - rigid->settings.penetration_slop;
                nv_float depth = NV_MAX(0.0f, depth_);
                // Baumgarte-like factor for solving the penetration error of particles
                nv_float B = 0.6f;
                nv_float position_bias = B * depth / (mpm->dt * (nv_float)mpm->substeps);

                if (depth <= 0.0f && normal_velocity >= 0.0f) continue;

                /*
                    Inelastic collision, only remove the approaching rtelative velocity.
                    No restitution and baumgarte.

                    TODO: Experiment with Baumgarte position bias because particles
                          stay stuck inside bodies. (divide by substep)
                */
                nv_float lambda = (position_bias - normal_velocity) / inv_mass_n;
                nv_float normal_impulse = NV_MAX(0.0f, lambda);

                nvVector2 impulse = nvVector2_mul(normal, normal_impulse);
                mpm->cells.velocity[node_i] = nvVector2_add(
                    mpm->cells.velocity[node_i],
                    nvVector2_mul(impulse, 1.0f / node_mass)
                );
                if (body->type == nvRigidBodyType_DYNAMIC) {
                    nvRigidBody_apply_impulse(body, nvVector2_neg(impulse), anchor);
                }

                // Friction, using the velocities updated by the normal impulse
                body_velocity = coupling_body_velocity_at(body, anchor);
                relative_velocity = nvVector2_sub(
                    mpm->cells.velocity[node_i], body_velocity
                );
                nvVector2 tangent = nvVector2_perp(normal);
                nv_float tangent_velocity = nvVector2_dot(relative_velocity, tangent);
                nv_float cross_t = nvVector2_cross(anchor, tangent);
                nv_float inv_mass_t = 1.0f / node_mass + body->invmass +
                    cross_t * cross_t * body->invinertia;
                if (inv_mass_t <= NV_FLOAT_TOLERANCE) continue;

                nv_float tangent_impulse = -tangent_velocity / inv_mass_t;
                if (!sticky) {
                    // same friction model as I use in contact constraints
                    nv_float max_friction = friction * nv_fabs(normal_impulse);
                    tangent_impulse = nv_fclamp(
                        tangent_impulse, -max_friction, max_friction
                    );
                }

                nvVector2 friction_impulse = nvVector2_mul(tangent, tangent_impulse);
                mpm->cells.velocity[node_i] = nvVector2_add(
                    mpm->cells.velocity[node_i],
                    nvVector2_mul(friction_impulse, 1.0f / node_mass)
                );
                if (body->type == nvRigidBodyType_DYNAMIC) {
                    nvRigidBody_apply_impulse(body, nvVector2_neg(friction_impulse), anchor);
                }
            }
        }
    }
}

void nvMPMSolver_G2P(nvMPMSpace *space) {
    for (size_t i = 0; i < space->n_particles; i++) {
        // Reset particle velocity because we calculate it from scratch each step
        // using the updated grid velocities.
        space->particles.velocity[i] = nvVector2_zero;

        // Zero motion of static particles
        if (space->particles.is_static[i]) {
            space->particles.C[i] = nvMatrix2_zero;

            // Do not reset F even for static particles in order to keep stress
            // consistent for neighbor particles.
            // space->particles.F[i] = nvMatrix2_identity;
            continue;
        }

        nvVector2 grid_position = nvMPMSpace_world_to_grid(space, space->particles.position[i]);
        nv_uint32 cell_idx_x = (nv_uint32)grid_position.x;
        nv_uint32 cell_idx_y = (nv_uint32)grid_position.y;
        nvVector2 cell_diff = nvVector2_sub(
            nvVector2_sub(grid_position, NV_VECTOR2((nv_float)cell_idx_x, (nv_float)cell_idx_y)),
            NV_VECTOR2(0.5f, 0.5f)
        );

        nvVector2 weights[3];
        quadratic_kernel(cell_diff, weights);

        // Constructing affine per-particle momentum matrix from APIC / MLS-MPM
        nvMatrix2 B = nvMatrix2_zero;

        // 3x3 neighboring cells
        for (size_t gx = 0; gx < 3; gx++) {
            for (size_t gy = 0; gy < 3; gy++) {
                float weight = weights[gx].x * weights[gy].y;

                nvVector2 nb_cell_pos = NV_VECTOR2(
                    (float)(cell_idx_x + gx - 1),
                    (float)(cell_idx_y + gy - 1)
                );
                if (
                    nb_cell_pos.x < 0.0f ||
                    nb_cell_pos.y < 0.0f ||
                    nb_cell_pos.x > (float)space->grid_width - 1.0f ||
                    nb_cell_pos.y > (float)space->grid_height - 1.0f
                ) {
                    continue;
                }
                nvVector2 nb_cell_dist = nvVector2_sub(
                    cell_center_world(space, (size_t)nb_cell_pos.x, (size_t)nb_cell_pos.y),
                    space->particles.position[i]
                );
                nv_uint32 nb_cell_idx = (nv_uint32)nb_cell_pos.y * space->grid_width + (nv_uint32)nb_cell_pos.x;

                nvVector2 weighted_vel = nvVector2_mul(space->cells.velocity[nb_cell_idx], weight);

                space->particles.velocity[i] = nvVector2_add(space->particles.velocity[i], weighted_vel);

                // APIC paper eq10, constructing inner term for B
                nvMatrix2 term = NV_MATRIX2(
                    weighted_vel.x * nb_cell_dist.x,
                    weighted_vel.y * nb_cell_dist.x,
                    weighted_vel.x * nb_cell_dist.y,
                    weighted_vel.y * nb_cell_dist.y
                );

                B = nvMatrix2_add(B, term);
            }
        }

        // TODO: Magic number 4?
        space->particles.C[i] = nvMatrix2_muls(B, 4.0f / (space->cell_size * space->cell_size));

        space->particles.C[i] = nvMatrix2_muls(space->particles.C[i], space->particles.affine_conservation[i]);

        // Advect particles
        space->particles.position[i] = nvVector2_add(
            space->particles.position[i],
            nvVector2_mul(space->particles.velocity[i], space->dt)
        );

        // Safety clamp to ensure particles don't exit domain and neighbors are valid
        nv_float safety_m = 1.0f;
        nvVector2 clamped_grid_position = nvMPMSpace_world_to_grid(space, space->particles.position[i]);
        clamped_grid_position.x = nv_fclamp(clamped_grid_position.x, safety_m, (nv_float)space->grid_width - safety_m);
        clamped_grid_position.y = nv_fclamp(clamped_grid_position.y, safety_m, (nv_float)space->grid_height - safety_m);
        space->particles.position[i] = nvMPMSpace_grid_to_world(space, clamped_grid_position);
    
        // Deformation gradient update - MPM course, eq.181
        nvMatrix2 Fp_new = nvMatrix2_identity;
        Fp_new = nvMatrix2_add(Fp_new, nvMatrix2_muls(space->particles.C[i], space->dt));
        space->particles.F[i] = nvMatrix2_mulm(Fp_new, space->particles.F[i]);

        // TODO: Hacky clamp
        // if (nvMatrix2_determinant(space->particles.F[i]) < NV_FLOAT_TOLERANCE) {
        //     space->particles.F[i] = nvMatrix2_identity;
        // }

        // Soft boundaries
        // TODO: Predicted position needs vel * dt?
        // nvVector2 next_pos = nvVector2_add(space->particles.position[i], nvVector2_mul(space->particles.velocity[i], space->dt));
        // float damping = 0.1f;
        // float wmin = 3.0f;
        // float xmax = (float)space->grid_width - (wmin + 1.0f);
        // float ymax = (float)space->grid_height - (wmin + 1.0f);
        // if (next_pos.x < wmin) space->particles.velocity[i].x += (wmin - next_pos.x) * damping;
        // if (next_pos.y < wmin) space->particles.velocity[i].y += (wmin - next_pos.y) * damping;
        // if (next_pos.x > xmax) space->particles.velocity[i].x += (xmax - next_pos.x) * damping;
        // if (next_pos.y > ymax) space->particles.velocity[i].y += (ymax - next_pos.y) * damping;
    }
}

void nvMPMSolver_finalize_particles(nvMPMSpace *space) {
    size_t n = space->n_particles;
    for (size_t i = n; i-- > 0;) {
        if (!is_particle_valid(space, i)) {
            // printf("Particle #%zu was invalid!\n", i);

            // Shift rest of the array back
            if (i < space->n_particles - 1) {
                size_t move_count = space->n_particles - i - 1;
                
                memmove(&space->particles.user_data[i], &space->particles.user_data[i + 1], sizeof(nv_uint32) * move_count);
                memmove(&space->particles.C[i], &space->particles.C[i + 1], sizeof(nvMatrix2) * move_count);
                memmove(&space->particles.F[i], &space->particles.F[i + 1], sizeof(nvMatrix2) * move_count);
                memmove(&space->particles.position[i], &space->particles.position[i + 1], sizeof(nvVector2) * move_count);
                memmove(&space->particles.velocity[i], &space->particles.velocity[i + 1], sizeof(nvVector2) * move_count);
                memmove(&space->particles.is_static[i], &space->particles.is_static[i + 1], sizeof(nv_bool) * move_count);
                memmove(&space->particles.mass[i], &space->particles.mass[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.material[i], &space->particles.material[i + 1], sizeof(nvMPMMaterial) * move_count);
                memmove(&space->particles.volume0[i], &space->particles.volume0[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.affine_conservation[i], &space->particles.affine_conservation[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.elastic_lambda[i], &space->particles.elastic_lambda[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.elastic_mu[i], &space->particles.elastic_mu[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.rest_density[i], &space->particles.rest_density[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.viscosity[i], &space->particles.viscosity[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.tait_stiffness[i], &space->particles.tait_stiffness[i + 1], sizeof(nv_float) * move_count);
                memmove(&space->particles.tait_power[i], &space->particles.tait_power[i + 1], sizeof(nv_float) * move_count);
            }

            space->n_particles--;
        }

        // printf(
        //     "Particle#%zu: %f, %f - %f,%f - [%f,%f,%f,%f] - [%f,%f,%f,%f]\n",
        //     i,
        //     space->particles.position[i].x,
        //     space->particles.position[i].y,
        //     space->particles.velocity[i].x,
        //     space->particles.velocity[i].y,
        //     space->particles.C[i].m[0],
        //     space->particles.C[i].m[1],
        //     space->particles.C[i].m[2],
        //     space->particles.C[i].m[3],
        //     space->particles.F[i].m[0],
        //     space->particles.F[i].m[1],
        //     space->particles.F[i].m[2],
        //     space->particles.F[i].m[3]
        // );
    }
}

void nvMPMSolver_calculate_volume(nvMPMSpace *space) {
    nvMPMSolver_P2G_scatter(space);

    for (size_t i = 0; i < space->n_particles; i++) {
        // Initial volume already calculated, skip
        if (space->particles.volume0[i] > 0.0f)
            continue;

        nvVector2 grid_position = nvMPMSpace_world_to_grid(space, space->particles.position[i]);
        nv_uint32 cell_idx_x = (nv_uint32)grid_position.x;
        nv_uint32 cell_idx_y = (nv_uint32)grid_position.y;
        nvVector2 cell_diff = nvVector2_sub(
            nvVector2_sub(grid_position, NV_VECTOR2((nv_float)cell_idx_x, (nv_float)cell_idx_y)),
            NV_VECTOR2(0.5f, 0.5f)
        );

        nvVector2 weights[3];
        quadratic_kernel(cell_diff, weights);

        float density = 0.0;

        // 3x3 neighboring cells
        for (size_t gx = 0; gx < 3; gx++) {
            for (size_t gy = 0; gy < 3; gy++) {
                float weight = weights[gx].x * weights[gy].y;

                nvVector2 nb_cell_pos = NV_VECTOR2(
                    (float)(cell_idx_x + gx - 1),
                    (float)(cell_idx_y + gy - 1)
                );

                if (nb_cell_pos.x < 0.0f || nb_cell_pos.y < 0.0f || nb_cell_pos.x > (float)space->grid_width - 1.0f || nb_cell_pos.y > (float)space->grid_height - 1.0f) continue;

                nv_uint32 nb_cell_idx = (nv_uint32)nb_cell_pos.y * space->grid_width + (nv_uint32)nb_cell_pos.x;

                density += space->cells.mass[nb_cell_idx] * weight;
            }
        }

        // Since this is 2d, "area" might be more correct
        density /= space->cell_size * space->cell_size;
        float volume = space->particles.mass[i] / density;
        space->particles.volume0[i] = volume;
    }
}
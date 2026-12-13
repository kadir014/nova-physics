/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#include "novaphysics/extensions/mpm/space.h"
#include "novaphysics/math.h"
#include "novaphysics/space.h"
#include "novaphysics/collision.h"
#include "novaphysics/broadphase.h"
#include "novaphysics/extensions/mpm/solver.h"


static void free_particles(nvMPMSpace *space) {
    if (!space) return;

    NV_FREE(space->particles.user_data);
    NV_FREE(space->particles.C);
    NV_FREE(space->particles.F);
    NV_FREE(space->particles.position);
    NV_FREE(space->particles.velocity);
    NV_FREE(space->particles.is_static);
    NV_FREE(space->particles.mass);
    NV_FREE(space->particles.material);
    NV_FREE(space->particles.volume0);
    NV_FREE(space->particles.affine_conservation);
    NV_FREE(space->particles.elastic_lambda);
    NV_FREE(space->particles.elastic_mu);
    NV_FREE(space->particles.rest_density);
    NV_FREE(space->particles.viscosity);
    NV_FREE(space->particles.tait_stiffness);
    NV_FREE(space->particles.tait_power);
}

static void free_grid(nvMPMSpace *space) {
    if (!space) return;

    NV_FREE(space->cells.velocity);
    NV_FREE(space->cells.mass);
}


nvMPMSpace *nvMPMSpace_new(
    nvAABB bounds,
    nv_float cell_size,
    size_t max_particles
) {
    if (
        !isfinite(cell_size) ||
        cell_size <= 0.0f ||
        !nvAABB_is_valid(bounds)
    ) {
        nv_set_error("Invalid MPM grid bounds or cell size.");
        return NULL;
    }

    nv_float width_f = (bounds.max_x - bounds.min_x) / cell_size;
    nv_float height_f = (bounds.max_y - bounds.min_y) / cell_size;
    size_t grid_width = (size_t)width_f;
    size_t grid_height = (size_t)height_f;

    // Given AABB is for minimal coverage only
    if ((nv_float)grid_width < width_f) grid_width++;
    if ((nv_float)grid_height < height_f) grid_height++;

    if (grid_width < 3 || grid_height < 3) {
        nv_set_error("Invalid MPM grid dimensions.");
        return NULL;
    }

    size_t n_cells = grid_width * grid_height;

    nvMPMSpace *space = NV_NEW_ZEROED(nvMPMSpace);
    NV_MEM_CHECK(space);

    space->particles.user_data = NV_MALLOC(sizeof(nv_uint32) * max_particles);
    if (!space->particles.user_data) goto fail;

    space->particles.C = NV_MALLOC(sizeof(nvMatrix2) * max_particles);
    if (!space->particles.C) goto fail;

    space->particles.F = NV_MALLOC(sizeof(nvMatrix2) * max_particles);
    if (!space->particles.F) goto fail;

    space->particles.position = NV_MALLOC(sizeof(nvVector2) * max_particles);
    if (!space->particles.position) goto fail;

    space->particles.velocity = NV_MALLOC(sizeof(nvVector2) * max_particles);
    if (!space->particles.velocity) goto fail;

    space->particles.is_static = NV_MALLOC(sizeof(nv_bool) * max_particles);
    if (!space->particles.is_static) goto fail;

    space->particles.mass = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.mass) goto fail;

    space->particles.material = NV_MALLOC(sizeof(nvMPMMaterial) * max_particles);
    if (!space->particles.material) goto fail;

    space->particles.volume0 = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.volume0) goto fail;

    space->particles.affine_conservation = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.affine_conservation) goto fail;

    space->particles.elastic_lambda = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.elastic_lambda) goto fail;

    space->particles.elastic_mu = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.elastic_mu) goto fail;

    space->particles.rest_density = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.rest_density) goto fail;

    space->particles.viscosity = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.viscosity) goto fail;

    space->particles.tait_stiffness = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.tait_stiffness) goto fail;

    space->particles.tait_power = NV_MALLOC(sizeof(nv_float) * max_particles);
    if (!space->particles.tait_power) goto fail;

    space->cells.velocity = NV_MALLOC(sizeof(nvVector2) * n_cells);
    if (!space->cells.velocity) goto fail;

    space->cells.mass = NV_MALLOC(sizeof(nv_float) * n_cells);
    if (!space->cells.mass) goto fail;

    space->grid_width = grid_width;
    space->grid_height = grid_height;
    space->grid_origin = NV_VECTOR2(bounds.min_x, bounds.min_y);
    space->cell_size = cell_size;
    space->inv_cell_size = 1.0f / cell_size;
    space->cell_size_sqr = cell_size * cell_size;

    space->dt = 0.0f;
    space->substeps = 0;
    space->gravity = NV_VECTOR2(0.0f, 9.81f);

    space->max_particles = max_particles;
    space->n_particles = 0;

    return space;

fail:
    free_particles(space);
    free_grid(space);
    NV_FREE(space);
    nv_set_error("Failed to allocate memory.");
    return NULL;
}

void nvMPMSpace_free(nvMPMSpace *space) {
    if (!space) return;

    free_particles(space);
    free_grid(space);
    NV_FREE(space);
}

void nvMPMSpace_clear(nvMPMSpace *space) {
    for (size_t i = 0; i < space->grid_width * space->grid_height; i++) {
        space->cells.velocity[i] = nvVector2_zero;
        space->cells.mass[i] = 0.0;
    }

    space->n_particles = 0;
}

void nvMPMSpace_add_fluid_particle(
    nvMPMSpace *space,
    nvVector2 position,
    nvVector2 velocity,
    nv_float mass,
    nv_float rest_density,
    nv_float viscosity,
    nv_float tait_stiffness,
    nv_float tait_power,
    nv_float affine_conservation,
    nv_bool is_static,
    nv_uint32 user_data
) {
    if (!space || space->n_particles >= space->max_particles) return;

    if (
        mass <= NV_FLOAT_TOLERANCE ||
        rest_density <= NV_FLOAT_TOLERANCE ||
        tait_power <= NV_FLOAT_TOLERANCE ||
        affine_conservation < 0.0f || affine_conservation > 1.0f
    ) {
        return;
    }

    nvVector2 grid_position = nvMPMSpace_world_to_grid(space, position);
    if (
        (grid_position.x <= 1.0f || grid_position.x > (nv_float)space->grid_width - 1.0f) ||
        (grid_position.y <= 1.0f || grid_position.y > (nv_float)space->grid_height - 1.0f)
    ) {
        return;
    }

    size_t i = space->n_particles;
    space->particles.user_data[i] = user_data;
    space->particles.is_static[i] = is_static;
    space->particles.C[i] = nvMatrix2_zero;
    space->particles.F[i] = nvMatrix2_identity;
    space->particles.position[i] = position;
    space->particles.velocity[i] = velocity;
    space->particles.mass[i] = mass;
    space->particles.material[i] = nvMPMMaterial_FLUID;
    space->particles.affine_conservation[i] = affine_conservation;

    space->particles.rest_density[i] = rest_density;
    space->particles.viscosity[i] = viscosity;
    space->particles.tait_stiffness[i] = tait_stiffness;
    space->particles.tait_power[i] = tait_power;

    space->particles.volume0[i] = 0.0f;
    space->particles.elastic_lambda[i] = 0.0f;
    space->particles.elastic_mu[i] = 0.0f;

    space->n_particles++;
}

void nvMPMSpace_add_elastic_particle(
    nvMPMSpace *space,
    nvVector2 position,
    nvVector2 velocity,
    nv_float mass,
    nv_float volume0,
    nv_float lame_lambda,
    nv_float lame_mu,
    nv_float affine_conservation,
    nv_bool is_static,
    nv_uint32 user_data
) {
    if (!space || space->n_particles >= space->max_particles) return;

    if (
        mass <= NV_FLOAT_TOLERANCE ||
        lame_lambda <= NV_FLOAT_TOLERANCE ||
        lame_mu <= NV_FLOAT_TOLERANCE ||
        affine_conservation < 0.0f || affine_conservation > 1.0f
    ) {
        return;
    }

    nvVector2 grid_position = nvMPMSpace_world_to_grid(space, position);
    if (
        (grid_position.x <= 1.0f || grid_position.x > (nv_float)space->grid_width - 1.0f) ||
        (grid_position.y <= 1.0f || grid_position.y > (nv_float)space->grid_height - 1.0f)
    ) {
        return;
    }

    size_t i = space->n_particles;
    space->particles.user_data[i] = user_data;
    space->particles.is_static[i] = is_static;
    space->particles.C[i] = nvMatrix2_zero;
    space->particles.F[i] = nvMatrix2_identity;
    space->particles.position[i] = position;
    space->particles.velocity[i] = velocity;
    space->particles.mass[i] = mass;
    space->particles.material[i] = nvMPMMaterial_ELASTIC;
    space->particles.affine_conservation[i] = affine_conservation;

    space->particles.rest_density[i] = 0.0f;
    space->particles.viscosity[i] = 0.0f;
    space->particles.tait_stiffness[i] = 0.0f;
    space->particles.tait_power[i] = 0.0f;

    space->particles.volume0[i] = volume0;
    space->particles.elastic_lambda[i] = lame_lambda;
    space->particles.elastic_mu[i] = lame_mu;

    space->n_particles++;
}

void nvMPMSpace_add_fluid_region(
    nvMPMSpace *space,
    nvAABB region,
    nv_float particles_per_cell,
    nvVector2 velocity,
    nv_float rest_density,
    nv_float viscosity,
    nv_float tait_stiffness,
    nv_float tait_power,
    nv_float affine_conservation,
    nv_uint32 user_data
) {
    // TODO
}

void nvMPMSpace_add_elastic_region(
    nvMPMSpace *space,
    nvAABB region,
    nv_float particles_per_cell,
    nvVector2 velocity,
    nv_float lame_lambda,
    nv_float lame_mu,
    nv_float affine_conservation,
    nv_uint32 user_data
) {
    // TODO
}

void nvMPMSpace_apply_brush(
    nvMPMSpace *space,
    nvVector2 position,
    nv_float radius,
    nvVector2 rel,
    nvMPMBrushType brush
) {
    nv_float real_hertz = 1.0f / ((nv_float)space->substeps * space->dt);
    nv_float sub_hertz = real_hertz;
    real_hertz /= (nv_float)space->substeps;

    for (size_t i = 0; i < space->n_particles; i++) {
        nvVector2 delta = nvVector2_sub(space->particles.position[i], position);
        if (nvVector2_dot(delta, delta) < radius * radius) {
            
            if (brush == nvMPMBrushType_DRAG) {
                nvVector2 drag = nvVector2_mul(rel, real_hertz * 0.75f);
                space->particles.velocity[i] = drag;
            }

            // else if (brush == nvMPMBrushType_PUSH) {
            //     nvVector2 dir = nvVector2_normalize(delta);
            //     nvVector2 r = nvVector2_add(position, nvVector2_mul(dir, radius));
            //     nvVector2 escape = nvVector2_sub(space->particles.position[i], r);
            //     escape = nvVector2_mul(escape, sub_hertz);
            //     space->particles.velocity[i] = nvVector2_sub(space->particles.velocity[i], escape);
            // }
            else if (brush == nvMPMBrushType_PUSH) {
                nvVector2 dir = nvVector2_normalize(delta);
                nvVector2 r = nvVector2_add(position, nvVector2_mul(dir, radius));
                nvVector2 escape = nvVector2_sub(space->particles.position[i], r);
                escape = nvVector2_mul(escape, sub_hertz);
                nv_float escape_mag = nvVector2_len(escape);

                nvVector2 sdir = delta.x > 0.0f ? NV_VECTOR2(1.0f, 0.0) : NV_VECTOR2(-1.0f, 0.0f);
                nvVector2 sescape = nvVector2_mul(sdir, escape_mag * 10.0f);

                space->particles.velocity[i] = nvVector2_add(space->particles.velocity[i], sescape);
            }

            else if (brush == nvMPMBrushType_SWIRL) {
                nvVector2 t = nvVector2_perp(nvVector2_normalize(delta));
                space->particles.velocity[i] = nvVector2_add(
                    space->particles.velocity[i],
                    nvVector2_mul(t, 1.5)
                );
            }
        }
    }
}

void nvMPMSpace_step(
    nvMPMSpace *mpm_space,
    nvSpace *rigid_space,
    nv_float dt,
    size_t substeps
) {
    if (
        !rigid_space ||
        !mpm_space ||
        substeps == 0 ||
        dt <= 0.0f
    ) {
        return;
    }

    mpm_space->dt = dt / (nv_float)substeps;
    mpm_space->substeps = substeps;

    /*
        Simulation route
        ----------------
        1. Clear grid
        2. P2G (two passes)
        3. Update grid velocities & apply external forces
        4. Two-way coupling between rigid bodies and grid cells
        5. G2P
    */

    nvMPMProfiler_reset(&mpm_space->profiler);
    nvMPMProfiler subprofiler = {0};
    nvPrecisionTimer timer, step_timer;
    NV_PROFILER_START(step_timer);

    for (size_t substep = 0; substep < mpm_space->substeps; substep++) {
        // Clear grid
        for (size_t i = 0; i < mpm_space->grid_width * mpm_space->grid_height; i++) {
            mpm_space->cells.velocity[i] = nvVector2_zero;
            mpm_space->cells.mass[i] = 0.0;
        }

        // The reason there are two P2G passes is, fluid density calculations
        // requires mass to be already accumulated in the grid beforehand.

        NV_PROFILER_START(timer);
        nvMPMSolver_P2G_scatter(mpm_space);
        NV_PROFILER_STOP(timer, subprofiler.p2g_scatter);

        NV_PROFILER_START(timer);
        nvMPMSolver_P2G_material(mpm_space);
        NV_PROFILER_STOP(timer, subprofiler.p2g_material);

        NV_PROFILER_START(timer);
        nvMPMSolver_grid_velocity(mpm_space);
        nvMPMSolver_finalize_grid(mpm_space);
        NV_PROFILER_STOP(timer, subprofiler.grid_velocity);

        NV_PROFILER_START(timer);
        nvMPMSolver_two_way_coupling(mpm_space, rigid_space);
        NV_PROFILER_STOP(timer, subprofiler.two_way_coupling);

        NV_PROFILER_START(timer);
        nvMPMSolver_G2P(mpm_space);
        nvMPMSolver_finalize_particles(mpm_space);
        NV_PROFILER_STOP(timer, subprofiler.g2p);

        // Accumulate back into the actual profiler
        mpm_space->profiler.p2g_scatter += subprofiler.p2g_scatter;
        mpm_space->profiler.p2g_material += subprofiler.p2g_material;
        mpm_space->profiler.grid_velocity += subprofiler.grid_velocity;
        mpm_space->profiler.two_way_coupling += subprofiler.two_way_coupling;
        mpm_space->profiler.g2p += subprofiler.g2p;
    }

    NV_PROFILER_STOP(step_timer, mpm_space->profiler.step);
}

size_t nvMPMSpace_total_memory_used(const nvMPMSpace *space) {
    size_t size = 0;
    if (!space) return size;

    // nvMPMSpace
    size += sizeof(nvMPMSpace);

    // nvMPMSpace->cells->velocity|mass
    size_t n_cells = space->grid_width + space->grid_height;
    size += sizeof(nvVector2) * n_cells;
    size += sizeof(nv_float) * n_cells;

    // nvMPMSpace->particles
    size_t max_particles = space->max_particles;
    size += sizeof(nv_uint32) * max_particles; // user_data
    size += sizeof(nvMatrix2) * max_particles; // C
    size += sizeof(nvMatrix2) * max_particles; // F
    size += sizeof(nvVector2) * max_particles; // position
    size += sizeof(nvVector2) * max_particles; // velocity
    size += sizeof(nv_bool) * max_particles; // is_static
    size += sizeof(nv_float) * max_particles; // mass
    size += sizeof(nvMPMMaterial) * max_particles; // material
    size += sizeof(nv_float) * max_particles; // affine_conservation
    size += sizeof(nv_float) * max_particles; // volume0
    size += sizeof(nv_float) * max_particles; // elastic_lambda
    size += sizeof(nv_float) * max_particles; // elastic_mu
    size += sizeof(nv_float) * max_particles; // rest_density
    size += sizeof(nv_float) * max_particles; // viscosity
    size += sizeof(nv_float) * max_particles; // tait_stiffness
    size += sizeof(nv_float) * max_particles; // tait_power

    return size;
}
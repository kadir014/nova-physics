/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_EXTENSIONS_MPM_SPACE_H
#define NOVAPHYSICS_EXTENSIONS_MPM_SPACE_H

#include "novaphysics/internal.h"
#include "novaphysics/extensions/mpm/matrix.h"
#include "novaphysics/extensions/mpm/material.h"
#include "novaphysics/aabb.h"
#include "novaphysics/vector.h"
#include "novaphysics/space.h"


/**
 * @file extensions/mpm/space.h
 * 
 * @brief MPM extension space.
 */


typedef struct {
    double step;
    double p2g_scatter;
    double p2g_material;
    double grid_velocity;
    double two_way_coupling;
    double g2p;
} nvMPMProfiler;

static inline void nvMPMProfiler_reset(nvMPMProfiler *profiler) {
    if (!profiler) return;
    profiler->step = 0.0;
    profiler->p2g_scatter = 0.0;
    profiler->p2g_material = 0.0;
    profiler->grid_velocity = 0.0;
    profiler->two_way_coupling = 0.0;
    profiler->g2p = 0.0;
}


typedef struct {
    // 32-bit per particle should be enough to encode any kind of data
    nv_uint32 *user_data;

    nvMatrix2 *C; // Affine velocity matrix
    nvMatrix2 *F; // Deformation gradient matrix
    nvVector2 *position;
    nvVector2 *velocity;

    // TODO: Would encode material data into one int be faster? (material | is_static | etc.)
    nv_bool *is_static;
    nv_float *mass;
    nvMPMMaterial *material;

    nv_float *affine_conservation;

    // Elastics & Plastics
    nv_float *volume0; // this is in 2D, rename to area0 ?
    nv_float *elastic_lambda;
    nv_float *elastic_mu;

    // Water
    nv_float *rest_density;
    nv_float *viscosity;
    nv_float *tait_stiffness;
    nv_float *tait_power;
} nvMPMParticles;

typedef struct {
    nvVector2 *velocity;
    nv_float *mass;
} nvMPMCells;

typedef struct {
    nvMPMParticles particles;
    size_t n_particles;
    size_t max_particles;
    nvMPMCells cells;

    size_t grid_width; /**< Number of grid cells along x */
    size_t grid_height; /**< Number of grid cells along y */
    nvVector2 grid_origin; /**< World-space lower-left corner of the grid */
    nv_float cell_size; /**< Uniform grid-cell width and height */
    nv_float inv_cell_size;
    nv_float cell_size_sqr;

    nvVector2 gravity;
    nv_float dt;
    size_t substeps;

    nvMPMProfiler profiler;
} nvMPMSpace;

/**
 * @brief Create an MPM space whose grid covers the requested bounds.
 *
 * The bounds are a minimum coverage. Grid dimensions are rounded up to whole
 * cells, so the resulting grid may extend past bounds.max_x/max_y.
 * 
 * @param bounds Domain boundaries for minimum coverage.
 * @param cell_size Dimension of one cell.
 * @param max_particles Number of space to allocate for particles.
 * @return `NULL` on error. Use @ref nv_get_error to get more information.
 */
nvMPMSpace *nvMPMSpace_new(
    nvAABB bounds,
    nv_float cell_size,
    size_t max_particles
);

/**
 * @brief Free MPM space and its resources.
 * 
 * It's safe to pass `NULL` to this function.
 * 
 * @param space MPM space.
 */
void nvMPMSpace_free(nvMPMSpace *space);

/**
 * @brief Clear all particle and grid data.
 * 
 * @param space MPM space.
 */
void nvMPMSpace_clear(nvMPMSpace *space);

/**
 * @brief Lower-level fluid particle creation functions.
 * 
 * Consider using @ref nvMPMSpace_add_fluid_region instead. It handles mass
 * and volume calculation automatically.
 * 
 * @param space MPM space.
 * @param position Position in world space.
 * @param velocity Initial linear velocity.
 * @param mass Mass.
 * @param rest_density Rest density. 
 * @param viscosity Viscosity.
 * @param tait_stiffness Stiffness value for Tait EoS. Higher values make the fluid less compressible.
 * @param tait_power Exponent for Tait EoS, usually around 4-8.
 * @param affine_conservation How much to conserve affine velocity, in range [0, 1].
 *                            For fluids, you can lower this to increase the viscosity effect
 *                            without straining the solver.
 * @param is_static Is the particle static (fixed in space)?
 * @param user_data User data.
 */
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
);

/**
 * @brief Lower-level elastic particle creation function.
 * 
 * Consider using @ref nvMPMSpace_add_elastic_region instead. It handles mass
 * and volume calculation automatically.
 * 
 * You can use @ref nvMPM_simple_elastic function to calculate Lamé parameters
 * from more inituitive parameters.
 * 
 * @param space MPM space.
 * @param position Position in world space.
 * @param velocity Initial linear velocity.
 * @param mass Mass.
 * @param volume0 Initial volume, leave 0 for calculation later on.
 * @param lame_lambda First Lamé parameter (λ).
 * @param lame_mu Second Lamé parameter (μ).
 * @param affine_conservation How much to conserve affine velocity, in range [0, 1].
 *                            For elastics, you can leave this at 1.
 * @param is_static Is the particle static (fixed in space)?
 * @param user_data User data.
 */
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
);

/**
 * @brief Create a region filled with fluid particles.
 * 
 * @param space MPM space.
 * @param region Region in world space.
 * @param particles_per_cell Density of number of particles per grid cell.
 * @param velocity Initial linear velocity.
 * @param rest_density Rest density.
 * @param viscosity Viscosity.
 * @param tait_stiffness Stiffness value for Tait EoS. Higher values make the fluid less compressible.
 * @param tait_power Exponent for Tait EoS, usually around 4-8.
 * @param affine_conservation How much to conserve affine velocity, in range [0, 1].
 *                            For fluids, you can lower this to increase the viscosity effect
 *                            without straining the solver.
 * @param user_data User data.
 */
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
);

/**
 * @brief Create a region filled with elastic particles.
 * 
 * You can use @ref nvMPM_simple_elastic function to calculate Lamé parameters
 * from more inituitive parameters.
 * 
 * @param space MPM space.
 * @param region Region in world space.
 * @param particles_per_cell Density of number of particles per grid cell.
 * @param velocity Initial linear velocity.
 * @param lame_lambda First Lamé parameter (λ).
 * @param lame_mu Second Lamé parameter (μ).
 * @param affine_conservation How much to conserve affine velocity, in range [0, 1].
 *                            For elastics, you can leave this at 1.
 * @param user_data User data.
 */
void nvMPMSpace_add_elastic_region(
    nvMPMSpace *space,
    nvAABB region,
    nv_float particles_per_cell,
    nvVector2 velocity,
    nv_float lame_lambda,
    nv_float lame_mu,
    nv_float affine_conservation,
    nv_uint32 user_data
);

/**
 * @brief Advance MPM simulation.
 * 
 * @param mpm_space MPM space.
 * @param rigid_space Rigid body space.
 * @param dt Time step size.
 * @param substeps Number of substeps.
 */
void nvMPMSpace_step(
    nvMPMSpace *mpm_space,
    nvSpace *rigid_space,
    nv_float dt,
    size_t substeps
);

/**
 * @brief Convert world coordinate to grid coordinate.
 * 
 * @param space MPM space.
 * @param p Coordinate in world space.
 * @return nvVector2
 */
static inline nvVector2 nvMPMSpace_world_to_grid(
    const nvMPMSpace *space,
    nvVector2 p
) {
    return NV_VECTOR2(
        (p.x - space->grid_origin.x) * space->inv_cell_size,
        (p.y - space->grid_origin.y) * space->inv_cell_size
    );
}

/**
 * @brief Convert grid coordinate to world coordinate.
 * 
 * @param space MPM space.
 * @param p Coordinate in grid space.
 * @return nvVector2
 */
static inline nvVector2 nvMPMSpace_grid_to_world(
    const nvMPMSpace *space,
    nvVector2 p
) {
    return NV_VECTOR2(
        space->grid_origin.x + p.x * space->cell_size,
        space->grid_origin.y + p.y * space->cell_size
    );
}

/**
 * @brief Get the total amount of memory used by this MPM space instance in bytes.
 * 
 * @param space MPM space.
 * @return size_t 
 */
size_t nvMPMSpace_total_memory_used(const nvMPMSpace *space);


/**
 * @brief Mouse interaction brush types.
 */
typedef enum {
    nvMPMBrushType_DRAG,
    nvMPMBrushType_PUSH,
    nvMPMBrushType_SWIRL
} nvMPMBrushType;

/**
 * @brief Mouse interaction helper.
 * 
 * @param space MPM space.
 * @param position Brush position.
 * @param radius Brush radius.
 * @param rel Relative brush movement since last frame.
 * @param brush Brush type.
 */
void nvMPMSpace_apply_brush(
    nvMPMSpace *space,
    nvVector2 position,
    nv_float radius,
    nvVector2 rel,
    nvMPMBrushType brush
);


#endif // NOVAPHYSICS_EXTENSIONS_MPM_SPACE_H

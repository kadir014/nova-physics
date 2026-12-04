/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_EXTENSIONS_MPM_SPACE_H
#define NOVAPHYSICS_EXTENSIONS_MPM_SPACE_H

#include "novaphysics/internal.h"
#include "novaphysics/vector.h"
#include "novaphysics/extensions/mpm/matrix.h"
#include "novaphysics/space.h"


/**
 * @file extensions/mpm/space.h
 * 
 * @brief MPM extension space.
 */


typedef enum {
    nvMPMMaterial_FLUID = 0,
    nvMPMMaterial_ELASTIC = 1,
} nvMPMMaterial;

typedef struct {
    // 32-bit per particle should be enough to encode any kind of data
    nv_uint32 *user_data;

    nvMatrix2 *C; // Affine velocity matrix
    nvMatrix2 *F; // Deformation gradient matrix
    nvVector2 *position;
    nvVector2 *velocity;

    nv_bool *is_static;
    nv_float *mass;
    nv_float *gravity_scale;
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
    float *mass;
} nvMPMCells;

typedef struct {
    nvMPMParticles particles;
    size_t n_particles;
    size_t max_particles;
    nvMPMCells cells;

    size_t grid_width;
    size_t grid_height;

    nvVector2 gravity;
    nv_float dt;
    size_t substeps;
} nvMPMSpace;

nvMPMSpace *nvMPMSpace_new(
    nv_float dt,
    size_t substeps,
    size_t grid_width,
    size_t grid_height,
    size_t max_particles
);

void nvMPMSpace_free(nvMPMSpace *space);

void nvMPMSpace_clear(nvMPMSpace *space);

void nvMPMSpace_add_fluid_particle_simple(
    nvMPMSpace *space,
    nvVector2 position,
    nvVector2 velocity,
    nv_float mass,
    nv_float rest_density,
    nv_float viscosity,
    nv_float stiffness,
    nv_uint32 user_data
);

void nvMPMSpace_add_fluid_particle_full(
    nvMPMSpace *space,
    nvVector2 position,
    nvVector2 velocity,
    nv_float mass,
    nv_float gravity_scale,
    nv_float rest_density,
    nv_float viscosity,
    nv_float tait_stiffness,
    nv_float tait_power,
    nv_float affine_conservation,
    nv_bool is_static,
    nv_uint32 user_data
);

void nvMPMSpace_add_elastic_particle_simple(
    nvMPMSpace *space,
    nvVector2 position,
    nvVector2 velocity,
    nv_float mass,
    nv_float stiffness,
    nv_bool is_static,
    nv_uint32 user_data
);

void nvMPMSpace_add_elastic_particle_full(
    nvMPMSpace *space,
    nvVector2 position,
    nvVector2 velocity,
    nv_float mass,
    nv_float gravity_scale,
    nv_float volume0,
    nv_float elastic_lambda,
    nv_float elastic_mu,
    nv_float affine_conservation,
    nv_bool is_static,
    nv_uint32 user_data
);

/**
 * @brief Calculate the volume of elastic material.
 * 
 * Call this once *after* placing all particles on the grid.
 * 
 * TODO: Give particles a "calculated_volume" flag, so this only calculates the volume of new particles.
 * 
 * @param space MPM space. 
 */
void nvMPMSpace_calculate_volume(nvMPMSpace *space);

void nvMPMSpace_step(nvMPMSpace *mpm_space, nvSpace *rigid_space);

typedef enum {
    nvMPMBrushType_DRAG,
    nvMPMBrushType_SWIRL
} nvMPMBrushType;

void nvMPMSpace_apply_brush(
    nvMPMSpace *space,
    nvVector2 position,
    nv_float radius,
    nvVector2 rel,
    nvMPMBrushType brush
);



#endif // NOVAPHYSICS_EXTENSIONS_MPM_SPACE_H
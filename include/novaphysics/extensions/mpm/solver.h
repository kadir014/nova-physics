/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_EXTENSIONS_MPM_SOLVER_H
#define NOVAPHYSICS_EXTENSIONS_MPM_SOLVER_H

#include "novaphysics/internal.h"
#include "novaphysics/space.h"
#include "novaphysics/extensions/mpm/space.h"


/**
 * @file extensions/mpm/solver.h
 * 
 * @brief MPM extension solver.
 */


/**
 * @brief Scatter mass and affine momentum of particles onto grid.
 * 
 * This first pass of P2G is needed for fluids (density calculation).
 * 
 * @param space MPM space. 
 */
void nvMPMSolver_P2G_scatter(nvMPMSpace *space);

/**
 * @brief Solve constituive material models and scatter velocity onto grid.
 * 
 * @param space MPM space.
 */
void nvMPMSolver_P2G_material(nvMPMSpace *space);

/**
 * @brief Update grid velocities.
 * 
 * Convert grid momentum into velocity, apply external forces and enforce boundaries.
 * 
 * @param space MPM space.
 */
void nvMPMSolver_grid_velocity(nvMPMSpace *space);

/**
 * @brief Finalize grid state.
 * 
 * Zero-out static grid cells and eliminate non-finite.
 * 
 * @param space MPM space.
 */
void nvMPMSolver_finalize_grid(nvMPMSpace *space);

/**
 * @brief Two-way coupling between rigid bodies and grid cells.
 * 
 * Current approach treats each cell as a rigid "circle" with a margin,
 * solves the velocities and adds a baumgarte-like energy to solve penetration.
 * 
 * @param mpm_space MPM space.
 * @param rigid_space Rigid body space.
 */
void nvMPMSolver_two_way_coupling(nvMPMSpace *mpm_space, nvSpace *rigid_space);

/**
 * @brief Gather state back into particles.
 * 
 * @param space MPM space.
 */
void nvMPMSolver_G2P(nvMPMSpace *space);

/**
 * @brief Finalize particle state, eliminate invalid particles.
 * 
 * @param space MPM space.
 */
void nvMPMSolver_finalize_particles(nvMPMSpace *space);

/**
 * @brief Calculate the volume of elastic material.
 * 
 * Call this once *after* placing all particles on the grid.
 * 
 * @param space MPM space.
 */
void nvMPMSolver_calculate_volume(nvMPMSpace *space);


#endif // NOVAPHYSICS_EXTENSIONS_MPM_SOLVER_H
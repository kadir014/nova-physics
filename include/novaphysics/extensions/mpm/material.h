/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_EXTENSIONS_MPM_MATERIAL_H
#define NOVAPHYSICS_EXTENSIONS_MPM_MATERIAL_H

#include "novaphysics/internal.h"

/**
 * @file extensions/mpm/material.h
 * 
 * @brief MPM extension material definition and helpers.
 */


/**
 * @brief Types of material models supported in this MPM implementation.
 */
typedef enum {
    nvMPMMaterial_FLUID, /**< Weakly-compressible fluid model using Tait equation of state. */
    nvMPMMaterial_ELASTIC /**< Hyper-elastic solid model using Neo-Hookean. */
} nvMPMMaterial;


/**
 * @brief Calculate elastic material terms from simpler paramaters.
 * 
 * @param stiffness Overall stiffness of the elastic material.
 * 
 *                  This represents Young's Modulus, it's usually a logarithmic scale.
 *                  For example, 1e3 for a *very* soft jelly, 1e4 for rubber,
 *                  1e5 and above for stiffer solids. You should test the values
 *                  in your simulation configuration too, higher stiffness requires
 *                  smaller timestep or higher substeps.
 * @param volume_ratio Volume preservation ratio for compressibility. Higher values
 *                     resist compression more.
 * 
 *                     This is Poisson's ratio, it's a linear scale in range [0, 0.5).
 *                     Approaching 0.5 gets closer to division by 0, so be careful with
 *                     higher values.
 * @param lame_lambda Out pointer to Lamé λ.
 * @param lame_mu Out pointer to Lamé μ.
 * @return Non-zero on invalid parameters. 
 */
static inline int nvMPM_simple_elastic(
    nv_float stiffness,
    nv_float volume_ratio,
    nv_float *lame_lambda,
    nv_float *lame_mu
) {
    if (!lame_lambda || !lame_mu) return 1;
    if (stiffness <= 0.0f || volume_ratio <= 0.0f) return 2;

    // Exact v=0.5 leads to divide by 0.
    nv_float max_v = 0.5f - NV_FLOAT_TOLERANCE;
    volume_ratio = NV_MIN(volume_ratio, max_v);

    nv_float e = stiffness;
    nv_float v = volume_ratio;

    nv_float z = 1.0f + v;
    *lame_lambda = (e * v) / (z * (1.0f - 2.0f * v));
    *lame_mu = e / (2.0f * z);

    return 0;
}


#endif // NOVAPHYSICS_EXTENSIONS_MPM_MATERIAL_H
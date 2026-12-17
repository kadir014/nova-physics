/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_SPACE_SETTINGS_H
#define NOVAPHYSICS_SPACE_SETTINGS_H

#include "novaphysics/internal.h"
#include "novaphysics/constraints/constraint.h"


/**
 * @file space_settings.h
 * 
 * @brief Physics space simulation settings.
 */


/**
 * @brief Space settings struct.
 */
typedef struct {
    nv_float baumgarte; /**< Baumgarte stabilization factor is used to correct constraint erros by feeding a fraction back to the velocity constraints. 
                             
                             This can add some energy to the system. Lower values make constraints spongier, higher values
                             make them stiffer but with more overshoot.
                             
                             It's a value between [0, 1]. For a game, it's best to leave this at the default value 0.2. */

    nv_float penetration_slop; /**< Amount of penetration error allowed in collisions.

                                    The reason we allow some error is for stability and avoid jitter.
                                    This value is dependant on the sizes of objects in your scene.

                                    The default value 0.05 units work best with objects that are are typically 0.5 - 10 units,
                                    this means the collision may rest overlapping UNTIL they pass this 0.05 units threshold of penetration.

                                    However, if all your objects are 10 units and above, you might increase the penetration
                                    slop value to 0.5 units. Same with even bigger objects, adjust this value proportionally.
    
                                    Please read the 'Units, Scales and Measurements' page in documentation. */

    nv_uint32 velocity_iterations; /**< Nova uses Sequential Impulses (also known as Projected Gauss-Seidel) with Baumgarte Stabilization, which is an iterative method.
                                        
                                        This value defines the number of iterations done by the solver in order to solve velocity constraints.
                                        If you have high number of iterations, constraints should converge to a better solution
                                        with the cost of more load on CPU. Lower number of iterations can result in poor
                                        accuracy and the simulation may look spongy.
                                        
                                        The default value is 8. For a game, 6-10 should be sufficient. */

    nv_float dt; /**< Length of one simulation timestep in seconds.

                      This is the total time per @ref nvSpace_step call, not per substep.
    
                      A fixed timestep is recommended. Large or rapidly changing timesteps
                      can cause jitter or instability and make results harder to reproduce.
                      
                      Default is 60 Hz (1 / 60 seconds). */

    nv_uint32 substeps; /**< Number of equal substeps per simulation step, at least 1.
    
                             Each lasts `dt / substeps` seconds and runs the whole simulation,
                             including collision detection, so performance cost grows roughly linearly.
                             
                             A game usually doesn't require any substeps, but you can adjust
                             if your game has very high stacks, fast objects or stiff constraints.
                             
                             Default is 1. */

    nv_bool determinism; /**< Ensure run-to-run determinism.

                              When enabled, the same binary compiled on the same machine given the same inputs
                              in the same order, produces identical results on every run.
                              This is NOT guaranted across different CPU architectures, compilers or build flags.

                              Disabling this *may* give some increase in performance as tasks dedicated to ensuring
                              determinism are skipped, such as sorting contact constraints in a consistent order, which
                              has some cost, even if highly dependent on the scene.
                              
                              You can disable it if your game doesn't care about determinism (reproducible simulations,
                              replays, networking rollback) and want to get the maximum performance.
                              
                              On by default. */

    nv_float linear_damping; /**< Amount of global damping applied to linear motion.

                                  Removes a fraction of kinetic energy, which helps counter energy added by numerical error.

                                  Instead of changing this value, you should change damping scales
                                  of individual bodies (@ref nvRigidBody_set_linear_damping_scale). */

    nv_float angular_damping; /**< Same as `linear_damping` but for angular motion. */

    nv_bool warmstarting; /**< Whether to allow warmstarting for constraints or not.
                               
                               This is a really neat feature of Gauss-Seidel based solvers that
                               allows to have greatly increased stability with little overhead.

                               For a game, you don't really have any reason to turn this off,
                               unless you're debugging the solver.
                               
                               On by default. */

    nvCoefficientMix restitution_mix; /**< How the restitution coefficients of two touching
                                           bodies are combined into one.
                                           
                                           Default is `nvCoefficientMix_SQRT`. */

    nvCoefficientMix friction_mix; /**< How the friction coefficients of two touching bodies
                                        are combined into one.
                                        
                                        Default is `nvCoefficientMix_SQRT`. */

} nvSpaceSettings;


#endif
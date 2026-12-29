/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_NARROWPHASE_H
#define NOVAPHYSICS_NARROWPHASE_H

#include "novaphysics/internal.h"
#include "novaphysics/body.h"
#include "novaphysics/shape.h"
#include "novaphysics/contact.h"
#include "novaphysics/core/array.h"
#include "novaphysics/core/refarray.h"


/**
 * @file narrowphase.h
 * 
 * @brief Narrow-phase.
 */


// TODO: Write docs for narrowphase scheduler helper structs

typedef struct {
    nv_bool had_old;
    nvPersistentContactPair pcp;
} nvNarrowPhaseCandidate;

typedef struct {
    struct nvSpace *space;
    size_t begin;
    size_t end;
    nvArray *candidates;
} nvNarrowPhaseRange;

typedef struct {
    nvNarrowPhaseRange *ranges;
    nvRefArray *worker_candidates;
} nvNarrowPhaseScratch;


/**
 * @brief Check the final geometry between bodies after finding possible collision
 *        pairs using broad-phase algorithms and update collision informations.
 * 
 * @param space Space
 */
void nv_narrow_phase(struct nvSpace *space);


#endif
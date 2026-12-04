/*

  This file is a part of the Nova Physics Engine
  project and distributed under the MIT license.

  Copyright © Kadir Aksoy
  https://github.com/kadir014/nova-physics

*/

#ifndef NOVAPHYSICS_EXTENSIONS_MPM_MATRIX_H
#define NOVAPHYSICS_EXTENSIONS_MPM_MATRIX_H

#include "novaphysics/internal.h"
#include "novaphysics/vector.h"


/**
 * @brief 2x2 matrix in column-major order.
 */
typedef struct {
    nv_float m[4];
} nvMatrix2;


/**
 * @brief Initialize nvMatrix2 literal.
 * 
 * @param m Array of elements in column-major order.
 * @return nvMatrix2
 */
#define NV_MATRIX2(...) ((nvMatrix2){{__VA_ARGS__}})

/**
 * @brief Constant 2x2 zero matrix.
 */
static const nvMatrix2 nvMatrix2_zero = {
    {
        0.0f, 0.0f,
        0.0f, 0.0f
    }
};


/**
 * @brief Constant 2x2 identity matrix.
 */
static const nvMatrix2 nvMatrix2_identity = {
    {
        1.0f, 0.0f,
        0.0f, 1.0f
    }
};


#define nvMatrix2_get(mat, row, col) (mat.m[(col) * 2 + (row)])

#define nvMatrix2_set(mat, row, col, value) (mat.m[(col) * 2 + (row)] = (value))


/**
 * @brief Add two matrices together.
 * 
 * @param a First matrix.
 * @param b Second matrix.
 * @return nvMatrix2
 */
static inline nvMatrix2 nvMatrix2_add(nvMatrix2 a, nvMatrix2 b) {
    return NV_MATRIX2(
        a.m[0] + b.m[0],
        a.m[1] + b.m[1],
        a.m[2] + b.m[2],
        a.m[3] + b.m[3]
    );
}

/**
 * @brief Subtract a matrix from another.
 * 
 * @param a First matrix.
 * @param b Second matrix.
 * @return nvMatrix2
 */
static inline nvMatrix2 nvMatrix2_sub(nvMatrix2 a, nvMatrix2 b) {
    return NV_MATRIX2(
        a.m[0] - b.m[0],
        a.m[1] - b.m[1],
        a.m[2] - b.m[2],
        a.m[3] - b.m[3]
    );
}

/**
 * @brief Multiply a matrix by a scalar.
 * 
 * @param m Matrix.
 * @param s Scalar.
 * @return nvMatrix2
 */
static inline nvMatrix2 nvMatrix2_muls(nvMatrix2 m, nv_float s) {
    return NV_MATRIX2(
        m.m[0] * s,
        m.m[1] * s,
        m.m[2] * s,
        m.m[3] * s
    );
}

/**
 * @brief Multiply a matrix by a vector.
 * 
 * @param m Matrix.
 * @param v 2D vector.
 * @return nvVector2
 */
static inline nvVector2 nvMatrix2_mulv(nvMatrix2 m, nvVector2 v) {
    return NV_VECTOR2(
        m.m[0] * v.x + m.m[2] * v.y,
        m.m[1] * v.x + m.m[3] * v.y
    );
}

/**
 * @brief Multiply two matrices together.
 * 
 * @param a First matrix.
 * @param b Second matrix.
 * @return nvMatrix2
 */
static inline nvMatrix2 nvMatrix2_mulm(nvMatrix2 a, nvMatrix2 b) {
    return NV_MATRIX2(
        a.m[0] * b.m[0] + a.m[2] * b.m[1],
        a.m[1] * b.m[0] + a.m[3] * b.m[1],
        a.m[0] * b.m[2] + a.m[2] * b.m[3],
        a.m[1] * b.m[2] + a.m[3] * b.m[3]
    );
}

/**
 * @brief Determinant of the matrix.
 * 
 * Determinant for 2x2 matrix: det(A) = ad - bc
 * 
 * @param m Matrix.
 * @return nv_float
 */
static inline nv_float nvMatrix2_determinant(nvMatrix2 m) {
    return m.m[0] * m.m[3] - m.m[2] * m.m[1];
}

/**
 * @brief Transpose a matrix.
 * 
 * @param m Matrix.
 * @return nvMatrix2
 */
static inline nvMatrix2 nvMatrix2_transpose(nvMatrix2 m) {
    return NV_MATRIX2(
        m.m[0],
        m.m[2],
        m.m[1],
        m.m[3]
    );
}

/**
 * @brief Inverse a matrix.
 * 
 * @param m Matrix.
 * @return nvMatrix2 
 */
static inline nvMatrix2 nvMatrix2_inverse(nvMatrix2 m) {
    nv_float det = nvMatrix2_determinant(m);

    if (nv_fabs(det) < NV_FLOAT_TOLERANCE) {
        return nvMatrix2_zero;
    }

    nv_float inv_det = 1.0f / det;
    return NV_MATRIX2(
        m.m[3] * inv_det,
        -m.m[1] * inv_det,
        -m.m[2] * inv_det,
        m.m[0] * inv_det
    );
}

static inline nv_bool nvMatrix2_is_valid(nvMatrix2 m) {
    return (
        isfinite(m.m[0]) &&
        isfinite(m.m[1]) &&
        isfinite(m.m[2]) &&
        isfinite(m.m[3])
    );
}


#endif // NOVAPHYSICS_EXTENSIONS_MPM_MATRIX_H
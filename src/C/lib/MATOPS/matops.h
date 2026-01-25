#ifndef MATOPS_LIB_H
#define MATOPS_LIB_H

// ---- MATRIX OPERATIONS LIBRARY ---
// This lib contains the definitions for basic matrix and vector operations used in the project.
//
// Matrices are defined as arrays with numRows rows and numColumns columns, in the code they are stored as 1D arrays like:
// float A[numRows * numColumns] = {
//      a00, a01, ..., a2numColumns
//      a10, a11, ..., a2numColumns,
//      a20, a21, ..., a2numColumns,
//              .......
//  }

// ***INCLUSIONS***
#include <stdint.h>
#include <stddef.h>
// ***END INCLUSIONS***

// ***DEFINITIONS AND MACROS***

// Macro for converting from row-column indexing to row only indexing
#define IDX(r, c, cols) ((r) * (cols) + (c))

// ***END DEFINITIONS AND MACROS***


// ***ENUMERATORS***

// Error feedback enumerator
typedef enum
{
    MATH_ERR_OK = 0,        // all good
    MATH_ERR_NULL_PTR = -1,     // null pointer to array passed into function
    MATH_ERR_BAD_DIM = 1,       // zero dimension array passed into function
    MATH_ERR_DIM_MISMATCH = 2,  // matmul dimension mismatch
    MATH_ERR_INPLACE_NOT_SUPPORTED = 3,     // does not support A = A*B and similar for matrix ops
    MATH_ERR_CROSS_DIM_MISMATCH = 4,        // cross product vectors not 3x1
    MATH_ERR_ZERO_NORM = 5,
} mat_op_err_enum;

// ***END ENUMERATORS***


// ***FUNCTION DECLARATIONS***

// Matrix addition
mat_op_err_enum mat_addsub(const float *A, 
             const float *B, 
             float *C, 
             size_t numRows, 
             size_t numColumns,
             int sign);

// Matrix multiplication
mat_op_err_enum mat_mul(
             const float *A, 
             const float *B, 
             float *C, 
             size_t rowsA, 
             size_t columnsA,
             size_t rowsB,
             size_t columnsB);

// Dot product
mat_op_err_enum dot_prod(
             const float *A, 
             const float *B, 
             float *C,
             size_t rowsA,
             size_t rowsB);

// Cross product
mat_op_err_enum cross_product(
             const float *A, 
             const float *B, 
             float *C);

mat_op_err_enum norm2(
        const float *A,
        float *result,
        size_t rowsA);

mat_op_err_enum norm_vec(
            const float *A,
            float *result,
            size_t rowsA,
            size_t rowsRes);

mat_op_err_enum mat_transpose(const float *A,
            float *result,
            size_t rowsA,
            size_t rowsRes);

// ***FUNCTION DECLARATIONS END***

#endif
#include <matops.h>


// Matrix add/subtract definition
mat_op_err_enum mat_addsub(
             const float *A, 
             const float *B, 
             float *C, 
             size_t numRows, 
             size_t numColumns,
             int sign)
{

    if(!A || !B || !C) return MATH_ERR_NULL_PTR;

    for(size_t r = 0; r < numRows; r++)
    {
        for(size_t c = 0; c < numColumns; c++)
        {
            size_t i = IDX(r, c, numColumns);

            // sign is 1 or -1 integer to 
            C[i] = A[i] + sign * B[i];
        }
    }
    
    return MATH_ERR_OK;

}


// Matrix multiplication definition
mat_op_err_enum mat_mul(
             const float *A, 
             const float *B, 
             float *C, 
             size_t rowsA, 
             size_t columnsA,
             size_t rowsB,
             size_t columnsB)
{
    if(!A || !B || !C) 
        return MATH_ERR_NULL_PTR;

    if(rowsA == 0 || columnsA == 0 || rowsB == 0 || columnsB == 0) 
        return MATH_ERR_BAD_DIM;

    if(columnsA != rowsB) 
        return MATH_ERR_DIM_MISMATCH;
    
    if (C == A || C == B)
        return MATH_ERR_INPLACE_NOT_SUPPORTED; // A = A * B not supported for matrices. Define C as A_new

    for (size_t r = 0; r < rowsA; r++)
    {
        for (size_t c = 0; c < columnsB; c++)
        {
            float acc = 0.0f;

            for (size_t k = 0; k < columnsA; k++)
            {
                acc += A[IDX(r, k, columnsA)] *
                       B[IDX(k, c, columnsB)];
            }

            C[IDX(r, c, columnsB)] = acc;
        }
    }

    return MATH_ERR_OK;
}

mat_op_err_enum dot_prod(
             const float *A, 
             const float *B, 
             float *C,
             size_t rowsA,
             size_t rowsB)
{
    if(!A || !B || !C) 
        return MATH_ERR_NULL_PTR;

    if(rowsA == 0 ||  rowsB == 0) 
        return MATH_ERR_BAD_DIM;

    if (rowsA != rowsB)
        return MATH_ERR_DIM_MISMATCH;


    float acc = 0.0f;

    for (size_t i = 0; i < rowsA; i++)
    {

        acc += A[i] * B[i];
    }

    *C = acc;

    return MATH_ERR_OK;
}

// Cross product
mat_op_err_enum cross_product(
             const float *A, 
             const float *B, 
             float *C)
{
    if(!A || !B || !C) 
        return MATH_ERR_NULL_PTR;

    // Evaluate cross product
    C[0] = A[1]*B[2] - A[2]*B[1];
    C[1] = A[2]*B[0] - A[0]*B[2];
    C[2] = A[0]*B[1] - A[1]*B[0];

    return MATH_ERR_OK;
}

// Euclidian norm
mat_op_err_enum norm2(
        const float *A,
        float *result,
        size_t rowsA)
{

    if(!A) 
        return MATH_ERR_NULL_PTR;

    if(rowsA == 0) 
        return MATH_ERR_BAD_DIM;


    float acc = 0.0f;
    for (size_t i = 0; i < rowsA; i++)
    {
        acc += A[i]*A[i];
    }

    *result = sqrtf(acc);

    return MATH_ERR_OK;
}

// vector normalization
mat_op_err_enum norm_vec(
            const float *A,
            float *result,
            size_t rowsA,
            size_t rowsRes)
{
    if(!A || !result) 
        return MATH_ERR_NULL_PTR;

    if(rowsA == 0 || rowsRes == 0) 
        return MATH_ERR_BAD_DIM;
    
    if(rowsA != rowsRes)
        return MATH_ERR_DIM_MISMATCH;

    float normVal; 
    mat_op_err_enum callback = norm2(A, &normVal, rowsA);

    if (callback != MATH_ERR_OK)
        return callback;
    
    if (normVal == 0)
        return MATH_ERR_ZERO_NORM;
    
    // Normalize element-wise
    float normReciprocal = 1.0f / normVal;
    for (size_t i = 0; i < rowsA; i++)
    {
        result[i] = A[i] * normReciprocal;
    }

    return MATH_ERR_OK;
}


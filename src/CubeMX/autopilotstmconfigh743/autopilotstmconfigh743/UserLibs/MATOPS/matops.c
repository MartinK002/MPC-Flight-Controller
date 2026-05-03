#include <matops.h>


// Matrix add/subtract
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


// Matrix multiplication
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

// Dot product of vectors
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

// Cross product of vectors
mat_op_err_enum cross_prod(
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

// Euclidian norm of vector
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

// Vector normalization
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

// Matrix transposition
mat_op_err_enum mat_transpose(const float *A,
            float *result,
            size_t rowsA,
            size_t columnsA)
{
    if (!A || !result)
        return MATH_ERR_NULL_PTR;

    if (rowsA == 0 || columnsA == 0)
        return MATH_ERR_BAD_DIM;

    for (size_t r = 0; r < rowsA; r++)
    {
        for (size_t c = 0; c < columnsA; c++)
        {
            // result matrix is now columnsA x rowsA
            result[IDX(c, r, rowsA)] = A[IDX(r, c, columnsA)];
        }
    }

    return MATH_ERR_OK;
}


// Cholesky decomposition
/*NOTE: A must be symmetric, positive definite*/
mat_op_err_enum cholesky(
            const float *A,
            float *L,
            size_t dimA)
{

    if (!A || !L)
        return MATH_ERR_NULL_PTR;

    if (dimA == 0)
        return MATH_ERR_BAD_DIM;


    for (size_t i = 0; i < dimA*dimA; i++)
        L[i] = 0.0f;
    
    
    for (size_t r = 0; r < dimA; r++)
    {
        for (size_t c = 0; c <= r; c++)
        {
          float sum = A[IDX(r, c, dimA)];

          for (size_t k = 0; k < c; k++)
            sum -= L[IDX(r, k, dimA)] * L[IDX(c, k, dimA)];

          if (r == c)
          {
            if(sum <= 0.0f)
                return MATH_ERR_NOT_POS_DEF;
            
            L[IDX(r, c, dimA)] = sqrtf(sum);
          }
          else
          {
            L[IDX(r, c, dimA)] = sum / L[IDX(c, c, dimA)];
          }
        }   
    }
    
    return MATH_ERR_OK;

}

// quat to euler angles
mat_op_err_enum quat_to_eul(
    const float *q,   
    float *phi,       
    float *theta,     
    float *psi) 
{
    if (!q || !phi || !theta || !psi)
        return MATH_ERR_NULL_PTR;

    float q0 = q[0];
    float q1 = q[1];
    float q2 = q[2];
    float q3 = q[3];

    // roll
    *phi = atan2f(
        2.0f * (q0*q1 + q2*q3),
        1.0f - 2.0f * (q1*q1 + q2*q2)
    );

    // pitch
    float s = 2.0f * (q0*q2 - q3*q1);
    s = fmaxf(-1.0f, fminf(1.0f, s));   // clamp
    *theta = atan2f(2*(q0*q2 - q3*q1), sqrtf(1 - s*s));

    // yaw
    *psi = atan2f(
        2.0f * (q0*q3 + q1*q2),
        1.0f - 2.0f * (q2*q2 + q3*q3)
    );

    return MATH_ERR_OK;
}

mat_op_err_enum mat_scale(const float *A, 
                          const float scale, 
                          float *res, 
                          size_t rows,
                          size_t columns)
{

    if (!A || !res)
        return MATH_ERR_NULL_PTR;

    if (rows == 0 || columns == 0)
        return MATH_ERR_BAD_DIM;
    

    for (size_t r = 0; r < rows; r++)
    {
        for (size_t c = 0; c < columns; c++)
        {
            res[IDX(r, c, columns)] = scale * A[IDX(r, c, columns)];
        }
    }

    return MATH_ERR_OK;
}

inline mat_op_err_enum quat_mul(const float *q1,
                                const float *q2,
                                float *res)
{
    if (!q1 || !q2 || !res)
        return MATH_ERR_NULL_PTR;

    float q[4];

    float a1 = q1[0];
    float b1 = q1[1];
    float c1 = q1[2];
    float d1 = q1[3];

    float a2 = q2[0];
    float b2 = q2[1];
    float c2 = q2[2];
    float d2 = q2[3];

    q[0] = a1*a2 - b1*b2 - c1*c2 - d1*d2;
    q[1] = a1*b2 + b1*a2 + c1*d2 - d1*c2;
    q[2] = a1*c2 - b1*d2 + c1*a2 + d1*b2;
    q[3] = a1*d2 + b1*c2 - c1*b2 + d1*a2;

    mat_op_err_enum merr = norm_vec(q, res, 4, 4);
    if(merr != MATH_ERR_OK)
        return merr;

    return MATH_ERR_OK;
}


mat_op_err_enum qr_givens(float * restrict A,
                          size_t rows,
                          size_t cols)
{
    if(!A)
        return MATH_ERR_NULL_PTR;

    for(size_t j = 0; j < cols; j++)
    {
        for(size_t i = rows - 1; i > j; i--)
        {

            float * restrict row_upper = A + (i-1) * cols;
            float * restrict row_lower = A + i * cols;

            float a = row_upper[j];
            float b = row_lower[j];

            if(fabsf(b) < 1e-7f * fabsf(a) || (fabsf(a) < 1e-12f && fabsf(b) < 1e-12f))
                continue;

            float oneOverr = 1.0f / sqrtf(a*a + b*b);
            float c        =  a * oneOverr;
            float s        = -b * oneOverr;

            float * restrict pu = row_upper + j;
            float * restrict pl = row_lower + j;
            size_t len = cols - j;

            for(size_t k = 0; k < len; k++)
            {
                float t1 = pu[k];
                float t2 = pl[k];
                pu[k] =  c * t1 - s * t2;
                pl[k] =  s * t1 + c * t2;
            }
        }

        if(A[IDX(j, j, cols)] < 0.0f)
        {
            float * restrict row_diag = A + j * cols + j;
            size_t len = cols - j;
            for(size_t k = 0; k < len; k++)
                row_diag[k] = -row_diag[k];
        }
    }

    return MATH_ERR_OK;
}

mat_op_err_enum choleskyUpper(
                    const float *A,
                    float *U,
                    size_t dimA)
{
    if (!A || !U)
        return MATH_ERR_NULL_PTR;

    if (dimA == 0)
        return MATH_ERR_BAD_DIM;

    for (size_t i = 0; i < dimA; i++)
    {
        for (size_t j = 0; j < i; j++)
            U[IDX(i, j, dimA)] = 0.0f;

        for (size_t j = i; j < dimA; j++)
            U[IDX(i, j, dimA)] = A[IDX(i, j, dimA)];
    }

    for (size_t k = 0; k < dimA; k++)
    {
        float diag = U[IDX(k,k,dimA)];
        if (diag < 1e-12f)
            return MATH_ERR_NOT_POS_DEF;

        diag = sqrtf(diag);
        U[IDX(k,k,dimA)] = diag;
        float invDiag = 1.0f / diag;
        for (size_t j = k + 1; j < dimA; j++)
            U[IDX(k,j,dimA)] *= invDiag;

        for (size_t i = k + 1; i < dimA; i++)
        {
            float Uki = U[IDX(k,i,dimA)];
            for (size_t j = i; j < dimA; j++)
                U[IDX(i,j,dimA)] -= Uki * U[IDX(k,j,dimA)];
        }
    }
    
    return MATH_ERR_OK;
}

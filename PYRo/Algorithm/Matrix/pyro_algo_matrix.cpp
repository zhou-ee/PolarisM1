/**
 * @file pyro_algo_matrix.cpp
 * @brief 轻量纯 C++ 小矩阵后端（替代 CMSIS-DSP 矩阵库以节省 Flash）。
 */
#include "pyro_algo_matrix.h"
#include <cmath>
#include <limits>

namespace pyro
{
namespace matrix
{
namespace
{
__attribute__((noinline)) bool valid(const_view_t A)
{
    return A.data && A.rows > 0 && A.cols > 0 && A.rows <= 65535 &&
           A.cols <= 65535 &&
           A.rows <=
               std::numeric_limits<std::size_t>::max() / sizeof(float) / A.cols;
}

bool same_shape(const_view_t A, const_view_t B)
{
    return A.rows == B.rows && A.cols == B.cols;
}

// 地址差避免尾地址加法溢出；只在视图已验证后调用。
__attribute__((noinline)) bool overlaps(const_view_t A, const_view_t B)
{
    const auto a = reinterpret_cast<std::uintptr_t>(A.data);
    const auto b = reinterpret_cast<std::uintptr_t>(B.data);
    return a <= b ? b - a < A.rows * A.cols * sizeof(float)
                  : a - b < B.rows * B.cols * sizeof(float);
}

arm_status elementwise(const_view_t A, const_view_t B, view_t out,
                       bool subtract_values)
{
    if (!valid(A) || !valid(B) || !valid(out))
        return ARM_MATH_ARGUMENT_ERROR;
    if (!same_shape(A, B) || !same_shape(A, out))
        return ARM_MATH_SIZE_MISMATCH;
    if ((A.data != out.data && overlaps(A, out)) ||
        (B.data != out.data && overlaps(B, out)))
        return ARM_MATH_ARGUMENT_ERROR;
    const std::size_t n = A.rows * A.cols;
    for (std::size_t i = 0; i < n; ++i)
        out.data[i] = subtract_values ? (A.data[i] - B.data[i])
                                      : (A.data[i] + B.data[i]);
    return ARM_MATH_SUCCESS;
}

arm_status triangular(const_view_t A, const_view_t B, view_t X, bool lower)
{
    if (!valid(A) || !valid(B) || !valid(X))
        return ARM_MATH_ARGUMENT_ERROR;
    if (A.rows != A.cols || A.cols != B.rows || !same_shape(B, X))
        return ARM_MATH_SIZE_MISMATCH;
    if (overlaps(A, X) || overlaps(B, X))
        return ARM_MATH_ARGUMENT_ERROR;
    const std::size_t n = A.rows;
    const std::size_t m = B.cols;
    for (std::size_t col = 0; col < m; ++col)
    {
        for (std::size_t step = 0; step < n; ++step)
        {
            const std::size_t row   = lower ? step : (n - 1U - step);
            const std::size_t k_beg = lower ? 0U : (row + 1U);
            const std::size_t k_end = lower ? row : n;
            float sum = B.data[row * m + col];
            for (std::size_t k = k_beg; k < k_end; ++k)
                sum -= A.data[row * n + k] * X.data[k * m + col];
            const float diag = A.data[row * n + row];
            if (diag == 0.0f)
                return ARM_MATH_SINGULAR;
            X.data[row * m + col] = sum / diag;
        }
    }
    return ARM_MATH_SUCCESS;
}
} // namespace

arm_status multiply(const_view_t A, const_view_t B, view_t out)
{
    if (!valid(A) || !valid(B) || !valid(out))
        return ARM_MATH_ARGUMENT_ERROR;
    if (A.cols != B.rows || out.rows != A.rows || out.cols != B.cols)
        return ARM_MATH_SIZE_MISMATCH;
    if (overlaps(A, out) || overlaps(B, out))
        return ARM_MATH_ARGUMENT_ERROR;
    for (std::size_t r = 0; r < A.rows; ++r)
    {
        for (std::size_t c = 0; c < B.cols; ++c)
        {
            float sum = 0.0f;
            for (std::size_t k = 0; k < A.cols; ++k)
                sum += A.data[r * A.cols + k] * B.data[k * B.cols + c];
            out.data[r * out.cols + c] = sum;
        }
    }
    return ARM_MATH_SUCCESS;
}

arm_status transpose(const_view_t A, view_t out)
{
    if (!valid(A) || !valid(out))
        return ARM_MATH_ARGUMENT_ERROR;
    if (out.rows != A.cols || out.cols != A.rows)
        return ARM_MATH_SIZE_MISMATCH;
    if (overlaps(A, out))
        return ARM_MATH_ARGUMENT_ERROR;
    for (std::size_t r = 0; r < A.rows; ++r)
        for (std::size_t c = 0; c < A.cols; ++c)
            out.data[c * A.rows + r] = A.data[r * A.cols + c];
    return ARM_MATH_SUCCESS;
}

arm_status add(const_view_t A, const_view_t B, view_t out)
{
    return elementwise(A, B, out, false);
}

arm_status subtract(const_view_t A, const_view_t B, view_t out)
{
    return elementwise(A, B, out, true);
}

arm_status inverse(const_view_t A, view_t out, view_t workspace)
{
    if (!valid(A) || !valid(out) || !valid(workspace))
        return ARM_MATH_ARGUMENT_ERROR;
    if (A.rows != A.cols || !same_shape(A, out) || !same_shape(A, workspace))
        return ARM_MATH_SIZE_MISMATCH;
    if (overlaps(A, out) || overlaps(A, workspace) || overlaps(out, workspace))
        return ARM_MATH_ARGUMENT_ERROR;
    const std::size_t n = A.rows;
    const std::size_t nn = n * n;
    for (std::size_t i = 0; i < nn; ++i)
    {
        workspace.data[i] = A.data[i];
        out.data[i]       = 0.0f;
    }
    for (std::size_t i = 0; i < n; ++i)
        out.data[i * n + i] = 1.0f;

    for (std::size_t col = 0; col < n; ++col)
    {
        std::size_t pivot = col;
        float max_val = std::fabs(workspace.data[col * n + col]);
        for (std::size_t row = col + 1U; row < n; ++row)
        {
            const float val = std::fabs(workspace.data[row * n + col]);
            if (val > max_val)
            {
                max_val = val;
                pivot   = row;
            }
        }
        if (max_val == 0.0f)
            return ARM_MATH_SINGULAR;
        if (pivot != col)
        {
            for (std::size_t k = 0; k < n; ++k)
            {
                const float tw = workspace.data[col * n + k];
                workspace.data[col * n + k]   = workspace.data[pivot * n + k];
                workspace.data[pivot * n + k] = tw;
                const float to = out.data[col * n + k];
                out.data[col * n + k]   = out.data[pivot * n + k];
                out.data[pivot * n + k] = to;
            }
        }
        const float inv_diag = 1.0f / workspace.data[col * n + col];
        for (std::size_t k = 0; k < n; ++k)
        {
            workspace.data[col * n + k] *= inv_diag;
            out.data[col * n + k] *= inv_diag;
        }
        for (std::size_t row = 0; row < n; ++row)
        {
            if (row == col)
                continue;
            const float factor = workspace.data[row * n + col];
            if (factor == 0.0f)
                continue;
            for (std::size_t k = 0; k < n; ++k)
            {
                workspace.data[row * n + k] -= factor * workspace.data[col * n + k];
                out.data[row * n + k] -= factor * out.data[col * n + k];
            }
        }
    }
    return ARM_MATH_SUCCESS;
}

arm_status cholesky(const_view_t A, view_t L)
{
    if (!valid(A) || !valid(L))
        return ARM_MATH_ARGUMENT_ERROR;
    if (A.rows != A.cols || !same_shape(A, L))
        return ARM_MATH_SIZE_MISMATCH;
    if (overlaps(A, L))
        return ARM_MATH_ARGUMENT_ERROR;
    const std::size_t n = A.rows;
    const std::size_t nn = n * n;
    for (std::size_t i = 0; i < nn; ++i)
        L.data[i] = 0.0f;
    for (std::size_t i = 0; i < n; ++i)
    {
        for (std::size_t j = 0; j <= i; ++j)
        {
            float sum = A.data[i * n + j];
            for (std::size_t k = 0; k < j; ++k)
                sum -= L.data[i * n + k] * L.data[j * n + k];
            if (i == j)
            {
                if (sum <= 0.0f)
                    return ARM_MATH_DECOMPOSITION_FAILURE;
                L.data[i * n + j] = std::sqrt(sum);
            }
            else
            {
                L.data[i * n + j] = sum / L.data[j * n + j];
            }
        }
    }
    return ARM_MATH_SUCCESS;
}

arm_status solve_lower(const_view_t L, const_view_t B, view_t X)
{
    return triangular(L, B, X, true);
}

arm_status solve_upper(const_view_t U, const_view_t B, view_t X)
{
    return triangular(U, B, X, false);
}

} // namespace matrix
} // namespace pyro

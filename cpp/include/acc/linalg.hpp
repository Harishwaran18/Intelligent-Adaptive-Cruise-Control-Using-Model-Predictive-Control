// SPDX-License-Identifier: Apache-2.0
// Copyright 2024-2026 Harishwaran18
//
// Minimal dense linear algebra for the ACC-MPC real-time port.
//
// Deliberately dependency-free: the matrices in the ACC QP are small and
// fixed-size (n = 3N, m = 6N with N = 20 by default), so a simple row-major
// container with hand-written kernels is both fast and easy to certify.
#ifndef ACC_LINALG_HPP
#define ACC_LINALG_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace acc {

struct Mat {
    int r = 0, c = 0;
    std::vector<double> a;

    Mat() = default;
    Mat(int r_, int c_, double v = 0.0) : r(r_), c(c_), a(static_cast<std::size_t>(r_) * c_, v) {}

    double& operator()(int i, int j) { return a[static_cast<std::size_t>(i) * c + j]; }
    double operator()(int i, int j) const { return a[static_cast<std::size_t>(i) * c + j]; }
};

inline Mat zeros(int r, int c) { return Mat(r, c, 0.0); }

inline Mat eye(int n) {
    Mat m(n, n, 0.0);
    for (int i = 0; i < n; ++i) m(i, i) = 1.0;
    return m;
}

inline Mat diag_from(const std::vector<double>& d) {
    Mat m(static_cast<int>(d.size()), static_cast<int>(d.size()), 0.0);
    for (std::size_t i = 0; i < d.size(); ++i) m(static_cast<int>(i), static_cast<int>(i)) = d[i];
    return m;
}

inline Mat transpose(const Mat& A) {
    Mat T(A.c, A.r);
    for (int i = 0; i < A.r; ++i)
        for (int j = 0; j < A.c; ++j) T(j, i) = A(i, j);
    return T;
}

inline Mat mul(const Mat& A, const Mat& B) {
    if (A.c != B.r) throw std::runtime_error("matmul shape mismatch");
    Mat C(A.r, B.c, 0.0);
    for (int i = 0; i < A.r; ++i)
        for (int k = 0; k < A.c; ++k) {
            const double aik = A(i, k);
            if (aik == 0.0) continue;
            for (int j = 0; j < B.c; ++j) C(i, j) += aik * B(k, j);
        }
    return C;
}

inline Mat add(const Mat& A, const Mat& B) {
    Mat C(A.r, A.c);
    for (std::size_t i = 0; i < A.a.size(); ++i) C.a[i] = A.a[i] + B.a[i];
    return C;
}

inline Mat sub(const Mat& A, const Mat& B) {
    Mat C(A.r, A.c);
    for (std::size_t i = 0; i < A.a.size(); ++i) C.a[i] = A.a[i] - B.a[i];
    return C;
}

inline Mat scale(const Mat& A, double s) {
    Mat C(A.r, A.c);
    for (std::size_t i = 0; i < A.a.size(); ++i) C.a[i] = A.a[i] * s;
    return C;
}

inline Mat blockdiag(const Mat& A, const Mat& B) {
    Mat C(A.r + B.r, A.c + B.c, 0.0);
    for (int i = 0; i < A.r; ++i)
        for (int j = 0; j < A.c; ++j) C(i, j) = A(i, j);
    for (int i = 0; i < B.r; ++i)
        for (int j = 0; j < B.c; ++j) C(A.r + i, A.c + j) = B(i, j);
    return C;
}

// Upper-triangular Cholesky factor R with R'R = A (A must be SPD).
inline Mat chol(const Mat& A) {
    const int n = A.r;
    Mat R(n, n, 0.0);
    for (int i = 0; i < n; ++i) {
        for (int j = i; j < n; ++j) {
            double s = A(i, j);
            for (int k = 0; k < i; ++k) s -= R(k, i) * R(k, j);
            if (i == j) {
                if (s <= 0.0) throw std::runtime_error("matrix is not positive definite");
                R(i, i) = std::sqrt(s);
            } else {
                R(i, j) = s / R(i, i);
            }
        }
    }
    return R;
}

// Solve R'R x = b given the upper factor R (two triangular solves).
inline std::vector<double> chol_solve(const Mat& R, const std::vector<double>& b) {
    const int n = R.r;
    std::vector<double> y(n, 0.0), x(n, 0.0);
    for (int i = 0; i < n; ++i) {
        double s = b[i];
        for (int j = 0; j < i; ++j) s -= R(j, i) * y[j];
        y[i] = s / R(i, i);
    }
    for (int i = n - 1; i >= 0; --i) {
        double s = y[i];
        for (int j = i + 1; j < n; ++j) s -= R(i, j) * x[j];
        x[i] = s / R(i, i);
    }
    return x;
}

inline double norm_inf(const std::vector<double>& v) {
    double m = 0.0;
    for (double x : v) m = std::max(m, std::fabs(x));
    return m;
}

inline double max_abs(const Mat& A) {
    double m = 0.0;
    for (double x : A.a) m = std::max(m, std::fabs(x));
    return m;
}

// Matrix exponential by scaling and squaring with a Taylor series. Adequate
// for the 6x6 augmented system used to discretise the prediction model.
inline Mat expm(const Mat& A) {
    const int n = A.r;
    double normA = 0.0;
    for (int i = 0; i < n; ++i) {
        double s = 0.0;
        for (int j = 0; j < n; ++j) s += std::fabs(A(i, j));
        normA = std::max(normA, s);
    }
    int squarings = 0;
    while (normA > 0.5) { normA *= 0.5; ++squarings; }
    const double sc = std::ldexp(1.0, -squarings);

    Mat As(n, n);
    for (std::size_t i = 0; i < A.a.size(); ++i) As.a[i] = A.a[i] * sc;

    Mat result = eye(n);
    Mat term = eye(n);
    for (int k = 1; k <= 18; ++k) {
        term = scale(mul(term, As), 1.0 / static_cast<double>(k));
        result = add(result, term);
    }
    for (int k = 0; k < squarings; ++k) result = mul(result, result);
    return result;
}

}  // namespace acc

#endif  // ACC_LINALG_HPP

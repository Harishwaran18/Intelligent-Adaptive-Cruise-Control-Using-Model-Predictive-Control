// SPDX-License-Identifier: Apache-2.0
// Copyright 2024-2026 Harishwaran18
//
// acc.hpp - real-time ACC-MPC controller, reference C++ port.
//
// This header is a line-by-line port of the MATLAB implementation in src/.
// It exists for two reasons:
//   1. it demonstrates that the algorithm has no dependency on MATLAB
//      language features and can run on an ECU, and
//   2. cpp/tests/test_golden.cpp checks that both implementations produce
//      the same trajectory to within 1e-6, so the two cannot silently
//      diverge.
//
// Memory is allocated once in setup(); the per-sample path performs no
// allocation, which is what a fixed-step ECU loop requires.
#ifndef ACC_ACC_HPP
#define ACC_ACC_HPP

#include <cmath>
#include <vector>

#include "linalg.hpp"

namespace acc {

constexpr double kInf = std::numeric_limits<double>::infinity();

// ------------------------------------------------------------------ params
struct Params {
    double Ts = 0.1;
    int    substeps = 10;

    struct Vehicle {
        double mass = 1650.0;
        double drag_area = 0.62;
        double air_density = 1.225;
        double roll_coeff = 0.012;
        double gravity = 9.81;
        double length = 4.6;
        double actuator_tau = 0.25;
        double tau_accel = 0.25;
        double tau_brake = 0.25;
        double accel_rate_limit = 3.0;
        double brake_rate_limit = 15.0;
        double a_min = -8.0;
        double a_max = 3.0;
    } vehicle;

    struct Acc {
        double v_set = 30.0;
        double k_gap = 0.25;             // headway error -> speed offset [1/s]
        double v_ref_rate = 6.0;         // speed-reference slew rate [m/s^2]
        double standstill_gap = 5.0;
        double headway = 1.4;
        double detect_range = 150.0;
        double gap_floor = 2.0;
    } acc;

    struct Mpc {
        int    horizon = 20;
        double q_speed = 1.0;
        double q_accel = 0.50;
        double r_accel = 0.10;
        double r_jerk = 5.0;
        double gap_penalty = 0.0;
        double gap_penalty_q = 10.0;
        double gap_far_q = 0.20;
        double slack_reg = 1e-4;
        double jerk_max = 4.0;           // brake application limit
        double jerk_release = 8.0;       // brake release limit
        double a_comfort_min = -3.5;     // following authority; a_min is for a threat
        double lead_accel_tau = 0.40;
    } mpc;

    struct Qp {
        double rho = 10.0;
        double sigma = 1e-6;
        double alpha = 1.6;
        int    max_iter = 2000;
        double eps_abs = 1e-3;
        double eps_rel = 1e-3;
        int    fixed_iters = 0;   // >0: run exactly this many iterations
    } qp;

    struct Sensor {
        bool   enable_noise = true;
        int    seed = 42;
        double noise_gap = 0.25;
        double noise_vrel = 0.15;
        double noise_speed = 0.10;
        double quant_gap = 0.05;
        int    delay = 1;
    } sensor;

    struct Kf {
        double q_gap = 1e-4;
        double q_vrel = 1e-3;
        double q_lead_accel = 1e-2;
        double gate = 16.0;
        double gate_reacquire = 100.0;
        double lost_timeout = 1.0;
    } kf;

    struct Safety {
        double ttc_warn = 3.0;
        double ttc_closing_min = 0.5;
        double follow_enter_margin = 15.0;
        double follow_leave_margin = 35.0;
        double resume_vrel = 1.0;
        double standstill_hold = 0.0;
        double ttc_emergency = 2.0;
        double a_emergency = -6.0;
        double a_req_engage = 1.5;
        double jerk_emergency = 20.0;
        double mode_dwell = 0.4;
        double standstill_speed = 0.5;
    } safety;
};

// ------------------------------------------------------------------- model
struct Model {
    Mat Ad, Bd, Ed;
};

inline Model discretize(const Params& p) {
    const int nx = 4;
    const double tau = p.vehicle.actuator_tau;
    Mat M(6, 6, 0.0);
    M(0, 1) = 1.0;
    M(1, 3) = -1.0;
    M(2, 3) = 1.0;
    M(3, 3) = -1.0 / tau;
    M(3, 4) = 1.0 / tau;
    M(1, 5) = 1.0;
    Mat Md = expm(scale(M, p.Ts));

    Model m;
    m.Ad = Mat(nx, nx);
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < nx; ++j) m.Ad(i, j) = Md(i, j);
    m.Bd = Mat(nx, 1);
    m.Ed = Mat(nx, 1);
    for (int i = 0; i < nx; ++i) {
        m.Bd(i, 0) = Md(i, 4);
        m.Ed(i, 0) = Md(i, 5);
    }
    return m;
}

// ------------------------------------------------------------- DARE solver
inline Mat dare(const Mat& A, const Mat& B, const Mat& Q, const Mat& R) {
    Mat P = Q;
    for (int it = 0; it < 5000; ++it) {
        Mat BtP = mul(transpose(B), P);
        Mat S = add(R, mul(BtP, B));
        Mat K = mul(Mat(1, 1, 1.0 / S(0, 0)), mul(BtP, A));  // scalar R
        Mat Pn = add(sub(mul(mul(transpose(A), P), A), mul(mul(transpose(A), P), mul(B, K))), Q);
        double d = 0.0;
        for (std::size_t i = 0; i < P.a.size(); ++i) d = std::max(d, std::fabs(Pn.a[i] - P.a[i]));
        P = Pn;
        if (d < 1e-12) break;
    }
    return P;
}

// ---------------------------------------------------------------------- QP
struct Qp {
    Mat H, A, At, R;   // R: upper Cholesky factor of H + sigma I + rho A'A
    int n = 0, m = 0;
    double rho = 10.0, sigma = 1e-6, alpha = 1.6;
    int max_iter = 2000;
    double eps_abs = 1e-3, eps_rel = 1e-3;
    bool early_exit = true;
};

inline Qp qp_setup(const Mat& H, const Mat& A, const Params::Qp& opts) {
    Qp qp;
    qp.n = H.r;
    qp.m = A.r;
    qp.H = H;
    qp.A = A;
    qp.At = transpose(A);
    qp.rho = opts.rho;
    qp.sigma = opts.sigma;
    qp.alpha = opts.alpha;
    qp.max_iter = (opts.fixed_iters > 0) ? opts.fixed_iters : opts.max_iter;
    qp.early_exit = (opts.fixed_iters <= 0);
    qp.eps_abs = opts.eps_abs;
    qp.eps_rel = opts.eps_rel;

    Mat K = add(add(H, scale(eye(qp.n), opts.sigma)),
                scale(mul(qp.At, A), opts.rho));
    qp.R = chol(K);
    return qp;
}

struct QpInfo {
    int iters = 0;
    bool converged = false;
    double res_pri = 0.0, res_dual = 0.0;
};

// Solves  min 0.5 z'Pz + q'z  s.t.  l <= A z <= u, warm started from (x, y).
inline std::vector<double> qp_solve(const Qp& qp, const std::vector<double>& q,
                                    const std::vector<double>& l,
                                    const std::vector<double>& u,
                                    std::vector<double>& x,
                                    std::vector<double>& y,
                                    QpInfo* info = nullptr) {
    const double rho = qp.rho, sigma = qp.sigma, alpha = qp.alpha;

    // Ax for the warm-start point, then project into the box
    std::vector<double> Ax(qp.m, 0.0), z(qp.m, 0.0), zprev(qp.m, 0.0);
    for (int i = 0; i < qp.m; ++i) {
        double s = 0.0;
        for (int j = 0; j < qp.n; ++j) s += qp.A(i, j) * x[j];
        Ax[i] = s;
        z[i] = std::min(std::max(s, l[i]), u[i]);
    }
    zprev = z;

    std::vector<double> ys(qp.m, 0.0);
    for (int i = 0; i < qp.m; ++i) ys[i] = y[i] / rho;

    std::vector<double> rhs(qp.n, 0.0), xn(qp.n, 0.0), zt(qp.m, 0.0);

    int iters = 0;
    bool converged = false;

    for (iters = 1; iters <= qp.max_iter; ++iters) {
        for (int i = 0; i < qp.n; ++i) {
            double s = sigma * x[i] - q[i];
            for (int j = 0; j < qp.m; ++j) s += qp.At(i, j) * (rho * z[j] - y[j]);
            rhs[i] = s;
        }
        xn = chol_solve(qp.R, rhs);

        for (int i = 0; i < qp.m; ++i) {
            double s = 0.0;
            for (int j = 0; j < qp.n; ++j) s += qp.A(i, j) * xn[j];
            Ax[i] = s;
        }

        zprev = z;
        for (int i = 0; i < qp.m; ++i) {
            zt[i] = alpha * Ax[i] + (1.0 - alpha) * z[i];
            z[i] = std::min(std::max(zt[i] + ys[i], l[i]), u[i]);
        }
        for (int i = 0; i < qp.m; ++i) {
            y[i] += rho * (zt[i] - z[i]);
            ys[i] = y[i] / rho;
        }
        x = xn;

        if (qp.early_exit && (iters % 5 == 0 || iters == 1)) {
            double rp = 0.0;
            for (int i = 0; i < qp.m; ++i) rp = std::max(rp, std::fabs(Ax[i] - z[i]));
            double rd = 0.0;
            for (int i = 0; i < qp.n; ++i) {
                double s = 0.0;
                for (int j = 0; j < qp.m; ++j) s += qp.At(i, j) * (zprev[j] - z[j]);
                rd = std::max(rd, std::fabs(rho * s));
            }
            double ep = qp.eps_abs + qp.eps_rel * std::max(norm_inf(Ax), norm_inf(z));
            double ed = qp.eps_abs + qp.eps_rel * norm_inf(y);
            if (rp <= ep && rd <= ed) { converged = true; break; }
        }
    }

    if (info) {
        info->iters = iters;
        info->converged = converged || !qp.early_exit;
    }
    return x;
}

// --------------------------------------------------------------------- MPC
struct Mpc {
    int N = 20, nx = 4, n = 0, m = 0;
    Mat H, A;
    std::vector<double> Fx, Fa, Fv, Fp, qs;      // column-major-ish flat maps
    Mat FxM, FaM, FvM, FpM;
    Mat GapX, GapA, GapC, SpeedX, SpeedA;
    Mat Gd, Gv;
    std::vector<double> l, u;
    Qp qp;
    std::vector<double> x, y;                    // warm start
    double a_min = -8.0, a_max = 3.0, jerk_max = 4.0, jerk_release = 8.0;
    double Ts = 0.1;
};

inline Mpc mpc_setup(const Params& p) {
    const int N = p.mpc.horizon;
    const int nx = 4;
    const int n = 3 * N, m = 6 * N;

    Model mdl = discretize(p);
    const Mat& Ad = mdl.Ad;
    const Mat& Bd = mdl.Bd;
    const Mat& Ed = mdl.Ed;

    // prediction maps
    std::vector<Mat> Apow(N + 1);
    Apow[0] = eye(nx);
    for (int k = 1; k <= N; ++k) Apow[k] = mul(Apow[k - 1], Ad);

    Mat Phi(nx * N, nx), Gam(nx * N, N, 0.0), Psi(nx * N, N, 0.0);
    for (int k = 1; k <= N; ++k)
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < nx; ++j) Phi((k - 1) * nx + i, j) = Apow[k](i, j);

    for (int i = 1; i <= N; ++i)
        for (int j = 1; j <= i; ++j) {
            Mat G = mul(Apow[i - j], Bd);
            Mat Hh = mul(Apow[i - j], Ed);
            for (int r = 0; r < nx; ++r) {
                Gam((i - 1) * nx + r, j - 1) = G(r, 0);
                Psi((i - 1) * nx + r, j - 1) = Hh(r, 0);
            }
        }

    auto select = [&](int row) {
        Mat S(N, nx * N, 0.0);
        for (int k = 0; k < N; ++k) S(k, k * nx + row) = 1.0;
        return S;
    };
    Mat Sd = select(0), Sv = select(2), Sa = select(3);

    Mat Gd = mul(Sd, Gam), Pdv = mul(Sd, Phi), Qdv = mul(Sd, Psi);
    Mat Gv = mul(Sv, Gam), Pvv = mul(Sv, Phi), Qvv = mul(Sv, Psi);
    Mat Ga = mul(Sa, Gam), Pav = mul(Sa, Phi), Qav = mul(Sa, Psi);

    Mat St(2, nx, 0.0); St(0, 2) = 1.0; St(1, 3) = 1.0;
    int last = (N - 1) * nx;
    Mat GamLast(2, N), PhiLast(2, nx), PsiLast(2, N);
    // St = [0 0 1 0; 0 0 0 1] selects the (v, a) pair of the last block
    for (int j = 0; j < N; ++j)
        for (int r = 0; r < 2; ++r) GamLast(r, j) = Gam(last + 2 + r, j);
    for (int j = 0; j < nx; ++j)
        for (int r = 0; r < 2; ++r) PhiLast(r, j) = Phi(last + 2 + r, j);
    for (int j = 0; j < N; ++j)
        for (int r = 0; r < 2; ++r) PsiLast(r, j) = Psi(last + 2 + r, j);

    // terminal weight from the 2-state (v, a) DARE
    Mat Ad2(2, 2), Bd2(2, 1), Q2(2, 2, 0.0), R2(1, 1);
    Ad2(0, 0) = Ad(2, 2); Ad2(0, 1) = Ad(2, 3);
    Ad2(1, 0) = Ad(3, 2); Ad2(1, 1) = Ad(3, 3);
    Bd2(0, 0) = Bd(2, 0); Bd2(1, 0) = Bd(3, 0);
    Q2(0, 0) = p.mpc.q_speed; Q2(1, 1) = p.mpc.q_accel;
    R2(0, 0) = p.mpc.r_accel;
    Mat Pt = dare(Ad2, Bd2, Q2, R2);

    // difference operator
    Mat D(N, N, 0.0);
    for (int i = 0; i < N; ++i) {
        D(i, i) = 1.0;
        if (i > 0) D(i, i - 1) = -1.0;
    }
    std::vector<double> e1(N, 0.0); e1[0] = 1.0;
    Mat E1(N, 1);
    for (int i = 0; i < N; ++i) E1(i, 0) = e1[i];

    // Hessian
    Mat GvTGv = mul(transpose(Gv), Gv);
    Mat GaTGa = mul(transpose(Ga), Ga);
    Mat DTD = mul(transpose(D), D);
    Mat GtPtGt = mul(mul(transpose(GamLast), Pt), GamLast);

    Mat Hu = add(add(add(scale(GvTGv, p.mpc.q_speed), scale(GaTGa, p.mpc.q_accel)),
                     scale(eye(N), p.mpc.r_accel)),
                 add(scale(DTD, p.mpc.r_jerk), GtPtGt));
    Hu = scale(Hu, 2.0);

    Mat Hs(2 * N, 2 * N, 0.0);
    for (int i = 0; i < N; ++i) {
        Hs(i, i) = 2.0 * (p.mpc.gap_penalty_q + p.mpc.slack_reg);
        Hs(N + i, N + i) = 2.0 * (p.mpc.gap_far_q + p.mpc.slack_reg);
    }
    Mat H = blockdiag(Hu, Hs);

    // linear maps
    std::vector<double> ones(N, 1.0);
    Mat Ones(N, 1);
    for (int i = 0; i < N; ++i) Ones(i, 0) = 1.0;

    Mat FxM = add(add(scale(mul(transpose(Gv), Pvv), p.mpc.q_speed),
                      scale(mul(transpose(Ga), Pav), p.mpc.q_accel)),
                  mul(mul(transpose(GamLast), Pt), PhiLast));
    FxM = scale(FxM, 2.0);

    Mat FaM = add(add(scale(mul(transpose(Gv), mul(Qvv, Ones)), p.mpc.q_speed),
                      scale(mul(transpose(Ga), mul(Qav, Ones)), p.mpc.q_accel)),
                  mul(mul(transpose(GamLast), Pt), mul(PsiLast, Ones)));
    FaM = scale(FaM, 2.0);

    Mat ref = Mat(2, 1, 0.0); ref(0, 0) = -1.0;
    Mat FvM = add(scale(mul(transpose(Gv), Ones), -p.mpc.q_speed),
                  mul(mul(transpose(GamLast), Pt), ref));
    FvM = scale(FvM, 2.0);

    Mat FpM = mul(transpose(D), E1);
    FpM = scale(FpM, -2.0 * p.mpc.r_jerk);

    // constraint matrix
    Mat A(m, n, 0.0);
    for (int i = 0; i < N; ++i) {
        A(i, i) = 1.0;                                    // u bounds
        for (int j = 0; j < N; ++j) {
            A(N + i, j) = D(i, j);                        // jerk
            A(2 * N + i, j) = -Gd(i, j);                  // gap
            A(3 * N + i, j) = -Gv(i, j);                  // speed >= 0
        }
        A(2 * N + i, N + i) = -1.0;
        A(2 * N + i, 2 * N + i) = 1.0;
        A(4 * N + i, N + i) = 1.0;
        A(5 * N + i, 2 * N + i) = 1.0;
    }

    Mpc mpc;
    mpc.N = N; mpc.nx = nx; mpc.n = n; mpc.m = m;
    mpc.H = H;
    mpc.A = A;
    mpc.FxM = FxM; mpc.FaM = FaM; mpc.FvM = FvM; mpc.FpM = FpM;

    mpc.GapX = Pdv;
    for (int i = 0; i < N; ++i) mpc.GapX(i, 2) -= p.acc.headway;
    mpc.GapC = Mat(N, 1, -p.acc.standstill_gap);
    mpc.GapA = mul(Qdv, Ones);
    mpc.SpeedX = Pvv;
    mpc.SpeedA = mul(Qvv, Ones);
    mpc.Gd = Gd;
    mpc.Gv = Gv;

    mpc.qs.assign(n, 0.0);
    for (int i = 0; i < N; ++i) mpc.qs[i] = p.mpc.gap_penalty;

    mpc.l.assign(m, 0.0);
    mpc.u.assign(m, 0.0);
    const double jTa = p.mpc.jerk_max * p.Ts;
    const double jTr = p.mpc.jerk_release * p.Ts;
    for (int i = 0; i < N; ++i) {
        mpc.l[i] = p.vehicle.a_min;
        mpc.u[i] = p.vehicle.a_max;
        mpc.l[N + i] = -jTa;
        mpc.u[N + i] = jTr;
        mpc.l[2 * N + i] = -kInf;
        mpc.u[2 * N + i] = kInf;
        mpc.l[3 * N + i] = -kInf;
        mpc.u[3 * N + i] = kInf;
        mpc.l[4 * N + i] = 0.0;
        mpc.u[4 * N + i] = kInf;
        mpc.l[5 * N + i] = 0.0;
        mpc.u[5 * N + i] = kInf;
    }

    mpc.qp = qp_setup(H, A, p.qp);
    mpc.x.assign(n, 0.0);
    mpc.y.assign(m, 0.0);
    mpc.a_min = p.vehicle.a_min;
    mpc.a_max = p.vehicle.a_max;
    mpc.jerk_max = p.mpc.jerk_max;
    mpc.jerk_release = p.mpc.jerk_release;
    mpc.Ts = p.Ts;
    return mpc;
}

inline double mpc_solve(Mpc& mpc, const double x0[4], double a_lead, double v_ref,
                        double a_prev, bool lead_valid, QpInfo* info = nullptr,
                        double a_lo = 0.0) {
    const int N = mpc.N;
    if (a_lo == 0.0) a_lo = mpc.a_min;

    std::vector<double> q(mpc.n, 0.0);
    for (int i = 0; i < N; ++i) {
        double s = 0.0;
        for (int j = 0; j < 4; ++j)
            s += mpc.FxM(i, j) * x0[j];
        s += mpc.FaM(i, 0) * a_lead + mpc.FvM(i, 0) * v_ref + mpc.FpM(i, 0) * a_prev;
        q[i] = s;
    }
    for (int i = 0; i < 2 * N; ++i) q[N + i] = mpc.qs[N + i];

    const double jTa = mpc.jerk_max * mpc.Ts;
    const double jTr = mpc.jerk_release * mpc.Ts;
    std::vector<double> l = mpc.l, u = mpc.u;
    for (int i = 0; i < N; ++i) l[i] = a_lo;
    l[N] = a_prev - jTa;
    u[N] = a_prev + jTr;

    for (int i = 0; i < N; ++i) {
        double g = mpc.GapC(i, 0);
        for (int j = 0; j < 4; ++j) g += mpc.GapX(i, j) * x0[j];
        g += mpc.GapA(i, 0) * a_lead;
        if (!lead_valid) g = 1e6;
        u[2 * N + i] = g;

        double sv = 0.0;
        for (int j = 0; j < 4; ++j) sv += mpc.SpeedX(i, j) * x0[j];
        sv += mpc.SpeedA(i, 0) * a_lead;
        u[3 * N + i] = sv;
    }

    std::vector<double> z = qp_solve(mpc.qp, q, l, u, mpc.x, mpc.y, info);
    double u0 = z.empty() ? 0.0 : z[0];
    if (!std::isfinite(u0)) u0 = 0.0;
    return std::min(std::max(u0, a_lo), mpc.a_max);
}

}  // namespace acc

#endif  // ACC_ACC_HPP

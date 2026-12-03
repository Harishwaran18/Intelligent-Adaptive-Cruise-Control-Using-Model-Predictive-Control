// SPDX-License-Identifier: Apache-2.0
// Copyright 2024-2026 Harishwaran18
//
// acc_loop.hpp - estimator, safety monitor, supervisor, controller and plant.
// Mirrors src/acc_kf_*.m, acc_safety.m, acc_supervisor.m, acc_controller_*.m
// and acc_plant_step.m one-for-one.
#ifndef ACC_LOOP_HPP
#define ACC_LOOP_HPP

#include <random>

#include "acc.hpp"

namespace acc {

// ------------------------------------------------------------------ sensor
struct Sensor {
    bool enable = true;
    double noise_gap = 0.25, noise_vrel = 0.15, noise_speed = 0.10;
    double quant_gap = 0.05;
    int delay = 1;
    bool primed = false;
    int idx = 0, nbuf = 2;
    std::vector<double> buf_gap, buf_vrel, buf_v;
    std::mt19937 rng;

    void init(const Params& p) {
        enable = p.sensor.enable_noise;
        noise_gap = p.sensor.noise_gap;
        noise_vrel = p.sensor.noise_vrel;
        noise_speed = p.sensor.noise_speed;
        quant_gap = p.sensor.quant_gap;
        delay = std::max(0, p.sensor.delay);
        nbuf = std::max(1, delay + 1);
        buf_gap.assign(nbuf, 0.0);
        buf_vrel.assign(nbuf, 0.0);
        buf_v.assign(nbuf, 0.0);
        idx = 0;
        primed = false;
        rng.seed(static_cast<unsigned>(p.sensor.seed));
    }
};

struct Measurement {
    double gap = kInf, vrel = 0.0, v_ego = 0.0, a_ego = 0.0, a_ego_true = 0.0;
    bool visible = false;
};

inline Measurement sensor_step(Sensor& s, double gap_true, double vrel_true,
                               double v_true, bool visible) {
    double gap_m = gap_true, vrel_m = vrel_true, v_m = v_true;
    if (s.enable) {
        std::normal_distribution<double> nd(0.0, 1.0);
        gap_m += s.noise_gap * nd(s.rng);
        vrel_m += s.noise_vrel * nd(s.rng);
        v_m += s.noise_speed * nd(s.rng);
    }
    if (std::isfinite(gap_m) && s.quant_gap > 0)
        gap_m = s.quant_gap * std::round(gap_m / s.quant_gap);
    if (!visible) { gap_m = kInf; vrel_m = 0.0; }

    if (!s.primed) {
        for (int i = 0; i < s.nbuf; ++i) {
            s.buf_gap[i] = gap_m; s.buf_vrel[i] = vrel_m; s.buf_v[i] = v_m;
        }
        s.primed = true;
    } else {
        s.buf_gap[s.idx] = gap_m; s.buf_vrel[s.idx] = vrel_m; s.buf_v[s.idx] = v_m;
    }

    int read = s.idx - s.delay;
    if (read < 0) read += s.nbuf;

    Measurement m;
    m.gap = s.buf_gap[read];
    m.vrel = s.buf_vrel[read];
    m.v_ego = v_m;
    m.visible = visible;

    s.idx = (s.idx + 1) % s.nbuf;
    return m;
}

// --------------------------------------------------------------- estimator
struct Kf {
    Mat F, B, H, Hd, Q, R, P;
    std::vector<double> x;
    double gate = 16.0, gate_reacquire = 100.0, lost_timeout = 1.0, lost_timer = 0.0;
    bool initialised = false;
    int gated = 0;
};

struct Estimate {
    double gap = 0.0, vrel = 0.0, a_lead = 0.0, v_lead = 0.0;
    bool valid = false;
    double lost_timer = 0.0;
};

inline Kf kf_init(const Params& p) {
    Kf kf;
    const double Ts = p.Ts;
    kf.F = Mat(3, 3, 0.0);
    kf.F(0, 0) = 1.0; kf.F(0, 1) = Ts;  kf.F(0, 2) = 0.5 * Ts * Ts;
    kf.F(1, 1) = 1.0; kf.F(1, 2) = Ts;
    kf.F(2, 2) = 1.0;
    kf.B = Mat(3, 1, 0.0);
    kf.B(0, 0) = -0.5 * Ts * Ts; kf.B(1, 0) = -Ts;
    kf.H = Mat(2, 3, 0.0);
    kf.H(0, 0) = 1.0; kf.H(1, 1) = 1.0;
    kf.Hd = Mat(2, 3, 0.0);
    kf.Hd(0, 0) = 1.0; kf.Hd(0, 1) = -p.sensor.delay * Ts; kf.Hd(1, 1) = 1.0;
    kf.Q = diag_from({p.kf.q_gap, p.kf.q_vrel, p.kf.q_lead_accel});
    kf.R = diag_from({p.sensor.noise_gap * p.sensor.noise_gap,
                      p.sensor.noise_vrel * p.sensor.noise_vrel});
    kf.x.assign(3, 0.0);
    kf.P = diag_from({1.0, 1.0, 1.0});
    kf.gate = p.kf.gate;
    kf.gate_reacquire = p.kf.gate_reacquire;
    kf.lost_timeout = p.kf.lost_timeout;
    return kf;
}

inline Estimate kf_step(Kf& kf, const Measurement& m, double a_ego, const Params& p) {
    // predict
    std::vector<double> Fx(3, 0.0);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) Fx[i] += kf.F(i, j) * kf.x[j];
        Fx[i] += kf.B(i, 0) * a_ego;
    }
    kf.x = Fx;
    kf.P = add(mul(mul(kf.F, kf.P), transpose(kf.F)), kf.Q);
    kf.P = scale(add(kf.P, transpose(kf.P)), 0.5);

    if (m.visible && std::isfinite(m.gap)) {
        double z[2] = {m.gap, m.vrel};

        if (!kf.initialised) {
            kf.x[0] = z[0]; kf.x[1] = z[1]; kf.x[2] = 0.0;
            kf.P = diag_from({kf.R(0, 0), kf.R(1, 1), 1.0});
            kf.initialised = true;
        }

        Mat S = add(mul(mul(kf.Hd, kf.P), transpose(kf.Hd)), kf.R);
        double innov[2];
        for (int i = 0; i < 2; ++i) {
            innov[i] = z[i];
            for (int j = 0; j < 3; ++j) innov[i] -= kf.Hd(i, j) * kf.x[j];
        }
        // d2 = innov' S^-1 innov  (2x2 closed form)
        const double det = S(0, 0) * S(1, 1) - S(0, 1) * S(1, 0);
        const double i00 =  S(1, 1) / det, i01 = -S(0, 1) / det;
        const double i10 = -S(1, 0) / det, i11 =  S(0, 0) / det;
        const double d2 = innov[0] * (i00 * innov[0] + i01 * innov[1]) +
                          innov[1] * (i10 * innov[0] + i11 * innov[1]);

        if (d2 > kf.gate_reacquire) {
            kf.x[0] = z[0]; kf.x[1] = z[1]; kf.x[2] = 0.0;
            kf.P = diag_from({kf.R(0, 0), kf.R(1, 1), 1.0});
            kf.gated += 1;
        } else {
            Mat K(3, 2, 0.0);
            Mat PHt = mul(kf.P, transpose(kf.Hd));
            Mat Si(2, 2, 0.0);
            Si(0, 0) = i00; Si(0, 1) = i01; Si(1, 0) = i10; Si(1, 1) = i11;
            K = mul(PHt, Si);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 2; ++j)
                    kf.x[i] += K(i, j) * innov[j];

            Mat IKH = sub(eye(3), mul(K, kf.Hd));
            kf.P = add(mul(mul(IKH, kf.P), transpose(IKH)), mul(mul(K, kf.R), transpose(K)));
            kf.P = scale(add(kf.P, transpose(kf.P)), 0.5);
        }
        kf.lost_timer = 0.0;
    } else {
        kf.lost_timer += p.Ts;
    }

    Estimate e;
    e.gap = kf.x[0];
    e.vrel = kf.x[1];
    e.a_lead = kf.x[2];
    e.v_lead = m.v_ego + kf.x[1];
    e.valid = kf.initialised && (kf.lost_timer < kf.lost_timeout);
    e.lost_timer = kf.lost_timer;
    return e;
}

// ------------------------------------------------------------------ safety
struct Safety {
    double ttc = kInf, closing = 0.0, a_req = 0.0;
    bool warn = false, critical = false;
};

inline Safety assess_safety(double d, double vrel, double v_ego, double a_lead,
                            const Params& p) {
    Safety sf;
    const double closing = -vrel;
    sf.closing = closing;
    // TTC is only defined above the closing speed the radar can resolve.
    // Below it the estimate is noise, and a 3 m gap at 0.1 m/s of apparent
    // closing reports a 30 s TTC that can dip under the emergency threshold on
    // an unlucky draw -- a false AEB while parked.
    sf.ttc = (closing > p.safety.ttc_closing_min) ? d / closing : kInf;

    double room = d - p.acc.gap_floor;
    if (room < 0.5) room = 0.5;

    if (closing > p.safety.ttc_closing_min)
        sf.a_req = a_lead - (closing * closing) / (2.0 * room);
    else
        sf.a_req = 0.0;
    if (sf.a_req < p.vehicle.a_min) sf.a_req = p.vehicle.a_min;

    sf.warn = sf.ttc < p.safety.ttc_warn;
    sf.critical = sf.ttc < p.safety.ttc_emergency;
    (void)v_ego;
    return sf;
}

// -------------------------------------------------------------- supervisor
struct SupervisorState {
    int mode = 0;      // 0 CRUISE, 1 FOLLOW, 2 EMERGENCY, 3 STANDSTILL
    double dwell = 0.0;
    double d_ref = 0.0;
};

inline void supervise(SupervisorState& s, const Params& p, bool lead_valid,
                      double d, double vrel, double v_ego, double ttc) {
    s.d_ref = p.acc.standstill_gap + p.acc.headway * v_ego;

    // CRUISE <-> FOLLOW is a Schmitt trigger: acquire on the narrow band,
    // release on the wide one. A single threshold makes a vehicle that has
    // opened a gap while accelerating back to the set speed drop out of
    // FOLLOW, accelerate, re-acquire and repeat.
    const double follow_band = (s.mode == 1) ? p.safety.follow_leave_margin
                                             : p.safety.follow_enter_margin;

    int target;
    if (!lead_valid)                                     target = 0;
    else if (ttc < p.safety.ttc_emergency)               target = 2;
    else if (v_ego < p.safety.standstill_speed && d < s.d_ref + 5 &&
             vrel < p.safety.resume_vrel)                target = 3;
    else if (d < s.d_ref + follow_band || vrel < 0)      target = 1;
    else                                                 target = 0;

    if (target == 2) {
        s.mode = 2;
        s.dwell = 0.0;
    } else if (target == 3 && (s.mode == 2 || s.mode == 3)) {
        s.mode = 3;
    } else if (target == s.mode) {
        s.dwell += p.Ts;
    } else {
        s.dwell += p.Ts;
        const bool leave_emergency =
            (s.mode == 2) && (ttc > 1.5 * p.safety.ttc_emergency);
        if (s.dwell >= p.safety.mode_dwell || s.mode != 2 || leave_emergency) {
            s.mode = target;
            s.dwell = 0.0;
        }
    }
}

// --------------------------------------------------------------- controller
struct Controller {
    Mpc mpc;
    Kf kf;
    SupervisorState sup;
    double a_prev = 0.0, a_lead_f = 0.0;
    double v_ref_prev = -1e9;   // disables the reference ramp on the first sample
};

struct ControlOutput {
    double a_cmd = 0.0, u_mpc = 0.0, ttc = kInf, d_ref = 0.0, a_req = 0.0;
    double gap_est = 0.0, vrel_est = 0.0, v_lead_est = 0.0, a_lead_est = 0.0;
    int mode = 0;
    bool lead_valid = false;
    int iters = 0;
    bool converged = false;
};

inline Controller controller_init(const Params& p) {
    Controller c;
    c.mpc = mpc_setup(p);
    c.kf = kf_init(p);
    return c;
}

inline ControlOutput controller_step(Controller& c, const Measurement& m,
                                     const Params& p) {
    Estimate est = kf_step(c.kf, m, m.a_ego_true, p);

    double gap_est = est.gap;
    if (!std::isfinite(gap_est)) gap_est = p.acc.detect_range;
    gap_est = std::min(std::max(gap_est, 0.0), 1e4);

    Safety sf;
    if (est.valid) sf = assess_safety(gap_est, est.vrel, m.v_ego, c.a_lead_f, p);

    supervise(c.sup, p, est.valid, gap_est, est.vrel, m.v_ego, sf.ttc);

    // EMERGENCY keeps the normal reference; only STANDSTILL asks for zero.
    double v_ref = p.acc.v_set;
    if (est.valid) {
        // Speed-offset reference: the lead's speed plus a term proportional to
        // the headway error. This is what damps the loop; leaving the gap error
        // to the MPC penalty alone makes the controller brake, overshoot the
        // gap, accelerate and repeat.
        v_ref = std::min(v_ref, est.v_lead + p.acc.k_gap * (gap_est - c.sup.d_ref));
    }
    if (c.sup.mode == 3) v_ref = 0.0;
    v_ref = std::max(0.0, v_ref);

    // Ramp the reference: an MPC asked to reach a stepped reference as fast as
    // its constraints allow saturates the brake.
    if (c.v_ref_prev > -1e3) {
        const double dv = p.acc.v_ref_rate * p.Ts;
        v_ref = std::min(std::max(v_ref, c.v_ref_prev - dv), c.v_ref_prev + dv);
    }
    c.v_ref_prev = v_ref;

    const double alpha_f = p.Ts / (p.mpc.lead_accel_tau + p.Ts);
    c.a_lead_f += alpha_f * (est.a_lead - c.a_lead_f);

    // While parked the MPC has nothing useful to say: it would ask for a
    // positive acceleration to close the remaining gap to d_ref and then be
    // clamped to <= 0, which pins it on the iteration cap every sample without
    // changing the output. Standstill hold is a brake function.
    QpInfo info;
    double u_mpc = 0.0;
    if (c.sup.mode != 3) {
        const double x0[4] = {gap_est, est.vrel, m.v_ego, m.a_ego};
        // Nominal following is limited to comfort braking; the full authority
        // is offered once the TTC is inside the warning band.
        const double a_lo = (sf.warn || sf.critical) ? p.vehicle.a_min
                                                     : p.mpc.a_comfort_min;
        u_mpc = mpc_solve(c.mpc, x0, c.a_lead_f, v_ref, c.a_prev, est.valid,
                          &info, a_lo);
    }

    double a_cmd = u_mpc;
    bool envelope_active = false;
    // The envelope is armed only below the warning TTC: a_req scales with
    // closing^2 / room, so without the gate it is active from 300 m out at
    // motorway closing speeds and the ego brakes for every distant object.
    if (sf.warn && sf.a_req < -p.safety.a_req_engage) {
        envelope_active = sf.a_req < u_mpc;
        a_cmd = std::min(a_cmd, sf.a_req);
    }
    if (c.sup.mode == 2)      a_cmd = std::min(a_cmd, p.safety.a_emergency);
    else if (c.sup.mode == 3) a_cmd = p.safety.standstill_hold;
    a_cmd = std::min(std::max(a_cmd, p.vehicle.a_min), p.vehicle.a_max);

    // Applying and releasing the brake have different limits.
    // While a safety intervention drives the command the comfort slew limits
    // do not apply: the brake has to unwind as fast as it was applied.
    const bool safety_driving = (c.sup.mode == 2) || envelope_active;
    double j_app = safety_driving ? p.safety.jerk_emergency : p.mpc.jerk_max;
    double j_rel = safety_driving ? p.safety.jerk_emergency : p.mpc.jerk_release;
    // The fast release belongs to the brake path only: on the drive side there
    // is no stored pressure to dump.
    if (c.a_prev >= 0.0 && !safety_driving) j_rel = p.mpc.jerk_max;
    double da = a_cmd - c.a_prev;
    da = std::min(std::max(da, -j_app * p.Ts), j_rel * p.Ts);
    a_cmd = c.a_prev + da;
    c.a_prev = a_cmd;

    ControlOutput o;
    o.a_cmd = a_cmd;
    o.u_mpc = u_mpc;
    o.ttc = sf.ttc;
    o.a_req = sf.a_req;
    o.d_ref = c.sup.d_ref;
    o.gap_est = gap_est;
    o.vrel_est = est.vrel;
    o.v_lead_est = est.v_lead;
    o.a_lead_est = est.a_lead;
    o.mode = c.sup.mode;
    o.lead_valid = est.valid;
    o.iters = info.iters;
    o.converged = info.converged;
    return o;
}

// -------------------------------------------------------------------- plant
struct Vehicle {
    double s = 0.0, v = 0.0, a = 0.0, a_meas = 0.0;
};

inline Vehicle plant_step(Vehicle veh, double a_cmd, const Params& p) {
    const double h = p.Ts / p.substeps;
    const double m = p.vehicle.mass;
    const double kdr = 0.5 * p.vehicle.air_density * p.vehicle.drag_area / m;
    const double crr = p.vehicle.gravity * p.vehicle.roll_coeff;

    double a_lim = std::min(std::max(a_cmd, p.vehicle.a_min), p.vehicle.a_max);
    double tau = (a_lim >= 0.0) ? p.vehicle.tau_accel : p.vehicle.tau_brake;
    double rate = (a_lim >= 0.0) ? p.vehicle.accel_rate_limit : p.vehicle.brake_rate_limit;

    double v_dot = 0.0;
    for (int k = 0; k < p.substeps; ++k) {
        double a_dot = (a_lim - veh.a) / tau;
        if (a_dot >  rate) a_dot =  rate;
        if (a_dot < -rate) a_dot = -rate;

        double drag = kdr * veh.v * veh.v + crr;
        if (veh.v <= 1e-6) drag = 0.0;
        v_dot = veh.a - drag;

        veh.s += veh.v * h;
        veh.v += v_dot * h;
        veh.a += a_dot * h;

        if (veh.v < 0.0) {
            veh.v = 0.0;
            if (veh.a < 0.0) veh.a = 0.0;
        }
    }
    veh.a_meas = v_dot;
    return veh;
}

}  // namespace acc

#endif  // ACC_LOOP_HPP

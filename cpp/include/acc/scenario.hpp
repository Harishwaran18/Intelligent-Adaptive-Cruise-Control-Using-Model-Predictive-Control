// SPDX-License-Identifier: Apache-2.0
// Copyright 2024-2026 Harishwaran18
//
// scenario.hpp - lead-vehicle trajectories and the closed-loop driver.
// Mirrors acc_scenario_trajectory.m and acc_simulate.m.
#ifndef ACC_SCENARIO_HPP
#define ACC_SCENARIO_HPP

#include <functional>
#include <string>
#include <vector>

#include "acc_loop.hpp"

namespace acc {

struct Scenario {
    std::string name;
    double duration = 70.0;
    double v_set = 30.0;
    double ego_v0 = 25.0;
    bool   lead_exists = true;
    double lead_v0 = 25.0;
    double lead_gap0 = 60.0;
    double appear_time = 0.0;
    std::function<double(double)> lead_accel = [](double) { return 0.0; };
};

struct Trajectory {
    std::vector<double> t, v, s, a;
    bool has_lead = false;
};

inline Trajectory make_trajectory(const Scenario& scn, const Params& p) {
    const double Ts = p.Ts;
    const int nt = static_cast<int>(std::lround(scn.duration / Ts)) + 1;

    Trajectory tr;
    tr.has_lead = scn.lead_exists;
    tr.t.resize(nt);
    tr.v.assign(nt, 0.0);
    tr.s.assign(nt, 0.0);
    tr.a.assign(nt, 0.0);
    for (int k = 0; k < nt; ++k) tr.t[k] = k * Ts;

    if (scn.lead_exists) {
        tr.v[0] = scn.lead_v0;
        tr.s[0] = p.vehicle.length + scn.lead_gap0;
        for (int k = 0; k < nt - 1; ++k) {
            double ak = scn.lead_accel(tr.t[k]);
            double vn = tr.v[k] + ak * Ts;
            if (vn < 0.0) { vn = 0.0; ak = 0.0; }
            tr.a[k] = ak;
            tr.v[k + 1] = vn;
            tr.s[k + 1] = tr.s[k] + tr.v[k] * Ts + 0.5 * ak * Ts * Ts;
        }
        tr.a[nt - 1] = scn.lead_accel(tr.t[nt - 1]);
    }
    return tr;
}

struct LogRow {
    double t, v_ego, a_ego, s_ego, v_lead, a_lead, gap, vrel;
    double a_cmd, u_mpc, mode, ttc, d_ref;
    double gap_est, vrel_est, alead_est, lead_valid;
    int iters, converged;
};

inline std::vector<LogRow> run_closed_loop(const Scenario& scn, const Params& p) {
    Trajectory tr = make_trajectory(scn, p);
    const int nt = static_cast<int>(tr.t.size());

    Controller ctrl = controller_init(p);
    Sensor sen; sen.init(p);

    Vehicle veh;
    veh.s = 0.0; veh.v = scn.ego_v0; veh.a = 0.0; veh.a_meas = 0.0;

    std::vector<LogRow> log;
    log.reserve(nt);

    for (int k = 0; k < nt; ++k) {
        const double gap_true  = tr.s[k] - veh.s - p.vehicle.length;
        const double vrel_true = tr.v[k] - veh.v;
        const bool visible = scn.lead_exists && (tr.t[k] >= scn.appear_time) &&
                             (gap_true <= p.acc.detect_range) &&
                             (gap_true > -p.vehicle.length);

        Measurement meas = sensor_step(sen, gap_true, vrel_true, veh.v, visible);
        meas.a_ego = veh.a;
        meas.a_ego_true = veh.a_meas;

        ControlOutput out = controller_step(ctrl, meas, p);

        LogRow r;
        r.t = tr.t[k];
        r.v_ego = veh.v;
        r.a_ego = veh.a;
        r.s_ego = veh.s;
        r.v_lead = tr.v[k];
        r.a_lead = tr.a[k];
        r.gap = scn.lead_exists ? gap_true : std::nan("");
        r.vrel = scn.lead_exists ? vrel_true : std::nan("");
        r.a_cmd = out.a_cmd;
        r.u_mpc = out.u_mpc;
        r.mode = out.mode;
        r.ttc = out.ttc;
        r.d_ref = out.d_ref;
        r.gap_est = out.gap_est;
        r.vrel_est = out.vrel_est;
        r.alead_est = out.a_lead_est;
        r.lead_valid = out.lead_valid ? 1.0 : 0.0;
        r.iters = out.iters;
        r.converged = out.converged ? 1 : 0;
        log.push_back(r);

        veh = plant_step(veh, out.a_cmd, p);
    }
    return log;
}

}  // namespace acc

#endif  // ACC_SCENARIO_HPP

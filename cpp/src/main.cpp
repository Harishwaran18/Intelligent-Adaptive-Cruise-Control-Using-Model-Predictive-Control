// SPDX-License-Identifier: Apache-2.0
// Copyright 2024-2026 Harishwaran18
//
// acc_sim - run the reference ACC-MPC controller and write a CSV log.
//
//   acc_sim [scenario] [output.csv] [--no-noise]
//
// The CSV has the same column layout as results/<scenario>.csv produced by
// the MATLAB validation suite, so the two can be diffed directly.

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>

#include "acc/scenario.hpp"

int main(int argc, char** argv) {
    std::string name = "follow_constant";
    std::string outfile = "acc_sim.csv";
    bool noise = true;

    int argi = 1;
    if (argi < argc && argv[argi][0] != '-') name = argv[argi++];
    if (argi < argc && argv[argi][0] != '-') outfile = argv[argi++];
    int fixed_iters = 0;
    for (; argi < argc; ++argi) {
        if (std::strcmp(argv[argi], "--no-noise") == 0) noise = false;
        else if (std::strcmp(argv[argi], "--fixed-iters") == 0 && argi + 1 < argc)
            fixed_iters = std::atoi(argv[++argi]);
    }

    acc::Params p;
    p.sensor.enable_noise = noise;
    p.qp.fixed_iters = fixed_iters;

    acc::Scenario scn;
    scn.name = name;
    if (name == "steady_cruise") {
        scn.duration = 60; scn.v_set = 30; scn.ego_v0 = 22;
        scn.lead_exists = false;
    } else if (name == "follow_constant") {
        scn.duration = 70; scn.v_set = 30; scn.ego_v0 = 25;
        scn.lead_v0 = 25; scn.lead_gap0 = 60;
    } else if (name == "lead_slowdown") {
        scn.duration = 70; scn.v_set = 30; scn.ego_v0 = 28;
        scn.lead_v0 = 28; scn.lead_gap0 = 70;
        scn.lead_accel = [](double t) { return (t >= 15 && t < 23) ? -1.5 : 0.0; };
    } else if (name == "lead_emergency_brake") {
        scn.duration = 50; scn.v_set = 28; scn.ego_v0 = 25;
        scn.lead_v0 = 25; scn.lead_gap0 = 32;
        scn.lead_accel = [](double t) { return (t >= 12 && t < 14.5) ? -6.0 : 0.0; };
    } else if (name == "emergency_stop") {
        scn.duration = 40; scn.v_set = 30; scn.ego_v0 = 30;
        scn.lead_v0 = 30; scn.lead_gap0 = 30;
        scn.lead_accel = [](double t) { return (t >= 8 && t < 11.34) ? -9.0 : 0.0; };
    } else if (name == "cut_in") {
        scn.duration = 60; scn.v_set = 30; scn.ego_v0 = 30;
        scn.lead_v0 = 20; scn.lead_gap0 = 140; scn.appear_time = 12;
        scn.lead_accel = [](double t) { return (t >= 12 && t < 17) ? 1.0 : 0.0; };
    } else if (name == "stop_and_go") {
        scn.duration = 80; scn.v_set = 25; scn.ego_v0 = 18;
        scn.lead_v0 = 18; scn.lead_gap0 = 45;
        scn.lead_accel = [](double t) {
            return (t >= 12 && t < 17) ? -3.6 : ((t >= 40 && t < 47) ? 2.14 : 0.0);
        };
    } else if (name == "noise_stress") {
        scn.duration = 70; scn.v_set = 30; scn.ego_v0 = 25;
        scn.lead_v0 = 25; scn.lead_gap0 = 55;
        scn.lead_accel = [](double t) { return (t >= 20 && t < 28) ? -2.0 : 0.0; };
        p.sensor.enable_noise = true;
        p.sensor.noise_gap = 0.75; p.sensor.noise_vrel = 0.45;
        p.sensor.noise_speed = 0.30; p.sensor.delay = 2;
    } else {
        std::fprintf(stderr, "unknown scenario '%s'\n", name.c_str());
        return 2;
    }

    auto t0 = std::chrono::steady_clock::now();
    std::vector<acc::LogRow> log = acc::run_closed_loop(scn, p);
    auto t1 = std::chrono::steady_clock::now();
    const double total_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();

    std::FILE* f = std::fopen(outfile.c_str(), "w");
    if (!f) { std::perror(outfile.c_str()); return 1; }

    std::fprintf(f, "t,v_ego,a_ego,s_ego,v_lead,a_lead,gap,vrel,a_cmd,u_mpc,"
                    "mode,ttc,d_ref,gap_est,vrel_est,alead_est,lead_valid,iters,converged\n");
    for (const auto& r : log) {
        std::fprintf(f,
            "%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,"
            "%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%d\n",
            r.t, r.v_ego, r.a_ego, r.s_ego, r.v_lead, r.a_lead, r.gap, r.vrel,
            r.a_cmd, r.u_mpc, r.mode, r.ttc, r.d_ref, r.gap_est, r.vrel_est,
            r.alead_est, r.lead_valid, r.iters, r.converged);
    }
    std::fclose(f);

    double min_gap = 1e9, max_v = 0.0;
    for (const auto& r : log) {
        if (std::isfinite(r.gap)) min_gap = std::min(min_gap, r.gap);
        max_v = std::max(max_v, r.v_ego);
    }
    std::printf("%-22s steps=%zu  v_end=%6.2f  v_max=%6.2f  gap_min=%7.2f"
                "  mean_step=%.3f ms\n",
                name.c_str(), log.size(), log.back().v_ego, max_v, min_gap,
                total_ms / static_cast<double>(log.size()));
    return 0;
}

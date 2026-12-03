function res = acc_simulate(scn, p)
%ACC_SIMULATE  Closed-loop simulation of the complete ACC system.
%
%   This is the reference implementation of the Simulink architecture:
%   the same sensor -> estimator -> supervisor -> MPC -> safety -> plant
%   chain, driven at the same sample time. It is used for the automated
%   validation suite and for the C++ golden-data cross-check.

if isfield(scn, 'overrides')
    p = acc_merge(p, scn.overrides);
end
if isfield(scn, 'v_set')
    p.acc.v_set = scn.v_set;
end

tr  = acc_scenario_trajectory(scn, p);
nt  = tr.nt;
Ts  = p.Ts;

c   = acc_controller_init(p);
sen = acc_sensor_init(p);

veh.s = 0;
veh.v = scn.ego_v0;
veh.a = 0;
veh.a_meas = 0;

% ---- pre-allocate the log
res = struct();
res.name = scn.name;
res.title = scn.title;
res.p = p;
res.t     = tr.t;
res.v_ego = zeros(1, nt);
res.a_ego = zeros(1, nt);
res.s_ego = zeros(1, nt);
res.v_lead = tr.v;
res.a_lead = tr.a;
res.gap   = zeros(1, nt);
res.vrel  = zeros(1, nt);
res.a_cmd = zeros(1, nt);
res.u_mpc = zeros(1, nt);
res.mode  = zeros(1, nt);
res.ttc   = zeros(1, nt);
res.d_ref = zeros(1, nt);
res.gap_est   = zeros(1, nt);
res.vrel_est  = zeros(1, nt);
res.alead_est = zeros(1, nt);
res.lead_valid = zeros(1, nt);
res.iters     = zeros(1, nt);
res.converged = zeros(1, nt);

for k = 1:nt
    gap_true = tr.s(k) - veh.s - p.vehicle.length;
    vrel_true = tr.v(k) - veh.v;

    visible = scn.lead_exists && (tr.t(k) >= scn.appear_time) && ...
              (gap_true <= p.acc.detect_range) && (gap_true > -p.vehicle.length);

    [sen, meas] = acc_sensor_step(sen, gap_true, vrel_true, veh.v, visible);
    meas.a_ego      = veh.a;        % actuator acceleration (MPC model input)
    meas.a_ego_true = veh.a_meas;   % realised acceleration (estimator input)

    [c, out] = acc_controller_step(c, meas, p);

    res.v_ego(k)  = veh.v;
    res.a_ego(k)  = veh.a;
    res.s_ego(k)  = veh.s;
    if scn.lead_exists
        res.gap(k)  = gap_true;
        res.vrel(k) = vrel_true;
    else
        res.gap(k)  = NaN;
        res.vrel(k) = NaN;
    end
    res.a_cmd(k)  = out.a_cmd;
    res.u_mpc(k)  = out.u_mpc;
    res.mode(k)   = out.mode;
    res.ttc(k)    = out.ttc;
    res.d_ref(k)  = out.d_ref;
    res.gap_est(k)  = out.gap_est;
    res.vrel_est(k) = out.vrel_est;
    res.alead_est(k)= out.a_lead_est;
    res.lead_valid(k) = out.lead_valid;
    res.iters(k)  = out.iters;
    res.converged(k) = out.converged;

    veh = acc_plant_step(veh, out.a_cmd, p);
end

res.scn = scn;
res.criteria = scn.criteria;
end

function p = acc_params(overrides)
%ACC_PARAMS  Central parameter set for the ACC-MPC stack.
%
%   P = ACC_PARAMS() returns the default, validated parameter set.
%   P = ACC_PARAMS(S) merges the nested struct S into the defaults, so
%   individual gains can be swept without touching this file:
%
%       p = acc_params(struct('mpc', struct('horizon', 30)));
%
%   All units are SI: metres, seconds, m/s, m/s^2, radians.
%
%   See also ACC_DISCRETIZE, ACC_MPC_SETUP, ACC_CONTROLLER_INIT.

p = struct();

% ---------------------------------------------------------------- sampling
p.Ts          = 0.1;      % controller / sensor sample time [s]
p.substeps    = 10;       % plant integration sub-steps per Ts

% ---------------------------------------------------------------- vehicle
p.vehicle.mass             = 1650;    % kerb mass [kg]
p.vehicle.drag_area        = 0.62;    % Cd*A [m^2]
p.vehicle.air_density      = 1.225;   % [kg/m^3]
p.vehicle.roll_coeff       = 0.012;   % dimensionless rolling resistance
p.vehicle.gravity          = 9.81;    % [m/s^2]
p.vehicle.length           = 4.6;     % bumper-to-bumper length [m]
p.vehicle.actuator_tau     = 0.25;    % lag used inside the MPC model [s]
p.vehicle.tau_accel        = 0.25;    % powertrain first-order lag [s]
p.vehicle.tau_brake        = 0.25;    % brake system first-order lag [s]
p.vehicle.accel_rate_limit = 3.0;     % drive-side slew rate [m/s^3]
p.vehicle.brake_rate_limit = 15.0;    % brake-side slew rate [m/s^3]
p.vehicle.a_min            = -8.0;    % emergency braking authority [m/s^2]
p.vehicle.a_max            =  3.0;    % maximum drive acceleration [m/s^2]

% ---------------------------------------------------------------- ACC spec
p.acc.v_set          = 30.0;   % driver-set cruise speed [m/s] (108 km/h)
p.acc.k_gap          = 0.25;   % headway error -> speed offset [1/s]
p.acc.v_ref_rate     = 6.0;    % speed-reference slew rate [m/s^2]
p.acc.standstill_gap = 5.0;    % bumper gap at standstill [m]
p.acc.headway        = 1.4;    % time headway [s]
p.acc.detect_range   = 150.0;  % radar range [m]
p.acc.gap_floor      = 2.0;    % absolute minimum gap enforced [m]

% ---------------------------------------------------------------- MPC
p.mpc.horizon        = 20;     % prediction steps N (N*Ts = 2.0 s)
p.mpc.q_speed        = 1.0;    % weight on (v - v_ref)^2
p.mpc.q_accel        = 0.50;   % weight on a_ego^2 (comfort)
p.mpc.r_accel        = 0.10;   % weight on u^2
p.mpc.r_jerk         = 5.0;    % weight on (u_k - u_{k-1})^2
p.mpc.gap_penalty    = 0.0;    % linear penalty per metre too close
                               % (a linear term makes the cost kink at the
                               %  boundary, and the MPC chatters across it)
p.mpc.gap_penalty_q  = 10.0;   % quadratic penalty when too close
p.mpc.gap_far_q      = 0.20;   % quadratic penalty when too far (headway pull)
p.mpc.slack_reg      = 1e-4;   % regularisation so the QP Hessian is PD
p.mpc.jerk_max       = 4.0;    % constraint on |du/dt| [m/s^3]
p.mpc.jerk_release   = 8.0;    % faster release than application [m/s^3]
p.mpc.a_comfort_min  = -3.5;   % deceleration authority in nominal following
                               % [m/s^2]; the full a_min is reserved for a
                               % genuine threat (TTC below the warning band)
p.mpc.lead_accel_tau = 0.40;   % low-pass on the lead-acceleration preview [s]

% ---------------------------------------------------------------- QP solver
p.qp.rho      = 10.0;     % ADMM step size
p.qp.sigma    = 1e-6;     % primal regularisation
p.qp.alpha    = 1.6;      % over-relaxation
p.qp.max_iter = 2000;     % deterministic iteration budget (WCET bound)
p.qp.eps_abs  = 1e-3;     % absolute tolerance
p.qp.eps_rel  = 1e-3;     % relative tolerance
p.qp.warm_start = true;
p.qp.fixed_iters = 0;    % >0: run exactly this many iterations (parity tests)

% ---------------------------------------------------------------- sensors
p.sensor.enable_noise = true;
p.sensor.seed         = 42;
p.sensor.noise_gap    = 0.25;   % 1-sigma range noise [m]
p.sensor.noise_vrel   = 0.15;   % 1-sigma relative-speed noise [m/s]
p.sensor.noise_speed  = 0.10;   % 1-sigma wheel-speed noise [m/s]
p.sensor.quant_gap    = 0.05;   % range quantisation step [m]
p.sensor.delay        = 1;      % measurement delay [samples]

% ---------------------------------------------------------------- estimator
p.kf.q_gap        = 1e-4;   % process noise on gap
p.kf.q_vrel       = 1e-3;   % process noise on relative speed
p.kf.q_lead_accel = 1.0e-2;  % process noise on lead acceleration
p.kf.gate         = 16.0;   % innovation gate (chi-square, 2 dof, 99.9 %)
p.kf.gate_reacquire = 100.0; % above this the track is re-acquired
p.kf.lost_timeout = 1.0;    % lead considered lost after [s] without echo

% ---------------------------------------------------------------- safety
p.safety.ttc_warn       = 3.0;   % TTC warning threshold [s]
p.safety.ttc_emergency  = 2.0;   % TTC emergency threshold [s]
p.safety.ttc_closing_min = 0.5;  % below this closing speed TTC is undefined [m/s]
p.safety.follow_enter_margin = 15.0; % gap band that acquires a target [m]
p.safety.follow_leave_margin = 35.0; % wider band that releases it [m]
p.safety.resume_vrel    = 1.0;   % lead departure speed that releases STANDSTILL [m/s]
p.safety.standstill_hold = 0.0;  % brake-hold demand while parked [m/s^2]
p.safety.a_emergency    = -6.0;  % AEB deceleration [m/s^2]
p.safety.a_req_engage   = 1.5;   % envelope engages above this braking demand
p.safety.jerk_emergency = 20.0;  % jerk allowance while the AEB is active [m/s^3]
p.safety.mode_dwell     = 0.4;   % minimum dwell per mode [s]
p.safety.standstill_speed = 0.5; % [m/s]

% ---------------------------------------------------------------- reporting
p.report.make_plots = true;
p.report.figure_dir = fullfile('results', 'figures');
p.report.data_dir   = fullfile('results');

if nargin >= 1 && ~isempty(overrides)
    p = acc_merge(p, overrides);
end

end

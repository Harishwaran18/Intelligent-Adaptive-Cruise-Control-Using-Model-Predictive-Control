function veh = acc_plant_step(veh, a_cmd, p)
%ACC_PLANT_STEP  Integrate the nonlinear longitudinal ego-vehicle model.
%
%   The plant is deliberately *not* the linear model used inside the MPC:
%   it adds aerodynamic drag, rolling resistance and a rate-limited
%   first-order powertrain/brake lag. The resulting model mismatch is what
%   the MPC feedback has to reject, which is exactly the situation on a
%   real vehicle.
%
%       a_dot = sat( (sat(u) - a) / tau_path , +/- rate_path )
%       v_dot = a - 0.5 rho Cd A v^2 / m - g Crr
%       s_dot = v
%
%   The drive and brake paths have separate lags and slew rates: a
%   powertrain builds torque slowly, a brake-by-wire system applies pressure
%   quickly. The MPC uses a single averaged lag, so the plant deliberately
%   presents it with a model mismatch in both directions.
%
%   VEH carries s, v, a (actuator acceleration) and a_meas (the realised
%   longitudinal acceleration seen by the inertial sensor).

h   = p.Ts / p.substeps;
m   = p.vehicle.mass;
kdr = 0.5 * p.vehicle.air_density * p.vehicle.drag_area / m;
crr = p.vehicle.gravity * p.vehicle.roll_coeff;
a_lim = min(max(a_cmd, p.vehicle.a_min), p.vehicle.a_max);

if a_lim >= 0
    tau  = p.vehicle.tau_accel;
    rate = p.vehicle.accel_rate_limit;
else
    tau  = p.vehicle.tau_brake;
    rate = p.vehicle.brake_rate_limit;
end

v_dot = 0;
for k = 1:p.substeps
    a_dot = (a_lim - veh.a) / tau;
    if a_dot >  rate, a_dot =  rate; end
    if a_dot < -rate, a_dot = -rate; end

    drag = kdr * veh.v * veh.v + crr;
    if veh.v <= 1e-6
        drag = 0;
    end
    v_dot = veh.a - drag;

    veh.s = veh.s + veh.v * h;
    veh.v = veh.v + v_dot * h;
    veh.a = veh.a + a_dot * h;

    if veh.v < 0
        veh.v = 0;
        if veh.a < 0, veh.a = 0; end
    end
end

veh.a_meas = v_dot;
end

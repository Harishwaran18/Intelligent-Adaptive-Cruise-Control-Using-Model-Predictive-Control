function test_plant()
%TEST_PLANT  Verify the nonlinear longitudinal vehicle model.

p = acc_params();

% ---- 1. a constant drive command reaches the command minus road load
veh = struct('s', 0, 'v', 25, 'a', 0, 'a_meas', 0);
for k = 1:300
    veh = acc_plant_step(veh, 2.0, p);
end
acc_check(veh.a > 1.5 && veh.a < 2.05, 'actuator settles on the command (a=%.2f)', veh.a);
acc_check(veh.v > 25, 'vehicle accelerates');

% ---- 2. the vehicle never reverses
veh = struct('s', 0, 'v', 3, 'a', 0, 'a_meas', 0);
for k = 1:300
    veh = acc_plant_step(veh, -8, p);
end
acc_check(veh.v >= 0, 'speed never negative');
acc_close(veh.v, 0, 1e-9, 'vehicle comes to rest');

% ---- 3. the actuator rate is bounded on the drive side
veh = struct('s', 0, 'v', 20, 'a', 0, 'a_meas', 0);
max_rate = 0;
for k = 1:100
    a_prev = veh.a;
    veh = acc_plant_step(veh, 3.0, p);
    max_rate = max(max_rate, abs(veh.a - a_prev) / p.Ts);
end
acc_check(max_rate <= p.vehicle.accel_rate_limit + 1e-6, ...
          'drive slew rate respected (%.2f)', max_rate);

% ---- 4. drag grows with speed
veh1 = struct('s', 0, 'v', 10, 'a', 0, 'a_meas', 0);
veh2 = struct('s', 0, 'v', 40, 'a', 0, 'a_meas', 0);
for k = 1:50
    veh1 = acc_plant_step(veh1, 0, p);
    veh2 = acc_plant_step(veh2, 0, p);
end
acc_check(veh2.a_meas < veh1.a_meas, 'drag increases with speed');
end

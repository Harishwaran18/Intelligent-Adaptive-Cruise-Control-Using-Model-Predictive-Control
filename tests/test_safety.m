function test_safety()
%TEST_SAFETY  Verify the collision-risk assessment and the deceleration bound.

p = acc_params();

% ---- 1. TTC for a closing target
sf = acc_safety(15, -10, 30, 0, p);       % gap 15 m, closing 10 m/s
acc_close(sf.ttc, 1.5, 1e-9, 'TTC');
acc_check(sf.warn && sf.critical, 'warning and emergency bands');
sf = acc_safety(25, -10, 30, 0, p);
acc_check(sf.warn && ~sf.critical, 'warning only at 2.5 s TTC');

% ---- 2. no closing: infinite TTC, no braking demand
sf = acc_safety(30, 0, 30, 0, p);
acc_check(isinf(sf.ttc), 'TTC infinite when not closing');
acc_check(sf.a_req == 0, 'no envelope demand when not closing');

% ---- 3. the envelope is the constant deceleration that stops at d_min
d = 20; closing = 10; a_lead = 0;
sf = acc_safety(d, -closing, 30, a_lead, p);
room = d - p.acc.gap_floor;
acc_close(sf.a_req, -(closing^2) / (2 * room), 1e-9, 'required deceleration');

% ---- 4. a braking lead raises the demand
sf2 = acc_safety(d, -closing, 30, -6, p);
acc_check(sf2.a_req < sf.a_req, 'lead braking increases the demand');

% ---- 5. the demand never exceeds the actuator authority
sf3 = acc_safety(3, -30, 30, 0, p);
acc_check(sf3.a_req >= p.vehicle.a_min - 1e-9, 'demand clamped to a_min');
end

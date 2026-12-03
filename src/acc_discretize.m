function m = acc_discretize(p)
%ACC_DISCRETIZE  Zero-order-hold discretisation of the ACC prediction model.
%
%   The prediction model is the standard ACC triple-integrator augmented
%   with a first-order actuator lag:
%
%       d/dt [ gap  ]   [ 0  1  0   0  ] [ gap  ]   [  0   ]      [ 0 ]
%            [ vrel ] = [ 0  0  0   0  ] [ vrel ] + [  0   ] u  + [ 1 ] a_lead
%            [ v    ]   [ 0  0  0   1  ] [ v    ]   [  0   ]      [ 0 ]
%            [ a    ]   [ 0  0  0 -1/tau] [ a    ]   [ 1/tau]      [ 0 ]
%
%   where gap is the bumper-to-bumper distance, vrel = v_lead - v_ego,
%   v = v_ego, a = a_ego and u = commanded acceleration.
%
%   The discretisation uses the matrix exponential of the augmented system,
%   which is exact for the ZOH assumption (a_lead held over one step).
%
%   Returns a struct with Ad (4x4), Bd (4x1), Ed (4x1) and Ts.

Ts  = p.Ts;
tau = p.vehicle.actuator_tau;

Ac = [0 1 0   0;
      0 0 0  -1;      % vrel_dot = -a_ego + a_lead
      0 0 0   1;
      0 0 0 -1/tau];
Bc = [0; 0; 0; 1/tau];
Ec = [0; 1; 0; 0];

n = 4;
M = [Ac, Bc, Ec;
     zeros(2, n + 2)];
Md = expm(M * Ts);

m.Ad = Md(1:n, 1:n);
m.Bd = Md(1:n, n + 1);
m.Ed = Md(1:n, n + 2);
m.Ts = Ts;
m.n  = n;
end

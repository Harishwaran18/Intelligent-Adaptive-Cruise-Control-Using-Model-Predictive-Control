function tr = acc_scenario_trajectory(scn, p)
%ACC_SCENARIO_TRAJECTORY  Pre-compute the lead-vehicle trajectory.
%
%   Integrating the lead offline makes every run reproducible and gives the
%   Simulink model a plain time series it can replay through From Workspace
%   blocks. The lead is integrated with the same Ts as the controller.

Ts = p.Ts;
nt = round(scn.duration / Ts) + 1;
t  = (0:nt-1) * Ts;

v = zeros(1, nt);
s = zeros(1, nt);
a = zeros(1, nt);

if scn.lead_exists
    v(1) = scn.lead_v0;
    s(1) = p.vehicle.length + scn.lead_gap0;   % ego starts at s = 0

    for k = 1:nt-1
        ak = scn.lead_accel(t(k));
        vn = v(k) + ak * Ts;
        if vn < 0
            vn = 0;
            ak = 0;
        end
        a(k)   = ak;
        v(k+1) = vn;
        s(k+1) = s(k) + v(k) * Ts + 0.5 * ak * Ts * Ts;
    end
    a(nt) = scn.lead_accel(t(nt));
end

tr.t = t;
tr.v = v;
tr.s = s;
tr.a = a;
tr.nt = nt;
tr.has_lead = scn.lead_exists;
end

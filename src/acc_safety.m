function sf = acc_safety(d, vrel, v_ego, a_lead, p)
%ACC_SAFETY  Collision-risk assessment and the deceleration envelope.
%
%   TTC is the classical time-to-collision for a closing target. The
%   deceleration envelope is the constant deceleration that brings the
%   relative speed to zero exactly at the minimum gap, i.e. the
%   "inevitable collision" bound. Applying  a_cmd = min(a_mpc, a_req)
%   guarantees, at the level of the prediction model, that a collision is
%   avoided even if the MPC is saturated or still converging.

closing = v_ego - (v_ego + vrel);      % = -vrel, positive when approaching

% TTC is only meaningful for a target that is really being approached. Below
% the sensor resolution the relative-speed estimate is noise, and a 3 m gap
% with 0.1 m/s of apparent closing reports a 30 s TTC that can dip under the
% emergency threshold on an unlucky draw -- a false AEB while parked behind a
% stationary lead. Require a closing speed the radar can actually resolve.
if closing > p.safety.ttc_closing_min
    ttc = d / closing;
else
    ttc = Inf;
end

room = d - p.acc.gap_floor;
if room < 0.5
    room = 0.5;
end

if closing > p.safety.ttc_closing_min
    % required ego acceleration so that the relative speed reaches zero
    % exactly at the minimum gap, allowing for the lead's own acceleration
    a_req = a_lead - (closing * closing) / (2 * room);
else
    a_req = 0;              % dead-band: no envelope when not really closing
end
a_req = max(a_req, p.vehicle.a_min);

sf.ttc      = ttc;
sf.closing  = closing;
sf.a_req    = a_req;
sf.warn     = ttc < p.safety.ttc_warn;
sf.critical = ttc < p.safety.ttc_emergency;
end

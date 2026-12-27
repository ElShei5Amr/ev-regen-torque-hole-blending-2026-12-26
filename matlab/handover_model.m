function r = handover_model(warning, lag, gap, P_after, dt)
% HANDOVER_MODEL  One axle hands its braking from the electric motor to the hydraulic brakes.
%
%   r = handover_model(warning, lag, gap, P_after, dt)      all inputs may be column vectors
%
% The car brakes from 240 km/h with the motor alone. After 1 s the battery's charging limit drops
% from 310 kW to P_after. The controller learns this `warning` seconds before it happens:
%   - from then on the hydraulic brakes are asked for the torque the motor is about to lose;
%   - the motor always supplies whatever the hydraulics do not supply yet, up to the battery limit.
%
% warning  time between the controller knowing and the limit dropping [s]
% lag      first-order lag of the hydraulic brake pressure [s]
% gap      pad-to-disc gap that must close before pressure builds [m], at 11 mm/s
% P_after  battery charging limit after the drop [W]
% dt       time step [s]
%
% Returns: r.lost     motor torque that disappears when the limit drops [Nm]
%          r.hole     largest shortfall of the axle against the driver's demand [Nm]
%          r.dip      the same as lost deceleration [m/s^2]
%          r.energy   energy sent to the battery [J]
    n = max([numel(warning) numel(lag) numel(gap) numel(P_after)]); one = ones(n, 1);
    warning = warning .* one; lag = lag .* one; gap = gap .* one; P_after = P_after .* one;

    m = 1780; Rw = 0.345; CdA = 0.64; rho = 1.225;                    % car
    P_before = 310e3; lag_motor = 0.004; piston = 0.011;              % battery limit, motor lag, pad speed
    demand = 1500; front = 3600; t_drop = 1.0;                        % torque asked of each axle [Nm]

    v = 240 / 3.6 * one; T_hyd = 0 * one; T_mot = 0 * one; x = gap;
    r.hole = 0 * one; r.energy = 0 * one; r.lost = 0 * one;
    for k = 1:round((t_drop + max(lag) * 4 + 0.05) / dt)
        t = (k - 1) * dt; w = v / Rw;
        limit = P_before ./ w; if t >= t_drop, limit = P_after ./ w; end
        knows = t >= t_drop - warning;
        ask = knows .* max(0, demand - P_after ./ w);                 % torque the motor is about to lose
        closing = ask > 0 & x > 0;
        x = x - closing * piston * dt;
        T_hyd = T_hyd + ~closing .* (ask - T_hyd) ./ lag * dt;
        T_mot = T_mot + (min(limit, max(0, demand - T_hyd)) - T_mot) / lag_motor * dt;
        T_mot = min(T_mot, limit);                                    % the battery limit is never exceeded
        if t < t_drop, r.lost = min(demand, P_before ./ w) - min(demand, P_after ./ w); end
        if t > 0.1, r.hole = max(r.hole, demand - T_hyd - T_mot); end
        r.energy = r.energy + T_mot .* w * dt;
        v = v - ((front + T_hyd + T_mot) / Rw + 0.5 * rho * CdA * v.^2) / m * dt;
    end
    r.dip = r.hole / Rw / m;
end

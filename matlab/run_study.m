function run_study()
% RUN_STUDY  How much warning does brake blending need?   (about 20 s in Octave)
%
% Compares a simulation of the handover with the rule
%     missing torque = lost torque * exp(-(warning - dead time) / brake lag)
% and works out what the warning costs in recovered energy. Writes data/*.csv.
    here = fileparts(mfilename('fullpath')); data = fullfile(here, '..', 'data');
    piston = 0.011; dt = 1e-4;

    % 1. the rule against the simulation: 4 brake lags x 2 pad gaps x 2 power drops x 5 warnings
    [k, lag, gap, P] = ndgrid([0 0.5 1 2 3], [0.025 0.05 0.10 0.25], [0 0.00035], [75e3 0]);
    k = k(:); lag = lag(:); gap = gap(:); P = P(:); dead = gap / piston;
    warning = dead + k .* lag;
    keep = warning < 0.85; k = k(keep); lag = lag(keep); gap = gap(keep); P = P(keep);
    dead = dead(keep); warning = warning(keep);
    r = handover_model(warning, lag, gap, P, dt);
    share = r.hole ./ r.lost; rule = exp(-k);
    write_csv(fullfile(data, 'rule_check.csv'), ...
        'brake_lag_ms,dead_time_ms,power_after_kW,warning_ms,lost_torque_Nm,missing_torque_Nm,missing_share_simulated,missing_share_rule', ...
        [1000*lag, 1000*dead, P/1000, 1000*warning, r.lost, r.hole, share, rule], ...
        '%.0f,%.1f,%.0f,%.1f,%.1f,%.1f,%.4f,%.4f\n');
    fprintf('Rule against simulation: %d cases, largest difference %.1f percentage points\n', ...
        numel(k), 100 * max(abs(share - rule)));

    % 2. the example: 50 ms brake, pads 0.35 mm off the disc, limit drops to 75 kW
    w = [0 0.05 0.065 0.10 0.15 0.20 0.25 0.30]'; e = handover_model(w, 0.05, 0.00035, 75e3, dt);
    fprintf('\nwarning   missing torque   lost deceleration   energy given up\n');
    fprintf('%4.0f ms   %6.0f Nm %3.0f%%    %.2f m/s^2          %4.1f kJ\n', ...
        [1000*w, e.hole, 100*e.hole./e.lost, e.dip, (e.energy(1) - e.energy)/1000]');
    write_csv(fullfile(data, 'example.csv'), ...
        'warning_ms,missing_torque_Nm,missing_share,lost_deceleration_mps2,energy_given_up_kJ', ...
        [1000*w, e.hole, e.hole./e.lost, e.dip, (e.energy(1) - e.energy)/1000], '%.0f,%.1f,%.4f,%.3f,%.2f\n');

    % 3. warning needed to keep the shortfall under 10% of the lost torque (calculated from the rule), with the
    %    pads 0.35 mm off the disc and with the pads already closed up
    L = [0.025 0.05 0.10 0.15 0.20 0.25]'; need = 0.00035 / piston + L * log(10);
    write_csv(fullfile(data, 'warning_needed.csv'), 'brake_lag_ms,warning_for_10_percent_ms,warning_with_no_pad_gap_ms', ...
        [1000*L, 1000*need, 1000*L*log(10)], '%.0f,%.0f,%.0f\n');
    fprintf('\nWarning needed for a shortfall under 10%%:\n');
    fprintf('  brake lag %3.0f ms -> %3.0f ms\n', [1000*L, 1000*need]');

    % 4. half the time step must give the same answer
    r2 = handover_model(warning, lag, gap, P, dt / 2);
    worst = 100 * max(abs(r2.hole ./ r2.lost - share));
    fprintf('\nHalving the time step changes the missing share by at most %.2f percentage points\n', worst);
    fid = fopen(fullfile(data, 'checks.csv'), 'w');
    fprintf(fid, 'quantity,value\ncases compared with the rule,%d\n', numel(k));
    fprintf(fid, 'largest difference from the rule (percentage points),%.2f\n', 100 * max(abs(share - rule)));
    fprintf(fid, 'largest change with half the time step (percentage points),%.2f\n', worst);
    fclose(fid);
end

function write_csv(path, header, rows, fmt)
    fid = fopen(path, 'w'); fprintf(fid, '%s\n', header); fprintf(fid, fmt, rows'); fclose(fid);
end

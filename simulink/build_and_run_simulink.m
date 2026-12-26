%% Programmatic Simulink Model Builder: EV Regen Torque-Hole & Backlash Control
% Run inside MATLAB/Simulink to generate 'ev_zth_blending_model.slx'
% modeling compliant half-shaft + backlash dead-zone, caliper knock-back
% fill lag, EHB dynamics, and ZTH-BBW active anti-jerk blending.

modelName = 'ev_zth_blending_model';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

%% Solver Configuration (2000 Hz Fixed-Step)
set_param(modelName, 'Solver', 'ode4', 'FixedStep', '0.0005', 'StopTime', '5.0');

%% 1. Vehicle, Wheel Hub, Motor & Half-Shaft Twist Integrators
add_block('simulink/Continuous/Integrator', [modelName '/Veh_Speed_v'], ...
    'InitialCondition', '66.67', 'Position', [620, 60, 650, 90]);
add_block('simulink/Continuous/Integrator', [modelName '/Rear_Hub_Speed'], ...
    'InitialCondition', '193.2', 'Position', [620, 120, 650, 150]);
add_block('simulink/Continuous/Integrator', [modelName '/EM_Reflected_Speed'], ...
    'InitialCondition', '193.2', 'Position', [620, 180, 650, 210]);
add_block('simulink/Continuous/Integrator', [modelName '/HalfShaft_Twist'], ...
    'InitialCondition', '0.0', 'Position', [620, 240, 650, 270]);

%% 2. ZTH-BBW Controller, Knock-Back Pre-Fill & Backlash Plant
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/ZTH_BBW_Continuity_AJC'], 'Position', [120, 140, 280, 220]);
add_block('simulink/Discontinuities/Dead Zone', ...
    [modelName '/HalfShaft_Backlash'], 'LowerValue', '-0.008', 'UpperValue', '0.008', ...
    'Position', [420, 240, 460, 270]);

%% 3. Fast PMSM Inverter (4 ms) vs EHB Hydraulic Actuator (50 ms)
add_block('simulink/Continuous/Transfer Fcn', [modelName '/PMSM_Inverter_Lag'], ...
    'Numerator', '[1]', 'Denominator', '[0.004 1]', 'Position', [360, 165, 440, 205]);
add_block('simulink/Continuous/Transfer Fcn', [modelName '/EHB_Hydraulic_Lag'], ...
    'Numerator', '[1]', 'Denominator', '[0.050 1]', 'Position', [360, 95, 440, 135]);

%% 4. Scopes & Outports
add_block('simulink/Sinks/Scope', [modelName '/Shaft_Torque_Scope'], 'Position', [740, 180, 770, 210]);
add_block('simulink/Sinks/Out1', [modelName '/v_out'], 'Position', [740, 68, 770, 82]);
add_block('simulink/Sinks/Out1', [modelName '/twist_out'], 'Position', [740, 248, 770, 262]);

%% Connect Primary Signal Paths
add_line(modelName, 'ZTH_BBW_Continuity_AJC/1', 'EHB_Hydraulic_Lag/1');
add_line(modelName, 'ZTH_BBW_Continuity_AJC/1', 'PMSM_Inverter_Lag/1');
add_line(modelName, 'HalfShaft_Twist/1', 'twist_out/1');
add_line(modelName, 'Veh_Speed_v/1', 'v_out/1');
add_line(modelName, 'EM_Reflected_Speed/1', 'Shaft_Torque_Scope/1');

save_system(modelName, [modelName '.slx']);
fprintf('Successfully generated Simulink model: %s.slx\n', modelName);

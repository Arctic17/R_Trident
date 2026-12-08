%% TopLevel_Simulation.m
% Top-level single-run simulation controller with dual machine presets.
% Calls: BaseSkript.m, Math_Model.m, Calculate_Workspace.m, SimulinkModel.slx
clear; clc; close all;

%% 1. SELECT WHICH MACHINE TO SIMULATE (1 or 2)
active_machine = 1;  % 1 = Machine 1, 2 = Machine 2

%% 2. MOTOR DATABASE
% Format: [I_rotor (kg*m^2), Tau_Continuous (Nm), Tau_Peak (Nm)]
motor_labels = {
    'EC 90 flat Open Rotor 48V', ...
    'EC 60 flat Ventilated 48V', ...
    'EC-i 52 High Torque 48V', ...
    'EC 60 brushless 48V', ...
    'EC 90 160W', ...
    'A6M60-400H2B1-M17 220V 400W'
};
motor_opts = [
    31.65e-5, 1.220, 9.57;   % Index 1
    8.32e-5,  0.581, 2.65;   % Index 2
    2.64e-5,  0.627, 7.83;   % Index 3
    8.31e-5,  0.460, 4.820;  % Index 4
    8.21e-5,  0.441, 2.650;  % Index 5
    0.60e-4,  1.270, 4.450   % Index 6: A6M60-400H2B1-M17
];

%% 3. DEFINE MACHINE 1 & MACHINE 2 PARAMETERS
% --- MACHINE 1 CONFIGURATION ---
machine(1).name           = 'Machine_1_A6M60_400W';
machine(1).motor_idx      = 6;       % A6M60-400H2B1-M17 220V 400W
machine(1).bicep_length   = 150;     % [mm]
machine(1).forearm_length = 315;     % [mm]
machine(1).base_radius    = 105.0;   % [mm] (f)
machine(1).plate_radius   = 45.0;    % [mm] (e)
machine(1).rod_diameter   = 8.0;     % [mm]
machine(1).R_belt         = 1.0;     % 1.0 = Direct Drive, >1.0 = Belt Reduction
machine(1).m_payload      = 0.20;     % [kg]

% --- MACHINE 2 CONFIGURATION ---
machine(2).name           = 'Machine_2_HeavyDuty';
machine(2).motor_idx      = 1;       % EC 90 flat Open Rotor 48V
machine(2).bicep_length   = 180;     % [mm]
machine(2).forearm_length = 380;     % [mm]
machine(2).base_radius    = 125.0;   % [mm] (f)
machine(2).plate_radius   = 45.0;    % [mm] (e)
machine(2).rod_diameter   = 8.0;     % [mm]
machine(2).R_belt         = 2.0;     % 1.0 = Direct Drive, >1.0 = Belt Reduction
machine(2).m_payload      = 0.5;     % [kg]

%% 4. DEFINE PATH & SIMULATION SETTINGS
path_cfg.trajectory_type       = 2;     % 1 = Star/Circular Path, 2 = Butterfly Cross Path
path_cfg.cycle_time            = 0.5;   % Initial cycle time [s]
path_cfg.sim_time              = 13.0;  % Total simulation duration [s]
path_cfg.r_arch                = 200;   % Path radius / width [mm]
path_cfg.h_arch                = 50;    % Arch jump height [mm]
path_cfg.y_span                = 50;    % Y span for Butterfly path [mm]
path_cfg.z_lift                = 0;     % Vertical plunge lift [mm]
path_cfg.enable_vertical_drops = 0;     % 1 = Vertical stops, 0 = Continuous parabolic
path_cfg.time_drop             = 0.05;  % Cycle time decrement per pattern [s]
path_cfg.err_tolerance         = 10.0;  % Max allowed tracking error [mm]

%% 5. LOAD BASELINE & APPLY SELECTED MACHINE + PATH
if ~exist('active_machine', 'var') || isempty(active_machine)
    active_machine = 1; % 1 = Machine 1, 2 = Machine 2
end

% Baseline defaults (replaces BaseSkript.m)
params.rho_carbon_fiber = 1600;
params.rho_aluminum     = 2700;
params.rho_steel        = 7850;
params.bicep_width      = 10;
params.bicep_height     = 25;
params.plate_thickness  = 10;
params.phi              = [0, 120, 240];
params.theta_max        = 165;
params.theta_min        = 0;
params.saturation_tau   = 10;
params.pulses_per_rev   = 2^17;
params.gear_ratio       = 1;
params.deg_to_pulses    = (params.pulses_per_rev * params.gear_ratio) / 360;
params.sqrt3            = sqrt(3);
params.sin120           = params.sqrt3 / 2;
params.cos120           = -0.5;
Kp = 40; Ki = 1.5; Kd = 2; Nd = 100;

cfg = machine(active_machine);
m_idx = cfg.motor_idx;

% Geometry & Mass Overrides
params.bicep_length   = cfg.bicep_length;
params.forearm_length = cfg.forearm_length;
params.f              = cfg.base_radius;
params.e              = cfg.plate_radius;
params.plate_radius   = cfg.plate_radius;
params.rod_diameter   = cfg.rod_diameter;
params.m_payload      = cfg.m_payload;

% Recalculate derived geometric offsets and masses
params.wb = params.f;
params.up = params.e;
params.sp = params.wb - params.up;

bicep_vol = (params.bicep_length * params.bicep_width * params.bicep_height) * 1e-9;
params.bicep_mass = bicep_vol * params.rho_aluminum;

rod_vol = (pi * (params.rod_diameter / 2)^2 * params.forearm_length) * 1e-9;
params.forearm_mass = (rod_vol * params.rho_carbon_fiber) * 2;

params.rod_radius = params.rod_diameter / 2; % [mm] for Simscape CylinderRadius
params.bicep_geo  = [params.bicep_length, params.bicep_width, params.bicep_height];

% Drive System & Motor Parameters
params.R_belt      = cfg.R_belt;
params.enable_belt = (params.R_belt > 1.0);
params.I_rotor     = motor_opts(m_idx, 1);
tau_cont_limit     = motor_opts(m_idx, 2);
tau_peak_limit     = motor_opts(m_idx, 3);

if params.R_belt == 1.0
    params.I_pulley_motor = 0.0;
    params.I_pulley_arm   = 0.0;
elseif params.R_belt == 2.0
    params.I_pulley_motor = 1.0e-7;
    params.I_pulley_arm   = 4.5e-5;
else
    params.I_pulley_motor = 1.2e-7;
    params.I_pulley_arm   = 9.0e-5;
end

% Path & Working Height Overrides
params.z_surface             = -0.85 * params.forearm_length;
params.trajectory_type       = path_cfg.trajectory_type;
params.cycle_time            = path_cfg.cycle_time;
params.sim_time              = path_cfg.sim_time;
params.r_arch                = path_cfg.r_arch;
params.h_arch                = path_cfg.h_arch;
params.y_span                = path_cfg.y_span;
params.z_lift                = path_cfg.z_lift;
params.enable_vertical_drops = path_cfg.enable_vertical_drops;
params.time_drop             = path_cfg.time_drop;
Nd = 100;

% Push variables to base workspace for Simulink
assignin('base', 'params', params);
assignin('base', 'Nd', Nd);

%% 6. SETUP OUTPUT DIRECTORY & LOGGING
config_tag = sprintf('%s_L1-%d_L2-%d_R-%.1f_%s', ...
    cfg.name, params.bicep_length, params.forearm_length, params.R_belt, motor_labels{m_idx});
safe_tag = regexprep(config_tag, '[ :()]', '_');

out_dir = fullfile('Single_Run_Results', sprintf('R%d_%s', round(params.r_arch), safe_tag));
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

fprintf('\n==================================================\n');
fprintf('Running: %s\n', config_tag);
fprintf('==================================================\n');

%% 7. CALL WORKSPACE, MATH MODEL & SIMSCAPE SIMULATION
% A. Workspace Check
[max_r, opt_z] = Calculate_Workspace(params);
fprintf('Workspace Reach: Max Radius = %.1f mm at Z = %.1f mm\n', max_r, opt_z);

% B. Analytical Math Model
disp('Running Math_Model.m...');
run('Math_Model.m');

% C. Simscape 3D Simulation
disp('Running SimulinkModel...');
try
    out = sim('SimulinkModel', 'StopTime', num2str(params.sim_time), 'MaxStep', '0.001');
    disp('Simscape Simulation Complete.');
catch ME
    error('Simscape execution failed: %s', ME.message);
end

%% 8. DATA EXTRACTION & INTERPOLATION
t_tau_raw = out.tau_motor.Time;
tau_raw   = out.tau_motor.Data;
t_pos_raw = out.pos_cmd.Time;
pos_c_raw = out.pos_cmd.Data;
pos_r_raw = out.EndEff_Pos.Data;

if ndims(tau_raw) == 3;   tau_raw   = squeeze(tau_raw)';   end
if ndims(pos_c_raw) == 3; pos_c_raw = squeeze(pos_c_raw)'; end
if ndims(pos_r_raw) == 3; pos_r_raw = squeeze(pos_r_raw)'; end

if max(abs(pos_r_raw(:))) < 2.0; pos_r_raw = pos_r_raw * 1000; end
if max(abs(pos_c_raw(:))) < 2.0; pos_c_raw = pos_c_raw * 1000; end

tau_sim_interp = interp1(t_tau_raw, tau_raw, t_sim, 'linear', 'extrap');
pos_c_interp   = interp1(t_pos_raw, pos_c_raw, t_sim, 'linear', 'extrap');
pos_r_interp   = interp1(t_pos_raw, pos_r_raw, t_sim, 'linear', 'extrap');
delta_pos      = pos_r_interp - pos_c_interp;

%% 9. EVALUATE PERFORMANCE TIERS
t_accum = 1.0;
T_current = params.cycle_time;
segment_boundaries = t_accum;

fprintf('\nSpeed Tier Evaluation:\n');
for p = 1:15
    T_pattern = (params.trajectory_type == 2) * (4 * T_current) + (params.trajectory_type ~= 2) * (6 * T_current);
    t_start = t_accum;
    t_end   = min(t_accum + T_pattern, params.sim_time);

    window_idx = (t_sim >= t_start) & (t_sim < t_end);
    if ~any(window_idx); break; end

    settle_idx = (t_sim >= (t_start + 0.1)) & (t_sim < t_end);
    if ~any(settle_idx); settle_idx = window_idx; end

    err_window   = max(vecnorm((pos_r_interp(settle_idx, :) - pos_c_interp(settle_idx, :))'));
    tau_window   = tau_sim_interp(settle_idx, :);
    max_tau_peak = max(abs(tau_window(:)));
    max_rms_tau  = max(rms(tau_window));

    if max_tau_peak > tau_peak_limit || max_rms_tau > tau_cont_limit || err_window > path_cfg.err_tolerance
        fprintf('  Tier %2d (CT = %.2fs): FAILED -> Peak: %.2f Nm, RMS: %.2f Nm, Err: %.2f mm\n', ...
            p, T_current, max_tau_peak, max_rms_tau, err_window);
        segment_boundaries(end+1) = t_end;
        break;
    else
        fprintf('  Tier %2d (CT = %.2fs): PASSED -> Peak: %.2f Nm, RMS: %.2f Nm, Err: %.2f mm\n', ...
            p, T_current, max_tau_peak, max_rms_tau, err_window);
    end

    t_accum = t_accum + T_pattern;
    segment_boundaries(end+1) = t_accum;
    T_current = max(0.05, T_current - params.time_drop);
    if t_accum >= params.sim_time; break; end
end

%% 10. GENERATE & SAVE PLOTS
c_light = [1.0 0.4 0.4; 0.4 1.0 0.4; 0.4 0.6 1.0];
c_dark  = [0.6 0.0 0.0; 0.0 0.6 0.0; 0.0 0.0 0.6];

% --- Figure 1: Kinematics ---
fig_kin = figure('Name', 'Kinematics', 'Color', 'w', 'Position', [50, 50, 1400, 900]);
subplot(3, 1, 1);
for j = 1:3
    plot(t_sim, pos_c_interp(:, j), '-',  'Color', c_light(j, :), 'LineWidth', 1); hold on;
    plot(t_sim, pos_r_interp(:, j), '--', 'Color', c_dark(j, :),  'LineWidth', 1.5);
end
grid on; title(sprintf('Cartesian Path [%s]', config_tag), 'Interpreter', 'none');
ylabel('Position [mm]'); legend('X Cmd', 'X Real', 'Y Cmd', 'Y Real', 'Z Cmd', 'Z Real', 'Location', 'eastoutside');
xlim([0, params.sim_time]);

subplot(3, 1, 2);
for j = 1:3
    plot(t_sim, delta_pos(:, j), 'Color', c_dark(j, :), 'LineWidth', 1.5); hold on;
end
grid on; title('Following Error (Real - Cmd)'); ylabel('\Delta Error [mm]');
legend('\Delta X', '\Delta Y', '\Delta Z', 'Location', 'eastoutside');
xlim([0, params.sim_time]); ylim([-20, 20]);

subplot(3, 1, 3);
for j = 1:3
    plot(t_sim, acc_math(j, :), '-', 'Color', c_light(j, :), 'LineWidth', 1.5); hold on;
end
grid on; title('Theoretical Acceleration'); ylabel('Acc [m/s^2]'); xlabel('Time [s]');
legend('Acc X', 'Acc Y', 'Acc Z', 'Location', 'eastoutside');
xlim([0, params.sim_time]); ylim([-80, 80]);

for sp = 1:3
    subplot(3, 1, sp); hold on;
    for sb = 1:length(segment_boundaries)
        xline(segment_boundaries(sb), 'k--', 'LineWidth', 1, 'Alpha', 0.6, 'HandleVisibility', 'off');
    end
end
print(fig_kin, fullfile(out_dir, sprintf('%s_Kinematics.png', safe_tag)), '-dpng', '-r200');
print(fig_kin, fullfile(out_dir, sprintf('%s_Kinematics.svg', safe_tag)), '-dsvg');

% --- Figure 2: Dynamics ---
fig_dyn = figure('Name', 'Dynamics', 'Color', 'w', 'Position', [100, 100, 1300, 900]);
motor_names = {'Motor 1', 'Motor 2', 'Motor 3'};
for j = 1:3
    subplot(3, 1, j);
    plot(t_sim, tau_math(j, :), '-',  'Color', c_light(j, :), 'LineWidth', 1); hold on; grid on;
    plot(t_sim, tau_sim_interp(:, j), '-', 'Color', c_dark(j, :),  'LineWidth', 1.5);
    yline(tau_cont_limit,  'r--', 'Continuous Limit', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    yline(-tau_cont_limit, 'r--', 'HandleVisibility', 'off');
    yline(tau_peak_limit,  'r-',  'Stall Limit',      'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    yline(-tau_peak_limit, 'r-',  'HandleVisibility', 'off');
    title(sprintf('%s Torque [%s]', motor_names{j}, config_tag), 'Interpreter', 'none');
    ylabel('Torque [Nm]'); legend('Theoretical', 'Simscape', 'Location', 'eastoutside');
    xlim([0, params.sim_time]);
    ylim([-max(10, tau_peak_limit * 1.15), max(10, tau_peak_limit * 1.15)]);
    for sb = 1:length(segment_boundaries)
        xline(segment_boundaries(sb), 'k--', 'LineWidth', 1, 'Alpha', 0.6, 'HandleVisibility', 'off');
    end
    if j == 3; xlabel('Time [s]'); end
end
print(fig_dyn, fullfile(out_dir, sprintf('%s_Dynamics.png', safe_tag)), '-dpng', '-r200');
print(fig_dyn, fullfile(out_dir, sprintf('%s_Dynamics.svg', safe_tag)), '-dsvg');

% --- Figure 3: 3D Trajectory ---
fig_3d = figure('Name', '3D Trajectory', 'Color', 'w', 'Position', [150, 150, 1000, 750]);
hold on; grid on; view(3);
p_math_m = (max(abs(pos_math(:))) < 2.0) * pos_math + (max(abs(pos_math(:))) >= 2.0) * (pos_math * 1e-3);
p_cmd_m  = pos_c_interp * 1e-3;
p_real_m = pos_r_interp * 1e-3;

plot3(p_math_m(1, :), p_math_m(2, :), p_math_m(3, :), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Theoretical');
plot3(p_cmd_m(:, 1), p_cmd_m(:, 2), p_cmd_m(:, 3), 'g-', 'LineWidth', 1.5, 'DisplayName', 'Commanded');
plot3(p_real_m(:, 1), p_real_m(:, 2), p_real_m(:, 3), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Simscape Real');
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
title(sprintf('3D Trajectory [%s]', config_tag), 'Interpreter', 'none');
legend('Location', 'best'); axis equal; rotate3d on;

print(fig_3d, fullfile(out_dir, sprintf('%s_Trajectory3D.png', safe_tag)), '-dpng', '-r200');
print(fig_3d, fullfile(out_dir, sprintf('%s_Trajectory3D.svg', safe_tag)), '-dsvg');

fprintf('\nResults saved to: %s\n', out_dir);
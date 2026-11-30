%--------------------------------------------------------------------------
% Runs the reference case and the 5 sensitivity cases from the homework
% (slide 7), saves all figures (EPS + PNG) to KF/graficas/<case>/ and
% prints a summary table. main.m is unchanged and still works for one case.
%--------------------------------------------------------------------------
clear
close all

%% Graphical properties (same as main.m)
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultAxesFontSize', 11);
set(groot, 'defaultAxesGridAlpha', 0.3);
set(groot, 'defaultAxesLineWidth', 0.75);
set(groot, 'defaultAxesXMinorTick', 'on');
set(groot, 'defaultAxesYMinorTick', 'on');
set(groot, 'defaultFigureRenderer', 'painters');
set(groot, 'defaultLegendBox', 'off');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultLegendLocation', 'best');
set(groot, 'defaultLineLineWidth', 1);
set(groot, 'defaultLineMarkerSize', 3);
set(groot, 'defaultTextInterpreter', 'latex');

% KF/graficas/, found relative to this script so the current folder doesn't
% matter. isfolder (not exist): exist also searches the MATLAB path.
graf_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'graficas');
if ~isfolder(graf_dir), mkdir(graf_dir); end

seed = 1;   % same noise realization in every case, so only the parameter changes

dt      = 0.1; % [s]
num_itr = 100; % [-]
t_arr   = linspace(0, dt*num_itr, num_itr+1);

%% Reference parameters (slide 7)
ref_RW.p_0         = 1;   % [m]
ref_RW.v_0         = 1;   % [m/s]
ref_RW.u_cmd       = 1;   % [m/s^2]
ref_RW.sigma_acc   = 1;   % [m/s^2]
ref_RW.sigma_range = 1;   % [m]

ref_OB.sigma_acc   = 1;              % [m/s^2]
ref_OB.sigma_range = 1;              % [m]
ref_OB.mu_0        = [20; 20];       % [m; m/s]
ref_OB.cov_0       = [10 0; 0 10];   % [m^2 m^2/s; m^2/s m^2/s^2]

%% Cases: one onboard parameter changed at a time
% 'folder' is the subfolder of graficas/ the figures go to
cases = struct( ...
    'folder', {'inicial', 'range_deviation_0.1', 'range_deviation_50', ...
               'accelerometer_deviation_0.001', 'accelerometer_deviation_50', ...
               'increased_error_initial_state'}, ...
    'field',  {'', 'sigma_range', 'sigma_range', 'sigma_acc', 'sigma_acc', 'mu_0'}, ...
    'value',  {[], 0.1,           50,            0.001,       50,          [100; 100]});
name_str = '_ref';   % file suffix kept as in main.m (KF_k_ref.eps, ...)

summary = table();
for c = 1:numel(cases)
    parm_OB = ref_OB;
    if ~isempty(cases(c).field)
        parm_OB.(cases(c).field) = cases(c).value;
    end

    rng(seed);
    [x_real, z, mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr] = ...
        KF_straight(dt, num_itr, parm_OB, ref_RW);

    out_dir = fullfile(graf_dir, cases(c).folder);
    if ~isfolder(out_dir), mkdir(out_dir); end
    plot_results(t_arr, x_real, z, mu_arr, cov_arr, inn_arr, k_arr, s_arr, name_str, out_dir);
    save(fullfile(out_dir, 'data.mat'), ...
        'x_real', 'z', 'mu_bar_arr', 'cov_bar_arr', 'mu_arr', 'cov_arr', ...
        'inn_arr', 'k_arr', 's_arr', 'parm_OB', 'ref_RW', 'dt', 'num_itr');

    % Numbers for the analysis (column 1 is k = 0: no update, so skip it)
    idx   = 2:num_itr+1;
    e     = mu_arr(:, idx) - x_real(:, idx);
    sig_p = sqrt(squeeze(cov_arr(1,1,idx)))';
    sig_v = sqrt(squeeze(cov_arr(2,2,idx)))';
    sig_r = sqrt(s_arr(idx));
    ss    = t_arr(idx) >= 5;     % "steady state": second half of the run

    row = table(string(cases(c).folder), ...
        k_arr(1,end), k_arr(2,end), ...
        rms(e(1, ss)), rms(e(2, ss)), ...
        100*mean(abs(e(1,:)) <= 3*sig_p), ...
        100*mean(abs(e(2,:)) <= 3*sig_v), ...
        100*mean(abs(inn_arr(idx)) <= 3*sig_r), ...
        'VariableNames', {'case', 'Kp_final', 'Kv_final', 'rms_ep_ss', 'rms_ev_ss', ...
                          'pct_ep_in_3sig', 'pct_ev_in_3sig', 'pct_r_in_3sqrt_s'});
    summary = [summary; row]; %#ok<AGROW>
end

disp(summary)
writetable(summary, fullfile(graf_dir, 'summary.csv'));

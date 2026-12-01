%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% 2026-12, Madrid
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% Extended Kalman Filter, aircraft tracking with ground-based radar
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------

clear all
close all
%% Set Graphical Properties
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
name_str = '_ref';

% EKF/graficas/, found relative to this script so the current folder doesn't
% matter (same convention as KF/matlab/run_all_cases.m)
graf_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'graficas');
if ~isfolder(graf_dir), mkdir(graf_dir); end

rng(1);             % fixed seed -> reproducible runs

dt      = 0.1;      % [s]: time duration at each step
num_itr = 300;      % [-]: number of iterations (not given in the statement; 30 s here)

%% Parameters for RealWorld simulation module
parm_RW.x_0         = 0;             % [m]: initial horizontal position
parm_RW.v_0         = 100;           % [m/s]: horizontal velocity
parm_RW.y_0         = 1000;          % [m]: initial altitude
parm_RW.sigma_v     = 0.02;          % [m/s]: std of velocity perturbation
parm_RW.sigma_y     = 0.1;           % [m]: std of altitude perturbation
parm_RW.sigma_r     = 5;             % [m]: std of range noise
parm_RW.sigma_gamma = deg2rad(0.5);  % [rad]: std of elevation noise

%% Parameters for OnBoard (ground station) software module
parm_OB.sigma_v     = 0.02;          % [m/s]
parm_OB.sigma_y     = 0.1;           % [m]
parm_OB.sigma_r     = 5;             % [m]
parm_OB.sigma_gamma = deg2rad(0.5);  % [rad]
parm_OB.mu_0        = [100; 50; 500];        % [m; m/s; m]: initial belief mean
parm_OB.cov_0       = diag([100, 25, 100]);  % [m^2; m^2/s^2; m^2]: initial belief covariance

%% Call EKF
[x_real_arr, z_arr, mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr] = ...
    EKF_radar(dt, num_itr, parm_RW, parm_OB);

%% Estimation error
t_arr = linspace(0, dt*num_itr, num_itr+1);   % [1:num_itr+1], discrete time
e_arr = mu_arr - x_real_arr;                  % [3:num_itr+1], e = mu - x_real

%% Plot state errors vs 3-sigma (semilogy)
labels = {'x', 'v', 'y'};
units  = {'[m]', '[m/s]', '[m]'};
fig = figure('Position', [500 300 400 650]);
for j = 1:3
    subplot(3,1,j)
    sig3 = 3*sqrt(squeeze(cov_arr(j,j,:)));
    semilogy(t_arr, abs(e_arr(j,:)), t_arr, sig3, '--', 'LineWidth', 1.5)
    grid on
    xlabel('$t \, [s]$');
    ylabel(['$|e_', labels{j}, '| \,', units{j}, '$']);
    legend(['$|e_', labels{j}, '|$'], ['$3\sigma_', labels{j}, '$'])
end
save_fig(fig, fullfile(graf_dir, ['EKF_err', name_str]));

%% Plot innovations vs 3*sqrt(s) (semilogy)
labels = {'r', '\gamma'};
units  = {'[m]', '[rad]'};
fig = figure('Position', [950 300 400 450]);
for j = 1:2
    subplot(2,1,j)
    sig3 = 3*sqrt(squeeze(s_arr(j,j,:)));
    semilogy(t_arr, abs(inn_arr(j,:)), 'o', t_arr, sig3, '--', 'LineWidth', 1.5)
    grid on
    xlabel('$t \, [s]$');
    ylabel(['$|r_', labels{j}, '| \,', units{j}, '$']);
    legend(['$|r_', labels{j}, '|$'], ['$3\sqrt{s_{', num2str(j), num2str(j), '}}$'])
end
save_fig(fig, fullfile(graf_dir, ['EKF_inn', name_str]));

%% ------------------------------ Helpers ----------------------------------
function save_fig(fig, base)
    % Same export as KF/matlab/plot_results.m: light theme so the figure on
    % screen is exactly what goes to the report, EPS (report) + PNG (preview).
    % The figure is left open (main.m is also used for interactive viewing).
    if ~isMATLABReleaseOlderThan("R2025a")
        theme(fig, "light");
    end
    set(fig, 'PaperPositionMode', 'auto');
    print(fig, '-vector', '-depsc', [base '.eps']);
    % print (not exportgraphics) so the PNG matches the EPS layout exactly
    print(fig, '-dpng', '-r200', [base '.png']);
end

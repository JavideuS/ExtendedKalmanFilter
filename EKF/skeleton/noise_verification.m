%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% 2026-12, Madrid
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% Noise verification: sample statistics of eps = L*eta and delta
% must match their analytical values (mean ~ 0, Sigma_eps ~ R, Sigma_delta ~ Q)
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------

clear all
close all
rng(1);

N  = 10000;          % [-]: number of realizations
dt = 0.1;            % [s]

sigma_v     = 0.02;          % [m/s]
sigma_y     = 0.1;           % [m]
sigma_r     = 5;             % [m]
sigma_gamma = deg2rad(0.5);  % [rad]

%% Analytical matrices
%------------------------Add your code here--------------------------------
L         = zeros(3, 3);   % TODO
Sigma_eta = zeros(3, 3);   % TODO
R         = L * Sigma_eta * L';
Q         = zeros(2, 2);   % TODO

%% Realizations
eps_arr   = zeros(3, N);   % [3:N], process noise samples   eps_i = L*eta_i
delta_arr = zeros(2, N);   % [2:N], measurement noise samples
%------------------------Add your code here--------------------------------
% TODO: fill eps_arr and delta_arr (one column per realization)

%% Sample statistics
%------------------------Add your code here--------------------------------
mu_eps    = zeros(3, 1);   % TODO: 1/N * sum
cov_eps   = zeros(3, 3);   % TODO: 1/(N-1) * sum (eps_i - mu)(eps_i - mu)'
mu_delta  = zeros(2, 1);   % TODO
cov_delta = zeros(2, 2);   % TODO

%% Comparison
disp('mu_eps ='),   disp(mu_eps)
disp('cov_eps ='),  disp(cov_eps)
disp('R ='),        disp(R)
disp('mu_delta ='), disp(mu_delta)
disp('cov_delta ='),disp(cov_delta)
disp('Q ='),        disp(Q)

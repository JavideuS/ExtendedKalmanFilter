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

%% Analytical matrices (same as mod_OB in EKF_radar.m)
L         = [0 dt 0; 0 1 0; 0 0 1];               % [3:3], noise mapping matrix
Sigma_eta = diag([0, sigma_v^2, sigma_y^2]);      % [3:3], perturbation covariance
R         = L * Sigma_eta * L';                   % [3:3], process noise covariance
Q         = diag([sigma_r^2, sigma_gamma^2]);     % [2:2], measurement noise covariance

%% Realizations
eps_arr   = zeros(3, N);   % [3:N], process noise samples   eps_i = L*eta_i
delta_arr = zeros(2, N);   % [2:N], measurement noise samples
for i = 1:N
    eta_i          = [0; sigma_v*randn(); sigma_y*randn()];   % same draw as mod_RW
    eps_arr(:,i)   = L * eta_i;
    delta_arr(:,i) = [sigma_r*randn(); sigma_gamma*randn()];
end

%% Sample statistics (sums written out as in the statement, section 1.3.1)
mu_eps   = zeros(3, 1);
mu_delta = zeros(2, 1);
for i = 1:N
    mu_eps   = mu_eps   + eps_arr(:,i);
    mu_delta = mu_delta + delta_arr(:,i);
end
mu_eps   = mu_eps   / N;    % [3:1]
mu_delta = mu_delta / N;    % [2:1]

cov_eps   = zeros(3, 3);
cov_delta = zeros(2, 2);
for i = 1:N
    d_eps     = eps_arr(:,i)   - mu_eps;
    d_delta   = delta_arr(:,i) - mu_delta;
    cov_eps   = cov_eps   + d_eps   * d_eps';
    cov_delta = cov_delta + d_delta * d_delta';
end
cov_eps   = cov_eps   / (N-1);   % [3:3], unbiased
cov_delta = cov_delta / (N-1);   % [2:2], unbiased

% Cross-check against MATLAB built-ins (cov also normalizes by N-1)
% (relative tolerance: loop sums and built-ins differ only by rounding)
assert(norm(cov_eps   - cov(eps_arr'))   <= 1e-9 * norm(cov_eps));
assert(norm(cov_delta - cov(delta_arr')) <= 1e-9 * norm(cov_delta));
assert(norm(mu_eps   - mean(eps_arr, 2))   <= 1e-9 * max(norm(mu_eps), eps));
assert(norm(mu_delta - mean(delta_arr, 2)) <= 1e-9 * max(norm(mu_delta), eps));

%% Comparison
disp('mu_eps ='),   disp(mu_eps)
disp('cov_eps ='),  disp(cov_eps)
disp('R ='),        disp(R)
disp('mu_delta ='), disp(mu_delta)
disp('cov_delta ='),disp(cov_delta)
disp('Q ='),        disp(Q)

% Relative error of the non-zero covariance entries (zeros in R/Q excluded)
rel_eps   = abs(cov_eps(R ~= 0)   - R(R ~= 0))   ./ abs(R(R ~= 0));
rel_delta = abs(cov_delta(Q ~= 0) - Q(Q ~= 0)) ./ abs(Q(Q ~= 0));
fprintf('max relative error  cov_eps vs R:   %.2f %%\n', 100*max(rel_eps));
fprintf('max relative error  cov_delta vs Q: %.2f %%\n', 100*max(rel_delta));
% Expected sampling error of a variance estimate ~ sqrt(2/N) = 1.4 % for N = 10000

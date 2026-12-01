%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% 2026-12, Madrid
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% Extended Kalman Filter, aircraft tracking with ground-based radar
%   state       x = [x; v; y]      (n = 3)
%   measurement z = [r; gamma]     (l = 2)
%   no control input
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------

function [x_real_arr, z_arr, mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr] = EKF_radar...
    (dt, num_itr, parm_RW, parm_OB)
%--------------------------------------------------------------------------
%---------------------------------Input------------------------------------
%--------------------------------------------------------------------------
% ---> dt [s]
%      [1:1], time duration at each step
% ---> num_itr
%      [1:1], number of iterations
% ---> parm_RW.x_0 [m]            [1:1], initial horizontal position
% ---> parm_RW.v_0 [m/s]          [1:1], initial horizontal velocity
% ---> parm_RW.y_0 [m]            [1:1], initial altitude
% ---> parm_RW.sigma_v [m/s]      [1:1], std of velocity perturbation
% ---> parm_RW.sigma_y [m]        [1:1], std of altitude perturbation
% ---> parm_RW.sigma_r [m]        [1:1], std of range measurement noise
% ---> parm_RW.sigma_gamma [rad]  [1:1], std of elevation measurement noise
% ---> parm_OB.sigma_v [m/s]      [1:1], std of velocity perturbation
% ---> parm_OB.sigma_y [m]        [1:1], std of altitude perturbation
% ---> parm_OB.sigma_r [m]        [1:1], std of range measurement noise
% ---> parm_OB.sigma_gamma [rad]  [1:1], std of elevation measurement noise
% ---> parm_OB.mu_0 [m; m/s; m]   [3:1], initial belief mean
% ---> parm_OB.cov_0              [3:3], initial belief covariance
%--------------------------------------------------------------------------
%---------------------------------Output-----------------------------------
%--------------------------------------------------------------------------
% ---> x_real_arr [m; m/s; m]     [3:num_itr+1], true state
% ---> z_arr [m; rad]             [2:num_itr+1], radar measurements
% ---> mu_bar_arr [m; m/s; m]     [3:num_itr+1], prior mean
% ---> cov_bar_arr                [3:3:num_itr+1], prior covariance
% ---> mu_arr [m; m/s; m]         [3:num_itr+1], posterior mean
% ---> cov_arr                    [3:3:num_itr+1], posterior covariance
% ---> inn_arr [m; rad]           [2:num_itr+1], innovation/residual
% ---> k_arr                      [3:2:num_itr+1], kalman gain
% ---> s_arr                      [2:2:num_itr+1], innovation covariance
%--------------------------------------------------------------------------
[x_real_arr, z_arr] = mod_RW(dt, num_itr, parm_RW);
[mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr] = mod_OB(dt, num_itr, parm_OB, z_arr);

end

function [x_real_arr, z_arr] = mod_RW(dt, num_itr, parm_RW)
%--------------------------------------------------------------------------
% Real world simulation module
%   x_k = g(x_{k-1}) + L*eta_k,   eta_k ~ N(0, Sigma_eta)
%   z_k = h(x_k) + delta_k,       delta_k ~ N(0, Q)
%--------------------------------------------------------------------------
% Inputs/outputs: see EKF_radar header.
%--------------------------------------------------------------------------
x_real_arr = zeros(3, num_itr+1);   % [3:num_itr+1]
z_arr      = zeros(2, num_itr+1);   % [2:num_itr+1]

%% Noise mapping matrix
L = zeros(3, 3);                    % [3:3], TODO

%% Initial condition
% TODO: x_real_arr(:,1) = [x_0; v_0; y_0]

%% Real-world state and sensor simulation
i = 2;
while i <= num_itr+1
    %------------------------Add your code here--------------------------------
    % TODO:
    %       draw eta_k   = [0; sigma_v*randn; sigma_y*randn]       [3:1]
    %       x_real_arr(:,i) = g(...) + L*eta_k
    %       draw delta_k = [sigma_r*randn; sigma_gamma*randn]      [2:1]
    %       z_arr(:,i)      = h(...) + delta_k
    i = i+1;
end

end

function [mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr] = mod_OB(dt, num_itr, parm_OB, z_arr)
%--------------------------------------------------------------------------
% Onboard (ground station) EKF software module
%--------------------------------------------------------------------------
% Inputs/outputs: see EKF_radar header.
%--------------------------------------------------------------------------
mu_bar_arr  = zeros(3, num_itr+1);      % [3:num_itr+1]
cov_bar_arr = zeros(3, 3, num_itr+1);   % [3:3:num_itr+1]
mu_arr      = zeros(3, num_itr+1);      % [3:num_itr+1]
cov_arr     = zeros(3, 3, num_itr+1);   % [3:3:num_itr+1]
inn_arr     = zeros(2, num_itr+1);      % [2:num_itr+1]
k_arr       = zeros(3, 2, num_itr+1);   % [3:2:num_itr+1]
s_arr       = zeros(2, 2, num_itr+1);   % [2:2:num_itr+1]

%% Noise covariances
%------------------------Add your code here--------------------------------
R = zeros(3, 3);   % [3:3], process noise covariance, TODO: L*Sigma_eta*L'
Q = zeros(2, 2);   % [2:2], measurement noise covariance, TODO

%% Initial belief
% TODO: mu_arr(:,1) = mu_0;  cov_arr(:,:,1) = cov_0;

%% Recursive Extended Kalman Filter
i = 2;
while i <= num_itr+1
    [mu_bar, cov_bar, inn, mu, cov, k, s] = EKF(mu_arr(:,i-1), cov_arr(:,:,i-1), z_arr(:,i), dt, R, Q);

    mu_bar_arr(:,i)    = mu_bar;
    cov_bar_arr(:,:,i) = cov_bar;
    inn_arr(:,i)       = inn;
    mu_arr(:,i)        = mu;
    cov_arr(:,:,i)     = cov;
    k_arr(:,:,i)       = k;
    s_arr(:,:,i)       = s;
    i = i+1;
end

end

function [mu_bar, cov_bar, inn, mu, cov, k, s] = EKF(mu_0, cov_0, z, dt, R, Q)
%--------------------------------------------------------------------------
% Extended Kalman Filter iteration step
%--------------------------------------------------------------------------
% ---> mu_0     [n:1], posterior mean from the previous step
% ---> cov_0    [n:n], posterior covariance from the previous step
% ---> z        [l:1], measurement
% ---> dt       [1:1], time step
% ---> R        [n:n], process noise covariance
% ---> Q        [l:l], measurement noise covariance
% <--- mu_bar   [n:1], prior mean
% <--- cov_bar  [n:n], prior covariance
% <--- inn      [l:1], innovation
% <--- mu       [n:1], posterior mean
% <--- cov      [n:n], posterior covariance
% <--- k        [n:l], kalman gain
% <--- s        [l:l], innovation covariance
%--------------------------------------------------------------------------
n = size(mu_0, 1);
l = size(z, 1);
mu_bar  = zeros(n, 1);
cov_bar = zeros(n, n);
inn     = zeros(l, 1);
mu      = zeros(n, 1);
cov     = zeros(n, n);
k       = zeros(n, l);
s       = zeros(l, l);

% PREDICTION
%------------------------Add your code here--------------------------------
% G = G_jac(mu_0, dt);  mu_bar = g(mu_0, dt);  cov_bar = G*cov_0*G' + R;

% MEASUREMENT UPDATE
%------------------------Add your code here--------------------------------
% H = H_jac(mu_bar);  inn = ...;  s = ...;  k = ...;  mu = ...;  cov = ...;

end

%% ------------------------ Models and Jacobians ---------------------------
% Shared by mod_RW (with noise added) and mod_OB (to predict and linearize)

function x_next = g(x, dt)
% State transition model.  x [3:1] -> x_next [3:1]
x_next = zeros(3, 1);   % TODO
end

function G = G_jac(x, dt)
% Jacobian of g evaluated at x.  [3:3]
G = zeros(3, 3);        % TODO
end

function z = h(x)
% Radar observation model.  x [3:1] -> z = [r; gamma] [2:1]
z = zeros(2, 1);        % TODO
end

function H = H_jac(x)
% Jacobian of h with respect to the state, evaluated at x.  [2:3]
H = zeros(2, 3);        % TODO
end

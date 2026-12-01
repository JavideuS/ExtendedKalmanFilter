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
x_real_arr = zeros(3, num_itr+1);
z_arr      = zeros(2, num_itr+1);

%% Noise mapping matrix
% It is constant
L = [0 dt 0; 0 1 0; 0 0 1];    % L from section 1.2.1

%% Initial condition
x_real_arr(:,1) = [parm_RW.x_0; parm_RW.v_0; parm_RW.y_0];

%% Real-world state and sensor simulation
i = 2;
while i <= num_itr+1
    % Noise updates
    eta_k = [0; parm_RW.sigma_v*randn(); parm_RW.sigma_y*randn()];
    delta_k = [parm_RW.sigma_r*randn() ; parm_RW.sigma_gamma*randn()];

    % First State
    % Manual
    %g_prev = [x_real_arr(1, i-1) + x_real_arr(2, i-1)*dt; x_real_arr(2, i-1); x_real_arr(3, i-1)];
    %x_real_arr(:, i) = g_prev + L*eta_k;
    x_real_arr(:,i) = g(x_real_arr(:,i-1), dt) + L*eta_k;

    % Then measurement (h depends on the state values)
    % Manual
    %h = [sqrt(x_real_arr(1, i)^2 + x_real_arr(3, i)^2), atan2(x_real_arr(3,i), x_real_arr(1, i))];
    %z_arr(:,i) = h + delta_k;
    z_arr(:,i) = h(x_real_arr(:,i)) + delta_k;

    i = i+1;
end

end

function [mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr] = mod_OB(dt, num_itr, parm_OB, z_arr)
%--------------------------------------------------------------------------
% Onboard (ground station) EKF software module
%--------------------------------------------------------------------------
% Inputs/outputs: see EKF_radar header.
%--------------------------------------------------------------------------
mu_bar_arr  = zeros(3, num_itr+1);
cov_bar_arr = zeros(3, 3, num_itr+1);
mu_arr      = zeros(3, num_itr+1);
cov_arr     = zeros(3, 3, num_itr+1);
inn_arr     = zeros(2, num_itr+1);
k_arr       = zeros(3, 2, num_itr+1);
s_arr       = zeros(2, 2, num_itr+1);

%% Noise covariances
%------------------------Add your code here--------------------------------
L = [0 dt 0; 0 1 0; 0 0 1];
Sigma_eta = diag([0, parm_OB.sigma_v^2, parm_OB.sigma_y^2]);
R = L * Sigma_eta * L';   % [3:3], process noise covariance
Q = diag([parm_OB.sigma_r^2, parm_OB.sigma_gamma^2]);

%% Initial belief
mu_arr(:,1)    = parm_OB.mu_0;
cov_arr(:,:,1) = parm_OB.cov_0;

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
I = eye(n);
mu_bar  = zeros(n, 1);
cov_bar = zeros(n, n);
inn     = zeros(l, 1);
mu      = zeros(n, 1);
cov     = zeros(n, n);
k       = zeros(n, l);
s       = zeros(l, l);

% PREDICTION
G = G_jac(mu_0, dt);
mu_bar = g(mu_0, dt);
cov_bar = G * cov_0 * G' + R;

% MEASUREMENT UPDATE
%------------------------Add your code here--------------------------------
% s = ...;  k = ...;  inn = ...;  mu = ...;  cov = ...;
H = H_jac(mu_bar);
inn = z - h(mu_bar);
s = H * cov_bar * H' + Q;
k=cov_bar * H' / s;
mu = mu_bar + k*inn;
cov= (I - k*H)*cov_bar;

end

%% ------------------------ Models and Jacobians ---------------------------
% Shared by mod_RW (with noise added) and mod_OB (to predict and linearize)

function x_next = g(x, dt)
% State transition model.  x [3:1] -> x_next [3:1]
% State transition model g(u_k, x_{k-1}); no control input here, so g(x_{k-1})
x_next = [x(1,1) + x(2,1)*dt;
    x(2,1);
    x(3,1)];
end

function G = G_jac(~, dt)
% Jacobian of g evaluated at x. g is linear, so G does not depend on x:
% the same matrix at every step (it plays the role of A in the linear KF).
G = [1 dt 0; 0 1 0; 0 0 1];
end

function z = h(x)
% Radar observation model.  x [3:1] -> z = [r; gamma] [2:1]
% Note: x_0 = 0 -> use atan2(y, x), not atan(y/x)
r=sqrt(x(1, 1)^2 + x(3, 1)^2);
gamma=atan2(x(3,1), x(1, 1));

z = [r; gamma];
end

function H = H_jac(x)
% Jacobian of h with respect to the state, evaluated at x.  [2:3]
x2y2 = x(1,1)^2 + x(3,1)^2;
H = [x(1,1) / sqrt(x2y2), 0, x(3,1) / sqrt(x2y2);
    - x(3,1) / x2y2, 0 , x(1,1) / x2y2];
end

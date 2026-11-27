%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% 2026-11, Madrid, X. Chen
%--------------------------------------------------------------------------
%--------------------------------------------------------------------------
% Kalman Filter, straight line with constant acceleration control input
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
set(groot, 'defaultTextInterpreter','latex');
name_str = '_ref';

dt          = 0.1; % [s]: time duration at each step 
num_itr     = 100; % [-]: number of iterations

%% Parameters for RealWorld software module 
parm_RW.p_0         = 1; % [m]: initial position
parm_RW.v_0         = 1; % [m/s]: initial velocity 
parm_RW.u_cmd       = 1; % [m/s^2]: commanded acceleration control input  
parm_RW.sigma_acc   = 1; % [m/s^2]: standard deviation of acceleration noise
parm_RW.sigma_range = 1; % [m]: standard deviation of range measurement noise

%% Parameters for OnBoard simulation module 
parm_OB.sigma_acc   = 1; % [m/s^2]: standard deviation of acceleration noise
parm_OB.sigma_range = 1; % [m]: standard deviation of range measurement noise
parm_OB.mu_0        = [50;50]; % [m; m/s]: initial state estimate 
parm_OB.cov_0       = [10 0; 0 10]; %[m^2 m^2/s; m^2/s m^2/s^2]: initial covariance matrix 

%% Call KF
[x_real, z, mu_bar_arr, cov_bar_arr, mu_arr, cov_arr, inn_arr, k_arr, s_arr]= KF_straight(dt, num_itr, parm_OB, parm_RW);
 
%% Plot results
t_arr   = linspace(0, dt*num_itr, num_itr+1); 
% [num_itr+1:1], discrete time array
 

set(gcf, 'Position', [500 500 350 500]); 
subplot(2,1,1); 
plot(t_arr,abs( inn_arr (1,:)), 'o', t_arr, 3*sqrt(s_arr(:)), '--', 'LineWidth', 1.5)
title('Innovation Covariance')
xlabel('$ t \, [s]$');  
legend( '$\vert r\vert $' ,'$3\sqrt{s}$')
subplot(2,1,2);   
yyaxis left
plot(t_arr,k_arr (1,:) )
ylabel('$k_p \, [-]$');
yyaxis right
plot(t_arr,k_arr (2,:) )
grid on
xlabel('$ t \, [s]$');  
ylabel('$k_v\, [1/s]$');
set(gcf, 'PaperPositionMode','auto')
print(gcf,'-vector','-depsc', ['KF_k', name_str]); 

figure
set(gcf, 'Position', [500 300 350 500]); 
subplot(2,1,1); 
plot(t_arr, mu_arr(1,:), t_arr, x_real(1,:), t_arr, z(1,:))
title('Position')
xlabel('$ t \, [s]$'); 
ylabel('$ p \, [m]$');
legend('$p_{\mu}$', '$p_{real}$', '$p_{laser}$')

subplot(2,1,2);   
sig_p = 3*sqrt(squeeze(cov_arr(1,1,:)));
plot(t_arr, mu_arr(1,:)-x_real(1,:), 'LineWidth', 1.5)
hold on
h1 = plot(t_arr, sig_p, '--', 'LineWidth', 1.5);
plot(t_arr, -sig_p, '--', 'LineWidth', 1.5, 'Color', h1.Color, 'HandleVisibility', 'off')
plot(t_arr, inn_arr(1,:), 'o', 'Color', '#EDB120')
hold off
grid on
xlabel('$ t \, [s]$');  
ylabel('error $[m]$');
legend('$p_{\mu}-p_{real}$', '$\pm 3\sigma_{p}$', '$r$')
set(gcf, 'PaperPositionMode','auto')
print(gcf,'-vector','-depsc', ['KF_p', name_str]);

figure
set(gcf, 'Position', [1000 300 350 500]); 
subplot(2,1,1); 
plot(t_arr, mu_arr(2,:), t_arr, x_real(2,:))
title('Velocity')
xlabel('$ t \, [s]$');
ylabel('$ v \, [m/s]$');
legend('$v_{\mu}$', '$v_{real}$')

subplot(2,1,2);  
sig_v = 3*sqrt(squeeze(cov_arr(2,2,:)));
plot(t_arr, mu_arr(2,:)-x_real(2,:))
hold on
h2 = plot(t_arr, sig_v, '--', 'LineWidth', 1.5);
plot(t_arr, -sig_v, '--', 'LineWidth', 1.5, 'Color', h2.Color, 'HandleVisibility', 'off')
hold off
xlabel('$ t \, [s]$');  
ylabel('error $[m/s]$');
legend('$v_{\mu}-v_{real}$', '$\pm 3\sigma_{v}$')
grid on
set(gcf, 'PaperPositionMode','auto')
print(gcf,'-vector','-depsc', ['KF_v', name_str]);

%% Plot gaussian ellipse

num_ell = 10; 
num_itr = 50;
d_itr = floor (num_itr / num_ell);
figure 
set(gcf, 'Position', [1500 300 350 300]); 
for i = 0:num_ell
    mu = mu_arr(:, i * d_itr + 1);
    sigma = cov_arr(:, :, i * d_itr + 1);
    [ell_x, ell_y] = coord_gaussian_ellipse(mu, sigma);
    hold on;
    plot(ell_x, ell_y);
end 
xlabel('$ p \, [m]$');
ylabel('$v\, [m/s]$');  
axis equal 

set(gcf, 'PaperPositionMode','auto')
print(gcf,'-vector','-depsc', ['KF_sigma', name_str]); 


function [x, y] = coord_gaussian_ellipse(mu, sigma)
    s = -2 * log(1 - 0.95);

    % Eigen decomposition
    [V, D] = eig(sigma);

    % Generate points on the unit circle
    theta = linspace(0, pi*2, 2000);
    circle = [cos(theta); sin(theta)];

    % Scale and rotate the circle to form the ellipse
    ell = V * sqrt(D * s) * circle;
   
    % Translate the ellipse to the mean
    x = ell(1, :) + mu (1) ;
    y = ell(2, :) + mu (2);


end 

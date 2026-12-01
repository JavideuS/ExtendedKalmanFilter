function plot_results(t_arr, x_real, z, mu_arr, cov_arr, inn_arr, k_arr, s_arr, name_str, out_dir)
%--------------------------------------------------------------------------
% Same plots as main.m, packaged as a function so run_all_cases.m can call
% it once per case. Each figure is saved as EPS (for the report) and PNG
% (for quick viewing) in out_dir, then closed.
%--------------------------------------------------------------------------

%% Innovation and Kalman gain
fig = figure('Position', [500 500 350 500]);
subplot(2,1,1);
plot(t_arr, abs(inn_arr(1,:)), 'o', t_arr, 3*sqrt(s_arr(:)), '--', 'LineWidth', 1.5)
title('Innovation Covariance')
xlabel('$ t \, [s]$');
legend('$\vert r\vert $', '$3\sqrt{s}$')
subplot(2,1,2);
yyaxis left
plot(t_arr, k_arr(1,:))
ylabel('$k_p \, [-]$');
yyaxis right
plot(t_arr, k_arr(2,:))
grid on
xlabel('$ t \, [s]$');
ylabel('$k_v\, [1/s]$');
save_fig(fig, fullfile(out_dir, ['KF_k', name_str]));

%% Position
fig = figure('Position', [500 300 350 500]);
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
save_fig(fig, fullfile(out_dir, ['KF_p', name_str]));

%% Velocity
fig = figure('Position', [1000 300 350 500]);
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
save_fig(fig, fullfile(out_dir, ['KF_v', name_str]));

%% Covariance ellipses (first 50 iterations, every 5th step)
num_ell = 10;
num_itr_ell = 50;
d_itr = floor(num_itr_ell / num_ell);
fig = figure('Position', [1500 300 350 300]);
hold on;
cols = parula(num_ell + 1);   % colour encodes time (dark blue = t=0, yellow = last)
for i = 0:num_ell
    mu = mu_arr(:, i*d_itr + 1);
    sigma = cov_arr(:, :, i*d_itr + 1);
    [ell_x, ell_y] = coord_gaussian_ellipse(mu, sigma);
    plot(ell_x, ell_y, 'Color', cols(i+1, :));
end
hold off;
colormap(gca, cols); clim(gca, [t_arr(1), t_arr(num_ell*d_itr + 1)]);
cb = colorbar;
cb.Label.String = '$t$ [s]'; cb.Label.Interpreter = 'latex';
cb.TickLabelInterpreter = 'latex';
xlabel('$ p \, [m]$');
ylabel('$v\, [m/s]$');
axis equal
save_fig(fig, fullfile(out_dir, ['KF_sigma', name_str]));

end

function save_fig(fig, base)
    % Light background so the figures print well in the report
    if ~isMATLABReleaseOlderThan("R2025a")
        theme(fig, "light");
    end
    set(fig, 'PaperPositionMode', 'auto');
    print(fig, '-vector', '-depsc', [base '.eps']);
    % print (not exportgraphics) so the PNG matches the EPS layout exactly
    print(fig, '-dpng', '-r200', [base '.png']);
    close(fig);
end

function [x, y] = coord_gaussian_ellipse(mu, sigma)
    s = -2 * log(1 - 0.95);          % 95% confidence ellipse
    [V, D] = eig(sigma);
    theta = linspace(0, 2*pi, 2000);
    circle = [cos(theta); sin(theta)];
    ell = V * sqrt(D * s) * circle;
    x = ell(1, :) + mu(1);
    y = ell(2, :) + mu(2);
end

%--------------------------------------------------------------------------
% Side-by-side comparison figures for the sensitivity analysis.
% Reads the data.mat files written by run_all_cases.m (run that first) and
% saves, for each group (range finder, accelerometer, initial estimate):
%   comp_<group>.eps/.png   : one column per case, rows = position error,
%                             velocity error, innovation, covariance ellipses
%   comp_<group>_K.eps/.png : Kalman gains of all cases overlaid
% Output folder: KF/graficas/comparacion/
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

graf_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'graficas');
out_dir  = fullfile(graf_dir, 'comparacion');
if ~isfolder(out_dir), mkdir(out_dir); end

col_e = [0 0.447 0.741];       % errors / innovation (blue)
col_b = [0.850 0.325 0.098];   % 3-sigma bounds (orange)

%% Comparison groups: the reference case sits between the two variations
groups = struct( ...
    'name',    {'range', 'acc', 'mu0'}, ...
    'title',   {'Range finder noise in the onboard filter', ...
                'Accelerometer noise in the onboard filter', ...
                'Initial state estimate'}, ...
    'folders', {{'range_deviation_0.1', 'inicial', 'range_deviation_50'}, ...
                {'accelerometer_deviation_0.001', 'inicial', 'accelerometer_deviation_50'}, ...
                {'inicial', 'increased_error_initial_state'}}, ...
    'labels',  {{'$\sigma_{range}=0.1$ m', 'ref: $\sigma_{range}=1$ m', '$\sigma_{range}=50$ m'}, ...
                {'$\sigma_{acc}=0.001$ m/s$^2$', 'ref: $\sigma_{acc}=1$ m/s$^2$', '$\sigma_{acc}=50$ m/s$^2$'}, ...
                {'ref: $\mu_0=[20;20]$', '$\mu_0=[100;100]$'}});

for g = 1:numel(groups)
    G  = groups(g);
    nc = numel(G.folders);

    % Load every case of the group
    D = cell(1, nc);
    for c = 1:nc
        f = fullfile(graf_dir, G.folders{c}, 'data.mat');
        if ~isfile(f)
            error('Missing %s. Run run_all_cases.m first.', f);
        end
        D{c} = load(f);
    end

    %% Figure 1: grid, one column per case
    fig = figure('Position', [100 100 340*nc 950]);
    tl  = tiledlayout(fig, 4, nc, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, G.title, 'Interpreter', 'latex');

    for c = 1:nc
        d   = D{c};
        t   = linspace(0, d.dt*d.num_itr, d.num_itr+1);
        e   = d.mu_arr - d.x_real;
        s_p = 3*sqrt(squeeze(d.cov_arr(1,1,:)))';
        s_v = 3*sqrt(squeeze(d.cov_arr(2,2,:)))';
        s_r = 3*sqrt(d.s_arr);

        % Row 1: position error and its 3-sigma bound
        ax = nexttile(tl, c);
        plot(ax, t, e(1,:), 'Color', col_e); hold(ax, 'on');
        plot(ax, t, s_p, '--', t, -s_p, '--', 'Color', col_b); hold(ax, 'off');
        grid(ax, 'on'); title(ax, G.labels{c});
        if c == 1, ylabel(ax, '$p_\mu - p_{real}$ [m]'); end
        if c == nc, legend(ax, 'error', '$\pm 3\sigma$', 'Location', 'northeast'); end

        % Row 2: velocity error and its 3-sigma bound
        ax = nexttile(tl, nc + c);
        plot(ax, t, e(2,:), 'Color', col_e); hold(ax, 'on');
        plot(ax, t, s_v, '--', t, -s_v, '--', 'Color', col_b); hold(ax, 'off');
        grid(ax, 'on');
        if c == 1, ylabel(ax, '$v_\mu - v_{real}$ [m/s]'); end

        % Row 3: |innovation| and its 3*sqrt(s) bound
        ax = nexttile(tl, 2*nc + c);
        plot(ax, t, abs(d.inn_arr), 'o', 'Color', col_e); hold(ax, 'on');
        plot(ax, t, s_r, '--', 'Color', col_b, 'LineWidth', 1.5); hold(ax, 'off');
        grid(ax, 'on'); xlabel(ax, '$t$ [s]');
        if c == 1, ylabel(ax, '$|r|$ [m]'); end
        if c == nc, legend(ax, '$|r|$', '$3\sqrt{s}$', 'Location', 'northeast'); end

        % Row 4: 95% covariance ellipses, first 50 steps, every 5th step
        % Colour encodes time (dark blue = t=0, yellow = t=5 s)
        ax = nexttile(tl, 3*nc + c); hold(ax, 'on');
        cols = parula(11);
        for i = 0:10
            [ex, ey] = coord_gaussian_ellipse(d.mu_arr(:, 5*i + 1), d.cov_arr(:, :, 5*i + 1));
            plot(ax, ex, ey, 'Color', cols(i+1, :));
        end
        hold(ax, 'off'); axis(ax, 'equal'); grid(ax, 'on');
        if c == nc
            colormap(ax, cols); clim(ax, [0, t(51)]);
            cb = colorbar(ax);
            cb.Label.String = '$t$ [s]'; cb.Label.Interpreter = 'latex';
            cb.TickLabelInterpreter = 'latex';
        end
        xlabel(ax, '$p$ [m]');
        if c == 1, ylabel(ax, '$v$ [m/s]'); end
    end
    save_fig(fig, fullfile(out_dir, ['comp_', G.name]));

    %% Figure 2: Kalman gains of all cases overlaid
    % Log scale for the noise groups (gains differ by orders of magnitude).
    % Column 1 (k = 0) has no update, so it is skipped.
    fig = figure('Position', [100 100 800 330]);
    tl  = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, [G.title, ': Kalman gain'], 'Interpreter', 'latex');
    styles = {'-', '--', ':'};
    names  = {'$k_p$ [-]', '$k_v$ [1/s]'};
    for row = 1:2
        ax = nexttile(tl, row); hold(ax, 'on');
        for c = 1:nc
            d = D{c};
            t = linspace(0, d.dt*d.num_itr, d.num_itr+1);
            plot(ax, t(2:end), d.k_arr(row, 2:end), styles{c}, 'LineWidth', 1.5);
        end
        hold(ax, 'off'); grid(ax, 'on');
        if ~strcmp(G.name, 'mu0')
            % Log scale with whole decades as limits, so a curve touching
            % the bottom edge is not mistaken for 0
            set(ax, 'YScale', 'log');
            kv = cell2mat(cellfun(@(d) d.k_arr(row, 2:end), D, 'UniformOutput', false));
            kv = kv(kv > 0);
            ylim(ax, 10.^[floor(log10(min(kv))), ceil(log10(max(kv)))]);
        end
        xlabel(ax, '$t$ [s]'); ylabel(ax, names{row});
        if row == 2
            % One shared legend below both plots
            lg = legend(ax, G.labels{:}, 'Orientation', 'horizontal');
            lg.Layout.Tile = 'south';
        end
    end
    save_fig(fig, fullfile(out_dir, ['comp_', G.name, '_K']));
end

function save_fig(fig, base)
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

%% Tables and figures for 2.4 (terminal weight P) and 2.5 (constraints)
% Saves to results_PC.


clear; close all

%% 2.4 Terminal weight P: table 
make_table({'P_on_N10','P_off_N10','P_on_N80','P_off_N80', ...
            'P_on_N150','P_off_N150'}, 'P_study')

%% 2.4 Terminal weight P: figure
make_P_fig([10 80 150], 'fig_P_study', 8)

%% 2.5 Constraints: table
make_table({'P_on_N10','umax_4','umax_2','umax_1p5','umax_1','umax_0p8', ...
            'dumax_1','dumax_0p7','dumax_0p5','both_2_0p7'}, 'constraints_study')

%% 2.5 Constraints: figures
make_fig({'P_on_N10','umax_4','umax_2','umax_1','umax_0p8'}, ...
         {'10 V','4 V','2 V','1 V','0.8 V (fell)'}, ...
         'Effect of u_{max} (\Deltau_{max} = 2 V/step)', 'fig_umax', 2)

make_fig({'P_on_N10','dumax_1','dumax_0p7','dumax_0p5'}, ...
         {'2 V/step','1 V/step','0.7 V/step','0.5 V/step (fell)'}, ...
         'Effect of \Deltau_{max} (u_{max} = 10 V)', 'fig_dumax', 2)

make_fig({'P_on_N10','umax_2','dumax_0p7','both_2_0p7'}, ...
         {'Baseline','2 V only','0.7 V/step only','Both'}, ...
         'Combined limits', 'fig_both', 2)

%% Functions
function [d, theta, alpha, du, on, fell] = load_run(name)
    % Load one run. "on" = samples before the controller switched off (10 deg).
    d     = load(['results_PC/' name '.mat']);
    theta = rad2deg(d.x(1,:));
    alpha = rad2deg(d.x(2,:));
    du    = diff([0, d.u]);                                % du(t) = u(t) - u(t-1)
    off   = find(abs(alpha) > 10, 1);
    fell  = ~isempty(off);
    if fell
        on = 1:off-1;
    else
        on = 1:numel(d.t);
    end
end

function make_table(files, name)
    for i = 1:numel(files)
        [d, theta, alpha, du, on, fell] = load_run(files{i});

        m = struct('N', d.MPC_N, 'P_on', d.MPC_useP, 'umax', d.MPC_umax, ...
                   'dumax', d.MPC_dumax, 'fell', fell, 't_fall', NaN, ...
                   'settle_s', NaN, 'peak_arm', NaN, 'final_arm', NaN, ...
                   'alpha_over', NaN, 'u_rms', NaN, 'du_rms', NaN);

        if fell
            m.t_fall = d.t(on(end) + 1);
        else
            final = mean(theta(d.t >= d.t(end) - 1));          % last 1 s
            last  = find(abs(theta - final) > 2, 1, 'last');   % 2 deg band
            if isempty(last)
                last = 0;
            end
            m.settle_s   = d.t(min(last + 1, end));
            m.peak_arm   = max(abs(theta));
            m.final_arm  = final;                              % steady-state offset
            m.alpha_over = max(alpha);                         % swing past upright

            w = d.t <= 10;                                     % RMS: first 10 s
            m.u_rms  = sqrt(mean(d.u(w).^2));
            m.du_rms = sqrt(mean(du(w).^2));
        end

        m.u_peak  = max(abs(d.u(on)));
        m.n_umax  = sum(abs(d.u(on)) >= d.MPC_umax  - 1e-4);   % steps at limit
        m.n_dumax = sum(abs(du(on))  >= d.MPC_dumax - 1e-4);
        r(i) = m;
    end

    T = struct2table(r);
    T.run = files';
    disp(name)
    disp(T)
    writetable(T, ['results_PC/' name '.csv'])
end

function make_P_fig(Ns, name, tmax)
    % One column per horizon: P on against P off. Red cross = controller off.
    yl    = {'\theta (deg)','\alpha (deg)','u (V)','\Deltau (V/step)'};
    ylims = {[-40 40], [-12 12], [-9 9], [-2.2 2.2]};
    cases = {'P_on_N','P_off_N'};
    cols  = {[0 0.45 0.74], [0.85 0.33 0.10]};                 % blue, orange
    n = numel(Ns);

    figure('Units','normalized','Position',[0.1 0.05 0.75 0.85]);
    try
        theme(gcf,'light');
    catch
    end

    for c = 1:n
        for j = 1:2
            [d, theta, alpha, du, on, fell] = load_run([cases{j} num2str(Ns(c))]);
            Y = {theta, alpha, d.u, du};

            for k = 1:4
                subplot(4, n, (k-1)*n + c); hold on
                h(j) = plot(d.t(on), Y{k}(on), 'Color', cols{j}, 'LineWidth', 1.2);
                if fell
                    plot(d.t(on(end)), Y{k}(on(end)), 'rx', ...
                         'MarkerSize', 10, 'LineWidth', 2)
                end

                grid on; xlim([0 tmax]); ylim(ylims{k})
                if c == 1, ylabel(yl{k}); end
                if k == 4, xlabel('Time (s)'); end
                if k == 1, title(sprintf('N = %d', Ns(c))); end
            end
        end
        subplot(4, n, 3*n + c); legend(h, {'P on','P off'}, 'Location', 'best')
    end

    exportgraphics(gcf, ['results_PC/' name '.png'], 'Resolution', 300)
    set(gcf, 'Name', name, 'NumberTitle', 'off', 'WindowStyle', 'docked')
end

function make_fig(files, labels, ttl, name, tmax)
    % Overlay. Red cross = controller switched off. (pendulum fell)
    yl    = {'\theta (deg)','\alpha (deg)','u (V)','\Deltau (V/step)'};
    ylims = {[-10 60], [-12 12], [-9 9], [-2.2 2.2]};          % same for all 2.5 figures

    figure('Units','normalized','Position',[0.2 0.05 0.45 0.85]);
    try
        theme(gcf,'light');
    catch
    end

    for i = 1:numel(files)
        [d, theta, alpha, du, on, fell] = load_run(files{i});
        Y = {theta, alpha, d.u, du};

        for k = 1:4
            subplot(4,1,k); hold on
            if k <= 2
                plot(d.t(on), Y{k}(on), 'LineWidth', 1.2)
            else
                stairs(d.t(on), Y{k}(on), 'LineWidth', 1.2)
            end
            if fell
                plot(d.t(on(end)), Y{k}(on(end)), 'rx', 'MarkerSize', 10, ...
                     'LineWidth', 2, 'HandleVisibility', 'off')
            end
        end
    end

    for k = 1:4
        subplot(4,1,k); grid on
        xlim([0 tmax]); ylim(ylims{k}); ylabel(yl{k})
        legend(labels, 'Location', 'eastoutside')
    end
    xlabel('Time (s)')
    subplot(4,1,1); title(ttl)

    exportgraphics(gcf, ['results_PC/' name '.png'], 'Resolution', 300)
    set(gcf, 'Name', name, 'NumberTitle', 'off', 'WindowStyle', 'docked')
end
%% Tables and figures for the Q and N studies.
clear; close all
R = 6;
repoDir = cd('results_QN');      % work inside the data folder
addpath(repoDir);                % so Forward_Euler is still found

%% Q values
qNames  = {'Q_x0p1', 'Q_base', 'Q_theta100', 'Q_alpha100'};
qLabels = {'Q x0.1', 'Q baseline', 'q_\theta = 100', 'q_\alpha = 100'};

for i = 1:numel(qNames)
    d = load([qNames{i} '.mat']);
    MQ(i) = compute_metrics(d.t, d.x, d.u, d.MPC_Q, R);
end
TQ = struct2table(MQ);
TQ.Properties.RowNames = qNames;
TQ_T = array2table(TQ{:,:}', ...
       'RowNames',      TQ.Properties.VariableNames, ...
       'VariableNames', TQ.Properties.RowNames);
writetable(TQ_T, 'Q_study.csv', 'WriteRowNames', true)
plot_runs(qNames, qLabels, 'Effect of Q (R = 6, N = 10)')
saveas(gcf, 'fig_Q_study.png')

%% N values
Ns      = [10 30 50 80];
nNames  = {'N_10', 'N_30', 'N_50', 'N_80'};
nLabels = {'N = 10', 'N = 30', 'N = 50', 'N = 80'};

for i = 1:numel(nNames)
    d = load([nNames{i} '.mat']);
    MN(i) = compute_metrics(d.t, d.x, d.u, d.MPC_Q, R);
end
TN = struct2table(MN);
TN.Properties.RowNames = nNames;
load('N_cost.mat')                         % gives Tcost
TN.solve_mean_ms = Tcost.solve_mean_ms;
TN_T = array2table(TN{:,:}', ...
       'RowNames',      TN.Properties.VariableNames, ...
       'VariableNames', TN.Properties.RowNames);
writetable(TN_T, 'N_study_T.csv', 'WriteRowNames', true)
plot_runs(nNames, nLabels, 'Effect of N (Q baseline, R = 6)')
saveas(gcf, 'fig_N_study.png')

%% Solve time vs N
figure
plot(Ns, Tcost.solve_mean_ms, 'o-'); hold on
yline(2, 'r--', 'Sample time = 2 ms')
xlabel('Prediction horizon N'); ylabel('Mean solve time (ms)'); grid on
title('Computational cost vs N')
saveas(gcf, 'fig_N_cost.png')

%% Show both tables
disp('Q Results'); disp(TQ_T)
disp('N Results'); disp(TN_T)
cd(repoDir);                     % go back to the repo folder

%Function to change run 

function m = compute_metrics(t, x, u, Q, R)
% Key numbers for one run.
theta = x(1,:);
alpha = x(2,:);
du    = diff([0, u]);                       % du(t) = u(t) - u(t-1)

% Tracking
band = deg2rad(2);                          % settled = within 2 deg of final value
theta_final = mean(theta(t >= t(end) - 1)); % where theta ends up (last 1 s)
last_out = find(abs(theta - theta_final) > band, 1, 'last');
if isempty(last_out), m.settle_s = 0; else, m.settle_s = t(min(last_out+1, end)); end
m.theta_peak_deg = rad2deg(max(abs(theta)));        % largest arm swing
m.theta_ss_deg   = rad2deg(abs(theta_final));       % size of steady-state arm offset
m.alpha_peak_deg = rad2deg(max(abs(alpha)));
m.alpha_ss_deg   = rad2deg(mean(abs(alpha(t >= t(end) - 1))));   % last 1 s

% Control effort and constraints
m.u_rms_V  = sqrt(mean(u.^2));
m.u_peak_V = max(abs(u));
m.n_sat    = sum(abs(u)  >= 10 - 1e-6);    % steps at the 10 V limit
m.n_rate   = sum(abs(du) >= 2  - 1e-6);    % steps at the 2 V/step rate limit

% Stability margins (LQR gain = MPC with terminal cost, no constraints)
[Ad, Bd, ts] = load_model();
K = dlqr(Ad, Bd, Q, R);
mg = allmargin(ss(Ad, Bd, K, 0, ts));      % loop broken at the motor input
gm = 20*log10(mg.GainMargin);
m.GM_down_dB = max(gm(gm < 0));            % how much the gain can drop
m.GM_up_dB   = min(gm(gm > 0));            % how much the gain can rise
m.PM_deg     = min(abs(mg.PhaseMargin));
end

function [Ad, Bd, ts] = load_model()
% Forward_Euler calls clear, so run it in its own small function
evalc('Forward_Euler');
end

function plot_runs(names, labels, ttl)
% Overlay theta, alpha, u and du for several saved runs.
figure('Units','normalized','Position',[0.25 0.05 0.4 0.85]);
theme(gcf,'light');
for i = 1:numel(names)
    d  = load([names{i} '.mat']);
    du = diff([0, d.u]);
    subplot(4,1,1); hold on; plot(d.t, rad2deg(d.x(1,:)), 'LineWidth', 1.2);
    subplot(4,1,2); hold on; plot(d.t, rad2deg(d.x(2,:)), 'LineWidth', 1.2);
    subplot(4,1,3); hold on; stairs(d.t, d.u, 'LineWidth', 1.2);
    subplot(4,1,4); hold on; stairs(d.t, du,  'LineWidth', 1.2);
end
yl = {'\theta (deg)', '\alpha (deg)', 'u (V)', '\Deltau (V)'};
for k = 1:4
    subplot(4,1,k); grid on; ylabel(yl{k}); xlim([0 10]);
end
subplot(4,1,3); yline([-10 10], 'k--', 'HandleVisibility', 'off');   % u limits
subplot(4,1,4); yline([-2 2],   'k--', 'HandleVisibility', 'off');   % du limits
subplot(4,1,4); xlabel('Time (s)');
subplot(4,1,1); title(ttl); legend(labels, 'Location', 'best');
end
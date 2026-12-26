% SPDX-License-Identifier: GPL-3.0-or-later
% Script generato automaticamente da tools/motor_id/identify.py (T22-acq)
% Grafici risposta al gradino open-loop e caratteristica statica per EDC

clear; clc; close all;

csvFile = 'tests/integration/results/edc/20261223_1626_g0_motor_step_openloop.csv';
opts = detectImportOptions(csvFile, 'CommentStyle', '#');
T = readtable(csvFile, opts);

wheelRadiusMm = 32.5000;
t_s = (T.t_ms - T.t_ms(1)) / 1000.0;
pwm_l_pct = double(T.pwm_l_pct) / 10.0;
pwm_r_pct = double(T.pwm_r_pct) / 10.0;
omega_l = (1) * double(T.vel_l_mms) / wheelRadiusMm;
omega_r = (1) * double(T.vel_r_mms) / wheelRadiusMm;

figure('Name', 'Identificazione Open-Loop Motori (T22-acq)', 'Color', 'w');

subplot(2, 1, 1);
plot(t_s, omega_l, 'b-', 'LineWidth', 1.2); hold on;
plot(t_s, omega_r, 'r--', 'LineWidth', 1.2);
grid on;
xlabel('Tempo [s]');
ylabel('\omega [rad/s]');
title('Risposta al gradino open-loop (K_L=0.0960, \tau_L=0.0969s | K_R=0.0908, \tau_R=0.1018s)');
legend('Motore Sinistro', 'Motore Destro', 'Location', 'best');

subplot(2, 1, 2);
plot(t_s, pwm_l_pct, 'b-', 'LineWidth', 1.2); hold on;
plot(t_s, pwm_r_pct, 'r--', 'LineWidth', 1.2);
grid on;
xlabel('Tempo [s]');
ylabel('PWM [%]');
title('Profilo di ingresso PWM');
legend('PWM L', 'PWM R', 'Location', 'best');

figure('Name', 'Caratteristica Statica K = Delta omega / Delta U', 'Color', 'w');
u_l = [40.00, 60.00, 80.00, 60.00, 40.00, 40.00, 60.00, 80.00, 60.00, 40.00, 40.00, 70.00, 90.00, 60.00, 40.00, 70.00, 90.00, 60.00];
w_l = [2.1804, 3.9065, 5.8750, 4.0277, 2.2410, 2.3167, 4.0428, 6.3141, 4.8453, 2.3924, 2.0744, 4.8756, 6.7128, 3.9520, 2.1501, 5.0876, 7.3112, 4.4516];
u_r = [40.00, 60.00, 80.00, 60.00, 40.00, 40.00, 60.00, 80.00, 60.00, 40.00, 40.00, 70.00, 90.00, 60.00, 40.00, 70.00, 90.00, 60.00];
w_r = [2.2712, 3.9217, 5.7690, 3.9671, 2.2561, 2.3015, 4.0882, 5.7387, 3.3009, 1.9533, 2.2712, 4.8908, 6.7512, 3.9217, 2.1653, 5.1027, 6.8969, 3.9974];
u_grid = linspace(0, 100, 100);
if ~isempty(u_l)
    plot(u_l, w_l, 'bo-', 'LineWidth', 1.4, 'MarkerSize', 6); hold on;
    plot(u_grid, 0.095584 * max(0, u_grid - 16.5492), 'b:', 'LineWidth', 1.1);
end
if ~isempty(u_r)
    plot(u_r, w_r, 'rs-', 'LineWidth', 1.4, 'MarkerSize', 6); hold on;
    plot(u_grid, 0.091376 * max(0, u_grid - 16.4895), 'r:', 'LineWidth', 1.1);
end
grid on;
xlabel('Duty Cycle PWM [%]');
ylabel('Velocita a regime \omega_{ss} [rad/s]');
title('Caratteristica statica sperimentale vs modello lineare');
legend('Dati L', 'Fit K_L', 'Dati R', 'Fit K_R', 'Location', 'northwest');

function ris = run_g0_pid_progetto()
%RUN_G0_PID_PROGETTO Calcolo del PID delle ruote: dal gradino misurato ai guadagni.
%   Passaggi, tutti stampati con i numeri intermedi:
%     1. K e tau dai gradini del banco, con valore finale e 63,2%;
%     2. obiettivi (sovraelongazione, assestamento) tradotti in poli;
%     3. Kp dall'assestamento, Ki dallo smorzamento critico, Kd nullo;
%     4. luogo delle radici nel piano s;
%     5. anello discreto a 10 ms con il ritardo della misura, piano z;
%     6. robustezza con K e tau agli estremi.
%   L'anello qui è lineare: attrito, stacco, limiti e conteggi interi sono in
%   tests/unit/pid_g0/sim_ruote.c. Grafici e tabelle in results/ (cartella locale).
%   I guadagni usati dal firmware sono in g0_ruote.c.
%
%   Uso: ris = run_g0_pid_progetto();   (Control System Toolbox)
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    qui = fileparts(mfilename('fullpath'));
    edc = fullfile(qui, '..', '..', '..', 'tests', 'integration', 'results', 'edc');
    dest = fullfile(qui, 'results');
    if ~exist(dest, 'dir')
        mkdir(dest);
    end

    % 1. Identificazione a mano
    corse = {'20261221_1217_g0_motor_step_openloop_6v.csv'
             '20261222_1058_g0_motor_step_openloop_6v.csv'
             '20261222_1104_g0_motor_velocita_6v.csv'};
    g = [];
    for c = 1:numel(corse)
        g = [g; gradini(fullfile(edc, corse{c}), c)]; %#ok<AGROW>
    end
    tab = struct2table(rmfield(g, {'t', 'v'}));
    fprintf('\n1. K e tau a mano, %d gradini tra livelli in moto\n', height(tab));
    for r = 1:2
        for v = [1 -1]
            x = tab(tab.ruota == r & tab.verso == v, :);
            fprintf('   ruota %d verso %+d: K %.2f (%.2f-%.2f), tau %.3f (%.3f-%.3f), mediana %.3f\n', ...
                    r, v, mean(x.K), min(x.K), max(x.K), mean(x.tau), min(x.tau), max(x.tau), median(x.tau));
        end
    end
    es = g(tab.corsa == 2 & tab.ruota == 1 & tab.verso == 1 & abs(tab.da - 0.6) < 1e-6 & abs(tab.a - 0.8) < 1e-6);
    fprintf('   Esempio, sinistra 0,6 -> 0,8: v0 %.2f, vf %.2f rad/s, K = %.2f/0,2 = %.2f, tau %.3f s\n', ...
            es.v0, es.vf, es.vf - es.v0, es.K, es.tau);
    writetable(tab, fullfile(dest, 'pid_progetto_gradini.csv'));

    % 2. Obiettivi. 3/sigma per l'assestamento al 5% è un punto di partenza: la verifica è
    % la simulazione. La sovraelongazione dà zeta
    K = 9.0;
    tau = 0.063;
    ts = 0.30;
    sovra = 0.10;
    sigma_min = 3 / ts;
    zeta_min = -log(sovra) / sqrt(pi^2 + log(sovra)^2);
    fprintf('\n2. K %.1f, tau %.3f s. Poli richiesti: sigma >= %.1f, zeta >= %.2f\n', K, tau, sigma_min, zeta_min);

    % 3. Guadagni: tau s^2 + (1 + K Kp) s + K Ki = 0
    kp_min = (2 * tau * sigma_min - 1) / K;
    kp = 0.04;
    ki_crit = (1 + K * kp)^2 / (4 * K * tau);
    ki = 0.8;
    p = roots([tau, 1 + K * kp, K * ki]);
    q = 2 * pi / 1092 / 0.02;
    fprintf('3. Kp >= %.4f, scelto %.2f. Ki critico %.4f, scelto %.1f\n', kp_min, kp, ki_crit, ki);
    % 3/sigma è l'inviluppo: con due poli reali vicini e uno zero l'assestamento vero si legge
    % dal gradino dell'anello
    H = tf([K * kp, K * ki], [tau, 1 + K * kp, K * ki]);
    si = stepinfo(H, 'SettlingTimeThreshold', 0.05);
    fprintf('   Anello ideale al gradino: assestamento %.2f s, sovraelongazione %.1f%%\n', si.SettlingTime, si.Overshoot);
    fprintf('   Poli %.2f e %.2f, zero %.1f, zeta %.2f\n', p(1), p(2), -ki / kp, (1 + K * kp) / (2 * sqrt(tau * K * ki)));
    fprintf('   Un conteggio su 2 periodi: %.3f rad/s, %.4f di duty con Kp %.2f; con Kd = 0,001 altri %.4f\n', ...
            q, q * kp, kp, 0.001 * q / 0.01);

    % 4. Luogo delle radici con lo zero fissato in -Ki/Kp
    s = tf('s');
    f = figure('Visible', 'off', 'Position', [0 0 760 520]);
    theme(f, 'light');
    L = (s + ki / kp) / (s * (tau * s + 1)) * K;
    [rad, gk] = rlocus(L, linspace(0, 0.6, 20000));
    plot(real(rad)', imag(rad)', 'Color', [0.16 0.47 0.84], 'LineWidth', 1.4);
    hold on;
    plot([0 -1 / tau], [0 0], 'kx', -ki / kp, 0, 'ko', 'MarkerSize', 9, 'LineWidth', 1.4);
    plot(real(p), imag(p), 's', 'Color', [0.77 0.32 0.12], 'MarkerSize', 9, 'LineWidth', 1.6);
    xline(-sigma_min, '--', 'Color', [0.4 0.4 0.4]);
    r = 40;
    th = acos(zeta_min);
    plot([0 -r * cos(th)], [0 r * sin(th)], ':', [0 -r * cos(th)], [0 -r * sin(th)], ':', 'Color', [0.4 0.4 0.4]);
    grid on;
    axis([-45 5 -20 20]);
    xlabel('Parte reale [1/s]');
    ylabel('Parte immaginaria [1/s]');
    title('Luogo delle radici, zero in -20: quadrati = K_p 0,04 e K_i 0,8');
    exportgraphics(f, fullfile(dest, 'pid_luogo_s.png'), 'Resolution', 200);
    assert(numel(gk) == 20000);

    % 5 e 6. Anello discreto con il ritardo della misura, K e tau agli estremi
    fprintf('\n5-6. Anello a 10 ms, velocità dalla differenza di posizione su N periodi e un passo di ritardo\n');
    fprintf('   K     tau    N  modulo max  margine di fase  zeta dominante\n');
    casi = [9 0.063; 8 0.04; 11 0.04; 9.5 0.10; 11 0.155; 9 0.20];
    righe = [];
    for i = 1:size(casi, 1)
        for N = [2 4]
            [m, pm, z] = discreto(casi(i, 1), casi(i, 2), kp, ki, N);
            fprintf('  %5.1f  %.3f  %d    %.3f        %5.1f          %.2f\n', casi(i, :), N, m, pm, z);
            righe = [righe; casi(i, :), N, m, pm, z]; %#ok<AGROW>
        end
    end
    assert(all(righe(:, 4) < 1), 'Anello instabile in uno dei casi.');
    writetable(array2table(righe, 'VariableNames', {'K', 'tau', 'N', 'modulo_max', 'margine_fase', 'zeta_dominante'}), ...
               fullfile(dest, 'pid_progetto_robustezza.csv'));

    % Gradino di esempio con il 63,2%
    clf(f);
    plot(es.t, es.v, '.-', 'Color', [0.16 0.47 0.84]);
    hold on;
    v63 = es.v0 + 0.632 * (es.vf - es.v0);
    yline([es.v0 es.vf v63], '--', {'prima', 'dopo', '63,2%'});
    xline(es.tau, '--', sprintf('\\tau = %.3f s', es.tau));
    tt = linspace(0, 0.6, 300);
    plot(tt, es.v0 + (es.vf - es.v0) * (1 - exp(-tt / es.tau)), 'k', 'LineWidth', 1.2);
    xlim([-0.1 0.6]);
    grid on;
    xlabel('Tempo dal gradino [s]');
    ylabel('Velocità della ruota [rad/s]');
    title('Ruota sinistra, duty da 0,6 a 0,8: misura (media di 5 periodi) e primo ordine');
    exportgraphics(f, fullfile(dest, 'pid_gradino_a_mano.png'), 'Resolution', 200);
    close(f);

    ris.gradini = tab;
    ris.poli = p;
    ris.kp_min = kp_min;
    ris.ki_crit = ki_crit;
    ris.robustezza = righe;
end

function g = gradini(file, corsa)
% Velocità prima e dopo su 0,6 s; tau dove la velocità media di 5 periodi passa il 63,2%.
% Nel CSV il duty di una riga vale per il periodo appena finito: il gradino comincia
% alla riga prima.
    d = readmatrix(file, 'CommentStyle', '#', 'NumHeaderLines', 0);
    d = d(~isnan(d(:, 1)), :);
    rad = 2 * pi / 1092;
    g = [];
    for r = 1:2
        u = d(:, 1 + r) / 1000;
        n = d(:, 3 + r);
        if max(abs(n)) < 200
            n = cumsum(n);
        end
        w = n * rad;
        salti = [find(diff(u) ~= 0) + 1; numel(u) + 1];
        for k = 1:numel(salti) - 1
            a = salti(k);
            if u(a - 1) * u(a) <= 0
                continue;
            end
            i0 = a - 1;
            fine = salti(k + 1) - 1;
            x.corsa = corsa;
            x.ruota = r;
            x.verso = sign(u(a));
            x.da = abs(u(a - 1));
            x.a = abs(u(a));
            x.v0 = (w(i0) - w(i0 - 60)) / 0.6;
            x.vf = (w(fine) - w(fine - 60)) / 0.6;
            x.K = (x.vf - x.v0) / (u(a) - u(a - 1));
            % Finestra di 5 periodi, assegnata al suo centro
            j = (i0 - 10:min(fine, i0 + 100))';
            x.v = (w(min(j + 2, numel(w))) - w(j - 3)) / 0.05;
            x.t = (j - i0) * 0.01 - 0.005;
            y = (x.v - x.v0) / (x.vf - x.v0);
            m = find(y >= 0.632 & x.t > 0, 1);
            x.tau = x.t(m - 1) + 0.01 * (0.632 - y(m - 1)) / (y(m) - y(m - 1));
            g = [g; x]; %#ok<AGROW>
        end
    end
end

function [modulo, pm, zeta] = discreto(K, tau, kp, ki, N)
    T = 0.01;
    z = tf('z', T);
    % Posizione della ruota con tenuta di ordine zero; velocità = differenza su N periodi
    a = exp(-T / tau);
    P = K * tf([T - tau * (1 - a), tau * (1 - a) - T * a], [1, -a], T);
    C = kp + ki * T / (z - 1);
    % (1 - z^-N)/(z - 1) = (z^(N-1) + ... + 1)/z^N: il polo della posizione si semplifica
    H = tf(ones(1, N) / (N * T), [1 zeros(1, N)], T) / z;
    L = minreal(C * P * H);
    p = pole(minreal(feedback(L, 1)));
    modulo = max(abs(p));
    [~, pm] = margin(L);
    [~, i] = max(abs(p));
    s = log(p(i)) / T;
    zeta = -real(s) / abs(s);
end

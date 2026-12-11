function run_braking_simulations()
% RUN_BRAKING_SIMULATIONS Esegue 4 scenari di validazione per rover_braking_ramps.slx,
% verifica i criteri di accettazione EDC/T26 (spazio di frenata da 1 m -> ~85 cm,
% emergenza < 75 cm, errore <= 20% rispetto al modello analitico) e salva i grafici PNG.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir = fileparts(mfilename('fullpath'));
    fig_dir  = fullfile(base_dir, 'figures');
    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    mdl = 'rover_braking_ramps';
    if ~exist(fullfile(base_dir, [mdl '.slx']), 'file')
        build_braking_model();
    end

    p = rover_braking_params();
    ts = p.ts_s;
    load_system(fullfile(base_dir, [mdl '.slx']));
    cleanup_obj = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

    % -------------------------------------------------------------------------
    % Scenario 1: Accelerazione dolce 0 -> 0.25 m/s (a = 0.50 m/s^2)
    % -------------------------------------------------------------------------
    N1 = 100; % 1.0 s
    t1 = (0:(N1-1))' * ts;
    out1 = sim_scenario(mdl, t1, ...
        single(0.25 * ones(N1, 1)), single(zeros(N1, 1)), ...
        uint8(zeros(N1, 1)), false(N1, 1));
    v1 = double(out1.v);
    idx_reach = find(v1 >= 0.25 - 1e-4, 1, 'first');
    t_accel = t1(idx_reach);
    max_dv1 = max(abs(diff(v1))) / ts;
    pass1 = (abs(t_accel - 0.49) <= 0.02) && (max_dv1 <= 0.50 + 1e-3);
    fprintf('[Scenario 1] Accel 0->0.25 m/s: t=%.3f s (atteso ~0.50 s), a_max=%.3f m/s^2 -> %s\n', ...
            t_accel, max_dv1, pass_str(pass1));

    % -------------------------------------------------------------------------
    % Scenario 2: Frenata dolce da 0.25 m/s (a = 0.35 m/s^2, ostacolo a 1.00 m)
    % -------------------------------------------------------------------------
    N2 = 160; % 0..0.60 s crociera (0.25 m/s), da t=0.60 s BRAKE_SMOOTH
    t2 = (0:(N2-1))' * ts;
    v_tgt2 = single(0.25 * ones(N2, 1));
    bm2 = uint8(zeros(N2, 1));
    k_brake2 = 61; % t = 0.60 s (gia a regime 0.25 m/s)
    bm2(k_brake2:end) = p.brake_mode_smooth;
    out2 = sim_scenario(mdl, t2, v_tgt2, single(zeros(N2, 1)), bm2, false(N2, 1));
    v2 = double(out2.v);
    stopped2 = logical(out2.stopped);

    % L'istante t=0 della frenata corrisponde a k_brake2-1 (v = 0.25 m/s, prima del 1o decremento)
    k0_2 = k_brake2 - 1;
    v2_brk = v2(k0_2:end);
    t2_brk = t2(k0_2:end) - t2(k0_2);
    idx_stop2 = find(stopped2(k0_2:end), 1, 'first');
    t_stop_smooth = t2_brk(idx_stop2);
    % Integrazione trapezoidale dello spazio di frenata puro della rampa
    s_ramp_smooth = trapz(t2_brk(1:idx_stop2), v2_brk(1:idx_stop2));
    s_analytic_smooth = (0.25^2) / (2.0 * 0.35); % 0.08929 m
    err_pct_smooth = abs(s_ramp_smooth - s_analytic_smooth) / s_analytic_smooth * 100.0;
    % Distanza residua da ostacolo a 1.00 m includendo latenza reazione E2E (174 ms da T13)
    t_lat_e2e = 0.174;
    s_lat_e2e = 0.25 * t_lat_e2e; % 0.0435 m
    dist_final_1m = 1.00 - (s_lat_e2e + s_ramp_smooth);
    pass2 = (err_pct_smooth <= 1.0) && (dist_final_1m >= 0.75) && (dist_final_1m <= 0.90);
    fprintf('[Scenario 2] Frenata dolce (0.35 m/s^2): t_stop=%.3f s, s_ramp=%.4f m (analitico %.4f m, err=%.2f%%), d_finale_da_1m=%.3f m -> %s\n', ...
            t_stop_smooth, s_ramp_smooth, s_analytic_smooth, err_pct_smooth, dist_final_1m, pass_str(pass2));

    % -------------------------------------------------------------------------
    % Scenario 3: Frenata emergenza da 0.25 m/s (a = 1.00 m/s^2, ostacolo < 75 cm)
    % -------------------------------------------------------------------------
    N3 = 120;
    t3 = (0:(N3-1))' * ts;
    v_tgt3 = single(0.25 * ones(N3, 1));
    bm3 = uint8(zeros(N3, 1));
    k_brake3 = 61;
    bm3(k_brake3:end) = p.brake_mode_emerg;
    out3 = sim_scenario(mdl, t3, v_tgt3, single(zeros(N3, 1)), bm3, false(N3, 1));
    v3 = double(out3.v);
    stopped3 = logical(out3.stopped);

    k0_3 = k_brake3 - 1;
    v3_brk = v3(k0_3:end);
    t3_brk = t3(k0_3:end) - t3(k0_3);
    idx_stop3 = find(stopped3(k0_3:end), 1, 'first');
    t_stop_emerg = t3_brk(idx_stop3);
    s_ramp_emerg = trapz(t3_brk(1:idx_stop3), v3_brk(1:idx_stop3));
    s_analytic_emerg = (0.25^2) / (2.0 * 1.00); % 0.03125 m
    err_pct_emerg = abs(s_ramp_emerg - s_analytic_emerg) / s_analytic_emerg * 100.0;
    dist_final_75cm = 0.75 - (s_lat_e2e + s_ramp_emerg);
    pass3 = (err_pct_emerg <= 1.0) && (dist_final_75cm >= 0.60);
    fprintf('[Scenario 3] Frenata emergenza (1.00 m/s^2): t_stop=%.3f s, s_ramp=%.4f m (analitico %.4f m, err=%.2f%%), d_finale_da_75cm=%.3f m -> %s\n', ...
            t_stop_emerg, s_ramp_emerg, s_analytic_emerg, err_pct_emerg, dist_final_75cm, pass_str(pass3));

    % -------------------------------------------------------------------------
    % Scenario 4: Inversione (+0.25 -> -0.10), rampa omega, saturazione e reset
    % -------------------------------------------------------------------------
    N4 = 220; % 2.2 s
    t4 = (0:(N4-1))' * ts;
    v_tgt4 = single(zeros(N4, 1));
    w_tgt4 = single(zeros(N4, 1));
    bm4    = uint8(zeros(N4, 1));
    rst4   = false(N4, 1);

    v_tgt4(1:60)    = single(0.80);   % testa saturazione a +0.25 m/s
    w_tgt4(1:60)    = single(5.00);   % testa saturazione a +2.00 rad/s
    v_tgt4(61:150)  = single(-0.10);  % inversione marcia dolce
    w_tgt4(61:150)  = single(-1.50);
    rst4(151)       = true;           % impulso reset_ramp
    v_tgt4(152:end) = single(0.15);
    w_tgt4(152:end) = single(0.0);

    out4 = sim_scenario(mdl, t4, v_tgt4, w_tgt4, bm4, rst4);
    v4 = double(out4.v);
    w4 = double(out4.w);
    stopped4 = logical(out4.stopped);
    pass4 = (max(v4) <= 0.25 + 1e-4) && (max(w4) <= 2.0 + 1e-4) && ...
            (abs(v4(151)) < 1e-6) && (abs(w4(151)) < 1e-6) && stopped4(151);
    fprintf('[Scenario 4] Saturazione, inversione e reset_ramp: max_v=%.3f, max_w=%.3f, reset_ok=%d -> %s\n', ...
            max(v4), max(w4), double(stopped4(151)), pass_str(pass4));

    assert(pass1 && pass2 && pass3 && pass4, 'Almeno uno scenario di validazione T26 e fallito!');

    % =========================================================================
    % GRAFICI AD ALTA RISOLUZIONE PER IL DOCUMENTO EDC
    % =========================================================================
    % Figura 1: Confronto profili velocita v(t) e retta analitica v0 - a*t
    f1 = figure('Visible', 'off', 'Position', [100 100 900 560]);
    subplot(2, 1, 1);
    hold on; grid on;
    plot(t2_brk, v2_brk, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Rampa dolce Simulink (0.35 m/s^2)');
    plot(t2_brk, max(0, 0.25 - 0.35 * t2_brk), 'b--', 'LineWidth', 1.2, 'DisplayName', 'Analitico v_0 - 0.35 t');
    plot(t3_brk, v3_brk, 'r-', 'LineWidth', 2.0, 'DisplayName', 'Rampa emergenza Simulink (1.00 m/s^2)');
    plot(t3_brk, max(0, 0.25 - 1.00 * t3_brk), 'r--', 'LineWidth', 1.2, 'DisplayName', 'Analitico v_0 - 1.00 t');
    xlabel('Tempo dall''inizio frenata [s]');
    ylabel('Velocita v [m/s]');
    title('Confronto Rampe di Frenata: Dolce (0.35 m/s^2) vs Emergenza (1.00 m/s^2)');
    legend('Location', 'northeast');
    xlim([0 0.9]); ylim([-0.02 0.28]);

    subplot(2, 1, 2);
    hold on; grid on;
    plot(t1, v1, 'k-', 'LineWidth', 2.0, 'DisplayName', 'Accelerazione Simulink (0.50 m/s^2)');
    plot(t1, min(0.25, 0.50 * t1), 'g--', 'LineWidth', 1.3, 'DisplayName', 'Analitico min(0.25, 0.50 t)');
    xlabel('Tempo [s]');
    ylabel('Velocita v [m/s]');
    title('Rampa di Accelerazione Nominale (0 -> 0.25 m/s)');
    legend('Location', 'southeast');
    xlim([0 0.9]); ylim([-0.02 0.28]);
    exportgraphics(f1, fullfile(fig_dir, 'fig1_accel_smooth_emerg.png'), 'Resolution', 200);
    close(f1);

    % Figura 2: Distanza residua dall'ostacolo (1.00 m dolce vs 0.75 m emergenza)
    f2 = figure('Visible', 'off', 'Position', [100 100 900 460]);
    hold on; grid on;
    s_cum_smooth = cumtrapz(t2_brk, v2_brk);
    s_cum_emerg  = cumtrapz(t3_brk, v3_brk);
    d_rem_smooth = 1.00 - s_lat_e2e - s_cum_smooth;
    d_rem_emerg  = 0.75 - s_lat_e2e - s_cum_emerg;
    plot(t2_brk + t_lat_e2e, d_rem_smooth * 100.0, 'b-', 'LineWidth', 2.0, ...
         'DisplayName', sprintf('Frenata dolce da 100 cm -> fermo a %.1f cm', dist_final_1m * 100.0));
    plot(t3_brk + t_lat_e2e, d_rem_emerg * 100.0, 'r-', 'LineWidth', 2.0, ...
         'DisplayName', sprintf('Frenata emergenza da 75 cm -> fermo a %.1f cm', dist_final_75cm * 100.0));
    yline(85.0, 'k:', 'LineWidth', 1.2, 'DisplayName', 'Target arresto dolce (~85 cm)');
    yline(75.0, 'm--', 'LineWidth', 1.2, 'DisplayName', 'Soglia emergenza (75 cm)');
    xlabel('Tempo dalla rilevazione ostacolo [s] (inclusa latenza E2E 174 ms)');
    ylabel('Distanza residua dall''ostacolo [cm]');
    title('Spazio di Arresto da 100 cm (Dolce) e da 75 cm (Emergenza) a v_0 = 0.25 m/s');
    legend('Location', 'east');
    xlim([0 1.0]); ylim([55 105]);
    exportgraphics(f2, fullfile(fig_dir, 'fig2_stopping_distance_1m.png'), 'Resolution', 200);
    close(f2);

    % Figura 3: Saturazione, inversione, rampa omega e impulso reset_ramp
    f3 = figure('Visible', 'off', 'Position', [100 100 900 560]);
    subplot(2, 1, 1);
    hold on; grid on;
    plot(t4, double(v_tgt4), 'k:', 'LineWidth', 1.2, 'DisplayName', 'v\_target (non saturato)');
    plot(t4, v4, 'b-', 'LineWidth', 2.0, 'DisplayName', 'v\_ramp\_ms');
    xline(t4(151), 'r--', 'LineWidth', 1.2, 'DisplayName', 'reset\_ramp = true');
    ylabel('v [m/s]'); title('Saturazione, Inversione di Marcia e Reset Rampa Lineare');
    legend('Location', 'northeast'); ylim([-0.18 0.35]);

    subplot(2, 1, 2);
    hold on; grid on;
    plot(t4, min(2.0, max(-2.0, double(w_tgt4))), 'k:', 'LineWidth', 1.2, 'DisplayName', 'omega\_target (saturato)');
    plot(t4, w4, 'm-', 'LineWidth', 2.0, 'DisplayName', 'omega\_ramp\_rads');
    xline(t4(151), 'r--', 'LineWidth', 1.2, 'DisplayName', 'reset\_ramp = true');
    xlabel('Tempo [s]'); ylabel('\omega [rad/s]');
    title('Rampa Velocita Angolare e Reset');
    legend('Location', 'northeast'); ylim([-2.2 2.4]);
    exportgraphics(f3, fullfile(fig_dir, 'fig3_omega_inversion_reset.png'), 'Resolution', 200);
    close(f3);

    fprintf('\n[run_braking_simulations] TUTTI E 4 GLI SCENARI PASS! Grafici salvati in %s\n', fig_dir);
end

function res = sim_scenario(mdl, t, v_tgt, w_tgt, bm, rst)
    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(v_tgt, t), 'v_target_ms');
    ds = ds.addElement(timeseries(w_tgt, t), 'omega_target_rads');
    ds = ds.addElement(timeseries(bm,    t), 'brake_mode');
    ds = ds.addElement(timeseries(rst,   t), 'reset_ramp');

    simIn = Simulink.SimulationInput(mdl);
    simIn = simIn.setModelParameter('StopTime', sprintf('%.6g', t(end)), ...
                                    'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'OutputSaveName', 'yout');
    simIn = simIn.setExternalInput(ds);
    out = sim(simIn);

    res.v       = single(out.yout.getElement(1).Values.Data);
    res.w       = single(out.yout.getElement(2).Values.Data);
    res.stopped = logical(out.yout.getElement(3).Values.Data);
end

function s = pass_str(ok)
    if ok
        s = 'PASS';
    else
        s = 'FAIL';
    end
end

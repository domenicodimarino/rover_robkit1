function results = run_kinematics_simulations()
% RUN_KINEMATICS_SIMULATIONS Valida rover_unicycle.slx e rover_odometry.slx sui
% 4 casi limite (Sez. 2.4), confronta Eulero vs Midpoint ed esporta grafici e
% diagrammi Simulink per la relazione EDC.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir = fileparts(mfilename('fullpath'));
    fig_dir  = fullfile(base_dir, 'figures');
    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    p = rover_kinematics_params();

    % Assicura che i modelli esistano e siano caricati
    if ~exist(fullfile(base_dir, 'rover_unicycle.slx'), 'file') || ...
       ~exist(fullfile(base_dir, 'rover_odometry.slx'), 'file')
        build_kinematics_models();
    end

    load_system(fullfile(base_dir, 'rover_unicycle.slx'));
    load_system(fullfile(base_dir, 'rover_odometry.slx'));

    % 1. Esporta immagini degli schemi a blocchi Simulink (verifica visiva + EDC)
    export_model_diagrams(fig_dir);

    % 2. Esegui i 4 casi limite + verifica reset
    fprintf('\n==================== VALIDAZIONE CINEMATICA & ODOMETRIA ====================\n');
    c1 = run_case(p, '1. Rettilineo (v=0.25, w=0)',        0.25, 0.0,  4.0, false);
    c2 = run_case(p, '2. Rotazione sul posto (v=0, w=2)',  0.0,  2.0,  4.0, false);
    c3 = run_case(p, '3. Arco di cerchio (R=0.50 m)',      0.20, 0.40, 7.86, false);
    c4 = run_case(p, '4. Ruota SX bloccata (R=b/2)',       0.135, 2.0, 3.16, false);
    c5 = run_case(p, '5. Verifica reset_pose',             0.20, 0.40, 4.0, true);

    results.cases = {c1, c2, c3, c4, c5};

    % 3. Confronto dedicato Eulero Semplice vs Midpoint su arco (dt = 20 ms e 50 ms)
    results.euler_cmp = run_euler_vs_midpoint_study(p);

    % 4. Genera i grafici PNG ad alta risoluzione per EDC
    plot_four_cases(results.cases(1:4), fig_dir);
    plot_euler_vs_midpoint(results.euler_cmp, fig_dir);
    plot_quantization_and_reset(c3, c5, fig_dir);

    % 5. Riepilogo PASS/FAIL
    all_pass = c1.pass && c2.pass && c3.pass && c4.pass && c5.pass && results.euler_cmp.pass;
    fprintf('============================================================================\n');
    if all_pass
        fprintf('ESITO GLOBALE SIMULAZIONI: PASS (tutti i 5 test + Eulero vs Midpoint OK)\n');
    else
        fprintf('ESITO GLOBALE SIMULAZIONI: FAIL (verificare i dettagli sopra)\n');
    end
    fprintf('Grafici e diagrammi salvati in: %s\n\n', fig_dir);

    close_system('rover_unicycle', 0);
    close_system('rover_odometry', 0);
end

function export_model_diagrams(fig_dir)
% EXPORT_MODEL_DIAGRAMS Esporta PNG puliti degli schemi Simulink.
    try
        print('-srover_unicycle', '-dpng', '-r200', fullfile(fig_dir, 'diagram_rover_unicycle.png'));
        print('-srover_odometry', '-dpng', '-r200', fullfile(fig_dir, 'diagram_rover_odometry.png'));
        print('-srover_odometry/normalize_angle', '-dpng', '-r200', fullfile(fig_dir, 'diagram_normalize_angle.png'));
        fprintf('[export_model_diagrams] Diagrammi Simulink esportati in %s\n', fig_dir);
    catch ME
        warning('Impossibile esportare uno o piu diagrammi Simulink: %s', ME.message);
    end
end

function res = run_case(p, label, v_cmd_val, w_cmd_val, t_end, test_reset)
% RUN_CASE Simula rover_unicycle.slx (10 ms) + plant 2WD quantizzato + rover_odometry.slx (20 ms).
    r_R = double(p.r_right_m);
    r_L = double(p.r_left_m);
    b   = double(p.wheel_base_m);
    kR  = double(p.k_enc_right_m);
    kL  = double(p.k_enc_left_m);

    % --- A) Simulazione rover_unicycle.slx a 10 ms ---
    t_kin = (0 : p.ts_kin_s : t_end)';
    N_kin = numel(t_kin);
    v_in  = single(v_cmd_val * ones(N_kin, 1));
    w_in  = single(w_cmd_val * ones(N_kin, 1));

    % Velocita ruote attese analitiche per testare anche la cinematica diretta
    v_sat = max(-double(p.v_max_ms),     min(double(p.v_max_ms),     v_cmd_val));
    w_sat = max(-double(p.omega_max_rads), min(double(p.omega_max_rads), w_cmd_val));
    wR_exp = (v_sat + 0.5 * b * w_sat) / r_R;
    wL_exp = (v_sat - 0.5 * b * w_sat) / r_L;

    ds_kin = Simulink.SimulationData.Dataset;
    ds_kin = ds_kin.addElement(timeseries(v_in, t_kin), 'v_cmd');
    ds_kin = ds_kin.addElement(timeseries(w_in, t_kin), 'omega_cmd');
    ds_kin = ds_kin.addElement(timeseries(single(wR_exp * ones(N_kin, 1)), t_kin), 'omega_R_meas');
    ds_kin = ds_kin.addElement(timeseries(single(wL_exp * ones(N_kin, 1)), t_kin), 'omega_L_meas');

    simInKin = Simulink.SimulationInput('rover_unicycle');
    simInKin = simInKin.setModelParameter('StopTime', sprintf('%.6g', t_end), ...
                                          'SaveOutput', 'on', ...
                                          'SaveFormat', 'Dataset', ...
                                          'OutputSaveName', 'yout');
    simInKin = simInKin.setExternalInput(ds_kin);
    outKin = sim(simInKin);

    wR_sim = double(outKin.yout.getElement(1).Values.Data);
    wL_sim = double(outKin.yout.getElement(2).Values.Data);
    v_meas_sim = double(outKin.yout.getElement(5).Values.Data);
    w_meas_sim = double(outKin.yout.getElement(6).Values.Data);

    err_inv_kin = max([abs(wR_sim - wR_exp); abs(wL_sim - wL_exp)]);
    err_fwd_kin = max([abs(v_meas_sim - v_sat); abs(w_meas_sim - w_sat)]);

    % --- B) Plant 2WD continuo (ground truth) + quantizzazione encoder a 20 ms ---
    t_od = (0 : p.ts_odom_s : t_end)';
    N_od = numel(t_od);
    dt   = p.ts_odom_s;

    x_true = zeros(N_od, 1);
    y_true = zeros(N_od, 1);
    th_true = zeros(N_od, 1);
    sR_cum = zeros(N_od, 1);
    sL_cum = zeros(N_od, 1);

    vR_true = r_R * wR_exp;
    vL_true = r_L * wL_exp;

    reset_vec = false(N_od, 1);
    reset_idx = round(N_od / 2);
    if test_reset
        reset_vec(reset_idx) = true;
    end

    for k = 2:N_od
        sR_cum(k) = sR_cum(k - 1) + vR_true * dt;
        sL_cum(k) = sL_cum(k - 1) + vL_true * dt;

        if reset_vec(k)
            x_true(k)  = 0.0;
            y_true(k)  = 0.0;
            th_true(k) = 0.0;
        else
            % Soluzione analitica esatta sull'intervallo dt a v, w costanti
            th_prev = th_true(k - 1);
            if abs(w_sat) < 1e-9
                x_true(k)  = x_true(k - 1) + v_sat * dt * cos(th_prev);
                y_true(k)  = y_true(k - 1) + v_sat * dt * sin(th_prev);
                th_true(k) = wrap_to_pi(th_prev);
            else
                R_icr = v_sat / w_sat;
                th_new = th_prev + w_sat * dt;
                x_true(k)  = x_true(k - 1) + R_icr * (sin(th_new) - sin(th_prev));
                y_true(k)  = y_true(k - 1) - R_icr * (cos(th_new) - cos(th_prev));
                th_true(k) = wrap_to_pi(th_new);
            end
        end
    end

    % Quantizzazione hardware encoder (Timer x4: contatore cumulato intero)
    ticksR_cum = int32(round(sR_cum / kR));
    ticksL_cum = int32(round(sL_cum / kL));
    dN_R = int32([0; diff(double(ticksR_cum))]);
    dN_L = int32([0; diff(double(ticksL_cum))]);

    % --- C) Simulazione rover_odometry.slx a 20 ms ---
    ds_od = Simulink.SimulationData.Dataset;
    ds_od = ds_od.addElement(timeseries(dN_R, t_od), 'delta_ticks_R');
    ds_od = ds_od.addElement(timeseries(dN_L, t_od), 'delta_ticks_L');
    ds_od = ds_od.addElement(timeseries(reset_vec, t_od), 'reset_pose');

    simInOd = Simulink.SimulationInput('rover_odometry');
    simInOd = simInOd.setModelParameter('StopTime', sprintf('%.6g', t_end), ...
                                        'SaveOutput', 'on', ...
                                        'SaveFormat', 'Dataset', ...
                                        'OutputSaveName', 'yout');
    simInOd = simInOd.setExternalInput(ds_od);
    outOd = sim(simInOd);

    x_sim  = double(outOd.yout.getElement(1).Values.Data);
    y_sim  = double(outOd.yout.getElement(2).Values.Data);
    th_sim = double(outOd.yout.getElement(3).Values.Data);

    % Metriche di errore
    pos_err_m = hypot(x_sim - x_true, y_sim - y_true);
    th_err_rad = abs(arrayfun(@wrap_to_pi, th_sim - th_true));
    max_pos_err_mm = max(pos_err_m) * 1000.0;
    max_th_err_deg = rad2deg(max(th_err_rad));
    wrap_ok = all((th_sim >= -pi - 1e-5) & (th_sim < pi + 1e-5));

    reset_ok = true;
    if test_reset
        reset_ok = (abs(x_sim(reset_idx)) < 1e-6) && ...
                   (abs(y_sim(reset_idx)) < 1e-6) && ...
                   (abs(th_sim(reset_idx)) < 1e-6);
    end

    % Criteri di accettazione (errori dovuti alla sola quantizzazione 0.187 mm/tick)
    pass = (err_inv_kin < 1e-4) && (err_fwd_kin < 1e-4) && ...
           (max_pos_err_mm < 5.0) && (max_th_err_deg < 0.5) && ...
           wrap_ok && reset_ok;

    fprintf('%-38s | wR=%6.2f wL=%6.2f rad/s | errPos=%5.2f mm | errTh=%5.3f deg | %s\n', ...
            label, wR_sim(end), wL_sim(end), max_pos_err_mm, max_th_err_deg, ...
            ternary_str(pass, 'PASS', 'FAIL'));

    res.label          = label;
    res.t_od           = t_od;
    res.x_true         = x_true;
    res.y_true         = y_true;
    res.th_true        = th_true;
    res.x_sim          = x_sim;
    res.y_sim          = y_sim;
    res.th_sim         = th_sim;
    res.pos_err_mm     = pos_err_m * 1000.0;
    res.wR_ref         = wR_sim(1);
    res.wL_ref         = wL_sim(1);
    res.max_pos_err_mm = max_pos_err_mm;
    res.max_th_err_deg = max_th_err_deg;
    res.pass           = pass;
end

function cmp = run_euler_vs_midpoint_study(p)
% RUN_EULER_VS_MIDPOINT_STUDY Confronta traiettoria analitica vs Eulero Semplice vs Midpoint
% su un quarto di cerchio di raggio R = 0.50 m a passi dt = 20 ms, 50 ms e 200 ms.
    R = 0.50;
    v = 0.25;
    w = v / R; % 0.50 rad/s
    t_arc = (pi / 2.0) / w; % quarto di cerchio (90 gradi)

    dts = [0.02, 0.05, 0.20];
    fprintf('\n--- Confronto Eulero Semplice vs Midpoint (arco 90 deg, R = %.2f m, v = %.2f m/s) ---\n', R, v);
    cmp.dts = dts;
    cmp.err_euler_mm = zeros(size(dts));
    cmp.err_mid_mm   = zeros(size(dts));

    for i = 1:numel(dts)
        dt = dts(i);
        N  = round(t_arc / dt);
        ds = v * dt;
        dth = w * dt;

        % Esatta al tempo finale T = N*dt
        T_tot = N * dt;
        x_ex = R * sin(w * T_tot);
        y_ex = R * (1.0 - cos(w * T_tot));

        xe = zeros(N + 1, 1); ye = zeros(N + 1, 1); the = 0.0;
        xm = zeros(N + 1, 1); ym = zeros(N + 1, 1); thm = 0.0;

        for k = 1:N
            % Eulero semplice
            xe(k + 1) = xe(k) + ds * cos(the);
            ye(k + 1) = ye(k) + ds * sin(the);
            the = wrap_to_pi(the + dth);

            % Midpoint (identico a rover_odometry.slx)
            th_mid = thm + 0.5 * dth;
            xm(k + 1) = xm(k) + ds * cos(th_mid);
            ym(k + 1) = ym(k) + ds * sin(th_mid);
            thm = wrap_to_pi(thm + dth);
        end

        cmp.err_euler_mm(i) = hypot(xe(end) - x_ex, ye(end) - y_ex) * 1000.0;
        cmp.err_mid_mm(i)   = hypot(xm(end) - x_ex, ym(end) - y_ex) * 1000.0;

        fprintf('dt = %3.0f ms | Errore finale Eulero = %7.3f mm | Errore finale Midpoint = %7.4f mm | Miglioramento = %6.1fx\n', ...
                dt * 1000.0, cmp.err_euler_mm(i), cmp.err_mid_mm(i), ...
                cmp.err_euler_mm(i) / max(cmp.err_mid_mm(i), 1e-9));

        if i == 3 % salva le traiettorie a 200 ms per un grafico ad alto contrasto visivo
            th_dense = linspace(0, w * T_tot, 300)';
            cmp.plot_x_ex = R * sin(th_dense);
            cmp.plot_y_ex = R * (1.0 - cos(th_dense));
            cmp.plot_xe   = xe; cmp.plot_ye = ye;
            cmp.plot_xm   = xm; cmp.plot_ym = ym;
        end
    end

    % Midpoint deve essere almeno 10x piu preciso di Eulero a tutti i passi
    cmp.pass = all(cmp.err_mid_mm < (0.1 * cmp.err_euler_mm));
    cmp.p = p;
end

function plot_four_cases(cases, fig_dir)
    f = figure('Visible', 'off', 'Position', [100 100 1100 820], 'Color', 'w');
    for i = 1:4
        c = cases{i};
        subplot(2, 2, i);
        if i == 2
            % Caso 2: rotazione sul posto -> grafico theta(t) per mostrare wrap [-pi, pi)
            plot(c.t_od, rad2deg(c.th_true), 'k--', 'LineWidth', 1.8); hold on;
            plot(c.t_od, rad2deg(c.th_sim),  'b-',  'LineWidth', 1.3);
            xlabel('Tempo [s]'); ylabel('\theta [deg]');
            ylim([-200 200]); yticks(-180:60:180);
            legend('Analitica', 'Simulink Midpoint', 'Location', 'best');
        else
            plot(c.x_true, c.y_true, 'k--', 'LineWidth', 1.8); hold on;
            plot(c.x_sim,  c.y_sim,  'b-',  'LineWidth', 1.3);
            xlabel('X [m]'); ylabel('Y [m]');
            axis equal;
            legend('Traiettoria Esatta', 'Simulink Midpoint (1092 tick)', 'Location', 'best');
        end
        grid on;
        title(sprintf('%s (err max %.2f mm)', c.label, c.max_pos_err_mm));
    end
    sgtitle('Validazione cinematica uniciclo e Odometria Midpoint - 4 casi limite (STEVAL-ROBKIT1)');
    exportgraphics(f, fullfile(fig_dir, 'fig1_casi_limite_2wd.png'), 'Resolution', 200);
    close(f);
end

function plot_euler_vs_midpoint(cmp, fig_dir)
    f = figure('Visible', 'off', 'Position', [100 100 1050 450], 'Color', 'w');

    subplot(1, 2, 1);
    plot(cmp.plot_x_ex, cmp.plot_y_ex, 'k--', 'LineWidth', 2.0); hold on;
    plot(cmp.plot_xe,   cmp.plot_ye,   'r-s', 'LineWidth', 1.4, 'MarkerSize', 5);
    plot(cmp.plot_xm,   cmp.plot_ym,   'g-o', 'LineWidth', 1.4, 'MarkerSize', 5);
    axis equal; grid on;
    xlabel('X [m]'); ylabel('Y [m]');
    title('Confronto traiettoria su arco 90 deg (R = 0.50 m, \Deltat = 200 ms)');
    legend('Reale Continua', 'Eulero Semplice', 'Midpoint (rover\_odometry)', 'Location', 'northwest');

    subplot(1, 2, 2);
    dt_cats = reordercats(categorical({'20 ms', '50 ms', '200 ms'}), {'20 ms', '50 ms', '200 ms'});
    bar(dt_cats, [cmp.err_euler_mm(:), cmp.err_mid_mm(:)]);
    set(gca, 'YScale', 'log');
    grid on;
    ylabel('Errore Finale Posizione [mm] (scala log)');
    xlabel('Passo di Integrazione \Deltat');
    title('Errore finale: Eulero semplice vs Midpoint');
    legend('Eulero Semplice', 'Midpoint', 'Location', 'northwest');

    exportgraphics(f, fullfile(fig_dir, 'fig2_euler_vs_midpoint.png'), 'Resolution', 200);
    close(f);
end

function plot_quantization_and_reset(c_arc, c_rst, fig_dir)
    f = figure('Visible', 'off', 'Position', [100 100 1050 430], 'Color', 'w');

    subplot(1, 2, 1);
    plot(c_arc.t_od, c_arc.pos_err_mm, 'b-', 'LineWidth', 1.5);
    grid on;
    xlabel('Tempo [s]'); ylabel('Errore di Posizione [mm]');
    title(sprintf('Errore odometrico con encoder quantizzati 1092 tick (max = %.2f mm)', c_arc.max_pos_err_mm));

    subplot(1, 2, 2);
    plot(c_rst.t_od, c_rst.x_sim, 'b-', 'LineWidth', 1.5); hold on;
    plot(c_rst.t_od, c_rst.y_sim, 'r-', 'LineWidth', 1.5);
    plot(c_rst.t_od, c_rst.th_sim, 'g-', 'LineWidth', 1.5);
    grid on;
    xlabel('Tempo [s]'); ylabel('Stato Posa [m / rad]');
    title('Verifica impulso reset\_pose su rover\_odometry.slx');
    legend('x [m]', 'y [m]', '\theta [rad]', 'Location', 'best');

    exportgraphics(f, fullfile(fig_dir, 'fig3_quantizzazione_e_reset.png'), 'Resolution', 200);
    close(f);
end

function a = wrap_to_pi(angle)
    a = mod(angle + pi, 2.0 * pi) - pi;
end

function s = ternary_str(cond, s_true, s_false)
    if cond
        s = s_true;
    else
        s = s_false;
    end
end

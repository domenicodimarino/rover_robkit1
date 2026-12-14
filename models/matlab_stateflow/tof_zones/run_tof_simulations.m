function run_tof_simulations(csv_dir)
% RUN_TOF_SIMULATIONS Esegue la validazione Simulink di rover_tof_zones.slx
% su file CSV conformi a docs/specs/log_format.md Sez. 3.2 (sintetici di default,
% oppure log reali registrati su STM32H7 in T21) ed esporta i grafici PNG per EDC.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir = fileparts(mfilename('fullpath'));
    fig_dir  = fullfile(base_dir, 'figures');
    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    if nargin < 1 || isempty(csv_dir)
        csv_dir = fullfile(base_dir, 'sample_logs');
        generate_synthetic_tof_logs(csv_dir);
    end

    mdl = 'rover_tof_zones';
    mdl_path = fullfile(base_dir, [mdl '.slx']);
    if ~exist(mdl_path, 'file')
        build_tof_model();
    end
    load_system(mdl_path);
    cleanup_obj = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

    p = rover_tof_params();

    % 1. Sequenza 1: corridoio libero + anti-speckle singolo pixel
    s1 = load_tof_csv(fullfile(csv_dir, 'tof_seq1_clear_corridor.csv'));
    r1 = sim_tof_sequence(mdl, p.ts_s, s1);
    pass1 = all(r1.flags == uint8(0)) && all(r1.action == p.act_clear) && ...
            all(r1.brake == p.brake_none) && all(r1.front >= uint16(1300));
    fprintf('[Seq 1] Corridoio libero + anti-speckle: front_min=%u mm, max_flags=%u -> %s\n', ...
            min(r1.front), max(r1.flags), pass_str(pass1));

    % 2. Sequenza 2: avvicinamento frontale <= 150 mm -> STOP_FRONT + TURN_LEFT
    s2 = load_tof_csv(fullfile(csv_dir, 'tof_seq2_front_obstacle_15cm.csv'));
    r2 = sim_tof_sequence(mdl, p.ts_s, s2);
    k_stop2 = find(bitand(r2.flags, p.flag_stop_front) ~= 0, 1, 'first');
    pass2 = ~isempty(k_stop2) && (r2.front(k_stop2) <= p.tof_stop_mm) && ...
            all(r2.action(k_stop2:end) == p.act_turn_left) && ...
            all(r2.brake(k_stop2:end) == p.brake_emergency) && ...
            all(r2.action(1:(k_stop2-1)) == p.act_clear);
    fprintf('[Seq 2] Ostacolo frontale 15 cm: trigger frame=%d (d_front=%u mm), action=%u -> %s\n', ...
            k_stop2, r2.front(k_stop2), r2.action(k_stop2), pass_str(pass2));

    % 3. Sequenza 3: ostacoli laterali -> TURN_RIGHT -> EMERGENCY_STOP (corridoio bloccato)
    s3 = load_tof_csv(fullfile(csv_dir, 'tof_seq3_lateral_and_blocked.csv'));
    r3 = sim_tof_sequence(mdl, p.ts_s, s3);
    pass3 = all(r3.action(1:15) == p.act_clear) && ...
            all(bitand(r3.flags(1:15), p.flag_obs_left) ~= 0) && ...
            all(r3.action(16:30) == p.act_turn_right) && ...
            all(r3.action(31:45) == p.act_emerg_stop) && ...
            all(r3.brake(16:45) == p.brake_emergency);
    fprintf('[Seq 3] Laterale / svolta DX / tutto bloccato: act(10)=%u, act(20)=%u, act(35)=%u -> %s\n', ...
            r3.action(10), r3.action(20), r3.action(35), pass_str(pass3));

    % 4. Sequenza 4: scalino / vuoto > 250 mm (e no-return 65535) -> CLIFF + EMERGENCY_STOP
    s4 = load_tof_csv(fullfile(csv_dir, 'tof_seq4_cliff_step_25cm.csv'));
    r4 = sim_tof_sequence(mdl, p.ts_s, s4);
    pass4 = all(r4.action(1:14) == p.act_clear) && ...
            all(bitand(r4.flags(15:35), p.flag_cliff) ~= 0) && ...
            all(r4.action(15:35) == p.act_emerg_stop) && ...
            all(r4.brake(15:35) == p.brake_emergency);
    fprintf('[Seq 4] Cliff (>250 mm + no-return): pre=%u, cliff_480=%u, cliff_noreturn=%u -> %s\n', ...
            r4.flags(10), r4.flags(20), r4.flags(30), pass_str(pass4));

    % 5. Sequenza 5: fault sensore (valid_mask = 0) + recovery
    s5 = load_tof_csv(fullfile(csv_dir, 'tof_seq5_sensor_fault_recovery.csv'));
    r5 = sim_tof_sequence(mdl, p.ts_s, s5);
    pass5 = all(r5.action(1:10) == p.act_clear) && ...
            all(bitand(r5.flags(11:20), p.flag_sensor_fault) ~= 0) && ...
            all(r5.action(11:20) == p.act_emerg_stop) && ...
            all(r5.brake(11:20) == p.brake_emergency) && ...
            all(r5.action(21:30) == p.act_clear) && ...
            all(r5.flags(21:30) == uint8(0));
    fprintf('[Seq 5] Sensor fault + recovery: pre=%u, fault_flags=%u, post=%u -> %s\n', ...
            r5.flags(5), r5.flags(15), r5.flags(25), pass_str(pass5));

    assert(pass1 && pass2 && pass3 && pass4 && pass5, 'Almeno una sequenza ToF T24 e fallita!');

    % =========================================================================
    % GRAFICI AD ALTA RISOLUZIONE PER DOCUMENTO EDC
    % =========================================================================
    % Figura 1: Heatmap 8x8 di 4 frame rappresentativi con partizione zone
    f1 = figure('Visible', 'off', 'Position', [100 100 980 760]);
    frames_hm = {
        reshape(double(s1.z(15, :)), 8, 8)', '1. Corridoio Libero + 1 Pixel Spurio (Ignorato)';
        reshape(double(s2.z(35, :)), 8, 8)', '2. Ostacolo Frontale <= 150 mm -> TURN_LEFT';
        reshape(double(s4.z(20, :)), 8, 8)', '3. Scalino / Cliff > 250 mm (Righe 6..7) -> STOP';
        reshape(double(s3.z(35, :)), 8, 8)', '4. Tutti i Settori Bloccati <= 150 mm -> STOP';
    };
    for idx = 1:4
        subplot(2, 2, idx);
        M = min(frames_hm{idx, 1}, 2000);
        imagesc(M, [0 2000]);
        colormap(parula);
        colorbar;
        hold on;
        % Linee di separazione 3 zone (col 0..1 | 2..5 | 6..7) e fascia cliff (righe 6..7)
        xline(2.5, 'w--', 'LineWidth', 1.5);
        xline(6.5, 'w--', 'LineWidth', 1.5);
        yline(6.5, 'r-',  'LineWidth', 1.8);
        title(frames_hm{idx, 2});
        xlabel('Colonna (0..1=L | 2..5=F | 6..7=R)');
        ylabel('Riga (0..5=Obs | 6..7=Cliff)');
        xticks(1:8); xticklabels(0:7);
        yticks(1:8); yticklabels(0:7);
    end
    exportgraphics(f1, fullfile(fig_dir, 'fig1_tof_8x8_heatmaps.png'), 'Resolution', 200);
    close(f1);

    % Figura 2: Sequenza 2 (avvicinamento frontale 150 mm)
    f2 = figure('Visible', 'off', 'Position', [100 100 900 540]);
    t2 = double(s2.t_ms) / 1000.0;
    subplot(2, 1, 1);
    hold on; grid on;
    plot(t2, double(r2.front), 'b-', 'LineWidth', 2.0, 'DisplayName', 'tof\_front\_mm');
    plot(t2, double(r2.left),  'g-', 'LineWidth', 1.5, 'DisplayName', 'tof\_left\_mm');
    plot(t2, double(r2.right), 'm-', 'LineWidth', 1.5, 'DisplayName', 'tof\_right\_mm');
    yline(150, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Soglia arresto ToF (150 mm)');
    ylabel('Distanza [mm]');
    title('Sequenza 2: Avvicinamento Ostacolo Frontale (Soglia 15 cm)');
    legend('Location', 'northeast'); ylim([0 1800]);

    subplot(2, 1, 2);
    hold on; grid on;
    stairs(t2, double(r2.action), 'k-', 'LineWidth', 2.0, 'DisplayName', 'tof\_action (0=CLEAR, 1=LEFT)');
    stairs(t2, double(r2.brake),  'r--', 'LineWidth', 1.6, 'DisplayName', 'tof\_brake\_mode (0=NONE, 2=EMERG)');
    xlabel('Tempo [s]'); ylabel('Stato');
    yticks(0:3); ylim([-0.3 3.3]);
    legend('Location', 'northwest');
    exportgraphics(f2, fullfile(fig_dir, 'fig2_tof_front_15cm.png'), 'Resolution', 200);
    close(f2);

    % Figura 3: Sequenza 4 (cliff > 250 mm + no-return) e Sequenza 5 (fault + recovery)
    f3 = figure('Visible', 'off', 'Position', [100 100 900 560]);
    t4 = double(s4.t_ms) / 1000.0;
    subplot(2, 1, 1);
    hold on; grid on;
    plot(t4, double(min(r4.cliff_max, uint16(800))), 'b-', 'LineWidth', 2.0, ...
         'DisplayName', 'tof\_cliff\_max\_mm (cap 800 mm)');
    yline(250, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Soglia cliff (250 mm)');
    stairs(t4, double(bitand(r4.flags, p.flag_cliff) ~= 0) * 600, 'm:', 'LineWidth', 2.0, ...
           'DisplayName', 'TOF\_FLAG\_CLIFF (x600)');
    ylabel('Distanza [mm]');
    title('Sequenza 4: Rilevamento Vuoto / Scalino (> 250 mm e Assenza Ritorno)');
    legend('Location', 'northwest'); ylim([0 850]);

    t5 = double(s5.t_ms) / 1000.0;
    subplot(2, 1, 2);
    hold on; grid on;
    stairs(t5, double(bitand(r5.flags, p.flag_sensor_fault) ~= 0), 'r-', 'LineWidth', 2.0, ...
           'DisplayName', 'TOF\_FLAG\_SENSOR\_FAULT');
    stairs(t5, double(r5.action), 'k--', 'LineWidth', 1.6, ...
           'DisplayName', 'tof\_action (0=CLEAR, 3=EMERG\_STOP)');
    xlabel('Tempo [s]'); ylabel('Stato');
    title('Sequenza 5: Guasto Sensore ToF (valid\_mask = 0) e Recovery');
    yticks(0:3); ylim([-0.3 3.4]);
    legend('Location', 'northeast');
    exportgraphics(f3, fullfile(fig_dir, 'fig3_tof_cliff_and_fault.png'), 'Resolution', 200);
    close(f3);

    fprintf('\n[run_tof_simulations] TUTTE E 5 LE SEQUENZE PASS! Grafici salvati in %s\n', fig_dir);
end

function s = load_tof_csv(filepath)
    T = readtable(filepath);
    s.t_ms          = uint32(T.t_ms);
    s.frame_id      = uint32(T.frame_id);
    s.valid_mask_lo = uint32(T.valid_mask_lo);
    s.valid_mask_hi = uint32(T.valid_mask_hi);
    N = height(T);
    z = uint16(zeros(N, 64));
    for i = 0:63
        col_name = sprintf('z%02d', i);
        z(:, i + 1) = uint16(T.(col_name));
    end
    s.z = z;
end

function res = sim_tof_sequence(mdl, ts_s, s)
    N = numel(s.t_ms);
    t = (0:(N-1))' * ts_s;

    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(s.z, t),             'z_mm');
    ds = ds.addElement(timeseries(s.valid_mask_lo, t), 'valid_mask_lo');
    ds = ds.addElement(timeseries(s.valid_mask_hi, t), 'valid_mask_hi');

    simIn = Simulink.SimulationInput(mdl);
    simIn = simIn.setModelParameter('StopTime', sprintf('%.8g', t(end)), ...
                                    'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'OutputSaveName', 'yout');
    simIn = simIn.setExternalInput(ds);
    out = sim(simIn);

    res.front     = uint16(out.yout.getElement(1).Values.Data);
    res.left      = uint16(out.yout.getElement(2).Values.Data);
    res.right     = uint16(out.yout.getElement(3).Values.Data);
    res.cliff_max = uint16(out.yout.getElement(4).Values.Data);
    res.flags     = uint8(out.yout.getElement(5).Values.Data);
    res.action    = uint8(out.yout.getElement(6).Values.Data);
    res.brake     = uint8(out.yout.getElement(7).Values.Data);
end

function s = pass_str(ok)
    if ok
        s = 'PASS';
    else
        s = 'FAIL';
    end
end

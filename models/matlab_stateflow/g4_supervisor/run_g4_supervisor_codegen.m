function run_g4_supervisor_codegen()
% RUN_G4_SUPERVISOR_CODEGEN Genera il codice C Embedded Coder (intero puro,
% non-reentrant) per STM32G4 ed esporta i vettori di riferimento SIL.
%
% Output:
%   - firmware/stm32_g4/EmbeddedCoder/g4_supervisor/*.{c,h}
%   - firmware/stm32_g4/EmbeddedCoder/g4_supervisor/GENERATED_INFO.md
%   - tests/unit/sil_g4_supervisor/sil_vectors.h
%
% Mini Rover STEVAL-ROBKIT1 - P2 (STM32G4)
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    script_dir = fileparts(mfilename('fullpath'));
    repo_root  = fileparts(fileparts(fileparts(script_dir)));
    model_name = 'g4_supervisor';
    model_path = fullfile(script_dir, [model_name '.slx']);
    ec_out_dir = fullfile(repo_root, 'firmware', 'stm32_g4', 'EmbeddedCoder', model_name);
    sil_dir    = fullfile(repo_root, 'tests', 'unit', 'sil_g4_supervisor');
    work_dir   = fullfile(tempdir, 'g4_supervisor_ec_build');

    if ~exist(model_path, 'file')
        build_g4_supervisor();
    end
    if ~exist(ec_out_dir, 'dir')
        mkdir(ec_out_dir);
    end
    if ~exist(sil_dir, 'dir')
        mkdir(sil_dir);
    end
    if exist(work_dir, 'dir')
        rmdir(work_dir, 's');
    end
    mkdir(work_dir);

    orig_dir = pwd;
    cleanupObj = onCleanup(@() cleanup_codegen(orig_dir, model_name));

    % 1. Generazione codice C Embedded Coder (solo codice, intero puro, non-reentrant)
    cd(work_dir);
    load_system(model_path);
    set_param(model_name, 'GenCodeOnly', 'on', 'PurelyIntegerCode', 'on', ...
              'CodeInterfacePackaging', 'Nonreusable function', ...
              'CastingMode', 'Standards', 'ParenthesesLevel', 'Maximum');
    fprintf('=== Avvio Embedded Coder slbuild(%s) ===\n', model_name);
    slbuild(model_name);

    gen_dir = fullfile(work_dir, [model_name '_ert_rtw']);
    if ~exist(gen_dir, 'dir')
        error('Cartella codice generato non trovata: %s', gen_dir);
    end

    % Pulizia vecchi file nella cartella di destinazione
    old_c = dir(fullfile(ec_out_dir, '*.c'));
    old_h = dir(fullfile(ec_out_dir, '*.h'));
    for i = 1:numel(old_c)
        delete(fullfile(ec_out_dir, old_c(i).name));
    end
    for i = 1:numel(old_h)
        delete(fullfile(ec_out_dir, old_h(i).name));
    end

    % Copia .c e .h escludendo ert_main.c
    src_files = [dir(fullfile(gen_dir, '*.c')); dir(fullfile(gen_dir, '*.h'))];
    copied = {};
    for i = 1:numel(src_files)
        nm = src_files(i).name;
        if strcmp(nm, 'ert_main.c')
            continue;
        end
        copyfile(fullfile(gen_dir, nm), fullfile(ec_out_dir, nm));
        copied{end + 1} = nm; %#ok<AGROW>
    end

    % Verifica automatica: ZERO float e ZERO double nel sorgente principale
    main_c = fileread(fullfile(ec_out_dir, [model_name '.c']));
    has_float  = ~isempty(regexp(main_c, '\<float\>', 'once'));
    has_double = ~isempty(regexp(main_c, '\<double\>', 'once'));
    if has_float || has_double
        error('VIOLAZIONE PurelyIntegerCode: trovati float=%d o double=%d in %s.c', ...
              has_float, has_double, model_name);
    end
    fprintf('[PASS] Verifica aritmetica intera pura: ZERO float, ZERO double in %s.c\n', model_name);

    % Scrittura GENERATED_INFO.md
    write_generated_info(fullfile(ec_out_dir, 'GENERATED_INFO.md'), copied);

    % 2. Generazione vettori SIL multi-episodio (15 episodi, copertura completa Spec v1.7 + review #61/#81)
    cd(script_dir);
    p  = g4_supervisor_params();
    ts = p.ts_s;

    [in_e1, out_e1]   = build_sil_episode_1(model_name, ts);  % Boot + encoder + ostacoli + improvviso (parita DX >=45 deg)
    [in_e2, out_e2]   = build_sil_episode_2(model_name, ts);  % Boot senza joypad + movimento + retro levetta + AUTO/ToF/Cliff
    [in_e3, out_e3]   = build_sil_episode_3(model_name, ts);  % DEGRADED_L2 + recupero + AUTO DEGRADED rotazione >=45 deg
    [in_e4, out_e4]   = build_sil_episode_4(model_name, ts);  % Consenso diagnostico + batt <=10% (1.98 s NO stop / 2.00 s FAULT_STOP)
    [in_e5, out_e5]   = build_sil_episode_5(model_name, ts);  % Multi-sonar=1 fault + 3 guasti non gravi (IMU+H7+batt) -> FAULT_STOP
    [in_e6, out_e6]   = build_sil_episode_6(model_name, ts);  % Rover cieco su sonar laterale SX KO + ToF KO -> FAULT_STOP (fault_code=6)
    [in_e7, out_e7]   = build_sil_episode_7(model_name, ts);  % AUTO DEGRADED: priorita sonar SX sano su fallback ToF DX
    [in_e8, out_e8]   = build_sil_episode_8(model_name, ts);  % Retro con ostacolo gia presente + sonar KO + ToF invalid + DEGRADED MANUAL
    [in_e9, out_e9]   = build_sil_episode_9(model_name, ts);  % Ostacolo improvviso vs statico 740 in moto + ToF bit5 + doppio encoder
    [in_e10, out_e10] = build_sil_episode_10(model_name, ts); % Doppio encoder guasto via g0_fault_flags=0x0C -> FAULT_STOP (fc=5)
    [in_e11, out_e11] = build_sil_episode_11(model_name, ts); % Scenario 8c: consenso H7<->G4 (disaccordo v e h7_mode solo loggato)
    [in_e12, out_e12] = build_sil_episode_12(model_name, ts); % Spec v1.7: ostacolo improvviso sonar SX da fermo (>=45 deg + rearm) + G0 muto (fc=8)
    [in_e13, out_e13] = build_sil_episode_13(model_name, ts); % Spec v1.7: guida manuale Regole 1-3-6 + AUTO graduale <=1m -> rotazione >=45 deg
    [in_e14, out_e14] = build_sil_episode_14(model_name, ts); % Review #61: pareti vicine 800/650 mm (retro/rotazione/sblocco) + curva + sfondo 2.8m + ToF
    [in_e15, out_e15] = build_sil_episode_15(model_name, ts); % Review #81 (Issue #79): mag_fault bit 8 -> L1, +IMU -> L2, +temp -> FAULT_STOP (fc=7)

    write_sil_vectors_header(fullfile(sil_dir, 'sil_vectors.h'), ...
        {in_e1, in_e2, in_e3, in_e4, in_e5, in_e6, in_e7, in_e8, in_e9, in_e10, in_e11, in_e12, in_e13, in_e14, in_e15}, ...
        {out_e1, out_e2, out_e3, out_e4, out_e5, out_e6, out_e7, out_e8, out_e9, out_e10, out_e11, out_e12, out_e13, out_e14, out_e15});

    fprintf('=== Codegen ed export vettori SIL completati (%d file copiati) ===\n', numel(copied));
end

function cleanup_codegen(orig_dir, model_name)
    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end
    cd(orig_dir);
end

function write_generated_info(path_md, copied_files)
    fid = fopen(path_md, 'w');
    fprintf(fid, '# Codice Generato Embedded Coder - g4_supervisor (T32)\n\n');
    fprintf(fid, '- **Modello sorgente**: `models/matlab_stateflow/g4_supervisor/g4_supervisor.slx`\n');
    fprintf(fid, '- **Script di build**: `models/matlab_stateflow/g4_supervisor/build_g4_supervisor.m`\n');
    fprintf(fid, '- **Script di codegen**: `models/matlab_stateflow/g4_supervisor/run_g4_supervisor_codegen.m`\n');
    fprintf(fid, '- **MATLAB / Simulink**: %s\n', version);
    fprintf(fid, '- **Target**: `ert.tlc`, `ARM Compatible->ARM Cortex-M`, C99, `-Os`\n');
    fprintf(fid, '- **Packaging**: `Nonreusable function` (dati statici, diversita Livello 2 rispetto a H7)\n');
    fprintf(fid, '- **Aritmetica**: `PurelyIntegerCode = on` (zero `float`, zero `double`)\n');
    fprintf(fid, '- **Stateflow**: grafico flat a un solo livello (`INIT`, `OPERATIONAL`, `DEGRADED_L1`, `DEGRADED_L2`, `FAULT_STOP`), zero `after()`/`duration()`, contatori espliciti\n');
    fprintf(fid, '- **Passo fisso**: `20 ms` (`50 Hz`, `ROVER_PERIOD_SUPERVISOR_MS`)\n\n');
    fprintf(fid, '## File generati\n\n');
    for i = 1:numel(copied_files)
        fprintf(fid, '- `%s`\n', copied_files{i});
    end
    fprintf(fid, '\n*Non modificare manualmente questi file: rigenerare eseguendo `run_g4_supervisor_codegen.m`.*\n');
    fclose(fid);
end

function inp = base_inp(N, ts)
    inp.t                 = (0:N-1)' * ts;
    inp.selftest_ok       = ones(N, 1, 'uint8');
    inp.estop_hw          = zeros(N, 1, 'uint8');
    inp.esp32_alive       = ones(N, 1, 'uint8');
    inp.h7_alive          = ones(N, 1, 'uint8');
    inp.joy_x             = zeros(N, 1, 'int16');
    inp.joy_y             = zeros(N, 1, 'int16');
    inp.joy_buttons       = zeros(N, 1, 'uint8');
    inp.joy_health        = ones(N, 1, 'uint8');
    inp.sonar_front_mm    = repmat(uint16(2500), N, 1);
    inp.sonar_left_mm     = repmat(uint16(2500), N, 1);
    inp.sonar_right_mm    = repmat(uint16(2500), N, 1);
    inp.sonar_valid_mask  = repmat(uint8(7), N, 1);
    inp.tof_min_mm        = repmat(uint16(1200), N, 1);
    inp.tof_flags         = ones(N, 1, 'uint8');
    inp.pitch_cdeg        = zeros(N, 1, 'int16');
    inp.v_left_mms        = zeros(N, 1, 'int16');
    inp.v_right_mms       = zeros(N, 1, 'int16');
    inp.batt_pct          = repmat(uint8(85), N, 1);
    inp.temp_deci_c       = repmat(int16(280), N, 1);
    inp.sensor_fault_mask = zeros(N, 1, 'uint16');
    inp.g0_fault_flags    = zeros(N, 1, 'uint8');
    inp.h7_cmd_v_mms      = zeros(N, 1, 'int16');
    inp.h7_cmd_w_mrads    = zeros(N, 1, 'int16');
    inp.h7_mode           = ones(N, 1, 'uint8');
    inp.g0_alive          = ones(N, 1, 'uint8');
end

function out = sim_episode(model_name, inp)
    names = {
        'selftest_ok', 'estop_hw', 'esp32_alive', 'h7_alive', ...
        'joy_x', 'joy_y', 'joy_buttons', 'joy_health', ...
        'sonar_front_mm', 'sonar_left_mm', 'sonar_right_mm', 'sonar_valid_mask', ...
        'tof_min_mm', 'tof_flags', 'pitch_cdeg', ...
        'v_left_mms', 'v_right_mms', 'batt_pct', 'temp_deci_c', ...
        'sensor_fault_mask', 'g0_fault_flags', ...
        'h7_cmd_v_mms', 'h7_cmd_w_mrads', 'h7_mode', 'g0_alive'
    };
    ds = Simulink.SimulationData.Dataset();
    for i = 1:numel(names)
        nm = names{i};
        ts_obj = timeseries(inp.(nm), inp.t);
        ts_obj.Name = nm;
        ds = ds.addElement(ts_obj, nm);
    end
    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setModelParameter('StopTime', sprintf('%.6f', inp.t(end)));
    simIn = simIn.setModelParameter('SaveOutput', 'on', 'OutputSaveName', 'yout', ...
                                    'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');
    simIn = simIn.setExternalInput(ds);
    simOut = sim(simIn);
    yout = simOut.yout;

    out.v_cmd_mms       = int16(yout.getElement(1).Values.Data);
    out.w_cmd_mrads     = int16(yout.getElement(2).Values.Data);
    out.brake_mode      = uint8(yout.getElement(3).Values.Data);
    out.fsm_state       = uint8(yout.getElement(4).Values.Data);
    out.op_mode         = uint8(yout.getElement(5).Values.Data);
    out.drive_mode      = uint8(yout.getElement(6).Values.Data);
    out.degraded_level  = uint8(yout.getElement(7).Values.Data);
    out.h7_isolated     = uint8(yout.getElement(8).Values.Data);
    out.h7_disagree_cnt = uint8(yout.getElement(9).Values.Data);
    out.estop_req       = uint8(yout.getElement(10).Values.Data);
    out.fault_code      = uint8(yout.getElement(11).Values.Data);
end

function [inp, out] = build_sil_episode_1(model_name, ts)
    N = 70;
    inp = base_inp(N, ts);
    inp.selftest_ok(1:5)      = uint8(0);
    inp.sonar_valid_mask(1:5) = uint8(0); % sensori non ancora pronti in INIT (no falso rover_blind)
    inp.tof_flags(1:5)        = uint8(0);
    inp.joy_y(6:end)          = int16(800);
    inp.h7_cmd_v_mms(6:end)   = int16(200);
    inp.v_left_mms(6:30)      = int16(200);
    inp.v_right_mms(6:15)     = int16(200);
    inp.v_right_mms(16:30)    = int16(165); % deriva ruota destra (L=135 mm)
    inp.h7_cmd_w_mrads(16:30) = int16(220);
    % Ostacolo statico 950 mm -> SMOOTH, poi 650 mm improvviso -> EMERG -> svolta DX su parita 1900==1900 (Spec. Sez. 4.3)
    inp.sonar_front_mm(31:40)= uint16(950);
    inp.h7_cmd_v_mms(31:60)  = int16(0);
    inp.sonar_front_mm(41:60)= uint16(650);
    inp.sonar_left_mm(41:60) = uint16(1900);
    inp.sonar_right_mm(41:60)= uint16(1900);
    inp.v_left_mms(41:48)    = int16(120);
    inp.v_right_mms(41:48)   = int16(120);
    inp.v_left_mms(49:end)   = int16(0);
    inp.v_right_mms(49:end)  = int16(0);
    inp.h7_cmd_w_mrads(49:60)= int16(-1200);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_2(model_name, ts)
    N = 70;
    inp = base_inp(N, ts);
    inp.sonar_front_mm(:) = uint16(3500);
    inp.sonar_left_mm(:)  = uint16(3500);
    inp.sonar_right_mm(:) = uint16(3500);
    % Primi 4 cicli senza joypad connesso -> DEVE restare MANUAL e ignorare stick/click
    inp.joy_health(1:4)   = uint8(0);
    inp.joy_y(2:3)        = int16(800);
    inp.joy_buttons(2:3)  = uint8(4); % CLICK_180 ignorato se joy_health != 1
    inp.joy_y(5:25)       = int16(800);
    inp.h7_cmd_v_mms(5:25)= int16(200);
    inp.v_left_mms(5:25)  = int16(200);
    inp.v_right_mms(5:25) = int16(200);
    % Ostacolo in movimento L -> F (cinematica L=135 mm dal ciclo k=17 dopo comando a k=16)
    inp.sonar_left_mm(5:8)   = uint16(2200);
    inp.sonar_front_mm(16:20)= uint16(2100);
    inp.v_left_mms(17:25)    = int16(146);
    inp.v_right_mms(17:25)   = int16(254);
    inp.h7_cmd_w_mrads(16:25)= int16(800);
    % Retromarcia diretta con sola levetta indietro (joy_buttons=0, Spec. Sez. 4.4)
    inp.joy_buttons(26:40)   = uint8(0);
    inp.joy_y(26:40)         = int16(-1000);
    inp.h7_cmd_v_mms(26:40)  = int16(-100);
    % Perdita joypad dopo connessione (joy_ever_seen=1) -> AUTONOMOUS + click ignorato anche con joy_health=1 + ToF cliff + pitch
    inp.joy_health(42:47)    = uint8(0);
    inp.joy_buttons(49:51)   = uint8(4); % CLICK_180 in AUTONOMOUS con joy_health=1 -> ignorato (Spec. Sez. 4.1)
    inp.h7_cmd_v_mms(42:55)  = int16(180);
    inp.tof_flags(56:62)     = uint8(9); % cliff
    inp.h7_cmd_v_mms(56:70)  = int16(0);
    inp.pitch_cdeg(63:70)    = int16(-2200);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_3(model_name, ts)
    N = 110;
    inp = base_inp(N, ts);
    inp.joy_y(:)        = int16(1000);
    inp.h7_cmd_v_mms(:) = int16(250);
    % Guasto ToF singolo (k=3..4) e poi encoder (k=5..15) -> DEGRADED_L2 (100 mm/s), poi rientra dopo 50 cicli
    inp.sensor_fault_mask(3:4)  = uint16(8);
    inp.tof_flags(3:4)          = uint8(32);
    inp.sensor_fault_mask(5:15) = uint16(32);
    inp.h7_cmd_v_mms(3:64)      = int16(100);
    inp.h7_mode(3:64)           = uint8(2); % H7Mode::DEGRADED = 2 (omogeneo a fsm_state)
    % Poi AUTONOMOUS + H7 silente >= 100 ms (6 cicli) -> DEGRADED_L1 (120 mm/s) permanente
    % + ostacolo <= 1000 mm -> emergenza, rotazione lato libero (parita DX) e ripartenza (Spec. Sez. 4.6)
    inp.joy_buttons(68:69)      = uint8(8); % CLICK_AUTO -> AUTONOMOUS
    inp.h7_alive(70:75)         = uint8(0);
    inp.h7_alive(76:110)        = uint8(1);
    inp.v_left_mms(76:84)       = int16(120);
    inp.v_right_mms(76:84)      = int16(120);
    inp.sonar_front_mm(80:98)   = uint16(900);
    inp.sonar_left_mm(80:98)    = uint16(1800);
    inp.sonar_right_mm(80:98)   = uint16(1800);
    inp.v_left_mms(85:110)      = int16(0);
    inp.v_right_mms(85:110)     = int16(0);
    inp.sonar_front_mm(99:110)  = uint16(2200);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_4(model_name, ts)
    N = 250;
    inp = base_inp(N, ts);
    inp.joy_y(:)           = int16(1000);
    inp.h7_cmd_v_mms(:)    = int16(250);
    % Ostacolo a 900 mm: G4 frena (v=0), H7 comanda 250 -> disaccordo solo loggato (NO FAULT_STOP)
    inp.sonar_front_mm(12:22) = uint16(900);
    % Calo batteria <= 10% (8%) per 1.98 s (99 cicli: k=25..123) -> NON ferma il rover
    inp.batt_pct(25:123)      = uint8(8);
    % Ritorno a 85% (k=124..135) -> reset contatore batt_crit_cnt
    % Secondo calo <= 10% (8%) per 2.00 s (100 cicli: k=136..235) -> FAULT_STOP esatto al 100o ciclo (k=235)
    inp.batt_pct(136:235)     = uint8(8);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_5(model_name, ts)
    N = 150;
    inp = base_inp(N, ts);
    % k=5..14: 2 sonar guasti (L+R = 6) con ToF buono -> 1 guasto unico -> DEGRADED_L1 (Spec. Sez. 4.6 + PR #40)
    inp.sensor_fault_mask(5:14)  = uint16(6);
    inp.sonar_valid_mask(5:14)   = uint8(1);
    % k=15..end: IMU guasta (bit4=16) + H7 isolata (k=15..25) -> 2 guasti non gravi (DEGRADED_L2)
    % + batt <= 25% per 2 s (k=35..134) -> 3 guasti non gravi -> FAULT_STOP (fault_code=7)
    inp.sensor_fault_mask(15:end)= uint16(16);
    inp.h7_alive(15:25)          = uint8(0);
    inp.batt_pct(35:end)         = uint8(24);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_6(model_name, ts)
    N = 20;
    inp = base_inp(N, ts);
    % k=5..20: ToF guasto (bit3=8) + sonar laterale SX guasto (bit1=2, frontale OK) -> rover cieco FAULT_STOP (fault_code=6)
    inp.sensor_fault_mask(5:20) = uint16(10);
    inp.sonar_valid_mask(5:20)  = uint8(5);
    inp.tof_flags(5:20)         = uint8(32);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_7(model_name, ts)
    N = 25;
    inp = base_inp(N, ts);
    % AUTO DEGRADED: sonar SX sano (>1000 mm), sonar DX guasto con ToF OBS_RIGHT=0 -> DEVE scegliere SX (+1200 mrad/s)
    inp.joy_buttons(3:4)        = uint8(8);
    inp.sensor_fault_mask(5:25) = uint16(4);
    inp.sonar_valid_mask(5:25)  = uint8(3);
    inp.sonar_front_mm(8:18)    = uint16(900);
    inp.sonar_left_mm(8:18)     = uint16(2000);
    inp.tof_flags(8:18)         = uint8(1);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_8(model_name, ts)
    N = 60;
    inp = base_inp(N, ts);
    % k=1..14: OPERATIONAL MANUAL, ostacolo 600 mm gia presente (non improvviso) + retromarcia -> v=-100, brake=0
    inp.sonar_front_mm(1:14)     = uint16(600);
    inp.joy_y(5:14)              = int16(-1000);
    inp.h7_cmd_v_mms(5:14)       = int16(-100);
    % k=20..50: Sonar SX KO + 3 cicli tof_flags=0x00 (senza SENSOR_FAULT bit5) -> resta DEGRADED_L1, NO FAULT_STOP
    inp.sensor_fault_mask(20:50) = uint16(2);
    inp.sonar_valid_mask(20:50)  = uint8(5);
    inp.tof_flags(25:27)         = uint8(0);
    % k=32..45: DEGRADED MANUAL con ostacolo 900 mm, stick avanti+SX -> v=0, w=+1000 (anche durante rotazione)
    inp.sonar_front_mm(32:45)    = uint16(900);
    inp.joy_y(32:45)             = int16(800);
    inp.joy_x(32:45)             = int16(-500);
    inp.v_left_mms(36:45)        = int16(-67);
    inp.v_right_mms(36:45)       = int16(67);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_9(model_name, ts)
    N = 90;
    inp = base_inp(N, ts);
    % k=5..42: ostacolo improvviso 650 mm + stick indietro: frena in emergenza finche avanza (+240), poi ruota >=45 deg
    inp.sonar_front_mm(5:42)     = uint16(650);
    inp.joy_y(5:42)              = int16(-1000);
    inp.v_left_mms(5:8)          = int16(240);
    inp.v_right_mms(5:8)         = int16(240);
    % k=48..55: ostacolo statico 740 mm + stick indietro: frena in emergenza finche avanza (+240), poi retro -100
    inp.sonar_front_mm(48:55)    = uint16(740);
    inp.joy_y(48:55)             = int16(-1000);
    inp.v_left_mms(48:51)        = int16(240);
    inp.v_right_mms(48:51)       = int16(240);
    % k=60..69: tof_flags bit5=0x20 standalone -> DEGRADED_L2 + rotazione asimmetrica (-50/+90, sum=40<=60)
    inp.tof_flags(60:69)         = uint8(32);
    inp.joy_y(60:63)             = int16(1000);
    inp.sonar_front_mm(64:69)    = uint16(900);
    inp.joy_y(64:69)             = int16(800);
    inp.joy_x(64:69)             = int16(-500);
    inp.v_left_mms(64:69)        = int16(-50);
    inp.v_right_mms(64:69)       = int16(90);
    % k=75..90: entrambi gli encoder guasti (mask 96) -> FAULT_STOP grave (fault_code=5)
    inp.sensor_fault_mask(75:90) = uint16(96);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_10(model_name, ts)
    N = 10;
    inp = base_inp(N, ts);
    % k=5..10: entrambi gli encoder guasti via g0_fault_flags=0x0C (sensor_fault_mask=0) -> FAULT_STOP (fc=5)
    inp.g0_fault_flags(5:10) = uint8(12);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_11(model_name, ts)
    % Scenario 8c: consenso H7 <-> G4 (disaccordo velocita e h7_mode solo loggato, NO stop/isolamento)
    N = 60;
    inp = base_inp(N, ts);
    inp.joy_y(:)             = int16(1000);
    inp.h7_cmd_v_mms(:)      = int16(250);
    inp.h7_cmd_v_mms(20:30)  = int16(0);
    inp.h7_mode(40:46)       = uint8(2);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_12(model_name, ts)
    % Spec v1.7: ostacolo improvviso su sonar SX da fermo con levetta al centro (>=45 deg + rearm)
    %            seguito da G0 muto >= 250 ms (13 cicli -> FAULT_STOP fc=8)
    N = 80;
    inp = base_inp(N, ts);
    inp.sonar_left_mm(10:55) = uint16(550);
    inp.g0_alive(58:69)      = uint8(0); % 12 cicli (240 ms) -> NO stop
    inp.g0_alive(70:70)      = uint8(1); % reset
    inp.g0_alive(71:80)      = uint8(0); % solo 10 cicli; episodio successivo copre 13o ciclo
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_13(model_name, ts)
    % Spec v1.7: guida manuale Regole 1-3-6 + AUTONOMOUS graduale <=1m + G0 muto 13o ciclo (fc=8)
    N = 160;
    inp = base_inp(N, ts);
    inp.sonar_front_mm(10:15)  = uint16([2250 2000 1750 1500 1250 1000]);
    inp.sonar_front_mm(16:25)  = uint16(900); % Regola 6 (levetta al centro -> fermo)
    inp.joy_y(26:45)           = int16(800);  % Regola 1 -> ruota SX (+1200), poi rilascia a k=46
    inp.sonar_front_mm(26:50)  = uint16(900);
    inp.sonar_left_mm(26:50)   = uint16(2200);
    inp.sonar_right_mm(26:50)  = uint16(1800);
    inp.sonar_left_mm(51:59)   = uint16([2250 2000 1750 1500 1250 1000 800 600 450]);
    inp.sonar_left_mm(60:75)   = uint16(400); % Regola 3 -> toglie sterzata SX, mantiene v=200
    inp.joy_y(60:75)           = int16(800);
    inp.joy_x(60:67)           = int16(-500);
    inp.joy_x(68:75)           = int16(500);
    inp.joy_buttons(80:81)     = uint8(8);    % AUTONOMOUS + ostacolo graduale <=1m
    inp.v_left_mms(82:92)      = int16(180);
    inp.v_right_mms(82:92)     = int16(180);
    inp.sonar_front_mm(85:90)  = uint16([2250 2000 1750 1500 1250 980]);
    inp.sonar_front_mm(91:126) = uint16(900);
    inp.v_left_mms(93:end)     = int16(0);
    inp.v_right_mms(93:end)    = int16(0);
    inp.sonar_front_mm(127:end)= uint16(2200);
    inp.g0_alive(140:160)      = uint8(0);    % G0 muto al 13o ciclo (k=152) -> FAULT_STOP (fc=8)
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_14(model_name, ts)
    % Review PR #61: pareti 800/650 mm (retro, rotazione, sblocco, eco perso in frenata), ToF retro/rot, DEGRADED ToF 45 deg
    N = 145;
    inp = base_inp(N, ts);
    inp.sonar_left_mm(1:25)    = uint16(800);
    inp.sonar_right_mm(1:25)   = uint16(800);
    inp.sonar_front_mm(6:25)   = uint16(600);
    inp.joy_y(6:10)            = int16(800);
    inp.joy_y(11:16)           = int16(-1000);
    inp.v_left_mms(12:16)      = int16([-20 -40 -60 -80 -100]);
    inp.v_right_mms(12:16)     = int16([-20 -40 -60 -80 -100]);
    inp.joy_x(17:22)           = int16(-500);
    inp.v_left_mms(18:22)      = int16([-30 -50 -67 -67 -50]);
    inp.v_right_mms(18:22)     = int16([ 30  50  67  67  90]);
    inp.sonar_left_mm(26:50)   = uint16(650);
    inp.sonar_right_mm(26:50)  = uint16(650);
    inp.sonar_front_mm(26:29)  = uint16(2500);
    inp.sonar_front_mm(30:35)  = uint16(600);
    inp.sonar_front_mm(36:50)  = uint16(2500);
    inp.joy_y(36:42)           = int16(800);
    % k=52..65: ToF <= 150 mm in manuale: avanza (52..53 -> frena), poi retro continua (54..59) e rotazione (60..65)
    inp.tof_min_mm(52:65)      = uint16(120);
    inp.joy_y(52:59)           = int16(-1000);
    inp.v_left_mms(52:53)      = int16(200);
    inp.v_right_mms(52:53)     = int16(200);
    inp.v_left_mms(55:59)      = int16([-20 -40 -60 -80 -100]);
    inp.v_right_mms(55:59)     = int16([-20 -40 -60 -80 -100]);
    inp.joy_x(60:65)           = int16(-500);
    inp.v_left_mms(61:65)      = int16([-30 -50 -67 -67 -50]);
    inp.v_right_mms(61:65)     = int16([ 30  50  67  67  90]);
    % k=68..85: AUTONOMOUS, pareti 800 mm, improvviso 600 mm + eco perso 4000 mm in frenata (74..76) -> resta in emergenza!
    inp.joy_buttons(68:69)     = uint8(8); % AUTONOMOUS
    inp.sonar_left_mm(70:85)   = uint16(800);
    inp.sonar_right_mm(70:85)  = uint16(800);
    inp.v_left_mms(70:78)      = int16(180);
    inp.v_right_mms(70:78)     = int16(180);
    inp.sonar_front_mm(72:73)  = uint16(600);
    inp.sonar_front_mm(74:76)  = uint16(4000);
    inp.sonar_front_mm(77:79)  = uint16(600);
    inp.sonar_front_mm(80:85)  = uint16(2500);
    % k=88..145: DEGRADED AUTONOMOUS + 2 cicli ToF basso -> completa 33 cicli (~45 deg)
    inp.sensor_fault_mask(88:145) = uint16(16);
    inp.tof_min_mm(92:93)      = uint16(120);
    out = sim_episode(model_name, inp);
end

function [inp, out] = build_sil_episode_15(model_name, ts)
    % Review PR #81 (Issue #79): mag_fault (bit 8 = 256) in sensor_fault_mask
    % k=1..9 NORMAL, k=10..19 mag -> L1, k=20..29 mag+IMU -> L2, k=30..40 mag+IMU+temp -> FAULT_STOP (fc=7)
    N = 40;
    inp = base_inp(N, ts);
    inp.sensor_fault_mask(10:19) = uint16(256);
    inp.sensor_fault_mask(20:29) = uint16(256 + 16);
    inp.sensor_fault_mask(30:40) = uint16(256 + 16 + 128);
    out = sim_episode(model_name, inp);
end

function write_sil_vectors_header(out_path, ins, outs)
    fid = fopen(out_path, 'w');
    fprintf(fid, '/**\n');
    fprintf(fid, ' * @file    sil_vectors.h\n');
    fprintf(fid, ' * @brief   Vettori di riferimento Simulink per test SIL di g4_supervisor (T32).\n');
    fprintf(fid, ' *\n');
    fprintf(fid, ' * Generato automaticamente da run_g4_supervisor_codegen.m.\n');
    fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
    fprintf(fid, ' */\n\n');
    fprintf(fid, '#ifndef G4_SUPERVISOR_SIL_VECTORS_H\n');
    fprintf(fid, '#define G4_SUPERVISOR_SIL_VECTORS_H\n\n');
    fprintf(fid, '#include <stdint.h>\n\n');

    fprintf(fid, 'typedef struct {\n');
    fprintf(fid, '    uint8_t  reset_before;\n');
    fprintf(fid, '    uint8_t  selftest_ok;\n');
    fprintf(fid, '    uint8_t  estop_hw;\n');
    fprintf(fid, '    uint8_t  esp32_alive;\n');
    fprintf(fid, '    uint8_t  h7_alive;\n');
    fprintf(fid, '    int16_t  joy_x;\n');
    fprintf(fid, '    int16_t  joy_y;\n');
    fprintf(fid, '    uint8_t  joy_buttons;\n');
    fprintf(fid, '    uint8_t  joy_health;\n');
    fprintf(fid, '    uint16_t sonar_front_mm;\n');
    fprintf(fid, '    uint16_t sonar_left_mm;\n');
    fprintf(fid, '    uint16_t sonar_right_mm;\n');
    fprintf(fid, '    uint8_t  sonar_valid_mask;\n');
    fprintf(fid, '    uint16_t tof_min_mm;\n');
    fprintf(fid, '    uint8_t  tof_flags;\n');
    fprintf(fid, '    int16_t  pitch_cdeg;\n');
    fprintf(fid, '    int16_t  v_left_mms;\n');
    fprintf(fid, '    int16_t  v_right_mms;\n');
    fprintf(fid, '    uint8_t  batt_pct;\n');
    fprintf(fid, '    int16_t  temp_deci_c;\n');
    fprintf(fid, '    uint16_t sensor_fault_mask;\n');
    fprintf(fid, '    uint8_t  g0_fault_flags;\n');
    fprintf(fid, '    int16_t  h7_cmd_v_mms;\n');
    fprintf(fid, '    int16_t  h7_cmd_w_mrads;\n');
    fprintf(fid, '    uint8_t  h7_mode;\n');
    fprintf(fid, '    uint8_t  g0_alive;\n');
    fprintf(fid, '    /* Uscite attese bit-exact */\n');
    fprintf(fid, '    int16_t  exp_v_cmd_mms;\n');
    fprintf(fid, '    int16_t  exp_w_cmd_mrads;\n');
    fprintf(fid, '    uint8_t  exp_brake_mode;\n');
    fprintf(fid, '    uint8_t  exp_fsm_state;\n');
    fprintf(fid, '    uint8_t  exp_op_mode;\n');
    fprintf(fid, '    uint8_t  exp_drive_mode;\n');
    fprintf(fid, '    uint8_t  exp_degraded_level;\n');
    fprintf(fid, '    uint8_t  exp_h7_isolated;\n');
    fprintf(fid, '    uint8_t  exp_h7_disagree_cnt;\n');
    fprintf(fid, '    uint8_t  exp_estop_req;\n');
    fprintf(fid, '    uint8_t  exp_fault_code;\n');
    fprintf(fid, '} g4_sil_vec_t;\n\n');

    total = 0;
    for e = 1:numel(ins)
        total = total + numel(ins{e}.t);
    end
    fprintf(fid, '#define G4_SIL_VECTOR_COUNT (%dU)\n\n', total);
    fprintf(fid, 'static const g4_sil_vec_t g4_sil_vectors[G4_SIL_VECTOR_COUNT] = {\n');

    idx = 0;
    for e = 1:numel(ins)
        inp = ins{e};
        out = outs{e};
        N   = numel(inp.t);
        for k = 1:N
            idx = idx + 1;
            rst = uint8(k == 1);
            comma = ',';
            if idx == total
                comma = '';
            end
            fprintf(fid, ['    { %uU, %uU, %uU, %uU, %uU, %d, %d, %uU, %uU, ' ...
                          '%uU, %uU, %uU, %uU, %uU, %uU, %d, %d, %d, %uU, %d, ' ...
                          '%uU, %uU, %d, %d, %uU, %uU, ' ...
                          '%d, %d, %uU, %uU, %uU, %uU, %uU, %uU, %uU, %uU, %uU }%s\n'], ...
                rst, inp.selftest_ok(k), inp.estop_hw(k), inp.esp32_alive(k), inp.h7_alive(k), ...
                inp.joy_x(k), inp.joy_y(k), inp.joy_buttons(k), inp.joy_health(k), ...
                inp.sonar_front_mm(k), inp.sonar_left_mm(k), inp.sonar_right_mm(k), inp.sonar_valid_mask(k), ...
                inp.tof_min_mm(k), inp.tof_flags(k), inp.pitch_cdeg(k), ...
                inp.v_left_mms(k), inp.v_right_mms(k), inp.batt_pct(k), inp.temp_deci_c(k), ...
                inp.sensor_fault_mask(k), inp.g0_fault_flags(k), ...
                inp.h7_cmd_v_mms(k), inp.h7_cmd_w_mrads(k), inp.h7_mode(k), inp.g0_alive(k), ...
                out.v_cmd_mms(k), out.w_cmd_mrads(k), out.brake_mode(k), out.fsm_state(k), ...
                out.op_mode(k), out.drive_mode(k), out.degraded_level(k), out.h7_isolated(k), ...
                out.h7_disagree_cnt(k), out.estop_req(k), out.fault_code(k), comma);
        end
    end

    fprintf(fid, '};\n\n');
    fprintf(fid, '#endif /* G4_SUPERVISOR_SIL_VECTORS_H */\n');
    fclose(fid);
    fprintf('Esportati %d vettori SIL in %s\n', total, out_path);
end

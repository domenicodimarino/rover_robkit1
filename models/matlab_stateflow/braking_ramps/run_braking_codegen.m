function run_braking_codegen()
% RUN_BRAKING_CODEGEN Genera il codice C Embedded Coder (ERT, ARM Cortex-M, C99,
% single, CDataTypesFixedWidth) per rover_braking_ramps.slx in
% firmware/stm32_g0/EmbeddedCoder/rover_braking_ramps/ ed esporta i vettori SIL.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir  = fileparts(mfilename('fullpath'));
    repo_root = fileparts(fileparts(fileparts(base_dir)));
    ec_root   = fullfile(repo_root, 'firmware', 'stm32_g0', 'EmbeddedCoder');
    sil_dir   = fullfile(repo_root, 'tests', 'unit', 'sil_braking_ramps');
    mdl       = 'rover_braking_ramps';

    if ~exist(sil_dir, 'dir')
        mkdir(sil_dir);
    end
    if ~exist(fullfile(base_dir, [mdl '.slx']), 'file')
        build_braking_model();
    end

    tmp_work = fullfile(tempdir, 'rover_braking_codegen');
    if exist(tmp_work, 'dir')
        rmdir(tmp_work, 's');
    end
    mkdir(tmp_work);

    orig_cfg = Simulink.fileGenControl('getConfig');
    cleanup_obj = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', orig_cfg)); %#ok<NASGU>
    Simulink.fileGenControl('set', 'CacheFolder', tmp_work, 'CodeGenFolder', tmp_work, 'createDir', true);

    p = rover_braking_params();
    load_system(fullfile(base_dir, [mdl '.slx']));
    set_param(mdl, 'GenCodeOnly', 'on');

    fprintf('[codegen] Generazione codice C per %s.slx...\n', mdl);
    slbuild(mdl);

    rtw_dir = fullfile(tmp_work, [mdl '_ert_rtw']);
    dst_dir = fullfile(ec_root, mdl);
    if exist(dst_dir, 'dir')
        rmdir(dst_dir, 's');
    end
    mkdir(dst_dir);

    c_files = dir(fullfile(rtw_dir, '*.c'));
    h_files = dir(fullfile(rtw_dir, '*.h'));
    copied = {};
    for i = 1:numel(c_files)
        if ~strcmp(c_files(i).name, 'ert_main.c')
            copyfile(fullfile(rtw_dir, c_files(i).name), fullfile(dst_dir, c_files(i).name));
            copied{end+1} = c_files(i).name; %#ok<AGROW>
        end
    end
    for i = 1:numel(h_files)
        copyfile(fullfile(rtw_dir, h_files(i).name), fullfile(dst_dir, h_files(i).name));
        copied{end+1} = h_files(i).name; %#ok<AGROW>
    end

    ec_ver = ver('embeddedcoder');
    ec_str = 'Embedded Coder';
    if ~isempty(ec_ver)
        ec_str = sprintf('%s %s %s', ec_ver(1).Name, ec_ver(1).Version, ec_ver(1).Release);
    end

    fid = fopen(fullfile(dst_dir, 'GENERATED_INFO.md'), 'w');
    fprintf(fid, '# Codice C Auto-Generato – %s\n\n', mdl);
    fprintf(fid, '- **Autore modello:** Giovanni Adinolfi (P2 – STM32G4, consegna T26 per STM32G0)\n');
    fprintf(fid, '- **Modello sorgente:** `models/matlab_stateflow/braking_ramps/%s.slx`\n', mdl);
    fprintf(fid, '- **Script rigenerazione:** `models/matlab_stateflow/braking_ramps/run_braking_codegen.m`\n');
    fprintf(fid, '- **Strumento:** MATLAB %s + %s\n', version, ec_str);
    fprintf(fid, '- **Configurazione:** `ert.tlc`, `ARM Cortex-M`, `C99 (ISO)`, `single` (float32), `DataTypeReplacement=CDataTypesFixedWidth`, `CastingMode=Standards`, `ParenthesesLevel=Maximum`, `Fixed-step discrete %.3f s`, `SupportNonFinite=off`, `SupportComplex=off`, `SupportAbsoluteTime=off`, `MatFileLogging=off`\n', p.ts_s);
    fprintf(fid, '- **Data generazione:** %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
    fprintf(fid, '- **File generati:** %s\n\n', strjoin(sort(copied), ', '));
    fprintf(fid, '**ATTENZIONE:** non modificare manualmente i file `.c`/`.h` in questa cartella. Aggiornare il modello Simulink e rigenerare.\n');
    fclose(fid);

    fprintf('[codegen] %s -> copiati %d file in %s\n', mdl, numel(copied), dst_dir);

    % Esportazione vettori SIL (300 campioni: accel + smooth brake + emerg brake + inversione + reset)
    N = 300;
    t = (0:(N-1))' * p.ts_s;
    v_tgt = single(zeros(N, 1));
    w_tgt = single(zeros(N, 1));
    bm    = uint8(zeros(N, 1));
    rst   = false(N, 1);

    % 1..60: accelerazione con saturazione (+0.60 -> +0.25 m/s, +3.0 -> +2.0 rad/s)
    v_tgt(1:60)    = single(0.60);
    w_tgt(1:60)    = single(3.00);
    % 61..145: frenata dolce (0.35 m/s^2) fino a fermo
    v_tgt(61:145)  = single(0.25);
    bm(61:145)     = p.brake_mode_smooth;
    % 146..200: accelerazione in marcia avanti + sterzata
    v_tgt(146:200) = single(0.25);
    w_tgt(146:200) = single(-1.80);
    % 201..235: frenata di emergenza (1.00 m/s^2) fino a fermo
    v_tgt(201:235) = single(0.25);
    w_tgt(201:235) = single(-1.80);
    bm(201:235)    = p.brake_mode_emerg;
    % 236..270: retromarcia -0.10 m/s
    v_tgt(236:270) = single(-0.10);
    w_tgt(236:270) = single(0.80);
    % 271: impulso reset_ramp
    v_tgt(271)     = single(-0.10);
    w_tgt(271)     = single(0.80);
    rst(271)       = true;
    % 272..300: ripresa normale dopo reset
    v_tgt(272:300) = single(0.12);
    w_tgt(272:300) = single(0.50);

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

    exp_v   = single(out.yout.getElement(1).Values.Data);
    exp_w   = single(out.yout.getElement(2).Values.Data);
    exp_stp = logical(out.yout.getElement(3).Values.Data);

    close_system(mdl, 0);

    out_header = fullfile(sil_dir, 'sil_vectors.h');
    fid = fopen(out_header, 'w');
    fprintf(fid, '/**\n');
    fprintf(fid, ' * @file sil_vectors.h\n');
    fprintf(fid, ' * @author Giovanni Adinolfi (P2 - STM32G4)\n');
    fprintf(fid, ' * @brief Vettori di riferimento Simulink auto-generati per verifica SIL di rover_braking_ramps.\n');
    fprintf(fid, ' *\n');
    fprintf(fid, ' * Generato da: models/matlab_stateflow/braking_ramps/run_braking_codegen.m\n');
    fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
    fprintf(fid, ' */\n\n');
    fprintf(fid, '#ifndef SIL_BRAKING_VECTORS_H\n#define SIL_BRAKING_VECTORS_H\n\n');
    fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
    fprintf(fid, '#define SIL_BRAKING_LEN (%dU)\n\n', N);
    fprintf(fid, 'typedef struct {\n');
    fprintf(fid, '    float v_target_ms;\n');
    fprintf(fid, '    float omega_target_rads;\n');
    fprintf(fid, '    uint8_t brake_mode;\n');
    fprintf(fid, '    bool reset_ramp;\n');
    fprintf(fid, '    float exp_v_ramp_ms;\n');
    fprintf(fid, '    float exp_omega_ramp_rads;\n');
    fprintf(fid, '    bool exp_is_stopped;\n');
    fprintf(fid, '} sil_braking_vec_t;\n\n');
    fprintf(fid, 'static const sil_braking_vec_t k_sil_braking[SIL_BRAKING_LEN] = {\n');
    for i = 1:N
        comma = ',';
        if i == N, comma = ''; end
        rst_s = 'false';
        if rst(i), rst_s = 'true'; end
        stp_s = 'false';
        if exp_stp(i), stp_s = 'true'; end
        fprintf(fid, '    { %.8eF, %.8eF, %uU, %s, %.8eF, %.8eF, %s }%s\n', ...
                v_tgt(i), w_tgt(i), uint32(bm(i)), rst_s, ...
                exp_v(i), exp_w(i), stp_s, comma);
    end
    fprintf(fid, '};\n\n');
    fprintf(fid, '#endif /* SIL_BRAKING_VECTORS_H */\n');
    fclose(fid);

    fprintf('[SIL] Esportati %d campioni di riferimento in %s\n', N, out_header);
end

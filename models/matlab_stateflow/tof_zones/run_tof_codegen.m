function run_tof_codegen()
% RUN_TOF_CODEGEN Genera il codice C Embedded Coder rientrante (ERT, ARM Cortex-M,
% C99, CDataTypesFixedWidth) per rover_tof_zones.slx in
% firmware/stm32_h7/EmbeddedCoder/rover_tof_zones/ ed esporta i vettori SIL.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    base_dir  = fileparts(mfilename('fullpath'));
    repo_root = fileparts(fileparts(fileparts(base_dir)));
    ec_root   = fullfile(repo_root, 'firmware', 'stm32_h7', 'EmbeddedCoder');
    sil_dir   = fullfile(repo_root, 'tests', 'unit', 'sil_tof_zones');
    csv_dir   = fullfile(base_dir, 'sample_logs');
    mdl       = 'rover_tof_zones';

    if ~exist(sil_dir, 'dir')
        mkdir(sil_dir);
    end
    if ~exist(fullfile(base_dir, [mdl '.slx']), 'file')
        build_tof_model();
    end
    if ~exist(csv_dir, 'dir')
        generate_synthetic_tof_logs(csv_dir);
    end

    tmp_work = fullfile(tempdir, 'rover_tof_codegen');
    if exist(tmp_work, 'dir')
        rmdir(tmp_work, 's');
    end
    mkdir(tmp_work);

    orig_cfg = Simulink.fileGenControl('getConfig');
    cleanup_cfg = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', orig_cfg)); %#ok<NASGU>
    Simulink.fileGenControl('set', 'CacheFolder', tmp_work, 'CodeGenFolder', tmp_work, 'createDir', true);

    p = rover_tof_params();
    load_system(fullfile(base_dir, [mdl '.slx']));
    set_param(mdl, 'GenCodeOnly', 'on');

    fprintf('[codegen] Generazione codice C rientrante per %s.slx (STM32H7)...\n', mdl);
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
    fprintf(fid, '- **Autore modello:** Giovanni Adinolfi (P2 – STM32G4, consegna T24 per STM32H7)\n');
    fprintf(fid, '- **Modello sorgente:** `models/matlab_stateflow/tof_zones/%s.slx`\n', mdl);
    fprintf(fid, '- **Script rigenerazione:** `models/matlab_stateflow/tof_zones/run_tof_codegen.m`\n');
    fprintf(fid, '- **Strumento:** MATLAB %s + %s\n', version, ec_str);
    fprintf(fid, '- **Configurazione:** `ert.tlc`, `ARM Cortex-M` (STM32H725), `C99 (ISO)`, `CodeInterfacePackaging=Reusable function`, `DataTypeReplacement=CDataTypesFixedWidth`, `Fixed-step discrete %.4f s` (~15 Hz), `SupportNonFinite=off`, `SupportComplex=off`, `SupportAbsoluteTime=off`, `MatFileLogging=off`, `GenCodeOnly=on`\n', p.ts_s);
    fprintf(fid, '- **Data generazione:** %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
    fprintf(fid, '- **File generati:** %s\n\n', strjoin(sort(copied), ', '));
    fprintf(fid, '**ATTENZIONE:** non modificare manualmente i file `.c`/`.h` in questa cartella. Aggiornare il modello Simulink e rigenerare.\n');
    fclose(fid);

    fprintf('[codegen] %s -> copiati %d file in %s\n', mdl, numel(copied), dst_dir);

    % =========================================================================
    % ESPORTAZIONE VETTORI SIL (concatenazione dei 5 scenari CSV = 180 frame)
    % =========================================================================
    csv_files = {
        'tof_seq1_clear_corridor.csv'
        'tof_seq2_front_obstacle_15cm.csv'
        'tof_seq3_lateral_and_blocked.csv'
        'tof_seq4_cliff_step_25cm.csv'
        'tof_seq5_sensor_fault_recovery.csv'
    };

    all_z   = uint16([]);
    all_mlo = uint32([]);
    all_mhi = uint32([]);
    for f = 1:numel(csv_files)
        T = readtable(fullfile(csv_dir, csv_files{f}));
        n_rows = height(T);
        z_cur = uint16(zeros(n_rows, 64));
        for c = 0:63
            z_cur(:, c + 1) = uint16(T.(sprintf('z%02d', c)));
        end
        all_z   = [all_z; z_cur]; %#ok<AGROW>
        all_mlo = [all_mlo; uint32(T.valid_mask_lo)]; %#ok<AGROW>
        all_mhi = [all_mhi; uint32(T.valid_mask_hi)]; %#ok<AGROW>
    end

    N = size(all_z, 1);
    t = (0:(N-1))' * p.ts_s;

    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(all_z,   t), 'z_mm');
    ds = ds.addElement(timeseries(all_mlo, t), 'valid_mask_lo');
    ds = ds.addElement(timeseries(all_mhi, t), 'valid_mask_hi');

    simIn = Simulink.SimulationInput(mdl);
    simIn = simIn.setModelParameter('StopTime', sprintf('%.8g', t(end)), ...
                                    'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'OutputSaveName', 'yout');
    simIn = simIn.setExternalInput(ds);
    out = sim(simIn);

    exp_front = uint16(out.yout.getElement(1).Values.Data);
    exp_left  = uint16(out.yout.getElement(2).Values.Data);
    exp_right = uint16(out.yout.getElement(3).Values.Data);
    exp_cliff = uint16(out.yout.getElement(4).Values.Data);
    exp_flags = uint8(out.yout.getElement(5).Values.Data);
    exp_act   = uint8(out.yout.getElement(6).Values.Data);
    exp_brk   = uint8(out.yout.getElement(7).Values.Data);

    close_system(mdl, 0);

    out_header = fullfile(sil_dir, 'sil_vectors.h');
    fid = fopen(out_header, 'w');
    fprintf(fid, '/**\n');
    fprintf(fid, ' * @file sil_vectors.h\n');
    fprintf(fid, ' * @author Giovanni Adinolfi (P2 - STM32G4)\n');
    fprintf(fid, ' * @brief Vettori di riferimento Simulink auto-generati per verifica SIL di rover_tof_zones.\n');
    fprintf(fid, ' *\n');
    fprintf(fid, ' * Generato da: models/matlab_stateflow/tof_zones/run_tof_codegen.m\n');
    fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
    fprintf(fid, ' */\n\n');
    fprintf(fid, '#ifndef SIL_TOF_VECTORS_H\n#define SIL_TOF_VECTORS_H\n\n');
    fprintf(fid, '#include <stdint.h>\n\n');
    fprintf(fid, '#define SIL_TOF_LEN (%dU)\n', N);
    fprintf(fid, '#define SIL_TOF_CELLS (64U)\n\n');
    fprintf(fid, 'typedef struct {\n');
    fprintf(fid, '    uint16_t z_mm[SIL_TOF_CELLS];\n');
    fprintf(fid, '    uint32_t valid_mask_lo;\n');
    fprintf(fid, '    uint32_t valid_mask_hi;\n');
    fprintf(fid, '    uint16_t exp_front_mm;\n');
    fprintf(fid, '    uint16_t exp_left_mm;\n');
    fprintf(fid, '    uint16_t exp_right_mm;\n');
    fprintf(fid, '    uint16_t exp_cliff_max_mm;\n');
    fprintf(fid, '    uint8_t  exp_flags;\n');
    fprintf(fid, '    uint8_t  exp_action;\n');
    fprintf(fid, '    uint8_t  exp_brake_mode;\n');
    fprintf(fid, '} sil_tof_vec_t;\n\n');
    fprintf(fid, 'static const sil_tof_vec_t k_sil_tof[SIL_TOF_LEN] = {\n');
    for i = 1:N
        comma = ',';
        if i == N, comma = ''; end
        fprintf(fid, '    { { ');
        for c = 1:64
            csep = ', ';
            if c == 64, csep = ''; end
            fprintf(fid, '%uU%s', all_z(i, c), csep);
        end
        fprintf(fid, ' }, %uUL, %uUL, %uU, %uU, %uU, %uU, %uU, %uU, %uU }%s\n', ...
                all_mlo(i), all_mhi(i), ...
                exp_front(i), exp_left(i), exp_right(i), exp_cliff(i), ...
                exp_flags(i), exp_act(i), exp_brk(i), comma);
    end
    fprintf(fid, '};\n\n');
    fprintf(fid, '#endif /* SIL_TOF_VECTORS_H */\n');
    fclose(fid);

    fprintf('[SIL] Esportati %d frame di riferimento in %s\n', N, out_header);
end

%% build_g4_safety_demo.m
% @file    build_g4_safety_demo.m
% @author  Giovanni Adinolfi (P2 - STM32G4)
% @brief   Genera il modello di prova Stateflow a tabelle (int16/int32)
%          e il codice C tramite Embedded Coder (T02).
%
% SPDX-License-Identifier: GPL-3.0-or-later

function build_g4_safety_demo()
    scriptDir = fileparts(mfilename('fullpath'));
    repoRoot  = fileparts(fileparts(scriptDir));
    modelName = 'g4_safety_demo';
    modelPath = fullfile(scriptDir, [modelName '.slx']);
    ecOutDir  = fullfile(repoRoot, 'firmware', 'stm32_g4', 'EmbeddedCoder', modelName);
    workDir   = fullfile(tempdir, 'g4_ec_build');

    if ~exist(workDir, 'dir')
        mkdir(workDir);
    end
    origDir = pwd;
    cleanupObj = onCleanup(@() cleanup_build(origDir, modelName));
    cd(workDir);

    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    if exist(modelPath, 'file')
        delete(modelPath);
    end

    % Creazione modello Simulink
    new_system(modelName);
    open_system(modelName);

    % Configurazione solver a passo fisso (20 ms = periodo ciclo CAN)
    set_param(modelName, ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'FixedStepDiscrete', ...
        'FixedStep', '0.02', ...
        'StopTime', '1.0');

    % Configurazione target Embedded Coder (C puro intero per ARM Cortex-M4)
    cs = getActiveConfigSet(modelName);
    cs.switchTarget('ert.tlc', []);
    set_param(modelName, ...
        'TargetLang', 'C', ...
        'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M', ...
        'GenCodeOnly', 'on', ...
        'GenerateSampleERTMain', 'off', ...
        'GenerateReport', 'off', ...
        'PurelyIntegerCode', 'on', ...
        'SupportNonFinite', 'off', ...
        'SupportComplex', 'off', ...
        'SupportContinuousTime', 'off', ...
        'IncludeMdlTerminateFcn', 'off', ...
        'CombineOutputUpdateFcns', 'on', ...
        'ERTCustomFileBanners', 'on');

    % Aggiunta blocco Stateflow Truth Table (diversita G4 a tabelle)
    chartBlock = [modelName '/G4_Safety_Table'];
    add_block('sflib/Truth Table', chartBlock, ...
              'Position', [240 80 460 280]);

    % Ingressi e uscite in tipi interi nativi (uint16 / int16 / uint8)
    inSpecs = {
        'dist_front_mm', 'uint16', [80 90 110 104];
        'temp_dc',       'int16',  [80 140 110 154];
        'batt_mv',       'uint16', [80 190 110 204];
        'estop_btn',     'uint8',  [80 240 110 254];
    };
    outSpecs = {
        'sys_mode',      'uint8',  [580 120 610 134];
        'vel_limit_mms', 'int16',  [580 210 610 224];
    };

    for i = 1:size(inSpecs, 1)
        blk = [modelName '/' inSpecs{i, 1}];
        add_block('simulink/Sources/In1', blk, 'Position', inSpecs{i, 3});
        set_param(blk, 'OutDataTypeStr', inSpecs{i, 2}, 'PortDimensions', '1');
    end
    for i = 1:size(outSpecs, 1)
        blk = [modelName '/' outSpecs{i, 1}];
        add_block('simulink/Sinks/Out1', blk, 'Position', outSpecs{i, 3});
        set_param(blk, 'OutDataTypeStr', outSpecs{i, 2}, 'PortDimensions', '1');
    end

    % Configurazione Truth Table Stateflow in aritmetica intera pura
    rt = sfroot();
    m  = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', modelName);
    ch = m.find('-isa', 'Stateflow.TruthTableChart', 'Path', chartBlock);

    % Rimuove le porte di default ('u', 'y') create dal blocco libreria
    existingData = ch.find('-isa', 'Stateflow.Data');
    for k = 1:numel(existingData)
        delete(existingData(k));
    end

    for i = 1:size(inSpecs, 1)
        d = Stateflow.Data(ch);
        d.Name     = inSpecs{i, 1};
        d.Scope    = 'Input';
        d.DataType = inSpecs{i, 2};
        d.Props.Array.Size = '1';
    end
    for i = 1:size(outSpecs, 1)
        d = Stateflow.Data(ch);
        d.Name     = outSpecs{i, 1};
        d.Scope    = 'Output';
        d.DataType = outSpecs{i, 2};
        d.Props.Array.Size = '1';
    end

    % Stato persistente interno per isteresi (1=NORMAL, 2=DEGRADED, 3=ESTOP)
    dPrev = Stateflow.Data(ch);
    dPrev.Name               = 'prev_mode';
    dPrev.Scope              = 'Local';
    dPrev.DataType           = 'uint8';
    dPrev.Props.InitialValue = '1';

    % Tabella condizioni (valori coerenti con rover_params.h, zero double)
    ch.ConditionTable = {
        'Pulsante E-Stop premuto',       'estop_btn ~= uint8(0)',                                   'T', '-', '-', '-', '-', '-';
        'Ostacolo emergenza < 750 mm',   'dist_front_mm < uint16(750)',                             '-', 'T', '-', '-', '-', '-';
        'Ostacolo rientrato >= 850 mm',  'dist_front_mm >= uint16(850)',                            '-', '-', 'F', '-', '-', '-';
        'Allarme temp o batteria',       'temp_dc >= int16(500) || batt_mv <= uint16(6900)',        '-', '-', '-', 'T', '-', '-';
        'Rientro isteresi temp e batt',  'temp_dc <= int16(470) && batt_mv >= uint16(7200)',        '-', '-', '-', '-', 'F', '-';
        'Stato precedente ESTOP',        'prev_mode == uint8(3)',                                   '-', '-', 'T', '-', '-', '-';
        'Stato precedente DEGRADED',     'prev_mode == uint8(2)',                                   '-', '-', '-', '-', 'T', '-';
        'Azioni',                        '',                                                        '3', '3', '3', '2', '2', '1';
    };

    % Tabella azioni (solo interi nativi)
    ch.ActionTable = {
        'Modalita NORMAL (500 mm/s)',    sprintf('prev_mode = uint8(1);\nsys_mode = uint8(1);\nvel_limit_mms = int16(500);');
        'Modalita DEGRADED (250 mm/s)',  sprintf('prev_mode = uint8(2);\nsys_mode = uint8(2);\nvel_limit_mms = int16(250);');
        'Modalita ESTOP (0 mm/s)',       sprintf('prev_mode = uint8(3);\nsys_mode = uint8(3);\nvel_limit_mms = int16(0);');
    };

    % Collegamento porte
    for i = 1:size(inSpecs, 1)
        add_line(modelName, [inSpecs{i, 1} '/1'], ['G4_Safety_Table/' num2str(i)], 'autorouting', 'on');
    end
    for i = 1:size(outSpecs, 1)
        add_line(modelName, ['G4_Safety_Table/' num2str(i)], [outSpecs{i, 1} '/1'], 'autorouting', 'on');
    end

    % Salvataggio modello nel repository
    save_system(modelName, modelPath);
    fprintf('Modello salvato: %s\n', modelPath);

    % Generazione codice C con Embedded Coder (ert.tlc)
    slbuild(modelName);

    % Copia dei soli file C/H generati in firmware/stm32_g4/EmbeddedCoder/g4_safety_demo/
    genDir = fullfile(workDir, [modelName '_ert_rtw']);
    if exist(ecOutDir, 'dir')
        rmdir(ecOutDir, 's');
    end
    mkdir(ecOutDir);

    cFiles = dir(fullfile(genDir, '*.c'));
    hFiles = dir(fullfile(genDir, '*.h'));
    allFiles = [cFiles; hFiles];
    for k = 1:numel(allFiles)
        srcFile = fullfile(genDir, allFiles(k).name);
        dstFile = fullfile(ecOutDir, allFiles(k).name);
        copyfile(srcFile, dstFile);
    end

    % File di annotazione esplicita della generazione (Regola 7)
    fid = fopen(fullfile(ecOutDir, 'GENERATED_CODE_INFO.txt'), 'w');
    fprintf(fid, 'Codice generato automaticamente - NON modificare a mano.\n');
    fprintf(fid, 'Modello sorgente: models/matlab_stateflow/%s.slx\n', modelName);
    fprintf(fid, 'Script generatore: models/matlab_stateflow/build_g4_safety_demo.m\n');
    fprintf(fid, 'Toolchain: MATLAB/Simulink %s + Stateflow Truth Table + Embedded Coder (ert.tlc)\n', version('-release'));
    fprintf(fid, 'Target: ARM Cortex-M4 (STM32G474RE), aritmetica intera pura (PurelyIntegerCode=on)\n');
    fclose(fid);

    fprintf('Codice Embedded Coder copiato in: %s (%d file)\n', ecOutDir, numel(allFiles));
end

function cleanup_build(origDir, modelName)
    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    cd(origDir);
end

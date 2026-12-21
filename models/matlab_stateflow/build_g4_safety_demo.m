%% build_g4_safety_demo.m
% @file    build_g4_safety_demo.m
% @author  Giovanni Adinolfi (P2 - STM32G4)
% @brief   Genera il modello di prova Stateflow a grafico in aritmetica intera
%          (int16/int32) e il codice C tramite Embedded Coder (T02).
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
        'TargetLangStandard', 'C99 (ISO)', ...
        'ProdHWDeviceType', 'ARM Compatible->ARM Cortex-M', ...
        'CodeInterfacePackaging', 'Nonreusable function', ...
        'DataTypeReplacement', 'CDataTypesFixedWidth', ...
        'CastingMode', 'Standards', ...
        'ParenthesesLevel', 'Maximum', ...
        'GenCodeOnly', 'on', ...
        'GenerateSampleERTMain', 'off', ...
        'GenerateReport', 'off', ...
        'PurelyIntegerCode', 'on', ...
        'SupportNonFinite', 'off', ...
        'SupportComplex', 'off', ...
        'SupportContinuousTime', 'off', ...
        'SupportAbsoluteTime', 'off', ...
        'IncludeMdlTerminateFcn', 'off', ...
        'CombineOutputUpdateFcns', 'on', ...
        'MatFileLogging', 'off', ...
        'SupportVariableSizeSignals', 'off', ...
        'DefaultParameterBehavior', 'Inlined', ...
        'ERTCustomFileBanners', 'on');

    % Aggiunta blocco Stateflow Chart a grafico
    chartBlock = [modelName '/G4_Safety_Chart'];
    add_block('sflib/Chart', chartBlock, ...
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

    % Configurazione Stateflow Chart in linguaggio C intero puro
    rt = sfroot();
    m  = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', modelName);
    ch = m.find('-isa', 'Stateflow.Chart', 'Path', chartBlock);
    ch.ActionLanguage = 'C';

    for i = 1:size(inSpecs, 1)
        d = Stateflow.Data(ch);
        d.Name             = inSpecs{i, 1};
        d.Scope            = 'Input';
        d.DataType         = inSpecs{i, 2};
        d.Props.Array.Size = '1';
    end
    for i = 1:size(outSpecs, 1)
        d = Stateflow.Data(ch);
        d.Name             = outSpecs{i, 1};
        d.Scope            = 'Output';
        d.DataType         = outSpecs{i, 2};
        d.Props.Array.Size = '1';
    end

    % Stati grafici (valori ufficiali da Specifiche_di_progetto.md / rover_params.h)
    % sys_mode: 1=NORMAL (250 mm/s), 2=DEGRADED_L1 (120 mm/s), 3=ESTOP (0 mm/s)
    sNormal = Stateflow.State(ch);
    sNormal.Position    = [60 80 220 110];
    sNormal.LabelString = sprintf('NORMAL\nentry:\nsys_mode = 1;\nvel_limit_mms = 250;');

    sDegraded = Stateflow.State(ch);
    sDegraded.Position    = [480 80 220 110];
    sDegraded.LabelString = sprintf('DEGRADED\nentry:\nsys_mode = 2;\nvel_limit_mms = 120;');

    sEstop = Stateflow.State(ch);
    sEstop.Position    = [270 330 220 110];
    sEstop.LabelString = sprintf('ESTOP\nentry:\nsys_mode = 3;\nvel_limit_mms = 0;');

    % Transizione di default -> NORMAL
    tDef = Stateflow.Transition(ch);
    tDef.Destination        = sNormal;
    tDef.DestinationOClock  = 0;
    tDef.SourceEndpoint     = [170 40];
    tDef.MidPoint           = [170 60];

    % Transizioni da NORMAL (priorita 1: ESTOP critico, priorita 2: DEGRADED L1)
    tN2E = Stateflow.Transition(ch);
    tN2E.Source         = sNormal;
    tN2E.Destination    = sEstop;
    tN2E.LabelString    = '[estop_btn != 0 || dist_front_mm < 750 || temp_dc >= 550 || batt_mv <= 6600]';
    tN2E.ExecutionOrder = 1;

    tN2D = Stateflow.Transition(ch);
    tN2D.Source         = sNormal;
    tN2D.Destination    = sDegraded;
    tN2D.LabelString    = '[temp_dc >= 450 || batt_mv <= 7200]';
    tN2D.ExecutionOrder = 2;

    % Transizioni da DEGRADED (priorita 1: ESTOP critico, priorita 2: NORMAL con isteresi)
    tD2E = Stateflow.Transition(ch);
    tD2E.Source         = sDegraded;
    tD2E.Destination    = sEstop;
    tD2E.LabelString    = '[estop_btn != 0 || dist_front_mm < 750 || temp_dc >= 550 || batt_mv <= 6600]';
    tD2E.ExecutionOrder = 1;

    tD2N = Stateflow.Transition(ch);
    tD2N.Source         = sDegraded;
    tD2N.Destination    = sNormal;
    tD2N.LabelString    = '[temp_dc <= 420 && batt_mv >= 7500]';
    tD2N.ExecutionOrder = 2;

    % Transizioni da ESTOP (rientro solo se condizioni critiche rientrate + isteresi)
    tE2D = Stateflow.Transition(ch);
    tE2D.Source         = sEstop;
    tE2D.Destination    = sDegraded;
    tE2D.LabelString    = '[estop_btn == 0 && dist_front_mm >= 850 && temp_dc < 520 && batt_mv > 6900 && (temp_dc >= 450 || batt_mv <= 7200)]';
    tE2D.ExecutionOrder = 1;

    tE2N = Stateflow.Transition(ch);
    tE2N.Source         = sEstop;
    tE2N.Destination    = sNormal;
    tE2N.LabelString    = '[estop_btn == 0 && dist_front_mm >= 850 && temp_dc < 450 && batt_mv > 7200]';
    tE2N.ExecutionOrder = 2;

    % Collegamento porte Simulink
    for i = 1:size(inSpecs, 1)
        add_line(modelName, [inSpecs{i, 1} '/1'], ['G4_Safety_Chart/' num2str(i)], 'autorouting', 'on');
    end
    for i = 1:size(outSpecs, 1)
        add_line(modelName, ['G4_Safety_Chart/' num2str(i)], [outSpecs{i, 1} '/1'], 'autorouting', 'on');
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
    fprintf(fid, 'Toolchain: MATLAB/Simulink %s + Stateflow Chart + Embedded Coder (ert.tlc)\n', version('-release'));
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

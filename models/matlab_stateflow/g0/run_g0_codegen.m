function run_g0_codegen()
%RUN_G0_CODEGEN Genera il codice C (Embedded Coder) dei modelli del G0.
%   Simula g0_filtro_test con l'ingresso di prova, genera il codice in
%   firmware/stm32_g0/EmbeddedCoder/g0_filtro_test/ con GENERATED_INFO.md e
%   scrive i vettori di riferimento per la verifica SIL in
%   tests/unit/sil_g0_filtro/. Il modello non viene modificato.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

mdlDir = fileparts(mfilename('fullpath'));
repo   = fileparts(fileparts(fileparts(mdlDir)));
ecRoot = fullfile(repo, 'firmware', 'stm32_g0', 'EmbeddedCoder');
silDir = fullfile(repo, 'tests', 'unit', 'sil_g0_filtro');

if ~exist(fullfile(mdlDir, 'g0_filtro_test.slx'), 'file')
    build_g0_filtro_test();
end
if ~exist(silDir, 'dir')
    mkdir(silDir);
end

% Cartella di lavoro temporanea: slprj/ e *_ert_rtw/ fuori dal repository
work = fullfile(tempdir, 'rover_g0_codegen');
if exist(work, 'dir')
    rmdir(work, 's');
end
mkdir(work);
cfg = Simulink.fileGenControl('getConfig');
ripristina = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
Simulink.fileGenControl('set', 'CacheFolder', work, 'CodeGenFolder', work, ...
                        'createDir', true);

[t, u, y] = simula_filtro_test(mdlDir);
genera_modello(mdlDir, work, ecRoot, 'g0_filtro_test');
scrivi_vettori(fullfile(silDir, 'sil_vectors.h'), t, u, y);

fprintf('Codice in %s, vettori SIL in %s\n', ecRoot, silDir);
end

function [t, u, y] = simula_filtro_test(mdlDir)
% Ingresso di prova (2 s): gradini a 0.5, 1.5 (oltre il limite), -0.8 e rampa.
mdl = 'g0_filtro_test';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));

t = (0:Ts:2)';
u = single(zeros(size(t)));
u(t >= 0.10) = 0.5;
u(t >= 0.60) = 1.5;
u(t >= 1.10) = -0.8;
r = t >= 1.50;
u(r) = single(-0.8 + 2 * (t(r) - 1.50));

in  = Simulink.SimulationInput(mdl);
in  = in.setExternalInput(timeseries(u, t));
in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                           'SaveOutput', 'on', 'SaveFormat', 'Array');
out = sim(in);
y   = single(out.yout);
close_system(mdl, 0);
end

function genera_modello(mdlDir, work, ecRoot, mdl)
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts   = str2double(get_param(mdl, 'FixedStep'));
lang = get_param(mdl, 'TargetLangStandard');
slbuild(mdl);

src = fullfile(work, [mdl '_ert_rtw']);
dst = fullfile(ecRoot, mdl);
if exist(dst, 'dir')
    rmdir(dst, 's');
end
mkdir(dst);

files  = [dir(fullfile(src, '*.c')); dir(fullfile(src, '*.h'))];
copied = {};
for k = 1:numel(files)
    if ~strcmp(files(k).name, 'ert_main.c')
        copyfile(fullfile(src, files(k).name), dst);
        copied{end + 1} = files(k).name; %#ok<AGROW>
    end
end

ec = ver('embeddedcoder');
fid = fopen(fullfile(dst, 'GENERATED_INFO.md'), 'w');
fprintf(fid, '# Codice C generato – %s\n\n', mdl);
fprintf(fid, '- **Modello sorgente:** `models/matlab_stateflow/g0/%s.slx`\n', mdl);
fprintf(fid, '- **Script di rigenerazione:** `models/matlab_stateflow/g0/run_g0_codegen.m`\n');
fprintf(fid, '- **Strumento:** MATLAB %s + %s %s %s\n', ...
        version, ec(1).Name, ec(1).Version, ec(1).Release);
fprintf(fid, ['- **Configurazione:** `ert.tlc`, `ARM Cortex-M`, `%s`, ' ...
              '`single` (float32), passo fisso `%.3f s`, `SupportNonFinite=off`, ' ...
              '`SupportAbsoluteTime=off`, `MatFileLogging=off`\n'], lang, Ts);
fprintf(fid, '- **Data di generazione:** %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
fprintf(fid, '- **File generati:** %s\n\n', strjoin(sort(copied), ', '));
fprintf(fid, 'I file `.c`/`.h` di questa cartella non si modificano a mano: si cambia il modello e si rigenera.\n');
fclose(fid);

close_system(mdl, 0);
end

function scrivi_vettori(file, t, u, y)
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_filtro_test.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#define SIL_FILTRO_LEN (%dU)\n\n', numel(t));
fprintf(fid, 'typedef struct {\n    float u;\n    float exp_y;\n} sil_filtro_sample_t;\n\n');
fprintf(fid, 'static const sil_filtro_sample_t SIL_FILTRO_VECTORS[SIL_FILTRO_LEN] = {\n');
for k = 1:numel(t)
    fprintf(fid, '    { %s, %s },\n', letterale_float(u(k)), letterale_float(y(k)));
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function s = letterale_float(x)
% Costante float C con il valore esatto del single (es. 0.5F, -0.800000012F).
s = sprintf('%.9g', double(x));
if ~any(s == '.') && ~any(s == 'e')
    s = [s '.0'];
end
s = [s 'F'];
end

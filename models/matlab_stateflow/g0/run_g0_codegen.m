function run_g0_codegen()
%RUN_G0_CODEGEN Genera il codice C (Embedded Coder) dei modelli del G0.
%   Per ogni modello simula gli ingressi di prova, genera il codice in
%   firmware/stm32_g0/EmbeddedCoder/<modello>/ con GENERATED_INFO.md e scrive
%   i vettori di riferimento per la verifica SIL in tests/unit/:
%     g0_filtro_test    -> sil_g0_filtro/
%     g0_deadline_check -> sil_g0_deadline/
%   I modelli non vengono modificati.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

mdlDir = fileparts(mfilename('fullpath'));
repo   = fileparts(fileparts(fileparts(mdlDir)));
ecRoot = fullfile(repo, 'firmware', 'stm32_g0', 'EmbeddedCoder');
silDir = fullfile(repo, 'tests', 'unit', 'sil_g0_filtro');
dlDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_deadline');

if ~exist(fullfile(mdlDir, 'g0_filtro_test.slx'), 'file')
    build_g0_filtro_test();
end
if ~exist(fullfile(mdlDir, 'g0_deadline_check.slx'), 'file')
    build_g0_deadline_check();
end
if ~exist(silDir, 'dir')
    mkdir(silDir);
end
if ~exist(dlDir, 'dir')
    mkdir(dlDir);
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

casi = simula_deadline_check(mdlDir);
genera_modello(mdlDir, work, ecRoot, 'g0_deadline_check');
scrivi_vettori_deadline(fullfile(dlDir, 'sil_vectors.h'), casi);

fprintf('Codice in %s, vettori SIL in %s e %s\n', ecRoot, silDir, dlDir);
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
pack = get_param(mdl, 'CodeInterfacePackaging');
tipo = get_param(mdl, 'DefaultUnderspecifiedDataType');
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
              'tipo predefinito `%s`, passo fisso `%.3f s`, `%s`, `SupportNonFinite=off`, ' ...
              '`SupportAbsoluteTime=off`, `MatFileLogging=off`\n'], lang, tipo, Ts, pack);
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

function casi = simula_deadline_check(mdlDir)
% Due sequenze di job (late = deadline mancata) con soglie diverse; nel test
% SIL girano alternate su due istanze per provare che il codice è rientrante.
mdl = 'g0_deadline_check';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));

late = { logical([0 1 1 0 1 1 0 0 1 0 1 1 1 0 0 1 1 1 0 0]'), ...
         logical([1 1 0 1 0 0 1 1 0 0 1 0 1 0 0 0 0 0 0 0]') };
soglia = [3 2];

casi = struct('late', {}, 'max_miss', {}, 'fail', {}, 'n_miss', {});
for c = 1:numel(late)
    t  = (0:numel(late{c}) - 1)' * Ts;
    mm = uint8(soglia(c) * ones(size(t)));
    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(late{c}, t), 'late');
    ds = ds.addElement(timeseries(mm, t), 'max_miss');
    in  = Simulink.SimulationInput(mdl);
    in  = in.setExternalInput(ds);
    in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                               'SaveOutput', 'on', 'SaveFormat', 'Dataset');
    out = sim(in);
    casi(c).late     = late{c};
    casi(c).max_miss = mm;
    casi(c).fail     = logical(out.yout.getElement(1).Values.Data);
    casi(c).n_miss   = uint8(out.yout.getElement(2).Values.Data);
end
close_system(mdl, 0);
end

function scrivi_vettori_deadline(file, casi)
n = numel(casi(1).late);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_deadline_check.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_DEADLINE_CASES (%dU)\n', numel(casi));
fprintf(fid, '#define SIL_DEADLINE_LEN   (%dU)\n\n', n);
fprintf(fid, 'typedef struct {\n    bool late;\n    uint8_t max_miss;\n    bool exp_fail;\n    uint8_t exp_n_miss;\n} sil_deadline_sample_t;\n\n');
fprintf(fid, 'static const sil_deadline_sample_t SIL_DEADLINE_VECTORS[SIL_DEADLINE_CASES][SIL_DEADLINE_LEN] = {\n');
for c = 1:numel(casi)
    fprintf(fid, '    {\n');
    for k = 1:n
        fprintf(fid, '        { %s, %uU, %s, %uU },\n', bool_c(casi(c).late(k)), ...
                casi(c).max_miss(k), bool_c(casi(c).fail(k)), casi(c).n_miss(k));
    end
    fprintf(fid, '    },\n');
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function s = bool_c(b)
if b
    s = 'true';
else
    s = 'false';
end
end

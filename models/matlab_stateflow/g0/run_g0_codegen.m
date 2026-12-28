function run_g0_codegen(solo)
%RUN_G0_CODEGEN Genera il codice C (Embedded Coder) dei modelli del G0.
%   Per ogni modello simula gli ingressi di prova, genera il codice in
%   firmware/stm32_g0/EmbeddedCoder/<modello>/ con GENERATED_INFO.md e scrive
%   i vettori di riferimento per la verifica SIL in tests/unit/:
%     g0_filtro_test    -> sil_g0_filtro/
%     g0_deadline_check -> sil_g0_deadline/
%     g0_motor_driver   -> sil_g0_motor_driver/
%     g0_imu            -> sil_g0_imu/
%     g0_ident_seq      -> sil_g0_ident_seq/
%     g0_comandi        -> sil_g0_comandi/
%     g0_motor_ctrl     -> sil_g0_motor_ctrl/
%     g0_fdir           -> sil_g0_fdir/
%   I modelli non vengono modificati.
%   RUN_G0_CODEGEN('g0_motor_ctrl') rigenera solo il modello indicato.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    solo = '';
end
fare = @(m) isempty(solo) || strcmp(solo, m);

mdlDir = fileparts(mfilename('fullpath'));
repo   = fileparts(fileparts(fileparts(mdlDir)));
ecRoot = fullfile(repo, 'firmware', 'stm32_g0', 'EmbeddedCoder');
silDir = fullfile(repo, 'tests', 'unit', 'sil_g0_filtro');
dlDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_deadline');
mdDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_motor_driver');
imDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_imu');
isDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_ident_seq');
cmDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_comandi');
mcDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_motor_ctrl');
fdDir  = fullfile(repo, 'tests', 'unit', 'sil_g0_fdir');

if ~exist(fullfile(mdlDir, 'g0_filtro_test.slx'), 'file')
    build_g0_filtro_test();
end
if ~exist(fullfile(mdlDir, 'g0_deadline_check.slx'), 'file')
    build_g0_deadline_check();
end
if ~exist(fullfile(mdlDir, 'g0_motor_driver.slx'), 'file')
    build_g0_motor_driver();
end
if ~exist(fullfile(mdlDir, 'g0_imu.slx'), 'file')
    build_g0_imu();
end
if ~exist(fullfile(mdlDir, 'g0_ident_seq.slx'), 'file')
    build_g0_ident_seq();
end
if ~exist(fullfile(mdlDir, 'g0_comandi.slx'), 'file')
    build_g0_comandi();
end
if ~exist(fullfile(mdlDir, 'g0_motor_ctrl.slx'), 'file')
    build_g0_motor_ctrl();
end
if ~exist(silDir, 'dir')
    mkdir(silDir);
end
if ~exist(dlDir, 'dir')
    mkdir(dlDir);
end
if ~exist(mdDir, 'dir')
    mkdir(mdDir);
end
if ~exist(imDir, 'dir')
    mkdir(imDir);
end
if ~exist(isDir, 'dir')
    mkdir(isDir);
end
if ~exist(cmDir, 'dir')
    mkdir(cmDir);
end
if ~exist(mcDir, 'dir')
    mkdir(mcDir);
end
if ~exist(fdDir, 'dir')
    mkdir(fdDir);
end
if ~exist(fullfile(mdlDir, 'g0_fdir.slx'), 'file')
    build_g0_fdir();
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

if fare('g0_filtro_test')
    [t, u, y] = simula_filtro_test(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_filtro_test');
    scrivi_vettori(fullfile(silDir, 'sil_vectors.h'), t, u, y);
end
if fare('g0_deadline_check')
    casi = simula_deadline_check(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_deadline_check');
    scrivi_vettori_deadline(fullfile(dlDir, 'sil_vectors.h'), casi);
end
if fare('g0_motor_driver')
    [um, ym] = simula_motor_driver(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_motor_driver');
    scrivi_vettori_motor_driver(fullfile(mdDir, 'sil_vectors.h'), um, ym);
end
if fare('g0_imu')
    [ui, yi] = simula_imu(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_imu');
    scrivi_vettori_imu(fullfile(imDir, 'sil_vectors.h'), ui, yi);
end
if fare('g0_ident_seq')
    [us, ys] = simula_ident_seq(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_ident_seq');
    scrivi_vettori_ident_seq(fullfile(isDir, 'sil_vectors.h'), us, ys);
end
if fare('g0_comandi')
    [uc, yc] = simula_comandi(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_comandi');
    scrivi_vettori_comandi(fullfile(cmDir, 'sil_vectors.h'), uc, yc);
end
if fare('g0_motor_ctrl')
    [uc, yc] = simula_motor_ctrl(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_motor_ctrl');
    scrivi_vettori_motor_ctrl(fullfile(mcDir, 'sil_vectors.h'), uc, yc);
end
if fare('g0_fdir')
    casi = simula_fdir(mdlDir);
    genera_modello(mdlDir, work, ecRoot, 'g0_fdir');
    scrivi_vettori_fdir(fullfile(fdDir, 'sil_vectors.h'), casi);
end

fprintf('Codice in %s, vettori SIL in %s\n', ecRoot, fullfile(repo, 'tests', 'unit'));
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
              '`SupportAbsoluteTime=off`, `MatFileLogging=off`, `CastingMode=%s`, `ParenthesesLevel=%s`\n'], ...
        lang, tipo, Ts, pack, get_param(mdl, 'CastingMode'), get_param(mdl, 'ParenthesesLevel'));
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

function [u, y] = simula_motor_driver(mdlDir)
% Sequenza di prova (400 periodi): driver spento con duty non nullo, avvio,
% duty oltre i limiti, sotto la soglia di zero e nei due versi, spegnimento e
% riaccensione; encoder lenti e veloci, con il giro del contatore nei due versi;
% contatore dei comandi fermo dal periodo 170: duty a zero dopo 250 ms; duty fuori
% da [-1, 1]: motore fermo (il NaN si prova nel test C, Simulink non lo accetta
% come ingresso). Canale A modulato, con il limite legato alla velocità in
% frenata e inversione (periodi 75..99) e da ferma (dal periodo 160), tranne nei
% periodi 100..159 con il PWM normale nei due versi. Dal periodo 300 comandi di
% nuovo validi e partenze da ferma nei due versi con salto_a a 0,4, 0,45 e 0,5 e
% con due valori non validi, che valgono 0,4.
mdl = 'g0_motor_driver';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));
n  = 400;
t  = (0:n - 1)' * Ts;
k  = (0:n - 1)';

u.enable = (k >= 5 & k < 110) | k >= 120;
u.duty_r = single(0.5 * ones(n, 1));
u.duty_r(k >= 20) = 1.5;
u.duty_r(k >= 35) = -0.3;
u.duty_r(k >= 50) = 0.005;
u.duty_r(k >= 60) = -1.2;
u.duty_r(k >= 75) = 0.02;
u.duty_r(k >= 90) = single(min(-0.9 + 0.02 * (k(k >= 90) - 90), 0.6));
u.duty_r(k >= 300) = single(0.6 - 1.2 * mod(floor(k(k >= 300) / 10), 2));
u.duty_l = single(-0.4 * ones(n, 1));
u.duty_l(k >= 25) = -2.0;
u.duty_l(k >= 40) = 0.7;
u.duty_l(k >= 55) = -0.009;
u.duty_l(k >= 65) = 1.0;
u.duty_l(k >= 80) = single(max(0.8 - 0.025 * (k(k >= 80) - 80), -0.6));

% Passi dei contatori: lenti (0..3), veloci, inversione; avanti = conteggi che scendono
pr = -mod(k, 4);
pr(k >= 60) = -15;
pr(k >= 100) = 7;
pr(k >= 140) = 0;
pl = 12 * ones(n, 1);
pl(k >= 50) = 1;
pl(k >= 70) = -40;
pl(k >= 130) = -(mod(k(k >= 130), 3) == 0);
u.enc_r = uint16(mod(20 + cumsum(pr), 65536));
u.enc_l = uint16(mod(65500 + cumsum(pl), 65536));
u.cmd_seq = uint16(mod(min(k, 170) + max(k - 299, 0) + 65530, 65536));
u.a_modulato = ~(k >= 100 & k < 160);
u.salto_a = single(0.4 * ones(n, 1));
u.salto_a(k >= 320) = 0.45;
u.salto_a(k >= 340) = 0.5;
u.salto_a(k >= 360) = 0.7;
u.salto_a(k >= 380) = -1;

ds = Simulink.SimulationData.Dataset;
nomi = {'enable', 'duty_r', 'duty_l', 'enc_r', 'enc_l', 'cmd_seq', 'a_modulato', 'salto_a'};
for i = 1:numel(nomi)
    ds = ds.addElement(timeseries(u.(nomi{i}), t), nomi{i});
end
in  = Simulink.SimulationInput(mdl);
in  = in.setExternalInput(ds);
in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                           'SaveOutput', 'on', 'SaveFormat', 'Dataset');
out = sim(in);
uscite = {'stby', 'ref', 'ccr_a', 'ccr_ph_a', 'mod_a', 'ph_a', 'ccr_b', 'ph_b', ...
          'ticks_r', 'ticks_l', 'vel_r', 'vel_l'};
for i = 1:numel(uscite)
    y.(uscite{i}) = out.yout.getElement(i).Values.Data;
end
close_system(mdl, 0);
end

function scrivi_vettori_motor_driver(file, u, y)
n = numel(u.enable);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_motor_driver.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_MOTOR_LEN (%dU)\n\n', n);
fprintf(fid, ['typedef struct {\n    bool enable;\n    float duty_r;\n    float duty_l;\n' ...
              '    uint16_t enc_r;\n    uint16_t enc_l;\n    uint16_t cmd_seq;\n    bool a_modulato;\n    float salto_a;\n' ...
              '    bool stby;\n    bool ref;\n    uint16_t ccr_a;\n    uint16_t ccr_ph_a;\n' ...
              '    bool mod_a;\n    bool ph_a;\n    uint16_t ccr_b;\n    bool ph_b;\n' ...
              '    int16_t ticks_r;\n    int16_t ticks_l;\n    float vel_r;\n    float vel_l;\n' ...
              '} sil_motor_sample_t;\n\n']);
fprintf(fid, 'static const sil_motor_sample_t SIL_MOTOR_VECTORS[SIL_MOTOR_LEN] = {\n');
for k = 1:n
    fprintf(fid, '    { %s, %s, %s, %uU, %uU, %uU, %s, %s, %s, %s, %uU, %uU, %s, %s, %uU, %s, %d, %d, %s, %s },\n', ...
            bool_c(u.enable(k)), letterale_float(u.duty_r(k)), letterale_float(u.duty_l(k)), ...
            u.enc_r(k), u.enc_l(k), u.cmd_seq(k), bool_c(u.a_modulato(k)), letterale_float(u.salto_a(k)), ...
            bool_c(y.stby(k)), bool_c(y.ref(k)), ...
            y.ccr_a(k), y.ccr_ph_a(k), bool_c(y.mod_a(k)), bool_c(y.ph_a(k)), ...
            y.ccr_b(k), bool_c(y.ph_b(k)), ...
            y.ticks_r(k), y.ticks_l(k), letterale_float(y.vel_r(k)), letterale_float(y.vel_l(k)));
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function [u, y] = simula_imu(mdlDir)
% Sequenza di prova (150 letture): dati con rumore, 3 letture fallite (nessun
% guasto), 7 letture fallite (guasto alla quinta), dati bloccati per 30
% letture (guasto alla venticinquesima), poi di nuovo dati buoni.
mdl = 'g0_imu';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));
n  = 150;
t  = (0:n - 1)' * Ts;
k  = (0:n - 1)';

rumore = mod(k * 7, 5) - 2;
u.acc_raw = int16([120 + rumore, -80 - rumore, 16390 + 3 * rumore]);
u.gyr_raw = int16([5 + rumore, -3 + mod(k, 3), 2 * rumore + 400 * (k >= 120)]);
u.acc_raw(81:111, :) = repmat(u.acc_raw(81, :), 31, 1);
u.gyr_raw(81:111, :) = repmat(u.gyr_raw(81, :), 31, 1);
u.nuovo = true(n, 1);
u.nuovo(31:33) = false;
u.nuovo(51:57) = false;

ds = Simulink.SimulationData.Dataset;
ds = ds.addElement(timeseries(u.acc_raw, t), 'acc_raw');
ds = ds.addElement(timeseries(u.gyr_raw, t), 'gyr_raw');
ds = ds.addElement(timeseries(u.nuovo, t), 'nuovo');
in  = Simulink.SimulationInput(mdl);
in  = in.setExternalInput(ds);
in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                           'SaveOutput', 'on', 'SaveFormat', 'Dataset');
out = sim(in);
y.acc    = squeeze(out.yout.getElement(1).Values.Data);
y.gyr    = squeeze(out.yout.getElement(2).Values.Data);
y.guasto = logical(out.yout.getElement(3).Values.Data);
if size(y.acc, 1) ~= n
    y.acc = y.acc';
    y.gyr = y.gyr';
end
close_system(mdl, 0);
end

function scrivi_vettori_imu(file, u, y)
n = numel(u.nuovo);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_imu.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_IMU_LEN (%dU)\n\n', n);
fprintf(fid, ['typedef struct {\n    int16_t acc_raw[3];\n    int16_t gyr_raw[3];\n    bool nuovo;\n' ...
              '    float acc[3];\n    float gyr[3];\n    bool guasto;\n} sil_imu_sample_t;\n\n']);
fprintf(fid, 'static const sil_imu_sample_t SIL_IMU_VECTORS[SIL_IMU_LEN] = {\n');
for k = 1:n
    fprintf(fid, '    { { %d, %d, %d }, { %d, %d, %d }, %s, { %s, %s, %s }, { %s, %s, %s }, %s },\n', ...
            u.acc_raw(k, :), u.gyr_raw(k, :), bool_c(u.nuovo(k)), ...
            letterale_float(y.acc(k, 1)), letterale_float(y.acc(k, 2)), letterale_float(y.acc(k, 3)), ...
            letterale_float(y.gyr(k, 1)), letterale_float(y.gyr(k, 2)), letterale_float(y.gyr(k, 3)), ...
            bool_c(y.guasto(k)));
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function [u, y] = simula_comandi(mdlDir)
% Sequenza di prova (400 periodi): attesa, comandi ogni 2 periodi, una pausa di
% 24 periodi (non scade) e una più lunga (scade), ripresa, stop ripetuto ogni 5
% periodi con comandi presenti, ripresa dopo 25 periodi senza stop, stop singolo
% seguito da silenzio, stop da scaduto e insieme a un comando; frenate di
% emergenza che finiscono prima e dopo che il rover è fermo.
mdl = 'g0_comandi';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));
n  = 400;
t  = (0:n - 1)' * Ts;
k  = (0:n - 1)';

pari = mod(k, 2) == 0;
u.cmd_nuovo = pari & ((k >= 10 & k <= 40) | (k >= 64 & k <= 80) | (k >= 120 & k < 230) | ...
                      (k >= 290 & k <= 300) | k >= 340);
u.v_cmd     = int16(mod(k * 13, 501) - 250);
u.omega_cmd = int16(2000 - mod(k * 37, 4001));
u.freno_cmd = uint8(mod(floor(k / 7), 3));
u.estop_nuovo = (k >= 150 & k <= 180 & mod(k, 5) == 0) | k == 230 | k == 330 | k == 380;
u.fermo = mod(k, 23) >= 18;

ds = Simulink.SimulationData.Dataset;
nomi = {'cmd_nuovo', 'v_cmd', 'omega_cmd', 'freno_cmd', 'estop_nuovo', 'fermo'};
for i = 1:numel(nomi)
    ds = ds.addElement(timeseries(u.(nomi{i}), t), nomi{i});
end
in  = Simulink.SimulationInput(mdl);
in  = in.setExternalInput(ds);
in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                           'SaveOutput', 'on', 'SaveFormat', 'Dataset');
out = sim(in);
uscite = {'stato', 'v_rif', 'omega_rif', 'freno_rif'};
for i = 1:numel(uscite)
    y.(uscite{i}) = out.yout.getElement(i).Values.Data;
end
close_system(mdl, 0);
end

function scrivi_vettori_comandi(file, u, y)
n = numel(u.cmd_nuovo);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_comandi.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_COMANDI_LEN (%dU)\n\n', n);
fprintf(fid, ['typedef struct {\n    bool cmd_nuovo;\n    int16_t v_cmd;\n    int16_t omega_cmd;\n' ...
              '    uint8_t freno_cmd;\n    bool estop_nuovo;\n    bool fermo;\n    uint8_t stato;\n    int16_t v_rif;\n' ...
              '    int16_t omega_rif;\n    uint8_t freno_rif;\n} sil_comandi_sample_t;\n\n']);
fprintf(fid, 'static const sil_comandi_sample_t SIL_COMANDI_VECTORS[SIL_COMANDI_LEN] = {\n');
for k = 1:n
    fprintf(fid, '    { %s, %d, %d, %uU, %s, %s, %uU, %d, %d, %uU },\n', ...
            bool_c(u.cmd_nuovo(k)), u.v_cmd(k), u.omega_cmd(k), u.freno_cmd(k), ...
            bool_c(u.estop_nuovo(k)), bool_c(u.fermo(k)), y.stato(k), y.v_rif(k), y.omega_rif(k), y.freno_rif(k));
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function [u, y] = simula_ident_seq(mdlDir)
% Prove in ordine: SW2 premuto già all'accensione (ignorato), una pressione con
% rimbalzi -> prova 1, due pressioni -> prova 2 (con pressioni ignorate durante la
% corsa), prova 3 dal debugger, prova 2 interrotta da ferma, quattro pressioni
% (annullate) e una quinta prima dei 2 s (ignorata), ferma insieme alla richiesta,
% numero di prova non valido, prove da 4 a 9 complete, poi con pulsante_ctrl una
% pressione -> prova 4, due -> prova 5, tre -> nessuna; prova 4 da
% SW2 interrotta, una pressione durante ferma (ignorata), prova 6 interrotta.
mdl = 'g0_ident_seq';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));
n  = 27400;
t  = (0:n - 1)' * Ts;
k  = (0:n - 1)';

tra = @(a, b) k >= a & k < b;
u.sw2 = tra(0, 20) | tra(50, 52) | tra(54, 57) | tra(60, 80) | ...
        tra(2400, 2420) | tra(2450, 2470) | tra(3000, 3030) | ...
        tra(7000, 7010) | tra(7030, 7040) | tra(7060, 7070) | tra(7090, 7100) | tra(7250, 7260) | ...
        tra(20700, 20710) | tra(22900, 22910) | tra(22930, 22940) | ...
        tra(25100, 25110) | tra(25130, 25140) | tra(25160, 25170) | ...
        tra(25700, 25710) | tra(26450, 26460);
u.abilita   = ~tra(2700, 4700);
u.prova_dbg = uint8(3 * tra(4800, 4810) + 2 * tra(6800, 6810) + tra(7400, 7410) + 12 * tra(7500, 7510) + ...
                    4 * tra(8000, 8010) + 5 * tra(10100, 10110) + 6 * tra(12300, 12310) + 7 * tra(14400, 14410) + ...
                    8 * tra(16500, 16510) + 9 * tra(18600, 18610) + 6 * tra(26900, 26910));
u.ferma     = tra(6900, 6950) | tra(7395, 7420) | tra(26200, 26250) | tra(26400, 26800) | ...
              tra(27000, 27020);
u.pulsante_ctrl = k >= 20650;

ds = Simulink.SimulationData.Dataset;
ingressi = {'sw2', 'abilita', 'prova_dbg', 'ferma', 'pulsante_ctrl'};
for i = 1:numel(ingressi)
    ds = ds.addElement(timeseries(u.(ingressi{i}), t), ingressi{i});
end
in  = Simulink.SimulationInput(mdl);
in  = in.setExternalInput(ds);
in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                           'SaveOutput', 'on', 'SaveFormat', 'Dataset');
out = sim(in);
uscite = {'duty_r', 'duty_l', 'registra', 'livello', 'fine', 'prova', 'livelli', 'periodi', 'pressioni', ...
          'v_rif', 'omega_rif', 'freno_rif'};
for i = 1:numel(uscite)
    y.(uscite{i}) = squeeze(out.yout.getElement(i).Values.Data);
end
close_system(mdl, 0);
end

function scrivi_vettori_ident_seq(file, u, y)
% Una riga per ogni gruppo di periodi consecutivi con ingressi e uscite uguali
n = numel(u.sw2);
tutto = [double(u.sw2), double(u.abilita), double(u.prova_dbg), double(u.ferma), double(u.pulsante_ctrl), ...
         double(y.duty_r), double(y.duty_l), double(y.registra), double(y.livello), ...
         double(y.fine), double(y.prova), double(y.livelli), double(y.periodi), double(y.pressioni), ...
         double(y.v_rif), double(y.omega_rif), double(y.freno_rif)];
inizi = find([true; any(diff(tutto, 1, 1) ~= 0, 2)]);
volte = diff([inizi; n + 1]);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_ident_seq.\n');
fprintf(fid, ' *        Ogni riga vale per "volte" periodi consecutivi.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_SEQ_RIGHE   (%dU)\n#define SIL_SEQ_PERIODI (%dU)\n\n', numel(inizi), n);
fprintf(fid, ['typedef struct {\n    uint16_t volte;\n    bool sw2;\n    bool abilita;\n    uint8_t prova_dbg;\n' ...
              '    bool ferma;\n    bool pulsante_ctrl;\n    float duty_r;\n    float duty_l;\n    bool registra;\n    uint8_t livello;\n' ...
              '    bool fine;\n    uint8_t prova;\n    uint8_t livelli;\n    uint16_t periodi;\n' ...
              '    uint8_t pressioni;\n    float v_rif;\n    float omega_rif;\n    uint8_t freno_rif;\n} sil_seq_sample_t;\n\n']);
fprintf(fid, 'static const sil_seq_sample_t SIL_SEQ_VECTORS[SIL_SEQ_RIGHE] = {\n');
for i = 1:numel(inizi)
    k = inizi(i);
    fprintf(fid, '    { %dU, %s, %s, %uU, %s, %s, %s, %s, %s, %uU, %s, %uU, %uU, %uU, %uU, %s, %s, %uU },\n', volte(i), ...
            bool_c(u.sw2(k)), bool_c(u.abilita(k)), u.prova_dbg(k), bool_c(u.ferma(k)), bool_c(u.pulsante_ctrl(k)), ...
            letterale_float(y.duty_r(k)), letterale_float(y.duty_l(k)), ...
            bool_c(y.registra(k)), y.livello(k), bool_c(y.fine(k)), ...
            y.prova(k), y.livelli(k), y.periodi(k), y.pressioni(k), ...
            letterale_float(y.v_rif(k)), letterale_float(y.omega_rif(k)), y.freno_rif(k));
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function [u, y] = simula_motor_ctrl(mdlDir)
% Sequenza di prova (900 periodi) ad anello aperto, con la velocità misurata
% imposta: partenza da ferma e stacco, inseguimento con errore nei due versi,
% saturazione e rientro, limite di velocità in curva, riferimento sotto la soglia,
% inversione in moto, ruota destra bloccata e sblocco, controllo spento e riacceso.
mdl = 'g0_motor_ctrl';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));
n  = 900;
t  = (0:n - 1)' * Ts;
k  = (0:n - 1)';

rampa = @(da, a, k0, passi) da + (a - da) * min(max((k - k0) / passi, 0), 1);
u.attivo  = k >= 5 & ~(k >= 700 & k < 720);
rr = rampa(0, 4, 10, 30) + rampa(0, 4, 200, 20) - rampa(0, 7.7, 300, 30) ...
     - rampa(0, 4.3, 350, 60) + rampa(0, 4, 500, 20) + rampa(0, 3, 640, 20);
rl = rampa(0, 3, 10, 30) - rampa(0, 1, 200, 20) - rampa(0, 1.7, 300, 30) ...
     + rampa(0, 5, 350, 60) - rampa(0, 9, 500, 40) + rampa(0, 3.7, 600, 40);
u.w_rif_r = single(rr);
u.w_rif_l = single(rl);
cont = 1092 / (2 * pi);
vr = cont * [zeros(4, 1); u.w_rif_r(1:end - 4)] .* (1 + 0.1 * sin(k / 9));
vl = cont * [zeros(6, 1); u.w_rif_l(1:end - 6)] .* (1 + 0.1 * cos(k / 7));
vr(k < 25) = 0;
vl(k < 30) = 0;
vr(k >= 220 & k < 290) = 500;      % sotto il riferimento: il duty satura
vr(k >= 500 & k < 640) = 0;        % ruota destra bloccata
u.vel_r = single(round(vr / 10) * 10);
u.vel_l = single(round(vl / 10) * 10);
u.esame_r = k >= 510 & k < 525;    % sospende il conteggio della ruota ferma
u.esame_l = k >= 100 & k < 110;    % ruota in moto: nessun effetto

ds = Simulink.SimulationData.Dataset;
nomi = {'attivo', 'w_rif_r', 'w_rif_l', 'vel_r', 'vel_l', 'esame_r', 'esame_l'};
for i = 1:numel(nomi)
    ds = ds.addElement(timeseries(u.(nomi{i}), t), nomi{i});
end
in  = Simulink.SimulationInput(mdl);
in  = in.setExternalInput(ds);
in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                           'SaveOutput', 'on', 'SaveFormat', 'Dataset');
out = sim(in);
uscite = {'duty_r', 'duty_l', 'saturo_r', 'saturo_l', 'bloccata_r', 'bloccata_l'};
for i = 1:numel(uscite)
    y.(uscite{i}) = squeeze(out.yout.getElement(i).Values.Data);
end
close_system(mdl, 0);
end

function scrivi_vettori_motor_ctrl(file, u, y)
n = numel(u.attivo);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_motor_ctrl.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_CTRL_LEN (%dU)\n\n', n);
fprintf(fid, ['typedef struct {\n    bool attivo;\n    float w_rif_r;\n    float w_rif_l;\n' ...
              '    float vel_r;\n    float vel_l;\n    bool esame_r;\n    bool esame_l;\n    float duty_r;\n    float duty_l;\n' ...
              '    bool saturo_r;\n    bool saturo_l;\n    bool bloccata_r;\n    bool bloccata_l;\n' ...
              '} sil_ctrl_sample_t;\n\n']);
fprintf(fid, 'static const sil_ctrl_sample_t SIL_CTRL_VECTORS[SIL_CTRL_LEN] = {\n');
for k = 1:n
    fprintf(fid, '    { %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s },\n', bool_c(u.attivo(k)), ...
            letterale_float(u.w_rif_r(k)), letterale_float(u.w_rif_l(k)), ...
            letterale_float(u.vel_r(k)), letterale_float(u.vel_l(k)), ...
            bool_c(u.esame_r(k)), bool_c(u.esame_l(k)), ...
            letterale_float(y.duty_r(k)), letterale_float(y.duty_l(k)), ...
            bool_c(y.saturo_r(k)), bool_c(y.saturo_l(k)), ...
            bool_c(y.bloccata_r(k)), bool_c(y.bloccata_l(k)));
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function casi = simula_fdir(mdlDir)
% Cinque sequenze, ognuna dallo stato iniziale:
%   1 disturbi brevi su linea, tensione e IMU, poi guasto del driver;
%   2 tensione assente all'accensione, regolare, bassa, rientro, alta, lettura a zero;
%   3 encoder destro guasto in marcia, limite di velocità, poi anche IMU guasta;
%   4 encoder sinistro guasto ruotando sul posto, poi marcia indietro;
%   5 ruota davvero ferma, tutte e due ferme, riferimento basso, IMU guasta: nessun
%     guasto degli encoder; ruote bloccate riportate nei bit.
mdl = 'g0_fdir';
load_system(fullfile(mdlDir, [mdl '.slx']));
Ts = str2double(get_param(mdl, 'FixedStep'));
n  = 1200;
t  = (0:n - 1)' * Ts;
k  = (0:n - 1)';
tra = @(a, b) k >= a & k < b;
cr  = 1092 / (2 * pi);                  % conteggi per radiante della ruota
cg  = 0.135 / (2 * pi * 0.0325 / 1092); % conteggi/s tra le ruote per 1 rad/s

base.stby       = k >= 2;
base.linea_alta = true(n, 1);
base.vbatt_mv   = uint16(5900 + 20 * mod(k, 7));
base.imu_guasta = false(n, 1);
base.gyro_z     = single(0.01 * sin(k / 5));
base.w_rif_r    = single(4 * min(max((k - 20) / 40, 0), 1));
base.w_rif_l    = base.w_rif_r;
base.vel_r      = single(round(cr * double(base.w_rif_r) + 10 * sin(k / 9)));
base.vel_l      = single(round(cr * double(base.w_rif_l) + 10 * cos(k / 7)));
base.bloccata_r = false(n, 1);
base.bloccata_l = false(n, 1);
base.v_cmd      = single(0.13 * ones(n, 1));
base.omega_cmd  = single(0.5 * sin(k / 50));

u = repmat(base, 5, 1);
u(1).linea_alta = ~(tra(0, 12) | tra(100, 114) | (tra(300, 500) & mod(k, 4) == 0) | (k >= 700 & mod(k, 2) == 0));
u(1).vbatt_mv(tra(200, 249)) = 3000;
u(1).imu_guasta = tra(260, 270);
u(1).stby = u(1).stby & ~tra(550, 560) & k < 1000;

u(2).vbatt_mv(tra(0, 150))    = 0;
u(2).vbatt_mv(tra(300, 420))  = 3999;
u(2).vbatt_mv(tra(420, 500))  = 4400;
u(2).vbatt_mv(tra(850, 910))  = 7001;
u(2).vbatt_mv(k >= 1150)      = 0;
u(2).linea_alta = ~tra(300, 420);

u(3).vel_r(k >= 200) = 0;
u(3).imu_guasta = k >= 900 & k < 1000;

verso = 1 - 2 * (k >= 600);
u(4).w_rif_r = single(3 * ones(n, 1) .* verso);
u(4).w_rif_l = single(-3 * ones(n, 1));
u(4).vel_r   = single(round(cr * 3 * verso));
u(4).vel_l   = single(-round(cr * 3) * (k < 100));
u(4).gyro_z  = single((double(u(4).vel_r) + round(cr * 3)) / cg);
u(4).v_cmd   = single(-0.09 * (k >= 600));
u(4).omega_cmd = single(1.4 * (k < 600));

fermaR = tra(200, 260) | tra(400, 460);
u(5).vel_r(fermaR) = 0;
u(5).gyro_z(tra(200, 260)) = single(-double(u(5).vel_l(tra(200, 260))) / cg);
u(5).vel_l(tra(400, 460)) = 0;
u(5).bloccata_r = tra(230, 260);
u(5).bloccata_l = tra(430, 460);
u(5).vel_r(k >= 600) = 0;
u(5).w_rif_r(tra(600, 700)) = 0.4;
u(5).imu_guasta = k >= 700;

ing = {'stby', 'linea_alta', 'vbatt_mv', 'imu_guasta', 'gyro_z', 'vel_r', 'vel_l', 'ticks_r', 'ticks_l', ...
       'w_rif_r', 'w_rif_l', 'bloccata_r', 'bloccata_l', 'v_cmd', 'omega_cmd'};
usc = {'guasti', 'ferma', 'v_rif', 'omega_rif', 'vel_ruota_r', 'vel_ruota_l', 'conteggi_r', 'conteggi_l', ...
       'esame_r', 'esame_l'};
casi = cell(1, 5);
for c = 1:5
    ds = Simulink.SimulationData.Dataset;
    v  = u(c);
    v.ticks_r = int16(round(v.vel_r * Ts));
    v.ticks_l = int16(round(v.vel_l * Ts));
    for i = 1:numel(ing)
        ds = ds.addElement(timeseries(v.(ing{i}), t), ing{i});
    end
    in  = Simulink.SimulationInput(mdl);
    in  = in.setExternalInput(ds);
    in  = in.setModelParameter('StopTime', num2str(t(end)), ...
                               'SaveOutput', 'on', 'SaveFormat', 'Dataset');
    out = sim(in);
    for i = 1:numel(usc)
        v.(usc{i}) = squeeze(out.yout.getElement(i).Values.Data);
    end
    casi{c} = v;
end
close_system(mdl, 0);
end

function scrivi_vettori_fdir(file, casi)
n = numel(casi{1}.stby);
fid = fopen(file, 'w');
fprintf(fid, '/**\n');
fprintf(fid, ' * @file sil_vectors.h\n');
fprintf(fid, ' * @brief Vettori di riferimento Simulink per la verifica SIL di g0_fdir.\n');
fprintf(fid, ' *\n');
fprintf(fid, ' * Generato da: models/matlab_stateflow/g0/run_g0_codegen.m\n');
fprintf(fid, ' * SPDX-License-Identifier: GPL-3.0-or-later\n');
fprintf(fid, ' */\n\n');
fprintf(fid, '#ifndef SIL_VECTORS_H\n#define SIL_VECTORS_H\n\n');
fprintf(fid, '#include <stdbool.h>\n#include <stdint.h>\n\n');
fprintf(fid, '#define SIL_FDIR_CASI (%dU)\n#define SIL_FDIR_LEN  (%dU)\n\n', numel(casi), n);
fprintf(fid, ['typedef struct {\n    bool stby;\n    bool linea_alta;\n    uint16_t vbatt_mv;\n    bool imu_guasta;\n' ...
              '    float gyro_z;\n    float vel_r;\n    float vel_l;\n    int16_t ticks_r;\n    int16_t ticks_l;\n' ...
              '    float w_rif_r;\n    float w_rif_l;\n    bool bloccata_r;\n    bool bloccata_l;\n' ...
              '    float v_cmd;\n    float omega_cmd;\n    uint8_t guasti;\n    bool ferma;\n    float v_rif;\n' ...
              '    float omega_rif;\n    float vel_ruota_r;\n    float vel_ruota_l;\n    int16_t conteggi_r;\n' ...
              '    int16_t conteggi_l;\n    bool esame_r;\n    bool esame_l;\n} sil_fdir_sample_t;\n\n']);
fprintf(fid, 'static const sil_fdir_sample_t SIL_FDIR_VECTORS[SIL_FDIR_CASI][SIL_FDIR_LEN] = {\n');
f = @letterale_float;
for c = 1:numel(casi)
    v = casi{c};
    fprintf(fid, '    {\n');
    for k = 1:n
        fprintf(fid, ['        { %s, %s, %uU, %s, %s, %s, %s, %d, %d, %s, %s, %s, %s, %s, %s, ' ...
                      '%uU, %s, %s, %s, %s, %s, %d, %d, %s, %s },\n'], ...
                bool_c(v.stby(k)), bool_c(v.linea_alta(k)), v.vbatt_mv(k), bool_c(v.imu_guasta(k)), ...
                f(v.gyro_z(k)), f(v.vel_r(k)), f(v.vel_l(k)), v.ticks_r(k), v.ticks_l(k), ...
                f(v.w_rif_r(k)), f(v.w_rif_l(k)), bool_c(v.bloccata_r(k)), bool_c(v.bloccata_l(k)), ...
                f(v.v_cmd(k)), f(v.omega_cmd(k)), v.guasti(k), bool_c(v.ferma(k)), f(v.v_rif(k)), ...
                f(v.omega_rif(k)), f(v.vel_ruota_r(k)), f(v.vel_ruota_l(k)), v.conteggi_r(k), v.conteggi_l(k), ...
                bool_c(v.esame_r(k)), bool_c(v.esame_l(k)));
    end
    fprintf(fid, '    },\n');
end
fprintf(fid, '};\n\n#endif /* SIL_VECTORS_H */\n');
fclose(fid);
end

function run_h7_codegen()
%RUN_H7_CODEGEN Genera il codice C (Embedded Coder) del modello della H7.
%   Applica h7_codegen_config al modello, lo salva (cosi' la configurazione
%   resta nel .slx), genera il codice in una cartella temporanea e copia i
%   sorgenti in firmware/stm32_h7/EmbeddedCoder/H7_Rover_Controller/, con
%   GENERATED_INFO.md. Alla fine controlla che il codice sia rientrante e
%   senza double.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

mdl    = 'H7_Rover_Controller';
mdlDir = fileparts(mfilename('fullpath'));
repo   = fileparts(fileparts(fileparts(mdlDir)));
outDir = fullfile(repo, 'firmware', 'stm32_h7', 'EmbeddedCoder', mdl);

addpath(mdlDir);   % enum H7Mode e DriveMode

% slprj/ e *_ert_rtw/ fuori dal repository
work = fullfile(tempdir, 'rover_h7_codegen');
if exist(work, 'dir')
    rmdir(work, 's');
end
mkdir(work);
cfg = Simulink.fileGenControl('getConfig');
ripristina = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg)); %#ok<NASGU>
Simulink.fileGenControl('set', 'CacheFolder', work, 'CodeGenFolder', work, ...
                        'createDir', true);

load_system(fullfile(mdlDir, [mdl '.slx']));
chiudi = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>
h7_codegen_config(mdl);
save_system(mdl);

slbuild(mdl);

genDir = fullfile(work, [mdl '_ert_rtw']);
if ~exist(genDir, 'dir')
    error('run_h7_codegen:noCode', 'Codice generato non trovato in %s', genDir);
end

% Copia dei sorgenti (si tolgono quelli vecchi)
if exist(outDir, 'dir')
    delete(fullfile(outDir, '*.c'));
    delete(fullfile(outDir, '*.h'));
else
    mkdir(outDir);
end
src = [dir(fullfile(genDir, '*.c')); dir(fullfile(genDir, '*.h'))];
nomi = {};
for i = 1:numel(src)
    if ~strcmp(src(i).name, 'ert_main.c')
        copyfile(fullfile(genDir, src(i).name), fullfile(outDir, src(i).name));
        nomi{end + 1} = src(i).name; %#ok<AGROW>
    end
end

% Controlli sul codice copiato (rtwtypes.h definisce solo i tipi standard,
% compresi quelli double che il codice non usa)
codice = '';
for i = 1:numel(nomi)
    if ~strcmp(nomi{i}, 'rtwtypes.h')
        codice = [codice fileread(fullfile(outDir, nomi{i}))]; %#ok<AGROW>
    end
end
if ~isempty(regexp(codice, '\<(double|real_T|real64_T)\>', 'once'))
    error('run_h7_codegen:double', 'Nel codice generato c''e'' ancora un double');
end
passo = regexp(fileread(fullfile(outDir, [mdl '.c'])), ...
               ['void\s+' mdl '_step\s*\(([^)]*)\)'], 'tokens', 'once');
if isempty(passo) || ~contains(passo{1}, 'RT_MODEL')
    error('run_h7_codegen:nonRientrante', ...
          '%s_step non riceve la struttura del modello: codice non rientrante', mdl);
end
fprintf('Codice rientrante e senza double: %s_step(%s)\n', mdl, strtrim(passo{1}));

scrivi_info(fullfile(outDir, 'GENERATED_INFO.md'), mdl, nomi, strtrim(passo{1}));
fprintf('Copiati %d file in %s\n', numel(nomi), outDir);
end

function scrivi_info(file, mdl, nomi, firma)
fid = fopen(file, 'w');
chiudi = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '# Codice generato - %s\n\n', mdl);
fprintf(fid, 'Generato con Embedded Coder: **non modificare a mano**, rigenerare con `models/matlab_stateflow/h7/run_h7_codegen.m`.\n\n');
fprintf(fid, '- Modello: `models/matlab_stateflow/h7/%s.slx`\n', mdl);
fprintf(fid, '- Configurazione: `models/matlab_stateflow/h7/h7_codegen_config.m`\n');
fprintf(fid, '- MATLAB / Simulink: %s\n', version);
fprintf(fid, '- Target: `ert.tlc`, `ARM Compatible->ARM Cortex-M`, C99\n');
fprintf(fid, '- Interfaccia: `Reusable function` (rientrante), ingressi e uscite come strutture\n');
fprintf(fid, '- Numeri: `single`, nessun `double`, niente inf/NaN\n');
fprintf(fid, '- Passo fisso: 20 ms (task supervisore)\n');
fprintf(fid, '- Diversita'' rispetto alla G4 (specifiche sez. 4.5): la G4 usa `Nonreusable function` e solo interi\n\n');
fprintf(fid, '## Uso\n\n');
fprintf(fid, '```c\n');
fprintf(fid, 'static RT_MODEL_%s_T mdl_m;\n', mdl);
fprintf(fid, 'static DW_%s_T mdl_dw;\n', mdl);
fprintf(fid, 'static ExtU_%s_T mdl_u;\n', mdl);
fprintf(fid, 'static ExtY_%s_T mdl_y;\n\n', mdl);
fprintf(fid, 'mdl_m.dwork = &mdl_dw;\n');
fprintf(fid, '%s_initialize(&mdl_m, &mdl_u, &mdl_y);  /* una volta */\n', mdl);
fprintf(fid, '%s_step(&mdl_m, &mdl_u, &mdl_y);        /* ogni 20 ms */\n', mdl);
fprintf(fid, '```\n\n');
fprintf(fid, 'Firma generata: `%s_step(%s)`.\n\n', mdl, regexprep(firma, '\s+', ' '));
fprintf(fid, '`h7_mode` (enum `H7Mode`) ha gli stessi numeri di `fsm_state` della G4 (INIT 0, OPERATIONAL 1, DEGRADED 2, FAULT_STOP 3); `op_mode` per il CAN si ricava da `h7_mode` e `speed_level` (specifiche sez. 4.10).\n\n');
fprintf(fid, '## File\n\n');
for i = 1:numel(nomi)
    fprintf(fid, '- `%s`\n', nomi{i});
end
end

function build_g0_imu(forza)
%BUILD_G0_IMU Crea il modello g0_imu.slx.
%   Misure dell'IMU LSM6DSR del G0, chiamato ogni 20 ms da tImuOdo.
%   - Conversione dei dati grezzi: accelerometro a ±2 g (0,061 mg/LSB) in
%     m/s^2, giroscopio a ±2000 dps (70 mdps/LSB) in rad/s. Senza un dato
%     nuovo le uscite tengono l'ultimo valore.
%   - Guasto (non memorizzato, la gestione è nel modello di sicurezza del G0): 5 letture fallite di
%     fila (100 ms) oppure dati grezzi identici per 25 letture (0,5 s), segno
%     di un sensore bloccato (il rumore cambia sempre gli ultimi bit).
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_IMU(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_imu';
Ts     = 0.02;
mdlDir = fileparts(mfilename('fullpath'));
file   = fullfile(mdlDir, [mdl '.slx']);

if exist(file, 'file') && ~forza
    fprintf('%s esiste già: nessuna modifica.\n', file);
    return;
end

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
load_system(mdl);

ingressi = {'acc_raw', 'int16', '3'; 'gyr_raw', 'int16', '3'; 'nuovo', 'boolean', '1'};
for k = 1:size(ingressi, 1)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{k, 1}], ...
              'OutDataTypeStr', ingressi{k, 2}, 'PortDimensions', ingressi{k, 3}, ...
              'SampleTime', num2str(Ts), 'Position', [40 40 + 60 * k 70 54 + 60 * k]);
end

add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Misure'], ...
          'Position', [200 60 340 220]);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Misure']);
em.Script = codice_misure();

uscite = {'acc', 'gyr', 'guasto'};
for k = 1:numel(uscite)
    add_block('simulink/Sinks/Out1', [mdl '/' uscite{k}], ...
              'Position', [420 40 + 60 * k 450 54 + 60 * k]);
end
for k = 1:numel(ingressi(:, 1))
    add_line(mdl, [ingressi{k, 1} '/1'], sprintf('Misure/%d', k), 'autorouting', 'smart');
end
for k = 1:numel(uscite)
    add_line(mdl, sprintf('Misure/%d', k), [uscite{k} '/1'], 'autorouting', 'smart');
end

g0_codegen_config(mdl, Ts);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

function s = codice_misure()
s = strjoin({
'function [acc, gyr, guasto] = misure(acc_raw, gyr_raw, nuovo)'
'%#codegen'
'% nuovo: lettura I2C riuscita con dati nuovi di accelerometro e giroscopio.'
'ACC_LSB   = single(0.061e-3 * 9.80665);   % m/s^2 per LSB a +-2 g'
'GYR_LSB   = single(70e-3 * pi / 180);     % rad/s per LSB a +-2000 dps'
'MAX_ERR   = uint8(5);                     % 100 ms senza dati'
'MAX_UGUALI = uint8(25);                   % 0,5 s con dati identici'
''
'persistent acc_m gyr_m prec n_err n_uguali'
'if isempty(n_err)'
'    acc_m = zeros(3, 1, ''single'');'
'    gyr_m = zeros(3, 1, ''single'');'
'    prec = zeros(6, 1, ''int16'');'
'    n_err = uint8(0);'
'    n_uguali = uint8(0);'
'end'
''
'if nuovo'
'    n_err = uint8(0);'
'    raw = [acc_raw(:); gyr_raw(:)];'
'    if all(raw == prec)'
'        if n_uguali < MAX_UGUALI'
'            n_uguali = n_uguali + 1;'
'        end'
'    else'
'        n_uguali = uint8(0);'
'    end'
'    prec = raw;'
'    acc_m = single(acc_raw(:)) * ACC_LSB;'
'    gyr_m = single(gyr_raw(:)) * GYR_LSB;'
'elseif n_err < MAX_ERR'
'    n_err = n_err + 1;'
'end'
''
'acc = acc_m;'
'gyr = gyr_m;'
'guasto = (n_err >= MAX_ERR) || (n_uguali >= MAX_UGUALI);'
'end'
}, newline);
end

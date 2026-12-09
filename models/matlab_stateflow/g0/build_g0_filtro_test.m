function build_g0_filtro_test(forza)
%BUILD_G0_FILTRO_TEST Crea il modello di prova g0_filtro_test.slx.
%   Filtro passa-basso del primo ordine a 10 ms con saturazione, usato per
%   provare la catena modello -> codice C -> firmware del G0:
%       y[k] = sat( y[k-1] + a*(u[k] - y[k-1]) ),  a = 0.2,  |y| <= 1
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_FILTRO_TEST(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_filtro_test';
Ts     = 0.01;
a      = 0.2;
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
open_system(mdl);

add_block('simulink/Sources/In1', [mdl '/u'], ...
          'OutDataTypeStr', 'single', 'SampleTime', num2str(Ts), ...
          'Position', [40 86 70 100]);
add_block('simulink/Math Operations/Sum', [mdl '/Errore'], ...
          'Inputs', '+-', 'IconShape', 'rectangular', ...
          'OutDataTypeStr', 'single', 'Position', [120 80 150 130]);
add_block('simulink/Math Operations/Gain', [mdl '/Guadagno'], ...
          'Gain', num2str(a), 'OutDataTypeStr', 'single', ...
          'ParamDataTypeStr', 'single', 'Position', [200 90 240 120]);
add_block('simulink/Math Operations/Sum', [mdl '/Somma'], ...
          'Inputs', '++', 'IconShape', 'rectangular', ...
          'OutDataTypeStr', 'single', 'Position', [290 92 320 142]);
add_block('simulink/Discontinuities/Saturation', [mdl '/Limite'], ...
          'UpperLimit', '1', 'LowerLimit', '-1', ...
          'Position', [370 102 410 132]);
add_block('simulink/Discrete/Unit Delay', [mdl '/Memoria'], ...
          'InitialCondition', '0', 'SampleTime', num2str(Ts), ...
          'Orientation', 'left', 'Position', [370 190 410 220]);
add_block('simulink/Sinks/Out1', [mdl '/y'], 'Position', [480 110 510 124]);

% Allinea in verticale ogni blocco alla porta che lo alimenta
allinea(mdl, 'u', 1, 'Errore', 1, 'sorgente');
allinea(mdl, 'Errore', 1, 'Guadagno', 1, 'destinazione');
allinea(mdl, 'Guadagno', 1, 'Somma', 1, 'destinazione');
allinea(mdl, 'Somma', 1, 'Limite', 1, 'destinazione');
allinea(mdl, 'Limite', 1, 'y', 1, 'destinazione');

add_line(mdl, 'u/1',        'Errore/1');
add_line(mdl, 'Errore/1',   'Guadagno/1');
add_line(mdl, 'Guadagno/1', 'Somma/1');
add_line(mdl, 'Somma/1',    'Limite/1');
add_line(mdl, 'Limite/1',   'y/1');
% Retroazione: uscita -> Memoria -> ingressi negativi/positivi dei sommatori
add_line(mdl, 'Limite/1',  'Memoria/1', 'autorouting', 'smart');
add_line(mdl, 'Memoria/1', 'Somma/2',   'autorouting', 'smart');
add_line(mdl, 'Memoria/1', 'Errore/2',  'autorouting', 'smart');

set_param([mdl '/y'], 'OutDataTypeStr', 'single');
g0_codegen_config(mdl, Ts);
set_param(mdl, 'StopTime', '2');
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

function allinea(mdl, src, ps, dst, pd, cosa)
% Sposta in verticale il blocco sorgente o destinazione finché le due porte
% non sono alla stessa altezza.
ho  = get_param([mdl '/' src], 'PortHandles');
hi  = get_param([mdl '/' dst], 'PortHandles');
po  = get_param(ho.Outport(ps), 'Position');
pin = get_param(hi.Inport(pd), 'Position');
if strcmp(cosa, 'destinazione')
    b  = [mdl '/' dst];
    dy = po(2) - pin(2);
else
    b  = [mdl '/' src];
    dy = pin(2) - po(2);
end
pos = get_param(b, 'Position');
set_param(b, 'Position', pos + [0 dy 0 dy]);
end

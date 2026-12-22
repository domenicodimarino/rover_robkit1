function build_g0_comandi(forza)
%BUILD_G0_COMANDI Crea il modello g0_comandi.slx.
%   Stato dei comandi ricevuti dall'ESP32, chiamato ogni 10 ms da tMotor:
%   - Attesa:  nessun comando valido dall'accensione, riferimenti a zero;
%   - Attivo:  riferimenti uguali all'ultimo comando valido; una frenata di
%     emergenza resta finché il rover non è fermo (ingresso fermo), anche se
%     il comando cambia prima;
%   - Scaduto: nessun comando per ROVER_TIMEOUT_G0_CMD_MS (rover_params.h),
%     riferimenti a zero con frenata dolce; riparte da solo al primo comando;
%   - Estop:   stop di emergenza, riferimenti a zero con frenata di emergenza;
%     si esce con un comando valido, ma solo se non arrivano stop da
%     ROVER_TIMEOUT_G0_CMD_MS (in STOP l'ESP32 lo ripete ogni 50 ms).
%   Uno stop e un comando nello stesso periodo: vince lo stop.
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_COMANDI(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_comandi';
Ts     = 0.01;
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

add_block('sflib/Chart', [mdl '/Stati'], 'Position', [220 60 380 300]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/Stati']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = num2str(Ts);
ch.ExecuteAtInitialization = true;

ingressi = {'cmd_nuovo', 'boolean'; 'v_cmd', 'int16'; 'omega_cmd', 'int16'; ...
            'freno_cmd', 'uint8'; 'estop_nuovo', 'boolean'; 'fermo', 'boolean'};
uscite   = {'stato', 'uint8'; 'v_rif', 'int16'; 'omega_rif', 'int16'; 'freno_rif', 'uint8'};
for k = 1:size(ingressi, 1)
    d = Stateflow.Data(ch);
    d.Name = ingressi{k, 1}; d.Scope = 'Input'; d.DataType = ingressi{k, 2};
end
for k = 1:size(uscite, 1)
    d = Stateflow.Data(ch);
    d.Name = uscite{k, 1}; d.Scope = 'Output'; d.DataType = uscite{k, 2};
end
locali = {'n', 'uint8'; 'v_ult', 'int16'; 'omega_ult', 'int16'; 'freno_ult', 'uint8'; 'tenuta', 'boolean'};
for k = 1:size(locali, 1)
    d = Stateflow.Data(ch);
    d.Name = locali{k, 1}; d.Scope = 'Local'; d.DataType = locali{k, 2};
end

N = round(timeout_comandi_ms(mdlDir) / 1000 / Ts);
azzera = 'v_rif = int16(0);\nomega_rif = int16(0);\n';
riceve = ['v_ult = v_cmd;\nomega_ult = omega_cmd;\nfreno_ult = freno_cmd;\n' ...
          'if freno_cmd >= uint8(2)\n  tenuta = true;\nend\n'];
applica = ['if fermo && freno_ult < uint8(2)\n  tenuta = false;\nend\n' ...
           'if tenuta\n  ' strrep(azzera, '\n', '\n  ') 'freno_rif = uint8(2);\n' ...
           'else\n  v_rif = v_ult;\n  omega_rif = omega_ult;\n  freno_rif = freno_ult;\nend\n'];

sAtt = stato(ch, [40 40 200 130], ...
    ['Attesa\nentry:\nstato = uint8(0);\nn = uint8(0);\n' azzera 'freno_rif = uint8(0);']);
sOk = stato(ch, [420 40 240 370], ...
    ['Attivo\nentry:\nstato = uint8(1);\nn = uint8(0);\ntenuta = false;\n' riceve applica ...
     'during:\nif cmd_nuovo\n  n = uint8(0);\n' riceve 'else\n  n = n + 1;\nend\n' applica]);
sSc = stato(ch, [840 40 200 130], ...
    ['Scaduto\nentry:\nstato = uint8(2);\n' azzera 'freno_rif = uint8(1);']);
sEs = stato(ch, [420 560 240 190], ...
    ['Estop\nentry:\nstato = uint8(3);\nn = uint8(0);\n' azzera 'freno_rif = uint8(2);\n' ...
     sprintf('during:\\nif estop_nuovo\\n  n = uint8(0);\\nelseif n < %d\\n  n = n + 1;\\nend', N)]);

t = Stateflow.Transition(ch);
t.Destination = sAtt; t.DestinationOClock = 0;
t.SourceEndpoint = [140 15]; t.MidPoint = [140 25];

% Condizioni esclusive: l'ordine delle transizioni non conta
transizione(ch, sAtt, sOk, 3, 10, '[cmd_nuovo && ~estop_nuovo]');
transizione(ch, sAtt, sEs, 6, 9,  '[estop_nuovo]');
transizione(ch, sOk,  sSc, 2, 10, sprintf('[~cmd_nuovo && ~estop_nuovo && n + 1 >= %d]', N));
transizione(ch, sSc,  sOk, 8, 4,  '[cmd_nuovo && ~estop_nuovo]');
transizione(ch, sOk,  sEs, 5, 1,  '[estop_nuovo]');
transizione(ch, sSc,  sEs, 6, 3,  '[estop_nuovo]');
transizione(ch, sEs,  sOk, 11, 7, sprintf('[cmd_nuovo && ~estop_nuovo && n + 1 >= %d]', N));

for k = 1:size(ingressi, 1)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{k, 1}], ...
              'OutDataTypeStr', ingressi{k, 2}, 'SampleTime', num2str(Ts), ...
              'Position', [60 30 + 50 * k 90 44 + 50 * k]);
    add_line(mdl, [ingressi{k, 1} '/1'], sprintf('Stati/%d', k), 'autorouting', 'smart');
end
for k = 1:size(uscite, 1)
    add_block('simulink/Sinks/Out1', [mdl '/' uscite{k, 1}], ...
              'Position', [480 30 + 55 * k 510 44 + 55 * k]);
    add_line(mdl, sprintf('Stati/%d', k), [uscite{k, 1} '/1'], 'autorouting', 'smart');
end

g0_codegen_config(mdl, Ts);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

function s = stato(ch, pos, testo)
s = Stateflow.State(ch);
s.Position = pos;
s.LabelString = sprintf(testo);
end

function transizione(ch, da, a, oraDa, oraA, testo)
t = Stateflow.Transition(ch);
t.Source = da;
t.Destination = a;
t.SourceOClock = oraDa;
t.DestinationOClock = oraA;
t.LabelString = testo;
end

function ms = timeout_comandi_ms(mdlDir)
% Scadenza dei comandi da rover_params.h, unica fonte del valore
repo = fileparts(fileparts(fileparts(mdlDir)));
testo = fileread(fullfile(repo, 'firmware', 'common', 'inc', 'rover_params.h'));
tok = regexp(testo, 'ROVER_TIMEOUT_G0_CMD_MS\s+\((\d+)U\)', 'tokens', 'once');
if isempty(tok)
    error('ROVER_TIMEOUT_G0_CMD_MS non trovato in rover_params.h');
end
ms = str2double(tok{1});
end

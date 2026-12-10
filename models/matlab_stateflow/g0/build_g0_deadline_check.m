function build_g0_deadline_check(forza)
%BUILD_G0_DEADLINE_CHECK Crea il modello g0_deadline_check.slx.
%   Controllo delle deadline di un task del G0, chiamato a fine di ogni job:
%   conta le deadline mancate di fila (late = true) e, quando arrivano a
%   max_miss, passa in FailSilent e ci resta (fail = true).
%   Il codice è rientrante: un'istanza per ogni task controllato.
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_DEADLINE_CHECK(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_deadline_check';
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

add_block('sflib/Chart', [mdl '/Controllo'], 'Position', [200 80 340 180]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/Controllo']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = num2str(Ts);
% Stato iniziale già attivo dopo initialize(): conta anche il primo job
ch.ExecuteAtInitialization = true;

d = Stateflow.Data(ch); d.Name = 'late';     d.Scope = 'Input';  d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'max_miss'; d.Scope = 'Input';  d.DataType = 'uint8';
d = Stateflow.Data(ch); d.Name = 'fail';     d.Scope = 'Output'; d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'n_miss';   d.Scope = 'Output'; d.DataType = 'uint8';

s1 = Stateflow.State(ch);
s1.Name = 'Normale';
s1.Position = [40 40 220 110];
s1.LabelString = sprintf(['Normale\nentry:\nfail = false;\nn_miss = uint8(0);\n' ...
                          'during:\nif late\n  n_miss = n_miss + 1;\nelse\n  n_miss = uint8(0);\nend']);

s2 = Stateflow.State(ch);
s2.Name = 'FailSilent';
s2.Position = [360 40 200 110];
s2.LabelString = sprintf('FailSilent\nentry:\nfail = true;');

t0 = Stateflow.Transition(ch);
t0.Destination = s1;
t0.DestinationOClock = 0;
t0.SourceEndpoint = [130 15];
t0.MidPoint = [130 25];

t1 = Stateflow.Transition(ch);
t1.Source = s1;
t1.Destination = s2;
t1.SourceOClock = 3;
t1.DestinationOClock = 9;
t1.LabelString = '[late && n_miss + 1 >= max_miss]{n_miss = n_miss + 1;}';

add_block('simulink/Sources/In1', [mdl '/late'], 'OutDataTypeStr', 'boolean', ...
          'SampleTime', num2str(Ts), 'Position', [60 98 90 112]);
add_block('simulink/Sources/In1', [mdl '/max_miss'], 'OutDataTypeStr', 'uint8', ...
          'SampleTime', num2str(Ts), 'Position', [60 148 90 162]);
add_block('simulink/Sinks/Out1', [mdl '/fail'], 'Position', [420 98 450 112]);
add_block('simulink/Sinks/Out1', [mdl '/n_miss'], 'Position', [420 148 450 162]);
add_line(mdl, 'late/1',       'Controllo/1', 'autorouting', 'smart');
add_line(mdl, 'max_miss/1',   'Controllo/2', 'autorouting', 'smart');
add_line(mdl, 'Controllo/1',  'fail/1',      'autorouting', 'smart');
add_line(mdl, 'Controllo/2',  'n_miss/1',    'autorouting', 'smart');

g0_codegen_config(mdl, Ts, 'Reusable function');
set_param(mdl, 'StopTime', '0.2');
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

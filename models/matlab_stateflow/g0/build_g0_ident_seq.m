function build_g0_ident_seq(forza)
%BUILD_G0_IDENT_SEQ Crea il modello g0_ident_seq.slx.
%   Sequenza di gradini di duty per l'identificazione dei motori (G0-7),
%   chiamata ogni 10 ms da tMotor; le due ruote ricevono lo stesso duty.
%   - Stati (Stateflow): Attesa -> Corsa (con avvia) -> Fine (a fine
%     sequenza o con ferma); da Fine torna in Attesa quando avvia e ferma
%     sono falsi.
%   - Corsa: 13 livelli da 1,5 s, 0 -> 0,4 -> 0,6 -> 0,8 -> 0,6 -> 0,4 -> 0,
%     poi gli stessi all'indietro, e 0 finale (19,5 s, 1950 campioni).
%     Gradini entro 0,4 e livelli sopra la zona morta (0,30 da ferma);
%     sul canale A il limite del driver (DUTY_SALTO = 0,4 dal duty della
%     velocità) li lascia passare interi se la ruota ha raggiunto la velocità
%     del livello precedente.
%   - Uscite: duty_r e duty_l, registra (vero in Corsa: il campione va
%     salvato), livello (1..13 in Corsa, 0 fuori), fine (vero in Fine).
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_IDENT_SEQ(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_ident_seq';
Ts     = 0.01;
mdlDir = fileparts(mfilename('fullpath'));
file   = fullfile(mdlDir, [mdl '.slx']);

livelli = [0 0.4 0.6 0.8 0.6 0.4 0 -0.4 -0.6 -0.8 -0.6 -0.4 0];
durata  = 150;      % periodi per livello: 1,5 s

if exist(file, 'file') && ~forza
    fprintf('%s esiste già: nessuna modifica.\n', file);
    return;
end

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
load_system(mdl);

add_block('sflib/Chart', [mdl '/Sequenza'], 'Position', [200 60 360 220]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/Sequenza']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = num2str(Ts);
ch.ExecuteAtInitialization = true;

d = Stateflow.Data(ch); d.Name = 'avvia';    d.Scope = 'Input';  d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'ferma';    d.Scope = 'Input';  d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'duty_r';   d.Scope = 'Output'; d.DataType = 'single';
d = Stateflow.Data(ch); d.Name = 'duty_l';   d.Scope = 'Output'; d.DataType = 'single';
d = Stateflow.Data(ch); d.Name = 'registra'; d.Scope = 'Output'; d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'livello';  d.Scope = 'Output'; d.DataType = 'uint8';
d = Stateflow.Data(ch); d.Name = 'fine';     d.Scope = 'Output'; d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'n_per';    d.Scope = 'Local';  d.DataType = 'uint16';

d = Stateflow.Data(ch);
d.Name = 'N_LIVELLI';
d.Scope = 'Constant';
d.DataType = 'uint8';
d.Props.InitialValue = num2str(numel(livelli));

d = Stateflow.Data(ch);
d.Name = 'DURATA';
d.Scope = 'Constant';
d.DataType = 'uint16';
d.Props.InitialValue = num2str(durata);

% Duty del livello n (1..N_LIVELLI); fuori dall'intervallo 0. La tabella resta
% una costante in flash nel codice generato.
f = Stateflow.EMFunction(ch);
f.Name = 'duty_livello';
f.Position = [40 260 200 60];
f.LabelString = 'd = duty_livello(n)';
f.Script = sprintf(['function d = duty_livello(n)\n' ...
                    'LIVELLI = single(%s);\n' ...
                    'd = single(0);\n' ...
                    'if n >= uint8(1) && n <= uint8(%d)\n' ...
                    '    d = LIVELLI(n);\n' ...
                    'end\n'], mat2str(livelli), numel(livelli));
fn = f.find('-isa', 'Stateflow.Data', 'Name', 'n');
fn.DataType = 'uint8';
fd = f.find('-isa', 'Stateflow.Data', 'Name', 'd');
fd.DataType = 'single';

s1 = Stateflow.State(ch);
s1.Name = 'Attesa';
s1.Position = [40 40 200 110];
s1.LabelString = sprintf(['Attesa\nentry:\nduty_r = single(0);\nduty_l = single(0);\n' ...
                          'registra = false;\nlivello = uint8(0);\nfine = false;']);

s2 = Stateflow.State(ch);
s2.Name = 'Corsa';
s2.Position = [320 40 260 200];
s2.LabelString = sprintf(['Corsa\nentry:\nlivello = uint8(1);\nn_per = uint16(1);\n' ...
                          'duty_r = duty_livello(uint8(1));\nduty_l = duty_r;\nregistra = true;\n' ...
                          'during:\nif n_per >= DURATA\n  livello = livello + 1;\n  n_per = uint16(1);\n' ...
                          '  duty_r = duty_livello(livello);\n  duty_l = duty_r;\n' ...
                          'else\n  n_per = n_per + 1;\nend']);

s3 = Stateflow.State(ch);
s3.Name = 'Fine';
s3.Position = [660 40 200 110];
s3.LabelString = sprintf(['Fine\nentry:\nduty_r = single(0);\nduty_l = single(0);\n' ...
                          'registra = false;\nlivello = uint8(0);\nfine = true;']);

t0 = Stateflow.Transition(ch);
t0.Destination = s1;
t0.DestinationOClock = 0;
t0.SourceEndpoint = [120 15];
t0.MidPoint = [120 25];

t1 = Stateflow.Transition(ch);
t1.Source = s1;
t1.Destination = s2;
t1.SourceOClock = 3;
t1.DestinationOClock = 9;
t1.LabelString = '[avvia && ~ferma]';

% Prima ferma, poi la fine della sequenza (ultimo periodo dell'ultimo livello)
t2 = Stateflow.Transition(ch);
t2.Source = s2;
t2.Destination = s3;
t2.SourceOClock = 2;
t2.DestinationOClock = 10;
t2.LabelString = '[ferma]';
t2.ExecutionOrder = 1;

t3 = Stateflow.Transition(ch);
t3.Source = s2;
t3.Destination = s3;
t3.SourceOClock = 4;
t3.DestinationOClock = 8;
t3.LabelString = '[livello >= N_LIVELLI && n_per >= DURATA]';
t3.ExecutionOrder = 2;

t4 = Stateflow.Transition(ch);
t4.Source = s3;
t4.Destination = s1;
t4.SourceOClock = 6;
t4.DestinationOClock = 6;
t4.LabelString = '[~avvia && ~ferma]';

ingressi = {'avvia', 'ferma'};
for i = 1:numel(ingressi)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{i}], 'OutDataTypeStr', 'boolean', ...
              'SampleTime', num2str(Ts), 'Position', [60 48 + 60 * i 90 62 + 60 * i]);
    add_line(mdl, [ingressi{i} '/1'], sprintf('Sequenza/%d', i), 'autorouting', 'smart');
end
uscite = {'duty_r', 'duty_l', 'registra', 'livello', 'fine'};
for i = 1:numel(uscite)
    add_block('simulink/Sinks/Out1', [mdl '/' uscite{i}], 'Position', [460 28 + 40 * i 490 42 + 40 * i]);
    add_line(mdl, sprintf('Sequenza/%d', i), [uscite{i} '/1'], 'autorouting', 'smart');
end

g0_codegen_config(mdl, Ts);
set_param(mdl, 'StopTime', '20');
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

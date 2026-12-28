function build_g0_ident_seq(forza)
%BUILD_G0_IDENT_SEQ Crea il modello g0_ident_seq.slx.
%   Sequenze per le prove sui motori, chiamate ogni 10 ms da tMotor. Nelle
%   prove 1..3 le due ruote ricevono lo stesso duty; le prove 4 e 5 danno
%   velocità e rotazione al controllo delle ruote e partono solo dal debugger. Ogni prova va avanti e poi
%   torna indietro, con al massimo 1950 campioni:
%     1  gradini: 13 livelli da 1,5 s sopra la zona morta, per K e tau
%     2  zona morta: 30 livelli da 0,65 s, salita da ferma a passi di 0,05
%        (soglia di partenza) e discesa in moto (soglia di arresto)
%     3  velocità: 13 livelli da 1,5 s fino a 0,9, tenuto per 3 s
%     4  controllo, marcia: 10 livelli da 1,95 s da 0,05 a 0,20 m/s
%     5  controllo, manovre: inversione, rotazione sul posto, curva,
%        frenata dolce e di emergenza da 0,20 m/s
%     6..9  partenze da ferma, solo dal debugger e a ruote sollevate: 5 a 0,40,
%        5 a 0,45 e 5 a 0,50, da 0,65 s con 0,65 s di pausa. 6 e 7 solo la
%        ruota destra, avanti e indietro; 8 e 9 tutte e due
%   Il driver limita il duty del canale A (ruota destra) a 0,4 da quello della
%   velocità: nella prova 2 i livelli 0,45 e 0,50 passano interi solo se la
%   ruota destra è già in moto. Nelle prove 6..9 il limite arriva a 0,5 (salto_a).
%   - Pulsante (Stateflow): conta le pressioni di SW2 (antirimbalzo 50 ms) e
%     dopo 2 s senza pressioni sceglie la prova con quel numero; più di 3
%     pressioni annullano, e si ricomincia dopo 2 s senza toccare il tasto. Un tasto già basso all'accensione non conta.
%   - Sequenza (Stateflow): Attesa -> Corsa (scelta dal pulsante o prova_dbg)
%     -> Fine (a fine sequenza o con ferma) -> Attesa senza richieste.
%   - Ingressi: sw2 (vero = premuto), abilita (falso: pulsante ignorato),
%     prova_dbg (1..9 dal debugger, 0 = nessuna), ferma, pulsante_ctrl (vero:
%     1 e 2 pressioni scelgono le prove 4 e 5, 3 nessuna).
%   - Uscite: duty_r e duty_l (zero nelle prove 4 e 5), v_rif [m/s] e
%     omega_rif [rad/s] (zero nelle prove 1..3), freno_rif, registra (vero in Corsa: il campione va
%     salvato), livello (1..livelli in Corsa, 0 fuori), fine (vero in Fine),
%     prova, livelli e periodi (periodi per livello) della corsa in atto,
%     pressioni (contate finora, per i LED).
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

prove(1).livelli = [0 0.4 0.6 0.8 0.6 0.4 0 -0.4 -0.6 -0.8 -0.6 -0.4 0];
prove(1).durata  = 150;
prove(2).livelli = [0 0.15 0.2 0.25 0.3 0.35 0.4 0.45 0.5 0.4 0.3 0.25 0.2 0.15 0.1 0 -0.15 -0.2 -0.25 -0.3 -0.35 -0.4 -0.45 -0.5 -0.4 -0.3 -0.25 -0.2 -0.15 -0.1];
prove(2).durata  = 65;
prove(3).livelli = [0 0.4 0.7 0.9 0.9 0.6 0 -0.4 -0.7 -0.9 -0.9 -0.6 0];
prove(3).durata  = 150;
% Prove del controllo: livelli = velocità [m/s], omega = rotazione [rad/s]
prove(4).livelli = [0 0.05 0.1 0.15 0.2 0.1 0 -0.1 -0.2 0];
prove(4).omega   = [0 0 0 0 0 0 0 0 0 0];
prove(4).durata  = 195;
prove(5).livelli = [0 0.1 -0.1 0 0 0.2 0.2 0 0.2 0];
prove(5).omega   = [0 0 0 2 -2 2 0 0 0 0];
prove(5).freno   = [0 0 0 0 0 0 0 1 0 2];
prove(5).durata  = 195;
prove(6).livelli = [0 0.4 0 0.4 0 0.4 0 0.4 0 0.4 0 0.45 0 0.45 0 0.45 0 0.45 0 0.45 0 0.5 0 0.5 0 0.5 0 0.5 0 0.5];
prove(6).durata  = 65;
prove(7).livelli = [0 -0.4 0 -0.4 0 -0.4 0 -0.4 0 -0.4 0 -0.45 0 -0.45 0 -0.45 0 -0.45 0 -0.45 0 -0.5 0 -0.5 0 -0.5 0 -0.5 0 -0.5];
prove(7).durata  = 65;
prove(8).livelli = [0 0.4 0 0.4 0 0.4 0 0.4 0 0.4 0 0.45 0 0.45 0 0.45 0 0.45 0 0.45 0 0.5 0 0.5 0 0.5 0 0.5 0 0.5];
prove(8).durata  = 65;
prove(9).livelli = [0 -0.4 0 -0.4 0 -0.4 0 -0.4 0 -0.4 0 -0.45 0 -0.45 0 -0.45 0 -0.45 0 -0.45 0 -0.5 0 -0.5 0 -0.5 0 -0.5 0 -0.5];
prove(9).durata  = 65;

if exist(file, 'file') && ~forza
    fprintf('%s esiste già: nessuna modifica.\n', file);
    return;
end

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
load_system(mdl);

ingressi = {'sw2', 'boolean'; 'abilita', 'boolean'; 'prova_dbg', 'uint8'; 'ferma', 'boolean'; ...
            'pulsante_ctrl', 'boolean'};
for i = 1:size(ingressi, 1)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{i, 1}], 'OutDataTypeStr', ingressi{i, 2}, ...
              'SampleTime', num2str(Ts), 'Position', [40 48 + 60 * i 70 62 + 60 * i]);
end
crea_pulsante(mdl, Ts);
crea_sequenza(mdl, Ts, prove);

uscite = {'duty_r', 'duty_l', 'registra', 'livello', 'fine', 'prova', 'livelli', 'periodi'};
for i = 1:numel(uscite)
    add_block('simulink/Sinks/Out1', [mdl '/' uscite{i}], 'Position', [620 28 + 40 * i 650 42 + 40 * i]);
end
add_block('simulink/Sinks/Out1', [mdl '/pressioni'], 'Position', [620 388 650 402]);
add_block('simulink/Sinks/Out1', [mdl '/v_rif'], 'Position', [620 428 650 442]);
add_block('simulink/Sinks/Out1', [mdl '/omega_rif'], 'Position', [620 468 650 482]);

add_line(mdl, 'sw2/1',       'Pulsante/1', 'autorouting', 'smart');
add_line(mdl, 'abilita/1',   'Pulsante/2', 'autorouting', 'smart');
add_line(mdl, 'Pulsante/1',  'Sequenza/1', 'autorouting', 'smart');
add_line(mdl, 'prova_dbg/1', 'Sequenza/2', 'autorouting', 'smart');
add_line(mdl, 'ferma/1',     'Sequenza/3', 'autorouting', 'smart');
add_line(mdl, 'pulsante_ctrl/1', 'Sequenza/4', 'autorouting', 'smart');
for i = 1:numel(uscite)
    add_line(mdl, sprintf('Sequenza/%d', i), [uscite{i} '/1'], 'autorouting', 'smart');
end
add_block('simulink/Sinks/Out1', [mdl '/freno_rif'], 'Position', [620 508 650 522]);
add_line(mdl, 'Sequenza/11', 'freno_rif/1', 'autorouting', 'smart');
add_line(mdl, 'Pulsante/2', 'pressioni/1', 'autorouting', 'smart');
add_line(mdl, 'Sequenza/9', 'v_rif/1', 'autorouting', 'smart');
add_line(mdl, 'Sequenza/10', 'omega_rif/1', 'autorouting', 'smart');

g0_codegen_config(mdl, Ts);
set_param(mdl, 'StopTime', '20');
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

function crea_pulsante(mdl, Ts)
ch = nuovo_chart(mdl, 'Pulsante', [160 90 300 190], Ts);
dato(ch, 'sw2',       'Input',  'boolean');
dato(ch, 'abilita',   'Input',  'boolean');
dato(ch, 'scelta',    'Output', 'uint8');
dato(ch, 'pressioni', 'Output', 'uint8');
dato(ch, 'n_rimb',    'Local',  'uint8');
dato(ch, 'n_pausa',   'Local',  'uint8');
costante(ch, 'RIMBALZO',  'uint8', 5);      % 50 ms
costante(ch, 'PAUSA',     'uint8', 200);    % 2 s
costante(ch, 'MAX_PROVA', 'uint8', 3);

sB = stato(ch, [40 60 180 100], ...
    'Bloccato\nentry:\nscelta = uint8(0);\npressioni = uint8(0);');
sR = stato(ch, [340 40 240 210], ...
    ['Rilasciato\nentry:\nn_rimb = uint8(0);\nn_pausa = uint8(0);\n' ...
     'during:\nif sw2\n  n_rimb = n_rimb + 1;\nelse\n  n_rimb = uint8(0);\nend\n' ...
     'if sw2 && pressioni > MAX_PROVA\n  n_pausa = uint8(0);\nelseif n_pausa < PAUSA\n  n_pausa = n_pausa + 1;\nend']);
sP = stato(ch, [700 40 240 150], ...
    ['Premuto\nentry:\nn_rimb = uint8(0);\n' ...
     'during:\nif sw2\n  n_rimb = uint8(0);\nelse\n  n_rimb = n_rimb + 1;\nend']);
sS = stato(ch, [340 340 180 70], 'Scelta\nentry:\nscelta = pressioni;');

iniziale(ch, sB);
transizione(ch, sB, sR, 3, 9, '[abilita && ~sw2]', 1);
transizione(ch, sR, sB, 8, 4, '[~abilita]', 1);
transizione(ch, sR, sP, 2, 10, ...
    '[n_rimb >= RIMBALZO && pressioni <= MAX_PROVA]{pressioni = pressioni + 1;}', 2);
transizione(ch, sR, sB, 7, 5, '[n_pausa >= PAUSA && pressioni > MAX_PROVA]', 3);
transizione(ch, sR, sS, 6, 0, '[n_pausa >= PAUSA && ~sw2 && pressioni > uint8(0)]', 4);
transizione(ch, sP, sB, 7, 6, '[~abilita]', 1);
transizione(ch, sP, sR, 8, 4, '[n_rimb >= RIMBALZO]', 2);
transizione(ch, sS, sB, 9, 6, '', 1);
end

function crea_sequenza(mdl, Ts, prove)
ch = nuovo_chart(mdl, 'Sequenza', [400 60 560 380], Ts);
dato(ch, 'scelta',    'Input',  'uint8');
dato(ch, 'prova_dbg', 'Input',  'uint8');
dato(ch, 'ferma',     'Input',  'boolean');
dato(ch, 'pulsante_ctrl', 'Input', 'boolean');
dato(ch, 'duty_r',    'Output', 'single');
dato(ch, 'duty_l',    'Output', 'single');
dato(ch, 'registra',  'Output', 'boolean');
dato(ch, 'livello',   'Output', 'uint8');
dato(ch, 'fine',      'Output', 'boolean');
dato(ch, 'prova',     'Output', 'uint8');
dato(ch, 'livelli',   'Output', 'uint8');
dato(ch, 'periodi',   'Output', 'uint16');
dato(ch, 'v_rif',     'Output', 'single');
dato(ch, 'omega_rif', 'Output', 'single');
dato(ch, 'freno_rif', 'Output', 'uint8');
dato(ch, 'n_per',     'Local',  'uint16');

% Prova richiesta: prima il debugger, poi il pulsante; 0 = nessuna
funzione(ch, 'richiesta', [40 300 200 50], 'p = richiesta()', ...
    {'function p = richiesta()'
     'p = uint8(0);'
     sprintf('if prova_dbg >= uint8(1) && prova_dbg <= uint8(%d)', numel(prove))
     '    p = prova_dbg;'
     'elseif pulsante_ctrl'
     '    if scelta >= uint8(1) && scelta <= uint8(2)'
     '        p = scelta + uint8(3);'
     '    end'
     'elseif scelta >= uint8(1) && scelta <= uint8(3)'
     '    p = scelta;'
     'end'}, {'p', 'uint8'});

% Valore (duty o velocità) del livello n della prova p; fuori dalle tabelle 0.
% Le tabelle, in centesimi, restano costanti in flash nel codice generato
righe = {'function d = valore_livello(p, n)'};
for i = 1:numel(prove)
    righe{end + 1} = sprintf('T%d = int8(%s);', i, mat2str(round(100 * prove(i).livelli))); %#ok<AGROW>
end
righe = [righe, {'c = int8(0);'}];
for i = 1:numel(prove)
    if i == 1
        parola = 'if';
    else
        parola = 'elseif';
    end
    righe = [righe, {sprintf('%s p == uint8(%d) && n >= uint8(1) && n <= uint8(%d)', ...
                             parola, i, numel(prove(i).livelli)), ...
                     sprintf('    c = T%d(n);', i)}]; %#ok<AGROW>
end
righe = [righe, {'end', 'd = single(c) / single(100);'}];
funzione(ch, 'valore_livello', [40 380 200 50], 'd = valore_livello(p, n)', righe, ...
         {'p', 'uint8'; 'n', 'uint8'; 'd', 'single'});

% Rotazione del livello n nelle prove del controllo, in decimi di rad/s
funzione(ch, 'omega_livello', [40 540 200 50], 'w = omega_livello(p, n)', ...
    {'function w = omega_livello(p, n)'
     sprintf('W = int8(%s);', mat2str(round(10 * prove(5).omega)))
     'w = single(0);'
     sprintf('if p == uint8(5) && n >= uint8(1) && n <= uint8(%d)', numel(prove(5).omega))
     '    w = single(W(n)) / single(10);'
     'end'}, {'p', 'uint8'; 'n', 'uint8'; 'w', 'single'});
funzione(ch, 'freno_livello', [40 620 200 50], 'f = freno_livello(p, n)', ...
    {'function f = freno_livello(p, n)'
     sprintf('F = uint8(%s);', mat2str(prove(5).freno))
     'f = uint8(0);'
     sprintf('if p == uint8(5) && n >= uint8(1) && n <= uint8(%d)', numel(prove(5).freno))
     '    f = F(n);'
     'end'}, {'p', 'uint8'; 'n', 'uint8'; 'f', 'uint8'});

nl = arrayfun(@(p) numel(p.livelli), prove);
du = [prove.durata];
funzione(ch, 'dimensioni', [40 460 200 50], '[l, q] = dimensioni(p)', ...
    {'function [l, q] = dimensioni(p)'
     sprintf('NL = uint8(%s);', mat2str(nl))
     sprintf('ND = uint16(%s);', mat2str(du))
     'l = uint8(0);'
     'q = uint16(0);'
     sprintf('if p >= uint8(1) && p <= uint8(%d)', numel(prove))
     '    l = NL(p);'
     '    q = ND(p);'
     'end'}, {'p', 'uint8'; 'l', 'uint8'; 'q', 'uint16'});

riferimenti = ['if prova == uint8(4) || prova == uint8(5)\n  v_rif = valore_livello(prova, livello);\n' ...
    '  omega_rif = omega_livello(prova, livello);\n' ...
    '  freno_rif = freno_livello(prova, livello);\nelse\n' ...
    '  duty_r = valore_livello(prova, livello);\n  duty_l = duty_r;\n' ...
    '  if prova == uint8(6) || prova == uint8(7)\n    duty_l = single(0);\n  end\nend\n'];
spento = ['duty_r = single(0);\nduty_l = single(0);\nv_rif = single(0);\nomega_rif = single(0);\nfreno_rif = uint8(0);\nregistra = false;\nlivello = uint8(0);\n' ...
          'prova = uint8(0);\nlivelli = uint8(0);\nperiodi = uint16(0);\n'];
s1 = stato(ch, [40 40 200 190], ['Attesa\nentry:\n' spento 'fine = false;']);
s2 = stato(ch, [340 40 300 330], ...
    ['Corsa\nentry:\nprova = richiesta();\n[livelli, periodi] = dimensioni(prova);\n' ...
     'livello = uint8(1);\nn_per = uint16(1);\n' ...
     riferimenti 'registra = true;\n' ...
     'during:\nif n_per >= periodi\n  livello = livello + 1;\n  n_per = uint16(1);\n' ...
     riferimenti ...
     'else\n  n_per = n_per + 1;\nend']);
s3 = stato(ch, [740 40 200 190], ['Fine\nentry:\n' spento 'fine = true;']);

iniziale(ch, s1);
transizione(ch, s1, s2, 3, 9, '[richiesta() > uint8(0) && ~ferma]', 1);
transizione(ch, s2, s3, 2, 10, '[ferma]', 1);
transizione(ch, s2, s3, 4, 8, '[livello >= livelli && n_per >= periodi]', 2);
transizione(ch, s3, s1, 6, 6, '[richiesta() == uint8(0) && ~ferma]', 1);
end

function ch = nuovo_chart(mdl, nome, pos, Ts)
add_block('sflib/Chart', [mdl '/' nome], 'Position', pos);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/' nome]);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = num2str(Ts);
ch.ExecuteAtInitialization = true;
end

function dato(ch, nome, ambito, tipo)
d = Stateflow.Data(ch);
d.Name = nome;
d.Scope = ambito;
d.DataType = tipo;
end

function costante(ch, nome, tipo, valore)
d = Stateflow.Data(ch);
d.Name = nome;
d.Scope = 'Constant';
d.DataType = tipo;
d.Props.InitialValue = num2str(valore);
end

function s = stato(ch, pos, testo)
s = Stateflow.State(ch);
s.Position = pos;
s.LabelString = sprintf(testo);
end

function iniziale(ch, s)
t = Stateflow.Transition(ch);
t.Destination = s;
t.DestinationOClock = 0;
t.SourceEndpoint = [s.Position(1) + 80, s.Position(2) - 25];
t.MidPoint = [s.Position(1) + 80, s.Position(2) - 15];
end

function transizione(ch, da, a, ora_da, ora_a, testo, ordine)
t = Stateflow.Transition(ch);
t.Source = da;
t.Destination = a;
t.SourceOClock = ora_da;
t.DestinationOClock = ora_a;
t.LabelString = testo;
t.ExecutionOrder = ordine;
end

function funzione(ch, nome, pos, firma, righe, tipi)
f = Stateflow.EMFunction(ch);
f.Name = nome;
f.Position = pos;
f.LabelString = firma;
f.Script = strjoin(righe, newline);
for i = 1:size(tipi, 1)
    d = f.find('-isa', 'Stateflow.Data', 'Name', tipi{i, 1});
    d.DataType = tipi{i, 2};
end
end

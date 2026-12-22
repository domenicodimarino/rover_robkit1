function build_g0_fdir(forza)
%BUILD_G0_FDIR Crea il modello g0_fdir.slx.
%   Guasti del G0 e reazione locale, chiamato ogni 10 ms da tMotor prima del
%   controllo delle ruote. Soglie in g0_fdir_params.m.
%   - Driver (Stateflow): guasto con almeno n_bassi letture basse della linea
%     EN/FAULT nella finestra, solo a driver attivo e con la tensione nei
%     limiti. La linea è unica per i due canali. Resta fino al riavvio.
%   - Tensione (Stateflow): guasto fuori da v_min..v_max per n_tensione
%     periodi; rientra con isteresi. All'accensione aspetta la tensione per
%     n_avvio periodi.
%   - Encoder (Stateflow): una ruota comandata non conta, ma l'altra ruota e il
%     giroscopio dicono che gira. Resta fino al riavvio. Con l'IMU guasta o
%     tutte e due le ruote senza conteggi decide g0_motor_ctrl (ruota bloccata).
%   - Uscite: guasti (bit di ROVER_G0_FAULT_*), ferma (motori fermi per driver
%     o tensione), riferimenti limitati a v_degradata con un encoder guasto,
%     velocità e conteggi delle ruote con la stima al posto dell'encoder guasto.
%     esame_r/l dicono a g0_motor_ctrl che l'encoder è sotto controllo.
%     Encoder e IMU guasti insieme: la velocità della ruota non si conosce più,
%     motori fermi e ruota segnalata come bloccata.
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_FDIR(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_fdir';
p      = g0_fdir_params();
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

ingressi = {'stby', 'boolean'; 'linea_alta', 'boolean'; 'vbatt_mv', 'uint16'; ...
            'imu_guasta', 'boolean'; 'gyro_z', 'single'; ...
            'vel_r', 'single'; 'vel_l', 'single'; 'ticks_r', 'int16'; 'ticks_l', 'int16'; ...
            'w_rif_r', 'single'; 'w_rif_l', 'single'; ...
            'bloccata_r', 'boolean'; 'bloccata_l', 'boolean'; ...
            'v_cmd', 'single'; 'omega_cmd', 'single'};
for k = 1:size(ingressi, 1)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{k, 1}], ...
              'OutDataTypeStr', ingressi{k, 2}, 'SampleTime', num2str(p.ts), ...
              'Position', [40 50 * k 70 14 + 50 * k]);
end

funzione(mdl, 'Limiti', [180 120 300 200], codice_limiti(p));
funzione(mdl, 'Linea',  [380 40 500 120],  codice_linea(p));
funzione(mdl, 'Stima',  [180 300 300 480], codice_stima(p));
funzione(mdl, 'Uscite', [820 100 980 700], codice_uscite(p));

% Driver
ch = grafico(mdl, 'Driver', [580 40 700 100], p.ts, {'n_bassi', 'uint8'}, {'driver', 'boolean'}, {});
a = stato(ch, [40 40 170 80], 'Regolare\nentry:\ndriver = false;');
b = stato(ch, [340 40 170 80], 'Guasto\nentry:\ndriver = true;');
iniziale(ch, a);
transizione(ch, a, b, 3, 9, sprintf('[n_bassi >= uint8(%d)]', p.n_bassi));

% Tensione
ch = grafico(mdl, 'Tensione', [380 160 500 240], p.ts, ...
             {'fuori', 'boolean'; 'rientro', 'boolean'}, {'tensione', 'boolean'}, {'n', 'uint8'});
a = stato(ch, [40 40 180 100], 'Avvio\nentry:\ntensione = false;\nn = uint8(0);\nduring:\nn = n + 1;');
b = stato(ch, [340 40 180 130], ['Regolare\nentry:\ntensione = false;\nn = uint8(0);\nduring:\n' ...
          'if fuori\n  n = n + 1;\nelse\n  n = uint8(0);\nend']);
c = stato(ch, [640 40 180 130], ['Fuori\nentry:\ntensione = true;\nn = uint8(0);\nduring:\n' ...
          'if rientro\n  n = n + 1;\nelse\n  n = uint8(0);\nend']);
iniziale(ch, a);
transizione(ch, a, b, 3, 9, sprintf('[~fuori || n + 1 >= %d]', p.n_avvio));
transizione(ch, b, c, 2, 10, sprintf('[fuori && n + 1 >= %d]', p.n_tensione));
transizione(ch, c, b, 8, 4, sprintf('[rientro && n + 1 >= %d]', p.n_rientro));

% Encoder
ch = grafico(mdl, 'Encoder', [580 300 700 400], p.ts, ...
             {'sospetta_r', 'boolean'; 'sospetta_l', 'boolean'}, ...
             {'encoder_r', 'boolean'; 'encoder_l', 'boolean'}, {'n_r', 'uint8'; 'n_l', 'uint8'});
a = stato(ch, [40 100 220 210], ['Regolari\nentry:\nencoder_r = false;\nencoder_l = false;\n' ...
          'n_r = uint8(0);\nn_l = uint8(0);\nduring:\n' ...
          'if sospetta_r\n  n_r = n_r + 1;\nelse\n  n_r = uint8(0);\nend\n' ...
          'if sospetta_l\n  n_l = n_l + 1;\nelse\n  n_l = uint8(0);\nend']);
b = stato(ch, [440 40 180 80], 'Destro\nentry:\nencoder_r = true;');
c = stato(ch, [440 260 180 80], 'Sinistro\nentry:\nencoder_l = true;');
iniziale(ch, a);
% Condizioni esclusive: sospetta_r vuole la sinistra in moto e viceversa
transizione(ch, a, b, 2, 9, sprintf('[sospetta_r && n_r + 1 >= %d]', p.n_encoder));
transizione(ch, a, c, 4, 9, sprintf('[sospetta_l && n_l + 1 >= %d]', p.n_encoder));

collega(mdl, 'Limiti',   {'vbatt_mv/1'});
collega(mdl, 'Linea',    {'stby/1', 'linea_alta/1', 'Limiti/1'});
collega(mdl, 'Driver',   {'Linea/1'});
collega(mdl, 'Tensione', {'Limiti/1', 'Limiti/2'});
collega(mdl, 'Stima',    {'vel_r/1', 'vel_l/1', 'gyro_z/1', 'imu_guasta/1', 'w_rif_r/1', 'w_rif_l/1', ...
                          'bloccata_r/1', 'bloccata_l/1'});
collega(mdl, 'Encoder',  {'Stima/3', 'Stima/4'});
collega(mdl, 'Uscite',   {'Driver/1', 'Tensione/1', 'Encoder/1', 'Encoder/2', 'imu_guasta/1', ...
                          'bloccata_r/1', 'bloccata_l/1', 'Stima/1', 'Stima/2', 'vel_r/1', 'vel_l/1', ...
                          'ticks_r/1', 'ticks_l/1', 'v_cmd/1', 'omega_cmd/1'});

uscite = {'guasti', 'ferma', 'v_rif', 'omega_rif', 'vel_ruota_r', 'vel_ruota_l', 'conteggi_r', 'conteggi_l', ...
          'esame_r', 'esame_l'};
sorgenti = [arrayfun(@(k) sprintf('Uscite/%d', k), 1:8, 'UniformOutput', false), {'Stima/3', 'Stima/4'}];
for k = 1:numel(uscite)
    add_block('simulink/Sinks/Out1', [mdl '/' uscite{k}], 'Position', [1080 60 + 60 * k 1110 74 + 60 * k]);
    add_line(mdl, sorgenti{k}, [uscite{k} '/1'], 'autorouting', 'smart');
end

g0_codegen_config(mdl, p.ts);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

function funzione(mdl, nome, pos, testo)
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/' nome], 'Position', pos);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/' nome]);
em.Script = testo;
end

function ch = grafico(mdl, nome, pos, Ts, ingressi, uscite, locali)
add_block('sflib/Chart', [mdl '/' nome], 'Position', pos);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/' nome]);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = num2str(Ts);
ch.ExecuteAtInitialization = true;
gruppi = {'Input', ingressi; 'Output', uscite; 'Local', locali};
for g = 1:3
    dati = gruppi{g, 2};
    for k = 1:size(dati, 1)
        d = Stateflow.Data(ch);
        d.Name = dati{k, 1}; d.Scope = gruppi{g, 1}; d.DataType = dati{k, 2};
    end
end
end

function s = stato(ch, pos, testo)
s = Stateflow.State(ch);
s.Position = pos;
s.LabelString = sprintf(testo);
end

function iniziale(ch, s)
t = Stateflow.Transition(ch);
t.Destination = s; t.DestinationOClock = 0;
x = s.Position(1) + s.Position(3) / 2;
t.SourceEndpoint = [x s.Position(2) - 25]; t.MidPoint = [x s.Position(2) - 15];
end

function transizione(ch, da, a, oraDa, oraA, testo)
t = Stateflow.Transition(ch);
t.Source = da;
t.Destination = a;
t.SourceOClock = oraDa;
t.DestinationOClock = oraA;
t.LabelString = testo;
end

function collega(mdl, blocco, sorgenti)
for k = 1:numel(sorgenti)
    add_line(mdl, sorgenti{k}, sprintf('%s/%d', blocco, k), 'autorouting', 'smart');
end
end

function s = num(x)
% Costante single con tutte le cifre utili
s = sprintf('single(%.9g)', x);
end

function s = codice_limiti(p)
s = strjoin({
'function [fuori, rientro] = limiti(vbatt_mv)'
'%#codegen'
'% Tensione dei motori fuori dai limiti; rientro solo dentro limiti più stretti.'
sprintf('fuori = (vbatt_mv < uint16(%d)) || (vbatt_mv > uint16(%d));', p.v_min, p.v_max)
sprintf('rientro = (vbatt_mv >= uint16(%d)) && (vbatt_mv <= uint16(%d));', p.v_min_ok, p.v_max_ok)
'end'
}, newline);
end

function s = codice_linea(p)
s = strjoin({
'function n_bassi = linea(stby, linea_alta, fuori)'
'%#codegen'
'% Letture basse di EN/FAULT nell''ultima finestra, a driver attivo.'
sprintf('N = uint8(%d);', p.n_finestra)
sprintf('RISVEGLIO = uint8(%d);', p.n_risveglio)
'persistent basse pos conta attesa'
'if isempty(basse)'
sprintf('    basse = false(1, %d);', p.n_finestra)
'    pos = uint8(1);'
'    conta = uint8(0);'
'    attesa = uint8(0);'
'end'
'if ~stby || fuori'
sprintf('    basse = false(1, %d);', p.n_finestra)
'    pos = uint8(1);'
'    conta = uint8(0);'
'    attesa = uint8(0);'
'elseif attesa < RISVEGLIO'
'    attesa = attesa + uint8(1);'
'else'
'    if basse(pos)'
'        conta = conta - uint8(1);'
'    end'
'    basse(pos) = ~linea_alta;'
'    if ~linea_alta'
'        conta = conta + uint8(1);'
'    end'
'    if pos >= N'
'        pos = uint8(1);'
'    else'
'        pos = pos + uint8(1);'
'    end'
'end'
'n_bassi = conta;'
'end'
}, newline);
end

function s = codice_stima(p)
s = strjoin({
'function [stima_r, stima_l, sospetta_r, sospetta_l] = stima(vel_r, vel_l, gyro_z, imu_guasta, w_rif_r, w_rif_l, bloccata_r, bloccata_l)'
'%#codegen'
'% Velocità di ogni ruota dall''altra ruota e dal giroscopio [conteggi/s]:'
'% rotazione positiva = la destra va più veloce della sinistra.'
['diff = gyro_z * ' num(p.conteggi_per_rad) ';']
'stima_r = vel_l + diff;'
'stima_l = vel_r - diff;'
'% A rover fermo resta solo l''errore del giroscopio'
['if abs(stima_r) < ' num(p.vel_ferma) ' && abs(vel_l) < ' num(p.vel_ferma)]
'    stima_r = single(0);'
'end'
['if abs(stima_l) < ' num(p.vel_ferma) ' && abs(vel_r) < ' num(p.vel_ferma)]
'    stima_l = single(0);'
'end'
'% Con una ruota bloccata l''altra sta frenando: la sua misura arriva dopo il giroscopio'
'valida = ~imu_guasta && ~bloccata_r && ~bloccata_l;'
'sospetta_r = valida && non_conta(vel_r, vel_l, stima_r, w_rif_r);'
'sospetta_l = valida && non_conta(vel_l, vel_r, stima_l, w_rif_l);'
'end'
''
'function s = non_conta(vel, altra, stima, rif)'
['FERMA = ' num(p.vel_ferma) ';']
['STIMA = ' num(p.vel_stima) ';']
['RIF   = ' num(p.w_rif_min) ';']
'verso = (rif >= RIF && stima >= STIMA) || (rif <= -RIF && stima <= -STIMA);'
's = verso && (abs(vel) < FERMA) && (abs(altra) >= FERMA);'
'end'
}, newline);
end

function s = codice_uscite(p)
s = strjoin({
['function [guasti, ferma, v_rif, omega_rif, vel_ruota_r, vel_ruota_l, conteggi_r, conteggi_l] = ' ...
 'uscite(driver, tensione, encoder_r, encoder_l, imu_guasta, bloccata_r, bloccata_l, ' ...
 'stima_r, stima_l, vel_r, vel_l, ticks_r, ticks_l, v_cmd, omega_cmd)']
'%#codegen'
'% Bit di ROVER_G0_FAULT_* (rover_params.h), arresto locale e valori per il controllo.'
['V_MAX = ' num(p.v_degradata) ';']
['MEZZO_PASSO = ' num(p.passo / 2) ';']
['TS = ' num(p.ts) ';']
'persistent resto'
'if isempty(resto)'
'    resto = single(0);'
'end'
''
'% Senza encoder e senza giroscopio la velocità della ruota non si conosce'
'ignota_r = encoder_r && imu_guasta;'
'ignota_l = encoder_l && imu_guasta;'
'ferma = driver || tensione || ignota_r || ignota_l;'
''
'guasti = uint8(0);'
'if driver'
'    guasti = bitor(guasti, uint8(3));'
'end'
'if encoder_r'
'    guasti = bitor(guasti, uint8(8));'
'end'
'if encoder_l'
'    guasti = bitor(guasti, uint8(4));'
'end'
'if bloccata_r || ignota_r'
'    guasti = bitor(guasti, uint8(32));'
'end'
'if bloccata_l || ignota_l'
'    guasti = bitor(guasti, uint8(16));'
'end'
'if imu_guasta'
'    guasti = bitor(guasti, uint8(64));'
'end'
'if tensione'
'    guasti = bitor(guasti, uint8(128));'
'end'
''
'% Con un encoder guasto le due ruote restano entro V_MAX, con la stessa curva'
'v_rif = v_cmd;'
'omega_rif = omega_cmd;'
'if encoder_r || encoder_l'
'    m = abs(v_cmd) + MEZZO_PASSO * abs(omega_cmd);'
'    if m > V_MAX'
'        s = V_MAX / m;'
'        v_rif = v_cmd * s;'
'        omega_rif = omega_cmd * s;'
'    end'
'end'
''
'% Velocità e conteggi stimati al posto di quelli dell''encoder guasto'
'vel_ruota_r = vel_r;'
'vel_ruota_l = vel_l;'
'conteggi_r = ticks_r;'
'conteggi_l = ticks_l;'
'if encoder_r && ~imu_guasta'
'    vel_ruota_r = stima_r;'
'    resto = resto + stima_r * TS;'
'    conteggi_r = int16(fix(resto));'
'    resto = resto - single(conteggi_r);'
'elseif encoder_l && ~imu_guasta'
'    vel_ruota_l = stima_l;'
'    resto = resto + stima_l * TS;'
'    conteggi_l = int16(fix(resto));'
'    resto = resto - single(conteggi_l);'
'end'
'end'
}, newline);
end

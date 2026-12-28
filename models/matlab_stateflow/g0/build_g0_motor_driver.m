function build_g0_motor_driver(forza)
%BUILD_G0_MOTOR_DRIVER Crea il modello g0_motor_driver.slx.
%   Driver dei motori e degli encoder del G0, chiamato ogni 10 ms da tMotor.
%   - Stati (Stateflow): Spento -> Avvio (un periodo, STBY e REF alti, PWM a
%     zero, per il risveglio dello STSPIN240) -> Attivo; con enable falso
%     torna in Spento.
%   - Uscite: duty con segno di ogni ruota (positivo = avanti) -> registri.
%     Ruota destra = canale A. Con a_modulato vero, PHASE modulato (locked
%     anti-phase): PWM_A fisso al massimo, duty di PHASE_A = (1 + d)/2 su
%     TIM17, perché il canale A della nostra scheda non funziona con PWM sotto
%     il 100%; il duty resta entro 0,4 da quello che corrisponde alla velocità
%     della ruota, in salita e in discesa, perché da ferma un gradino a 0,5 fa
%     già intervenire a volte la protezione dello STSPIN240 (fino a 0,45 mai);
%     il limite è l'ingresso salto_a, valido da 0,4 a 0,5 e altrimenti 0,4: solo
%     le prove di partenza lo alzano;
%     con l'encoder destro guasto (velocità sempre zero) la ruota resta entro
%     0,4. Con a_modulato falso (schede sane), PWM su
%     TIM1 e PHASE_A per il verso, come il canale B. Ruota sinistra = canale
%     B, PWM su TIM16 e PHASE_B per il verso. Se cmd_seq (contatore dei
%     comandi) non cambia per ROVER_TIMEOUT_G0_CMD_MS (rover_params.h),
%     i duty valgono zero.
%   - Encoder: conteggi del periodo con segno corretto (avanti positivo) e
%     velocità in conteggi/s su una finestra variabile di 1..10 periodi, che
%     si allunga quando la ruota è lenta.
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_MOTOR_DRIVER(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_motor_driver';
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

% Ingressi
ingressi = {'enable', 'boolean'; 'duty_r', 'single'; 'duty_l', 'single'; ...
            'enc_r', 'uint16'; 'enc_l', 'uint16'; 'cmd_seq', 'uint16'; ...
            'a_modulato', 'boolean'; 'salto_a', 'single'};
for k = 1:size(ingressi, 1)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{k, 1}], ...
              'OutDataTypeStr', ingressi{k, 2}, 'SampleTime', num2str(Ts), ...
              'Position', [40 40 + 60 * k 70 54 + 60 * k]);
end

% Stati del driver
add_block('sflib/Chart', [mdl '/Stati'], 'Position', [180 60 300 160]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/Stati']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = num2str(Ts);
ch.ExecuteAtInitialization = true;

d = Stateflow.Data(ch); d.Name = 'enable'; d.Scope = 'Input';  d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'stby';   d.Scope = 'Output'; d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'ref';    d.Scope = 'Output'; d.DataType = 'boolean';
d = Stateflow.Data(ch); d.Name = 'attivo'; d.Scope = 'Output'; d.DataType = 'boolean';

sSp = Stateflow.State(ch);
sSp.Position = [40 40 160 90];
sSp.LabelString = sprintf('Spento\nentry:\nstby = false;\nref = false;\nattivo = false;');

sAv = Stateflow.State(ch);
sAv.Position = [280 40 160 90];
sAv.LabelString = sprintf('Avvio\nentry:\nstby = true;\nref = true;\nattivo = false;');

sAt = Stateflow.State(ch);
sAt.Position = [520 40 160 90];
sAt.LabelString = sprintf('Attivo\nentry:\nattivo = true;');

t = Stateflow.Transition(ch);
t.Destination = sSp; t.DestinationOClock = 0;
t.SourceEndpoint = [120 15]; t.MidPoint = [120 25];

t = Stateflow.Transition(ch);
t.Source = sSp; t.Destination = sAv;
t.SourceOClock = 2; t.DestinationOClock = 10;
t.LabelString = '[enable]';

t = Stateflow.Transition(ch);
t.Source = sAv; t.Destination = sSp;
t.SourceOClock = 8; t.DestinationOClock = 4;
t.LabelString = '[~enable]';

t = Stateflow.Transition(ch);
t.Source = sAv; t.Destination = sAt;
t.SourceOClock = 2; t.DestinationOClock = 10;
t.LabelString = '[enable]';

t = Stateflow.Transition(ch);
t.Source = sAt; t.Destination = sSp;
t.SourceOClock = 6; t.DestinationOClock = 6;
t.MidPoint = [360 200];
t.LabelString = '[~enable]';

% Uscite verso i registri
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Uscite'], ...
          'Position', [380 60 500 200]);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Uscite']);
em.Script = codice_uscite(timeout_comandi_ms(mdlDir), Ts);

% Encoder
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Encoder'], ...
          'Position', [380 260 500 360]);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Encoder']);
em.Script = codice_encoder();

% Uscite del modello
uscite = {'stby', 'Stati/1'; 'ref', 'Stati/2'; ...
          'ccr_a', 'Uscite/1'; 'ccr_ph_a', 'Uscite/2'; 'mod_a', 'Uscite/3'; ...
          'ph_a', 'Uscite/4'; 'ccr_b', 'Uscite/5'; 'ph_b', 'Uscite/6'; ...
          'ticks_r', 'Encoder/1'; 'ticks_l', 'Encoder/2'; ...
          'vel_r', 'Encoder/3'; 'vel_l', 'Encoder/4'};
for k = 1:size(uscite, 1)
    add_block('simulink/Sinks/Out1', [mdl '/' uscite{k, 1}], ...
              'Position', [600 20 + 40 * k 630 34 + 40 * k]);
end

add_line(mdl, 'enable/1', 'Stati/1',  'autorouting', 'smart');
add_line(mdl, 'Stati/3',  'Uscite/1', 'autorouting', 'smart');
add_line(mdl, 'duty_r/1', 'Uscite/2', 'autorouting', 'smart');
add_line(mdl, 'duty_l/1', 'Uscite/3', 'autorouting', 'smart');
add_line(mdl, 'cmd_seq/1', 'Uscite/4', 'autorouting', 'smart');
add_line(mdl, 'Encoder/3', 'Uscite/5', 'autorouting', 'smart');
add_line(mdl, 'a_modulato/1', 'Uscite/6', 'autorouting', 'smart');
add_line(mdl, 'salto_a/1', 'Uscite/7', 'autorouting', 'smart');
add_line(mdl, 'enc_r/1',  'Encoder/1', 'autorouting', 'smart');
add_line(mdl, 'enc_l/1',  'Encoder/2', 'autorouting', 'smart');
for k = 1:size(uscite, 1)
    add_line(mdl, uscite{k, 2}, [uscite{k, 1} '/1'], 'autorouting', 'smart');
end

g0_codegen_config(mdl, Ts);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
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

function s = codice_uscite(timeout_ms, Ts)
s = strjoin({
'function [ccr_a, ccr_ph_a, mod_a, ph_a, ccr_b, ph_b] = uscite(attivo, duty_r, duty_l, cmd_seq, vel_r, a_modulato, salto_a)'
'%#codegen'
'% Duty con segno (positivo = avanti) -> registri dei due canali dello STSPIN240.'
'% Comando scaduto (cmd_seq fermo per CMD_TIMEOUT periodi): duty a zero.'
'% Periodi: TIM1/TIM16 49960 conteggi (1,28 kHz), TIM17 6400 (1,25 kHz).'
'PWM_PERIODO = single(49960);'
'PWM_MAX     = uint16(49957);   % mai il 100% pieno, come il firmware ST'
'PH_PERIODO  = single(6400);'
'DUTY_MAX    = single(0.9);     % uguale sulle due ruote; sul canale A duty di PHASE tra 5% e 95%'
'DUTY_ZERO   = single(0.01);    % sotto: motore libero, nessuna corrente'
'PH_A_ALTO_AVANTI = true;       % canale A, ruota destra'
'PH_B_ALTO_AVANTI = false;      % canale B, ruota sinistra: avanti = PHASE_B basso'
sprintf('CMD_TIMEOUT = uint16(%d);      %% %d ms, ROVER_TIMEOUT_G0_CMD_MS', round(timeout_ms / 1000 / Ts), timeout_ms)
'VEL_PER_DUTY = single(1570);   % conteggi/s per duty 1 (1415 a 0,9, ruote sollevate, 6 V)'
'DUTY_SALTO  = single(0.4);     % gradino massimo da ferma: 0,45 mai la protezione, 0,5 a volte'
'SALTO_PROVE = single(0.5);     % massimo ammesso per salto_a'
''
'persistent seq_prec eta'
'if isempty(eta)'
'    seq_prec = cmd_seq;'
'    eta = CMD_TIMEOUT;'
'end'
'if cmd_seq ~= seq_prec'
'    eta = uint16(0);'
'elseif eta < CMD_TIMEOUT'
'    eta = eta + 1;'
'end'
'seq_prec = cmd_seq;'
''
'ccr_a = uint16(0);'
'ccr_ph_a = uint16(0);'
'mod_a = false;'
'ph_a = false;'
'ccr_b = uint16(0);'
'ph_b = false;'
'if ~attivo || eta >= CMD_TIMEOUT'
'    return;'
'end'
''
'% Duty non valido (NaN, infinito o fuori da [-1, 1]): motore fermo. Il confronto'
'% con NaN è sempre falso, quindi la condizione resta scritta in positivo.'
'd_dx = single(0);'
'if abs(duty_r) <= single(1)'
'    d_dx = duty_r;'
'end'
'd_sx = single(0);'
'if abs(duty_l) <= single(1)'
'    d_sx = duty_l;'
'end'
'd_dx = min(max(d_dx, -DUTY_MAX), DUTY_MAX);'
'd_sx = min(max(d_sx, -DUTY_MAX), DUTY_MAX);'
''
'% Canale A modulato: tensione media = (2 * duty di PHASE - 1) nel verso di PHASE alto.'
'% Tensione applicata entro il limite (DUTY_SALTO) da quella che corrisponde alla velocità della'
'% ruota (forza contro-elettromotrice), in salita e in discesa: limita la corrente in'
'% partenza, in inversione e in frenata; passano interi i gradini entro DUTY_SALTO.'
'% Con l''encoder destro fermo (guasto) la ruota non supera DUTY_SALTO.'
'if abs(d_dx) >= DUTY_ZERO'
'    if a_modulato'
'        % Limite chiesto non valido (anche NaN): DUTY_SALTO'
'        salto = DUTY_SALTO;'
'        if salto_a > DUTY_SALTO && salto_a <= SALTO_PROVE'
'            salto = salto_a;'
'        end'
'        d_vel = vel_r / VEL_PER_DUTY;'
'        d_dx = min(max(d_dx, d_vel - salto), d_vel + salto);'
'        d_dx = min(max(d_dx, -DUTY_MAX), DUTY_MAX);'
'        if ~PH_A_ALTO_AVANTI'
'            d_dx = -d_dx;'
'        end'
'        ccr_a = PWM_MAX;'
'        ccr_ph_a = uint16(single(0.5) * (single(1) + d_dx) * PH_PERIODO);'
'        mod_a = true;'
'    else'
'        % Canale A sano: PWM proporzionale, verso con PHASE_A'
'        ccr_a = min(uint16(abs(d_dx) * PWM_PERIODO), PWM_MAX);'
'        ph_a = (d_dx > single(0)) == PH_A_ALTO_AVANTI;'
'    end'
'end'
''
'% Canale B: PWM proporzionale, verso con PHASE_B'
'if abs(d_sx) >= DUTY_ZERO'
'    ccr_b = min(uint16(abs(d_sx) * PWM_PERIODO), PWM_MAX);'
'    ph_b = (d_sx > single(0)) == PH_B_ALTO_AVANTI;'
'end'
'end'
}, newline);
end

function s = codice_encoder()
s = strjoin({
'function [ticks_r, ticks_l, vel_r, vel_l] = encoder(enc_r, enc_l)'
'%#codegen'
'% Contatori degli encoder (16 bit bassi) -> conteggi del periodo con segno'
'% (avanti positivo) e velocità in conteggi/s su una finestra variabile.'
'TS        = single(0.01);'
'N_MAX     = 10;              % finestra massima: 100 ms'
'MIN_TICKS = int32(20);       % finestra più corta con almeno 20 conteggi'
'SEGNO_R   = int32(-1);       % in avanti i contatori scendono'
'SEGNO_L   = int32(-1);'
''
'persistent prec_r prec_l buf_r buf_l primo'
'if isempty(primo)'
'    prec_r = uint16(0);'
'    prec_l = uint16(0);'
'    buf_r = zeros(1, N_MAX, ''int32'');'
'    buf_l = zeros(1, N_MAX, ''int32'');'
'    primo = true;'
'end'
'if primo'
'    prec_r = enc_r;'
'    prec_l = enc_l;'
'    primo = false;'
'end'
''
'dr = SEGNO_R * delta16(enc_r, prec_r);'
'dl = SEGNO_L * delta16(enc_l, prec_l);'
'prec_r = enc_r;'
'prec_l = enc_l;'
''
'buf_r = [dr, buf_r(1:N_MAX - 1)];'
'buf_l = [dl, buf_l(1:N_MAX - 1)];'
''
'ticks_r = int16(dr);'
'ticks_l = int16(dl);'
'vel_r = velocita(buf_r, MIN_TICKS, TS);'
'vel_l = velocita(buf_l, MIN_TICKS, TS);'
'end'
''
'function d = delta16(ora, prima)'
'% Differenza tra due letture di un contatore a 16 bit, con il giro del contatore'
'd = int32(ora) - int32(prima);'
'if d > int32(32767)'
'    d = d - int32(65536);'
'elseif d < int32(-32768)'
'    d = d + int32(65536);'
'end'
'end'
''
'function v = velocita(buf, min_ticks, ts)'
'% Somma i periodi più recenti finché bastano i conteggi o finisce il buffer'
'somma = int32(0);'
'n = int32(0);'
'for k = 1:numel(buf)'
'    somma = somma + buf(k);'
'    n = int32(k);'
'    if abs(somma) >= min_ticks'
'        break;'
'    end'
'end'
'v = single(somma) / (single(n) * ts);'
'end'
}, newline);
end

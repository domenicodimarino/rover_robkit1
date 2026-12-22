function build_g0_motor_ctrl(forza)
%BUILD_G0_MOTOR_CTRL Crea il modello g0_motor_ctrl.slx.
%   Controllo di velocità delle due ruote, chiamato ogni 10 ms da tMotor tra
%   rover_unicycle e g0_motor_driver. Parametri in g0_pid_params.m.
%   - Limite: se una ruota supera w_max, le due velocità si riducono della
%     stessa proporzione, così la curva resta uguale.
%   - Ruote: per ogni ruota anticipo dal modello del motore (velocità,
%     attrito, accelerazione) più PID discreto con anti-windup a clamping.
%     L'errore è rispetto al riferimento filtrato con il ritardo atteso di
%     motore e misura, così l'integrale non si carica durante le rampe.
%     Da ferma, duty minimo di stacco che cresce finché la ruota non si
%     muove, con l'integrale fermo; dopo n_stacco periodi senza moto la ruota è bloccata
%     e il duty resta zero finché il riferimento non torna a zero.
%     Il duty non spinge mai nel verso opposto al riferimento.
%   - Arresto: con una ruota bloccata si fermano tutte e due, altrimenti il
%     rover girerebbe su se stesso.
%   - Ingressi: attivo (falso = tutto a zero), w_rif_r e w_rif_l [rad/s],
%     vel_r e vel_l [conteggi/s] del passo precedente di g0_motor_driver,
%     esame_r e esame_l (g0_fdir sta controllando l'encoder: i periodi senza
%     moto non si contano).
%   - Uscite: duty_r e duty_l, saturo_r/l (duty limitato), bloccata_r/l.
%   Se il modello esiste già non viene toccato, salvo BUILD_G0_MOTOR_CTRL(true).
%   Il codice si genera con run_g0_codegen.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

if nargin < 1
    forza = false;
end

mdl    = 'g0_motor_ctrl';
p      = g0_pid_params();
Ts     = p.ts;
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

ingressi = {'attivo', 'boolean'; 'w_rif_r', 'single'; 'w_rif_l', 'single'; ...
            'vel_r', 'single'; 'vel_l', 'single'; ...
            'esame_r', 'boolean'; 'esame_l', 'boolean'};
for k = 1:size(ingressi, 1)
    add_block('simulink/Sources/In1', [mdl '/' ingressi{k, 1}], ...
              'OutDataTypeStr', ingressi{k, 2}, 'SampleTime', num2str(Ts), ...
              'Position', [40 40 + 60 * k 70 54 + 60 * k]);
end

funzione(mdl, 'Limite',  [160 140 280 220], codice_limite(p));
funzione(mdl, 'Destra',  [380 60 520 180],  codice_ruota(p));
funzione(mdl, 'Sinistra', [380 260 520 380], codice_ruota(p));

funzione(mdl, 'Arresto', [560 60 620 180], strjoin({
'function [d_r, d_l] = arresto(duty_r, duty_l, bloccata_r, bloccata_l)'
'%#codegen'
'd_r = duty_r;'
'd_l = duty_l;'
'if bloccata_r || bloccata_l'
'    d_r = single(0);'
'    d_l = single(0);'
'end'
'end'
}, newline));

add_line(mdl, 'w_rif_r/1', 'Limite/1', 'autorouting', 'smart');
add_line(mdl, 'w_rif_l/1', 'Limite/2', 'autorouting', 'smart');
ruote = {'Destra', 'r'; 'Sinistra', 'l'};
for k = 1:2
    add_line(mdl, 'attivo/1', [ruote{k, 1} '/1'], 'autorouting', 'smart');
    add_line(mdl, sprintf('Limite/%d', k), [ruote{k, 1} '/2'], 'autorouting', 'smart');
    add_line(mdl, ['vel_' ruote{k, 2} '/1'], [ruote{k, 1} '/3'], 'autorouting', 'smart');
    add_line(mdl, ['esame_' ruote{k, 2} '/1'], [ruote{k, 1} '/5'], 'autorouting', 'smart');
end

for k = 1:2
    em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/' ruote{k, 1}]);
    d = find(em, '-isa', 'Stateflow.Data', 'Name', 'altra_bloccata');
    d.DataType = 'boolean';
end

nomi = {'duty', 'saturo', 'bloccata'};
for j = 1:3
    for k = 1:2
        nome = [nomi{j} '_' ruote{k, 2}];
        y = 40 + 40 * (2 * (j - 1) + k);
        add_block('simulink/Sinks/Out1', [mdl '/' nome], 'Position', [640 y 670 y + 14]);
        if j == 1
            add_line(mdl, sprintf('Arresto/%d', k), [nome '/1'], 'autorouting', 'smart');
        else
            add_line(mdl, sprintf('%s/%d', ruote{k, 1}, j), [nome '/1'], 'autorouting', 'smart');
        end
    end
end

for k = 1:2
    add_line(mdl, [ruote{k, 1} '/1'], sprintf('Arresto/%d', k), 'autorouting', 'smart');
    add_line(mdl, [ruote{k, 1} '/3'], sprintf('Arresto/%d', k + 2), 'autorouting', 'smart');
    rit = ['Ritardo_' ruote{k, 2}];
    add_block('simulink/Discrete/Unit Delay', [mdl '/' rit], 'InitialCondition', 'false', ...
              'SampleTime', num2str(Ts), 'Position', [440 340 + 80 * k 470 370 + 80 * k]);
    add_line(mdl, [ruote{k, 1} '/3'], [rit '/1'], 'autorouting', 'smart');
    add_line(mdl, [rit '/1'], [ruote{3 - k, 1} '/4'], 'autorouting', 'smart');
end

g0_codegen_config(mdl, Ts);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('Creato %s\n', file);
end

function funzione(mdl, nome, pos, testo)
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/' nome], 'Position', pos);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/' nome]);
em.Script = testo;
end

function s = num(x)
% Costante single con tutte le cifre utili
s = sprintf('single(%.9g)', x);
end

function s = codice_limite(p)
s = strjoin({
'function [w_r, w_l] = limite(w_rif_r, w_rif_l)'
'%#codegen'
'% Riduce insieme le due ruote se una supera la velocità massima.'
['W_MAX = ' num(p.w_max) ';']
'w_r = w_rif_r;'
'w_l = w_rif_l;'
'm = max(abs(w_rif_r), abs(w_rif_l));'
'if m > W_MAX'
'    s = W_MAX / m;'
'    w_r = w_rif_r * s;'
'    w_l = w_rif_l * s;'
'end'
'end'
}, newline);
end

function s = codice_ruota(p)
s = strjoin({
'function [duty, saturo, bloccata] = ruota(attivo, w_rif, vel, altra_bloccata, esame)'
'%#codegen'
'% Anticipo + PID di una ruota. Velocità in rad/s, duty in [-1, 1].'
['RAD_PER_CONT = ' num(p.rad_per_conteggio) ';']
['W_MIN     = ' num(p.w_min) ';']
['W_LIM     = ' num(1.01 * p.w_max) ';   % dopo Limite il riferimento non lo supera mai']
['DW_MAX    = ' num(p.acc_max * p.ts) ';   % variazione massima nell''anticipo']
['INV_K     = ' num(1 / p.k_nom) ';']
['ATTRITO   = ' num(p.attrito) ';']
['ANT_ACC   = ' num(p.tau_ant / p.ts / p.k_nom) ';   % tau / (Ts K)']
['KP        = ' num(p.kp) ';']
['KI_TS     = ' num(p.ki * p.ts) ';']
['KD_TS     = ' num(p.kd / p.ts) ';']
['A_RIF     = ' num(1 - exp(-p.ts / p.tau_rif)) ';   % filtro del riferimento']
['I_MAX     = ' num(p.i_max) ';']
['STACCO    = ' num(p.stacco) ';']
['D_STACCO  = ' num(p.d_stacco) ';']
['VEL_MOTO  = ' num(p.vel_moto) ';']
['N_STACCO  = uint8(' num2str(p.n_stacco) ');']
['DUTY_MAX  = ' num(p.duty_max) ';']
['SALTO     = ' num(p.duty_salto) ';']
['INV_VEL   = ' num(1 / p.vel_per_duty) ';']
''
'persistent integ rif_prec rif_fil w_prec n_fermo stop'
'if isempty(integ)'
'    integ = single(0);'
'    rif_prec = single(0);'
'    rif_fil = single(0);'
'    w_prec = single(0);'
'    n_fermo = uint8(0);'
'    stop = false;'
'end'
''
'duty = single(0);'
'saturo = false;'
'w = vel * RAD_PER_CONT;'
'dw = w - w_prec;'
'w_prec = w;'
''
'% Riferimento nullo o controllo spento: ruota libera, stato azzerato. Vale anche'
'% per un riferimento NaN: il confronto con NaN è sempre falso, quindi resta scritto'
'% in positivo e il valore usato è zero.'
'rif = single(0);'
'if abs(w_rif) <= W_LIM'
'    rif = w_rif;'
'end'
'if ~attivo || abs(rif) < W_MIN'
'    integ = single(0);'
'    n_fermo = uint8(0);'
'    stop = false;'
'    rif_fil = single(0);'
'    rif_prec = single(0);'
'elseif stop'
'    % Ruota bloccata: duty zero finché il riferimento non torna a zero'
'elseif altra_bloccata'
'    % Fermata per l''altra ruota: non è un blocco, riparte da stato azzerato'
'    integ = single(0);'
'    n_fermo = uint8(0);'
'    rif_fil = single(0);'
'    rif_prec = single(0);'
'else'
'    verso = single(1);'
'    if rif < single(0)'
'        verso = single(-1);'
'    end'
'    if rif_prec * verso < single(0)   % inversione'
'        integ = single(0);'
'    end'
'    acc = min(max(rif - rif_prec, -DW_MAX), DW_MAX);'
'    rif_prec = rif;'
'    rif_fil = rif_fil + A_RIF * (rif - rif_fil);'
'    err = rif_fil - w;'
'    u = INV_K * rif + ATTRITO * verso + ANT_ACC * acc + KP * err + integ - KD_TS * dw;'
''
'    % Pochi conteggi isolati (gioco del riduttore) non sono un movimento'
'    fermo = (abs(vel) < VEL_MOTO);'
'    if fermo'
'        spinta = min(STACCO + D_STACCO * single(n_fermo), SALTO);'
'        if u * verso < spinta'
'            u = spinta * verso;'
'        end'
'        if ~esame'
'            n_fermo = n_fermo + uint8(1);'
'        end'
'        stop = (n_fermo >= N_STACCO);'
'    else'
'        n_fermo = uint8(0);'
'    end'
''
'    % Limiti: mai contro il riferimento, entro SALTO dal duty della velocità, +-DUTY_MAX'
'    d = u;'
'    if d * verso < single(0)'
'        d = single(0);'
'    end'
'    d_vel = vel * INV_VEL;'
'    d = min(max(d, d_vel - SALTO), d_vel + SALTO);'
'    d = min(max(d, -DUTY_MAX), DUTY_MAX);'
'    saturo = (d ~= u);'
''
'    % Integrale fermo durante lo stacco e quando spinge oltre il limite'
'    if ~fermo && (~saturo || (u - d) * err < single(0))'
'        integ = min(max(integ + KI_TS * err, -I_MAX), I_MAX);'
'    end'
'    if ~stop'
'        duty = d;'
'    end'
'end'
'bloccata = stop;'
'end'
}, newline);
end

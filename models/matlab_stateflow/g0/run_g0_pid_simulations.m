function esito = run_g0_pid_simulations()
%RUN_G0_PID_SIMULATIONS Prova in anello chiuso la catena di velocità del G0.
%   Collega i modelli veri (rampe, uniciclo, g0_motor_ctrl, g0_motor_driver)
%   a un modello delle due ruote: primo ordine con attrito, stacco da ferma e
%   conteggi interi dell'encoder. Le prove coprono gli estremi di K, tau,
%   stacco e attrito misurati sul banco. Restituisce una tabella e la scrive
%   in results/g0_pid_simulazioni.csv (cartella locale).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

g0Dir  = fileparts(mfilename('fullpath'));
msDir  = fileparts(g0Dir);
vecchio = path;
ripPath = onCleanup(@() path(vecchio));
addpath(g0Dir, fullfile(msDir, 'braking_ramps'), fullfile(msDir, 'kinematics'));
work = fullfile(tempdir, 'rover_g0_pid');
if ~exist(work, 'dir')
    mkdir(work);
end
cfg = Simulink.fileGenControl('getConfig');
ripCfg = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cfg));
Simulink.fileGenControl('set', 'CacheFolder', work, 'CodeGenFolder', work, 'createDir', true);

banco = crea_banco();
chiudi = onCleanup(@() chiudi_banco(banco));

% Estremi: K [rad/s per duty], tau [s], stacco, attrito
[a, b, c, d] = ndgrid([8.4 8.8 9.5], [0.05 0.09], [0.25 0.35], [0.08 0.11]);
griglia = single([a(:) b(:) c(:) d(:)]);

righe = {};
prove = {'da ferma', 0, 0.05; 'da ferma', 0, 0.10; 'da ferma', 0, 0.15; 'da ferma', 0, 0.20; ...
         'da ferma, indietro', 0, -0.10; 'in moto', 0.10, 0.20; 'in moto', 0.20, 0.10; ...
         'inversione', 0.15, -0.15};
for i = 1:size(prove, 1)
    v0 = prove{i, 2};
    v1 = prove{i, 3};
    t1 = 0.1 + 2 * (v0 ~= 0);
    prof = @(t) deal(v0 * (t >= 0.1 & t < t1) + v1 * (t >= t1), 0 * t);
    s_max = 0; t_max = 0; e_max = 0; red = 0;
    for g = 1:size(griglia, 1)
        % Ruota destra con i parametri della riga, sinistra con quelli opposti
        r = simula(banco, prof, t1 + 3, griglia(g, :), griglia(end + 1 - g, :));
        m = misure(r, t1, v0, v1);
        s_max = max(s_max, m.sovra); t_max = max(t_max, m.assest); e_max = max(e_max, m.errore);
        red = red + r.ridotti;
    end
    righe(end + 1, :) = {sprintf('%s %.2f -> %.2f m/s', prove{i, 1}, v0, v1), s_max, t_max, e_max, red}; %#ok<AGROW>
end
esito = cell2table(righe, 'VariableNames', {'prova', 'sovra_pct', 'assest_s', 'errore_pct', 'ridotti'});
disp(esito);

nom = single([9.0 0.07 0.30 0.095]);

% Rotazione sul posto e curva oltre il limite: rapporto tra le ruote conservato
r = simula(banco, @(t) deal(0 * t, 2 * (t >= 0.1)), 3, nom, nom);
fprintf('Rotazione 2 rad/s: destra %.3f, sinistra %.3f rad/s\n', mean(r.w(end-99:end, :)));
r = simula(banco, @(t) deal(0.2 * (t >= 0.1), 2 * (t >= 0.1)), 3, nom, nom);
w = mean(r.w(end-99:end, :));
fprintf('Curva 0,20 m/s e 2 rad/s: destra %.3f, sinistra %.3f rad/s, rapporto %.3f (atteso %.3f)\n', ...
        w, w(2) / w(1), (0.2 - 0.135) / (0.2 + 0.135));

% Tensione bassa: 0,20 non raggiungibile, poi 0,10. Deve rientrare senza accumulo
basso = single([6.6 0.07 0.33 0.11]);
r = simula(banco, @(t) deal(0.2 * (t >= 0.1 & t < 3) + 0.1 * (t >= 3), 0 * t), 6, basso, basso);
m = misure(r, 3, 0.2, 0.1);
fprintf('Tensione bassa: a 0,20 arriva a %.3f m/s, duty %.2f; rientro a 0,10 in %.2f s, minimo %.3f m/s\n', ...
        0.0325 * mean(r.w(200:299, 1)), r.duty(299, 1), m.assest, 0.0325 * min(r.w(301:end, 1)));

% Ruota destra bloccata: dopo 0,3 s si fermano tutte e due
r = simula(banco, @(t) deal(0.1 * (t >= 0.1), 0 * t), 2, single([9 0.07 1 0.095]), nom);
fprintf('Ruota bloccata: duty destra finale %.2f, massimo %.2f, segnalata %d; sinistra %.3f m/s\n', ...
        r.duty(end, 1), max(r.duty(:, 1)), r.bloccata(end, 1), 0.0325 * r.w(end, 2));

% Arresto dalla velocità massima con le tre frenate
for freno = 0:2
    r = simula(banco, @(t) deal(0.2 * (t >= 0.1 & t < 2), 0 * t), 4, nom, nom, freno);
    k = find(any(r.w(201:end, :) ~= 0, 2), 1, 'last');
    fprintf('Frenata %d: ferme dopo %.2f s, %.0f mm\n', freno, k * 0.01, ...
            1000 * 0.0325 * 0.01 * sum(r.w(201:end, 1)));
end

out = fullfile(g0Dir, 'results');
if ~exist(out, 'dir')
    mkdir(out);
end
writetable(esito, fullfile(out, 'g0_pid_simulazioni.csv'));
end

function chiudi_banco(banco)
set_param(banco, 'FastRestart', 'off');
bdclose('all');
end

function m = misure(r, t1, v0, v1)
Ts = 0.01;
rif = v1 / 0.0325;
i0 = round(t1 / Ts) + 1;
w = r.w(i0:end, :);
salto = sign(v1 - v0);
m.sovra  = max(0, max(max(salto * (w - rif))) / abs(rif) * 100);
fuori = find(any(abs(w / rif - 1) > 0.05, 2), 1, 'last');
if isempty(fuori)
    fuori = 0;
end
m.assest = max(0, fuori * Ts - abs(v1 - v0) / 0.5);
m.errore = max(abs(mean(w(end-99:end, :)) / rif - 1)) * 100;
end

function r = simula(banco, prof, tfin, pr, pl, freno)
if nargin < 6
    freno = 0;
end
Ts = 0.01;
% Un periodo in più negli ingressi: l'ultimo passo cade a volte dopo tfin
n = round(tfin / Ts);
t = (0:n + 1)' * Ts;
[v, om] = prof(t);
ultimo = find(v ~= 0 | om ~= 0, 1, 'last');
modo = zeros(size(t));
modo(ultimo + 1:end) = freno;
ds = Simulink.SimulationData.Dataset;
ds = ds.addElement(timeseries(single(v), t), 'v');
ds = ds.addElement(timeseries(single(om), t), 'omega');
ds = ds.addElement(timeseries(uint8(modo), t), 'freno');
ds = ds.addElement(timeseries(repmat([pr pl], numel(t), 1), t), 'ruote');
in = Simulink.SimulationInput(banco);
in = in.setExternalInput(ds);
in = in.setModelParameter('StopTime', num2str(n * Ts));
out = sim(in);
y = @(i) squeeze(out.yout.getElement(i).Values.Data);
r.w = colonne(y(1));
r.duty = colonne(y(2));
r.bloccata = colonne(y(3));
r.appl = colonne(y(4));
if any(isnan([r.w(:); r.duty(:); r.appl(:)]))
    error('Valori NaN nella simulazione');
end
% Periodi in cui il driver cambia il duty del controllo (un passo di quantizzazione escluso)
attivi = (1:size(r.duty, 1))' > 5;
r.ridotti = sum(attivi & abs(r.appl(:, 1) - r.duty(:, 1)) > 0.005 & abs(r.duty(:, 1)) > 0.01);
end

function x = colonne(x)
if size(x, 2) ~= 2
    x = x';
end
x = double(x);
end

function banco = crea_banco()
banco = 'g0_pid_banco';
if bdIsLoaded(banco)
    close_system(banco, 0);
end
new_system(banco);
load_system(banco);
ing = {'v', 'single', '1'; 'omega', 'single', '1'; 'freno', 'uint8', '1'; 'ruote', 'single', '8'};
for k = 1:4
    add_block('simulink/Sources/In1', [banco '/' ing{k, 1}], 'OutDataTypeStr', ing{k, 2}, ...
              'PortDimensions', ing{k, 3}, 'SampleTime', '0.01', 'Interpolate', 'off');
end
mod = {'rampe', 'rover_braking_ramps'; 'uniciclo', 'rover_unicycle'; ...
       'ctrl', 'g0_motor_ctrl'; 'driver', 'g0_motor_driver'};
for k = 1:4
    load_system(mod{k, 2});
    add_block('simulink/Ports & Subsystems/Model', [banco '/' mod{k, 1}], ...
              'ModelName', mod{k, 2}, 'SimulationMode', 'Normal');
end
costanti = {'falso', 'false', 'boolean'; 'vero', 'true', 'boolean'; 'zero', '0', 'single'};
for k = 1:3
    add_block('simulink/Sources/Constant', [banco '/' costanti{k, 1}], 'Value', costanti{k, 2}, ...
              'OutDataTypeStr', costanti{k, 3}, 'SampleTime', '0.01');
end
add_block('simulink/User-Defined Functions/MATLAB Function', [banco '/motori']);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [banco '/motori']);
em.Script = codice_motori();
add_block('simulink/User-Defined Functions/MATLAB Function', [banco '/contatore']);
em = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [banco '/contatore']);
em.Script = strjoin({'function n = contatore()', '%#codegen', 'persistent c', ...
    'if isempty(c)', '    c = uint16(0);', 'end', 'c = c + uint16(1);', 'n = c;', 'end'}, newline);
for k = {'rit_vr', 'rit_vl'}
    add_block('simulink/Discrete/Unit Delay', [banco '/' k{1}], 'SampleTime', '0.01', ...
              'InitialCondition', 'single(0)');
end
for k = {'rit_er', 'rit_el'}
    add_block('simulink/Discrete/Unit Delay', [banco '/' k{1}], 'SampleTime', '0.01', ...
              'InitialCondition', 'uint16(0)');
end
for k = {'m_duty', 'm_blocc'}
    add_block('simulink/Signal Routing/Mux', [banco '/' k{1}], 'Inputs', '2');
end
for k = {'w', 'duty', 'bloccata', 'applicato'}
    add_block('simulink/Sinks/Out1', [banco '/' k{1}]);
end

collega(banco, 'rampe',    {'v_target_ms', 'v/1'; 'omega_target_rads', 'omega/1'; ...
                            'brake_mode', 'freno/1'; 'reset_ramp', 'falso/1'});
collega(banco, 'uniciclo', {'v_cmd', porta('rampe', 'rover_braking_ramps', 'v_ramp_ms'); ...
                            'omega_cmd', porta('rampe', 'rover_braking_ramps', 'omega_ramp_rads'); ...
                            'omega_R_meas', 'zero/1'; 'omega_L_meas', 'zero/1'});
collega(banco, 'ctrl',     {'attivo', 'vero/1'; ...
                            'w_rif_r', porta('uniciclo', 'rover_unicycle', 'omega_R_ref'); ...
                            'w_rif_l', porta('uniciclo', 'rover_unicycle', 'omega_L_ref'); ...
                            'vel_r', 'rit_vr/1'; 'vel_l', 'rit_vl/1'; ...
                            'esame_r', 'falso/1'; 'esame_l', 'falso/1'});
collega(banco, 'driver',   {'enable', 'vero/1'; 'duty_r', 'ctrl/1'; 'duty_l', 'ctrl/2'; ...
                            'enc_r', 'rit_er/1'; 'enc_l', 'rit_el/1'; ...
                            'cmd_seq', 'contatore/1'; 'a_modulato', 'vero/1'; 'salto_a', 'zero/1'});
coppie = {porta('driver', 'g0_motor_driver', 'vel_r'), 'rit_vr/1'; ...
          porta('driver', 'g0_motor_driver', 'vel_l'), 'rit_vl/1'; ...
          porta('driver', 'g0_motor_driver', 'mod_a'), 'motori/1'; ...
          porta('driver', 'g0_motor_driver', 'ccr_ph_a'), 'motori/2'; ...
          porta('driver', 'g0_motor_driver', 'ccr_b'), 'motori/3'; ...
          porta('driver', 'g0_motor_driver', 'ph_b'), 'motori/4'; ...
          'ruote/1', 'motori/5'; ...
          'motori/1', 'rit_er/1'; 'motori/2', 'rit_el/1'; 'motori/3', 'w/1'; ...
          'motori/4', 'applicato/1'; ...
          'ctrl/1', 'm_duty/1'; 'ctrl/2', 'm_duty/2'; 'm_duty/1', 'duty/1'; ...
          'ctrl/5', 'm_blocc/1'; 'ctrl/6', 'm_blocc/2'; 'm_blocc/1', 'bloccata/1'};
for k = 1:size(coppie, 1)
    add_line(banco, coppie{k, 1}, coppie{k, 2});
end
% Uscite della rampa, dell'uniciclo e del driver non usate
for k = 1:4
    ph = get_param([banco '/' mod{k, 1}], 'PortHandles');
    for j = 1:numel(ph.Outport)
        if get_param(ph.Outport(j), 'Line') == -1
            tm = add_block('simulink/Sinks/Terminator', sprintf('%s/t_%s_%d', banco, mod{k, 1}, j));
            pt = get_param(tm, 'PortHandles');
            add_line(banco, ph.Outport(j), pt.Inport(1));
        end
    end
end
set_param(banco, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.01', ...
          'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'FastRestart', 'on');
end

function collega(banco, blocco, ingressi)
mdl = get_param([banco '/' blocco], 'ModelName');
for k = 1:size(ingressi, 1)
    n = get_param([mdl '/' ingressi{k, 1}], 'Port');
    add_line(banco, ingressi{k, 2}, [blocco '/' n]);
end
end

function s = porta(blocco, mdl, uscita)
s = [blocco '/' get_param([mdl '/' uscita], 'Port')];
end

function s = codice_motori()
s = strjoin({
'function [enc_r, enc_l, w, d] = motori(mod_a, ccr_ph_a, ccr_b, ph_b, ruote)'
'%#codegen'
'% Registri del driver -> duty, velocità [rad/s] e contatori (in avanti scendono).'
'persistent ws pos'
'if isempty(ws)'
'    ws = zeros(2, 1);'
'    pos = zeros(2, 1);'
'end'
'u = zeros(2, 1);'
'if mod_a'
'    u(1) = 2 * double(ccr_ph_a) / 6400 - 1;'
'end'
'u(2) = double(ccr_b) / 49960;'
'if ph_b'
'    u(2) = -u(2);'
'end'
'q = double(reshape(ruote, 4, 2));'
'for i = 1:2'
'    for k = 1:10'
'        if abs(ws(i)) < 0.05 && abs(u(i)) <= q(3, i)'
'            ws(i) = 0;'
'        elseif abs(u(i)) < 0.13 && abs(ws(i)) < 0.45'
'            ws(i) = 0;'
'        else'
'            if abs(ws(i)) >= 0.05'
'                verso = sign(ws(i));'
'            else'
'                verso = sign(u(i));'
'            end'
'            n = ws(i) + (q(1, i) * (u(i) - q(4, i) * verso) - ws(i)) / q(2, i) * 0.001;'
'            if n * ws(i) < 0'
'                n = 0;'
'            end'
'            ws(i) = n;'
'        end'
'        pos(i) = pos(i) + ws(i) * 0.001;'
'    end'
'end'
'c = -floor(pos * 1092 / (2 * pi));'
'enc_r = uint16(mod(c(1), 65536));'
'enc_l = uint16(mod(c(2), 65536));'
'w = ws;'
'd = u;'
'end'
}, newline);
end

function ok = run_h7_simulations()
%RUN_H7_SIMULATIONS Prove ripetibili del modello della H7.
%   OK = RUN_H7_SIMULATIONS() simula i casi principali delle specifiche
%   (sez. 4.1, 4.6, 4.10) e confronta le uscite con i valori attesi.
%   Stampa PASS/FAIL per ogni controllo e restituisce true se passano tutti.
%   Il modello non viene modificato.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

mdl    = 'H7_Rover_Controller';
mdlDir = fileparts(mfilename('fullpath'));
addpath(mdlDir);
load_system(fullfile(mdlDir, [mdl '.slx']));
chiudi = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>

global H7SIM_RIS %#ok<GVMIS>
H7SIM_RIS = [0 0];   % [passati, falliti]

TS = 0.02;  % passo del modello [s]
F  = H7Mode.FAULT_STOP;
D  = H7Mode.DEGRADED;
O  = H7Mode.OPERATIONAL;
M  = DriveMode.MANUAL;
A  = DriveMode.AUTONOMOUS;

%% 1. Avvio nominale
u = ingressi(4);
y = simula(mdl, u);
verifica('avvio: INIT al primo passo, fermo', y.mode(1) == H7Mode.INIT && y.speed(1) == 3);
verifica('avvio: OPERATIONAL entro 0,1 s', y.mode(at(y, 0.1)) == O);
verifica('avvio: livello 0 in OPERATIONAL', all(y.speed(y.mode == O) == 0));
verifica('avvio: sempre in MANUAL', all(y.drive == M));
verifica('avvio: nessun guasto', ~any(y.mode == F) && ~any(y.mode == D));

%% 2. G4 muta dopo l'avvio -> DEGRADED, livello 1, mai stop
u = ingressi(6);
u.g4_msg_valid(u.t >= 3) = false;
y = simula(mdl, u);
t = primo(y, y.mode == D);
verifica('G4 muta: DEGRADED entro 140 ms', t > 3 && t <= 3.14);
verifica('G4 muta: g4_lost', y.g4_lost(end));
verifica('G4 muta: livello 1', y.speed(end) == 1);
verifica('G4 muta: niente stop', ~any(y.mode == F));

%% 3. ESP32 muta -> FAULT_STOP
u = ingressi(5);
u.esp_msg_valid(u.t >= 3) = false;
y = simula(mdl, u);
t = primo(y, y.mode == F);
verifica('ESP32 muta: FAULT_STOP entro 140 ms', t > 3 && t <= 3.14);
verifica('ESP32 muta: fermo (livello 3)', y.speed(end) == 3);

%% 4. G4 che non risponde mai -> dopo 2 s DEGRADED
u = ingressi(4);
u.g4_msg_valid(:) = false;
y = simula(mdl, u);
verifica('G4 mai vista: INIT fino a 2 s', all(y.mode(y.t < 1.98) == H7Mode.INIT));
t = primo(y, y.mode == D);
verifica('G4 mai vista: DEGRADED a 2 s', abs(t - 2) <= 0.04);
verifica('G4 mai vista: niente stop', ~any(y.mode == F));

%% 5. Batteria all'8% -> FAULT_STOP dopo 2 s (non prima)
u = ingressi(7);
u.batt_pct(u.t >= 3) = uint8(8);
y = simula(mdl, u);
t = primo(y, y.mode == F);
verifica('batteria 8%: FAULT_STOP a 5,00 s', abs(t - 5) <= TS + 1e-9);
verifica('batteria 8%: nessuno stop a 4,96 s', y.mode(at(y, 4.96)) ~= F);

%% 6. Batteria al 20% e poi all'8%: lo stop arriva 2 s dopo l'8%
u = ingressi(10);
u.batt_pct(u.t >= 3) = uint8(20);
u.batt_pct(u.t >= 6) = uint8(8);
y = simula(mdl, u);
t = primo(y, y.mode == D);
verifica('batteria 20%: DEGRADED a 5 s', abs(t - 5) <= TS + 1e-9);
t = primo(y, y.mode == F);
verifica('batteria 20% poi 8%: FAULT_STOP a 8 s', abs(t - 8) <= TS + 1e-9);

%% 7. Batteria bassa che torna buona -> OPERATIONAL (isteresi 2 s + 1 s)
u = ingressi(12);
u.batt_pct(u.t >= 3) = uint8(20);
u.batt_pct(u.t >= 6) = uint8(35);
y = simula(mdl, u);
verifica('batteria 35%: ancora DEGRADED a 8,9 s', y.mode(at(y, 8.9)) == D);
t = primo(y, y.mode == O & y.t > 6);
verifica('batteria 35%: OPERATIONAL a 9 s', abs(t - 9) <= 2 * TS + 1e-9);

%% 8. Temperatura a 60 gradi -> DEGRADED a 3 s, FAULT_STOP a 5 s
u = ingressi(10);
u.temp_c(u.t >= 3) = single(60);
y = simula(mdl, u);
t = primo(y, y.mode == D);
verifica('60 gradi: DEGRADED a 6 s', abs(t - 6) <= TS + 1e-9);
t = primo(y, y.mode == F);
verifica('60 gradi: FAULT_STOP a 8 s', abs(t - 8) <= TS + 1e-9);

%% 9. Temperatura a 50 gradi che torna normale
u = ingressi(14);
u.temp_c(u.t >= 3) = single(50);
u.temp_c(u.t >= 8) = single(25);
y = simula(mdl, u);
verifica('50 gradi: DEGRADED a 7 s', y.mode(at(y, 7)) == D);
verifica('50 gradi: niente stop', ~any(y.mode == F));
t = primo(y, y.mode == O & y.t > 8);
verifica('50 gradi: OPERATIONAL a 12 s (3 s + 1 s)', abs(t - 12) <= 2 * TS + 1e-9);

%% 10. Autotest finito in ritardo (3 s)
u = ingressi(6);
u.selftest_done(u.t < 3) = false;
y = simula(mdl, u);
t = primo(y, y.mode == D);
verifica('autotest in ritardo: DEGRADED a 2 s', abs(t - 2) <= 0.04);
t = primo(y, y.mode == O);
verifica('autotest in ritardo: OPERATIONAL a 4 s', abs(t - 4) <= 2 * TS + 1e-9);

%% 11. Doppio click (impulso di 100 ms): un solo cambio per impulso
u = ingressi(7);
u.double_click(u.t >= 3 & u.t < 3.1) = true;
u.double_click(u.t >= 5 & u.t < 5.1) = true;
y = simula(mdl, u);
verifica('doppio click: AUTONOMOUS a 3,5 s', y.drive(at(y, 3.5)) == A);
verifica('doppio click: di nuovo MANUAL a 5,5 s', y.drive(at(y, 5.5)) == M);
verifica('doppio click: due cambi in tutto', sum(diff(double(y.drive)) ~= 0) == 2);

%% 12. Joypad mai collegato -> resta in MANUAL
u = ingressi(5);
u.joypad_ok(:) = false;
y = simula(mdl, u);
verifica('joypad mai collegato: sempre MANUAL', all(y.drive == M));
verifica('joypad mai collegato: OPERATIONAL', y.mode(end) == O);

%% 13. Joypad perso dopo il collegamento -> AUTONOMOUS, e ci resta
u = ingressi(7);
u.joypad_ok(u.t >= 3 & u.t < 5) = false;
y = simula(mdl, u);
verifica('joypad perso: AUTONOMOUS a 3,1 s', y.drive(at(y, 3.1)) == A);
verifica('joypad tornato: resta AUTONOMOUS', y.drive(end) == A);
verifica('joypad perso: resta OPERATIONAL', y.mode(end) == O);

%% 14. In FAULT_STOP la guida resta bloccata
u = ingressi(6);
u.esp_msg_valid(u.t >= 3) = false;
u.double_click(u.t >= 4 & u.t < 4.1) = true;
y = simula(mdl, u);
verifica('FAULT_STOP: doppio click ignorato', all(y.drive == M));

%% 15. ToF guasto per 200 ms -> DEGRADED, poi OPERATIONAL dopo 1 s
u = ingressi(6);
u.tof_fault(u.t >= 3 & u.t < 3.2) = true;
y = simula(mdl, u);
verifica('ToF 200 ms: DEGRADED a 3,1 s', y.mode(at(y, 3.1)) == D);
verifica('ToF 200 ms: livello 2', y.speed(at(y, 3.1)) == 2);
verifica('ToF 200 ms: n_sensor_faults = 1', y.nsens(at(y, 3.1)) == 1);
t = primo(y, y.mode == O & y.t > 3);
verifica('ToF 200 ms: OPERATIONAL circa 1 s dopo', t > 4.1 && t <= 4.3);

%% 16. Rover cieco: ToF guasto e sonar non disponibili -> FAULT_STOP
u = ingressi(5);
u.tof_fault(u.t >= 3) = true;
u.g4_sonar_ok(u.t >= 3) = false;
y = simula(mdl, u);
t = primo(y, y.mode == F);
verifica('cieco (ToF + sonar): FAULT_STOP subito', t >= 3 && t <= 3.04);

%% 17. Sonar non ancora letti prima del primo messaggio della G4: non e' cieco
u = ingressi(5);
u.tof_fault(:) = true;
u.g4_msg_valid(u.t < 1) = false;
u.g4_sonar_ok(u.t < 1) = false;
y = simula(mdl, u);
verifica('ToF guasto prima della G4: niente stop', ~any(y.mode == F));
verifica('ToF guasto prima della G4: DEGRADED', y.mode(end) == D);

%% 18. G4 persa e poi ToF guasto -> cieco
u = ingressi(7);
u.g4_msg_valid(u.t >= 3) = false;
u.tof_fault(u.t >= 5) = true;
y = simula(mdl, u);
verifica('G4 persa: DEGRADED a 4 s', y.mode(at(y, 4)) == D);
t = primo(y, y.mode == F);
verifica('G4 persa + ToF: FAULT_STOP a 5 s', t >= 5 && t <= 5.04);

%% 19. Tre guasti non gravi di qualunque tipo -> FAULT_STOP
u = ingressi(10);
u.mag_fault(u.t >= 3) = true;
u.imu_fault(u.t >= 4) = true;
u.batt_pct(u.t >= 5) = uint8(20);   % bassa dopo 2 s, a 7 s
y = simula(mdl, u);
verifica('due guasti: DEGRADED a 6 s', y.mode(at(y, 6)) == D);
verifica('due guasti: n_sensor_faults = 2', y.nsens(at(y, 6)) == 2);
t = primo(y, y.mode == F);
verifica('terzo guasto (batteria bassa): FAULT_STOP a 7 s', abs(t - 7) <= TS + 1e-9);

%% 20. Motore o driver guasti -> FAULT_STOP subito
u = ingressi(5);
u.motor_fault(u.t >= 3) = true;
y = simula(mdl, u);
t = primo(y, y.mode == F);
verifica('motore guasto: FAULT_STOP subito', t >= 3 && t <= 3.04);
u = ingressi(5);
u.driver_fault(u.t >= 3) = true;
y = simula(mdl, u);
t = primo(y, y.mode == F);
verifica('driver guasto: FAULT_STOP subito', t >= 3 && t <= 3.04);

%% 21. Un sonar guasto (ToF buono) -> DEGRADED, non stop
u = ingressi(6);
u.g4_sonar_ok(u.t >= 3) = false;
y = simula(mdl, u);
verifica('sonar guasto: DEGRADED', y.mode(end) == D);
verifica('sonar guasto: niente stop', ~any(y.mode == F));

%% 22. Encoder guasto -> livello 2; quando rientra, livello 1 e poi 0
u = ingressi(6);
u.enc_fault(u.t >= 3 & u.t < 4) = true;
y = simula(mdl, u);
verifica('encoder: livello 2', y.speed(at(y, 3.5)) == 2);
verifica('encoder rientrato: livello 1 mentre e'' ancora DEGRADED', y.mode(at(y, 4.5)) == D && y.speed(at(y, 4.5)) == 1);
verifica('encoder rientrato: livello 0 in OPERATIONAL', y.mode(end) == O && y.speed(end) == 0);

%% 23. Un guasto che non riduce i sensori -> 1; con un secondo -> 2; poi di nuovo 1
u = ingressi(7);
u.imu_fault(u.t >= 3) = true;
u.mag_fault(u.t >= 4 & u.t < 5) = true;
y = simula(mdl, u);
verifica('IMU da sola: livello 1', y.speed(at(y, 3.5)) == 1);
verifica('IMU + magnetometro: livello 2', y.speed(at(y, 4.5)) == 2);
verifica('magnetometro rientrato: livello 1', y.speed(at(y, 5.5)) == 1);

%% 24. Sonar da solo -> 1; sonar + IMU -> 2
u = ingressi(6);
u.g4_sonar_ok(u.t >= 3) = false;
u.imu_fault(u.t >= 4) = true;
y = simula(mdl, u);
verifica('sonar da solo: livello 1', y.speed(at(y, 3.5)) == 1);
verifica('sonar + IMU: livello 2', y.speed(at(y, 4.5)) == 2);

%% 25. Anche i guasti non dei sensori contano: batteria bassa + temperatura alta
u = ingressi(9);
u.batt_pct(u.t >= 1) = uint8(20);   % bassa a 3 s
u.temp_c(u.t >= 2) = single(50);    % alta a 5 s
y = simula(mdl, u);
verifica('batteria bassa: livello 1', y.speed(at(y, 4)) == 1);
verifica('batteria bassa + temperatura alta: livello 2', y.speed(at(y, 6)) == 2);

%% 26. G4 persa + un altro guasto non grave -> 2
u = ingressi(6);
u.g4_msg_valid(u.t >= 3) = false;
u.imu_fault(u.t >= 4) = true;
y = simula(mdl, u);
verifica('G4 persa: livello 1', y.speed(at(y, 3.5)) == 1);
verifica('G4 persa + IMU: livello 2', y.speed(at(y, 4.5)) == 2);

%% Riepilogo
fprintf('\n%d controlli passati, %d falliti\n', H7SIM_RIS(1), H7SIM_RIS(2));
ok = (H7SIM_RIS(2) == 0);
end

% -------------------------------------------------------------------------

function u = ingressi(durata)
% Ingressi nominali (tutto funziona) per DURATA secondi.
u.t = (0:0.02:durata)';
n = numel(u.t);
u.tof_fault     = false(n, 1);
u.mag_fault     = false(n, 1);
u.imu_fault     = false(n, 1);
u.enc_fault     = false(n, 1);
u.motor_fault   = false(n, 1);
u.driver_fault  = false(n, 1);
u.g4_msg_valid  = true(n, 1);
u.g4_sonar_ok   = true(n, 1);
u.esp_msg_valid = true(n, 1);
u.batt_pct      = repmat(uint8(100), n, 1);
u.temp_c        = repmat(single(25), n, 1);
u.selftest_done = true(n, 1);
u.double_click  = false(n, 1);
u.joypad_ok     = true(n, 1);
end

function y = simula(mdl, u)
% Simula il modello con gli ingressi U, nell'ordine delle porte.
nomi = {'tof_fault', 'mag_fault', 'imu_fault', 'enc_fault', 'motor_fault', ...
        'driver_fault', 'g4_msg_valid', 'g4_sonar_ok', 'esp_msg_valid', ...
        'batt_pct', 'temp_c', 'selftest_done', 'double_click', 'joypad_ok'};
ds = Simulink.SimulationData.Dataset();
for i = 1:numel(nomi)
    ts = timeseries(u.(nomi{i}), u.t);
    ts.Name = nomi{i};
    ds = ds.addElement(ts, nomi{i});
end
in = Simulink.SimulationInput(mdl);
in = in.setExternalInput(ds);
in = in.setModelParameter('StopTime', num2str(u.t(end)), ...
                          'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
                          'SaveFormat', 'Dataset', 'SaveTime', 'off', ...
                          'ReturnWorkspaceOutputs', 'on');
out = sim(in);
uscita = @(k) out.yout.getElement(k).Values;
v = uscita(1);
y.t     = v.Time;
y.mode  = v.Data(:);
y.speed = double(uscita(2).Data(:));
y.drive = uscita(3).Data(:);
y.g4_lost = logical(uscita(4).Data(:));
y.nsens = double(uscita(5).Data(:));
end

function k = at(y, t)
% Indice del campione al tempo t.
[~, k] = min(abs(y.t - t));
end

function t = primo(y, cond)
% Primo istante in cui COND e' vera (Inf se mai).
k = find(cond, 1);
if isempty(k)
    t = Inf;
else
    t = y.t(k);
end
end

function verifica(nome, cond)
global H7SIM_RIS %#ok<GVMIS>
if cond
    H7SIM_RIS(1) = H7SIM_RIS(1) + 1;
    fprintf('PASS  %s\n', nome);
else
    H7SIM_RIS(2) = H7SIM_RIS(2) + 1;
    fprintf('FAIL  %s\n', nome);
end
end

function p = g0_pid_params()
%G0_PID_PARAMS Parametri del controllo di velocità delle ruote (g0_motor_ctrl).
%   Valori dalle prove sul banco del 22/12/2026 (6 V, ruote sollevate), in
%   tests/integration/results/g0_driver_motori_encoder.md: provvisori fino
%   alle prove a terra. Duty in [-1, 1], velocità delle ruote in rad/s.
%
%   In moto la velocità a regime è circa K * (duty - attrito): 0,30 serve solo
%   a staccare la ruota da ferma.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

r_ruota   = 0.0325;                     % ROVER_WHEEL_RADIUS_M
conteggi  = 1092;                       % ROVER_ENCODER_TICKS_PER_REV

p.ts      = 0.01;                       % periodo di tMotor [s]
p.rad_per_conteggio = 2 * pi / conteggi;

% Riferimenti
p.w_max   = 0.20 / r_ruota;             % massima velocità di una ruota: 0,20 m/s
p.w_min   = 0.5;                        % sotto (16 mm/s) la ruota resta ferma
p.acc_max = 1.0 / r_ruota;              % accelerazione usata nell'anticipo: 1 m/s^2

% Anticipo (inverso del modello G(s) = K/(tau s + 1) con attrito)
p.k_nom   = 9.0;                        % guadagno nominale [rad/s per duty 1]
p.attrito = 0.095;                      % duty perso in moto
p.tau_ant = 0.03;                       % sotto il tau minimo misurato (0,05 s) [s]

% PID: Kp in duty/(rad/s), Ki in duty/rad, Kd in duty*s/(rad/s)
p.kp      = 0.04;
p.ki      = 0.8;
p.kd      = 0;                          % la derivata amplifica la quantizzazione
p.tau_rif = 0.08;                       % ritardo atteso di motore e misura [s]
p.i_max   = 0.35;                       % limite dell'integrale

% Partenza da ferma
p.stacco  = 0.35;                       % duty minimo iniziale finché la ruota non si muove
p.d_stacco = 0.005;                     % aumento a ogni periodo, fino a duty_salto
p.vel_moto = 50;                        % conteggi/s: sotto, la ruota è considerata ferma
p.n_stacco = 30;                        % periodi senza moto prima di rinunciare (0,3 s)

% Limiti del duty, uguali a quelli di g0_motor_driver
p.duty_max  = 0.9;
p.duty_salto = 0.4;                     % distanza massima dal duty della velocità
p.vel_per_duty = 1570;                  % conteggi/s per duty 1
end

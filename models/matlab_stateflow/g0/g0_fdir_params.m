function p = g0_fdir_params()
%G0_FDIR_PARAMS Soglie dei guasti del G0 (g0_fdir).
%   Tempi in periodi di tMotor (10 ms), tensioni in mV, velocità in conteggi/s
%   dove non indicato. Soglie provvisorie fino alle prove a terra.
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

p.ts = 0.01;
r_ruota  = 0.0325;                      % ROVER_WHEEL_RADIUS_M
conteggi = 1092;                        % ROVER_ENCODER_TICKS_PER_REV
p.passo  = 0.135;                       % ROVER_WHEEL_BASE_M
m_per_conteggio = 2 * pi * r_ruota / conteggi;

% Linea EN/FAULT dello STSPIN240: al banco mai bassa con partenze fino a duty 0,45,
% bassa in 12 letture su 25 con la ruota che non partiva
p.n_finestra = 50;                      % finestra: 0,5 s
p.n_bassi    = 15;                      % letture basse per il guasto
p.n_risveglio = 10;                     % letture ignorate dopo l'uscita dallo standby

% Tensione dei motori
p.v_min     = 4000;                     % sotto lo stop per batteria della G4 (circa 4,2 V)
p.v_max     = 7000;                     % a fondo scala g0_vbatt dà 7,26 V
p.v_min_ok  = 4500;                     % rientro, con isteresi
p.v_max_ok  = 6800;
p.n_tensione = 50;                      % conferma: 0,5 s
p.n_rientro  = 200;                     % rientro: 2 s
p.n_avvio    = 200;                     % attesa massima della tensione all'accensione: 2 s

% Encoder: una ruota comandata non conta, ma l'altra ruota e il giroscopio dicono che gira
p.w_rif_min = 0.5;                      % come w_min in g0_pid_params.m [rad/s]
p.vel_ferma = 50;                       % come vel_moto in g0_pid_params.m
p.vel_stima = 75;                       % velocità stimata minima (14 mm/s)
p.conteggi_per_rad = p.passo / m_per_conteggio; % differenza tra le ruote per 1 rad/s di rotazione
p.n_encoder = 15;                       % conferma: 0,15 s; intanto g0_motor_ctrl non conta la ruota ferma

% Marcia con un encoder guasto: il driver tiene la ruota destra entro duty 0,4, cioè
% circa 0,09 m/s a 6 V e 0,06 m/s a 4 V
p.v_degradata = 0.06;                   % velocità massima di una ruota [m/s]
end

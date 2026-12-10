function p = rover_kinematics_params()
% ROVER_KINEMATICS_PARAMS Parametri meccanici e cinematici del Mini Rover STEVAL-ROBKIT1.
%
% Tutti i parametri numerici destinati alla generazione codice su STM32G0 sono
% definiti in precisione singola (single / float32), allineati a
% firmware/common/inc/rover_params.h e alle specifiche EDC (3v2-cinematica).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    % Parametri geometrici nominali (r_R e r_L separati per supporto calibrazione UMBmark)
    p.wheel_diameter_m = single(0.065);
    p.r_right_m        = single(0.0325);
    p.r_left_m         = single(0.0325);
    p.wheel_base_m     = single(0.135);

    % Risoluzione encoder di quadratura: 540 da dispensa 2v2 Sez. 1.4 (x4, riduzione 1:48).
    % Nota: in ST Robkit_MotorCtrl/encoder.h compare PULSES_PER_REVOLUTION = 1060;
    % valore DA CONFERMARE SU KIT FISICO (T01 / T22-acq / driver encoder G0).
    p.ticks_per_rev    = single(540.0);
    p.k_enc_right_m    = single((2.0 * pi * double(p.r_right_m)) / double(p.ticks_per_rev));
    p.k_enc_left_m     = single((2.0 * pi * double(p.r_left_m))  / double(p.ticks_per_rev));

    % Limiti operativi di sicurezza (allineati a ROVER_V_MAX_MS e ROVER_OMEGA_MAX_RADS)
    p.v_max_ms         = single(0.25);
    p.omega_max_rads   = single(2.0);

    % Costanti trigonometriche in precisione singola
    p.pi_f             = single(pi);
    p.two_pi_f         = single(2.0 * pi);

    % Periodi di campionamento dei task FreeRTOS su STM32G0 [s]
    p.ts_kin_s         = 0.01;  % 10 ms (100 Hz) - anello veloce PID + cinematica
    p.ts_odom_s        = 0.02;  % 20 ms (50 Hz)  - integrazione odometrica Midpoint
end

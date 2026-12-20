function p = rover_braking_params()
% ROVER_BRAKING_PARAMS Parametri delle rampe di accelerazione e frenata per STM32G0 (T26).
%
% Tutti i parametri numerici destinati alla generazione codice su STM32G0 sono
% definiti in precisione singola (single / float32), allineati a
% firmware/common/inc/rover_params.h e alle specifiche EDC/ESD (Sez. 4.2 e 4.3).
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    % Periodo del task veloce PID + rampe su STM32G0 [s] (10 ms = 100 Hz)
    p.ts_s               = 0.01;
    p.ts_f               = single(p.ts_s);

    % Limiti operativi di sicurezza (ROVER_V_MAX_MS, ROVER_OMEGA_MAX_RADS)
    p.v_max_ms           = single(0.25);
    p.omega_max_rads     = single(2.0);

    % Accelerazioni/decelerazioni lineari [m/s^2] (rover_params.h)
    p.accel_ramp_ms2     = single(0.50);  % ROVER_ACCEL_RAMP_MS2
    p.brake_smooth_ms2   = single(0.35);  % ROVER_BRAKE_SMOOTH_MS2 (da 1 m -> fermo a ~85 cm)
    p.brake_emerg_ms2    = single(1.00);  % ROVER_BRAKE_EMERG_MS2  (< 75 cm)

    % Accelerazioni/decelerazioni angolari [rad/s^2]
    p.omega_accel_rads2  = single(4.0);   % 0 -> 2 rad/s in 0.50 s
    p.omega_smooth_rads2 = single(3.0);   % arresto rotazione dolce
    p.omega_emerg_rads2  = single(8.0);   % 2 -> 0 rad/s in 0.25 s (allineato a emergenza lineare)

    % Incrementi massimi per passo Ts = 10 ms (precalcolati: zero divisioni a runtime)
    p.dv_acc_step        = single(p.accel_ramp_ms2     * p.ts_f); % 0.0050 m/s
    p.dv_smooth_step     = single(p.brake_smooth_ms2   * p.ts_f); % 0.0035 m/s
    p.dv_emerg_step      = single(p.brake_emerg_ms2    * p.ts_f); % 0.0100 m/s

    p.dw_norm_step       = single(p.omega_accel_rads2  * p.ts_f); % 0.0400 rad/s
    p.dw_smooth_step     = single(p.omega_smooth_rads2 * p.ts_f); % 0.0300 rad/s
    p.dw_emerg_step      = single(p.omega_emerg_rads2  * p.ts_f); % 0.0800 rad/s

    % Soglie di rilevazione veicolo fermo (is_stopped)
    p.v_stop_eps_ms      = single(0.001); % 1 mm/s
    p.w_stop_eps_rads    = single(0.01);  % 10 mrad/s

    % Valori enum rover_brake_mode_t (allineati a rover.dbc e rover_params.h)
    p.brake_mode_none    = uint8(0);
    p.brake_mode_smooth  = uint8(1);
    p.brake_mode_emerg   = uint8(2);
end

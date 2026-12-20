function results = run_g4_supervisor_simulations()
% RUN_G4_SUPERVISOR_SIMULATIONS Esegue 8 scenari di validazione su g4_supervisor.slx
% ed esporta 3 figure PNG ad alta risoluzione in figures/.
%
% Mini Rover STEVAL-ROBKIT1 - P2 (STM32G4)
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    script_dir = fileparts(mfilename('fullpath'));
    fig_dir    = fullfile(script_dir, 'figures');
    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    model_name = 'g4_supervisor';
    model_path = fullfile(script_dir, [model_name '.slx']);
    if ~exist(model_path, 'file')
        build_g4_supervisor();
    end
    load_system(model_path);
    cleanupObj = onCleanup(@() close_system(model_name, 0));

    p  = g4_supervisor_params();
    ts = p.ts_s;

    fprintf('=== Avvio suite di validazione g4_supervisor (8 scenari, Ts=%.3f s) ===\n', ts);

    % -------------------------------------------------------------------------
    % SCENARIO 1: Boot INIT->OPERATIONAL (sensori non ancora pronti in INIT) + Controllo encoder
    % -------------------------------------------------------------------------
    N1 = 150; % 3.0 s
    in1 = make_default_inputs(N1, ts);
    in1.selftest_ok(1:10)      = uint8(0); % primi 0.2 s in INIT
    in1.sonar_valid_mask(1:10) = uint8(0); % primo eco sonar non ancora arrivato in INIT
    in1.tof_flags(1:10)        = uint8(0); % primo pacchetto ToF da H7 non ancora arrivato in INIT
    in1.joy_y(11:end)          = int16(800); % v_ref = 200 mm/s
    in1.h7_cmd_v_mms(11:end)   = int16(200);
    in1.v_left_mms(11:end)     = int16(200);
    in1.v_right_mms(11:end)    = int16(200);
    % Da t=1.0 s (k=51) a t=2.2 s (k=110): deriva ruota destra lenta (170 mm/s)
    in1.v_right_mms(51:110)    = int16(170);
    % H7 allineato alla correzione (anche in deadband dove enc_int_acc resta tenuto)
    in1.h7_cmd_w_mrads(51:150) = int16(250);
    out1 = run_one_sim(model_name, in1, ts);

    assert(out1.fsm_state(5) == 0 && out1.op_mode(5) == 0 && out1.fault_code(5) == 0, ...
        'S1: in INIT con sonar/ToF ancora a 0 non deve scattare rover_blind');
    assert(out1.fsm_state(20) == 1 && out1.op_mode(20) == 1, 'S1: deve entrare in OPERATIONAL');
    assert(out1.v_cmd_mms(30) == 200 && out1.w_cmd_mrads(30) == 0, 'S1: marcia dritta nominale 200 mm/s');
    assert(out1.w_cmd_mrads(80) > 100, 'S1: controllo encoder (L=135 mm) deve correggere deriva ruota destra');
    assert(out1.w_cmd_mrads(120) > 100, 'S1: dentro deadband deve mantenere il bias integrale senza scatti');
    assert(out1.estop_req(end) == 0, 'S1: nessun estop atteso');
    fprintf('[PASS] Scenario 1: Boot INIT (no falso blind) + encoder L=135 mm (w_corr=%d, deadband_hold=%d mrad/s)\n', ...
        out1.w_cmd_mrads(80), out1.w_cmd_mrads(120));

    % -------------------------------------------------------------------------
    % SCENARIO 2: Ostacolo statico frontale (1000 mm dolce / blocco, 750 mm emergenza)
    % -------------------------------------------------------------------------
    N2 = 150; % 3.0 s
    in2 = make_default_inputs(N2, ts);
    in2.joy_y(:)         = int16(1000); % 250 mm/s richiesti
    in2.h7_cmd_v_mms(:)  = int16(250);
    in2.v_left_mms(1:40) = int16(250);
    in2.v_right_mms(1:40)= int16(250);
    % k=41..90: ostacolo a 950 mm (<= 1000 mm -> frenata dolce, poi fermo bloccato)
    in2.sonar_front_mm(41:90) = uint16(950);
    in2.h7_cmd_v_mms(41:end)  = int16(0);
    % k=91..130: ostacolo a 720 mm (<= 750 mm -> frenata emergenza)
    in2.sonar_front_mm(91:130) = uint16(720);
    % k=131..150: ostacolo rimosso (2000 mm)
    in2.sonar_front_mm(131:150) = uint16(2000);
    in2.h7_cmd_v_mms(131:150)   = int16(250);
    out2 = run_one_sim(model_name, in2, ts);

    assert(out2.v_cmd_mms(20) == 250 && out2.brake_mode(20) == 0, 'S2: crociera 250 mm/s');
    assert(out2.v_cmd_mms(60) == 0 && out2.brake_mode(60) == 1, 'S2: frenata dolce a 950 mm');
    assert(out2.v_cmd_mms(110) == 0 && out2.brake_mode(110) == 2, 'S2: emergenza a 720 mm');
    assert(out2.v_cmd_mms(145) == 250 && out2.brake_mode(145) == 0, 'S2: ripartenza a ostacolo rimosso');
    fprintf('[PASS] Scenario 2: Ostacolo statico (950 mm SMOOTH, 720 mm EMERGENCY, ripartenza OK)\n');

    % -------------------------------------------------------------------------
    % SCENARIO 3: Ostacolo improvviso < 700 mm -> emergenza + rotazione lato libero
    % -------------------------------------------------------------------------
    N3 = 160; % 3.2 s
    in3 = make_default_inputs(N3, ts);
    in3.joy_y(:)             = int16(800);
    in3.h7_cmd_v_mms(1:30)   = int16(200);
    in3.v_left_mms(1:55)     = int16(200);
    in3.v_right_mms(1:55)    = int16(200);
    % k=31: compare ostacolo improvviso a 600 mm (< 700 mm) mentre il rover corre
    in3.sonar_front_mm(31:110) = uint16(600);
    in3.sonar_left_mm(31:110)  = uint16(1800); % sinistra libera (> 1000 mm)
    in3.sonar_right_mm(31:110) = uint16(600);  % destra occupata
    % k=56: il rover si e fermato -> ruota verso sinistra (+1200 mrad/s)
    in3.v_left_mms(56:end)     = int16(0);
    in3.v_right_mms(56:end)    = int16(0);
    in3.h7_cmd_v_mms(31:110)   = int16(0);
    in3.h7_cmd_w_mrads(56:110) = int16(1200);
    % k=111..160: fronte di nuovo libero (2200 mm)
    in3.sonar_front_mm(111:160)= uint16(2200);
    in3.h7_cmd_v_mms(111:160)  = int16(200);
    out3 = run_one_sim(model_name, in3, ts);

    assert(out3.v_cmd_mms(40) == 0 && out3.brake_mode(40) == 2, 'S3: emergenza mentre ancora in moto');
    assert(out3.v_cmd_mms(80) == 0 && out3.w_cmd_mrads(80) == 1200 && out3.brake_mode(80) == 0, ...
        'S3: da fermo ruota verso lato sinistro libero (+1200 mrad/s)');
    assert(out3.v_cmd_mms(130) == 200 && out3.w_cmd_mrads(130) == 0, 'S3: riprende marcia dopo fronte libero');

    % S3b: parita di spazio laterale (1800 == 1800) -> sceglie DESTRA (-1200 mrad/s, Spec. Sez. 4.3)
    N3b = 60;
    in3b = make_default_inputs(N3b, ts);
    in3b.joy_y(:)             = int16(800);
    in3b.sonar_front_mm(10:40)= uint16(600);
    in3b.sonar_left_mm(10:40) = uint16(1800);
    in3b.sonar_right_mm(10:40)= uint16(1800);
    out3b = run_one_sim(model_name, in3b, ts);
    assert(out3b.v_cmd_mms(20) == 0 && out3b.w_cmd_mrads(20) == -1200 && out3b.brake_mode(20) == 0, ...
        'S3b: a parita di spazio laterale deve ruotare a DESTRA (-1200 mrad/s, Spec. Sez. 4.3)');
    assert(out3b.v_cmd_mms(50) == 200 && out3b.w_cmd_mrads(50) == 0, 'S3b: riprende marcia a fronte libero');
    fprintf('[PASS] Scenario 3: Ostacolo improvviso <700 mm (SX libero + parita a DESTRA -1200 mrad/s -> ripresa)\n');

    % -------------------------------------------------------------------------
    % SCENARIO 4: Ostacolo in movimento (1500..3000 mm, L -> F in 15 cicli)
    % -------------------------------------------------------------------------
    N4 = 120; % 2.4 s
    in4 = make_default_inputs(N4, ts);
    in4.joy_y(:)        = int16(800); % 200 mm/s
    in4.h7_cmd_v_mms(:) = int16(200);
    in4.v_left_mms(:)   = int16(200);
    in4.v_right_mms(:)  = int16(200);
    % Default sonars lontani (3500 mm)
    in4.sonar_front_mm(:) = uint16(3500);
    in4.sonar_left_mm(:)  = uint16(3500);
    in4.sonar_right_mm(:) = uint16(3500);
    % k=25..30: oggetto visto sul sonar SINISTRO a 2200 mm
    in4.sonar_left_mm(25:30)  = uint16(2200);
    % k=45..52: oggetto passa sul sonar ANTERIORE a 2100 mm (age ~ 20 cicli in [8..100])
    in4.sonar_front_mm(45:52) = uint16(2100);
    % Durante la sterzata a +800 mrad/s (25 cicli: k=45..69) cinematica differenziale L=135 mm
    in4.v_left_mms(45:69)     = int16(146);
    in4.v_right_mms(45:69)    = int16(254);
    in4.h7_cmd_w_mrads(45:69) = int16(800);
    out4 = run_one_sim(model_name, in4, ts);

    assert(out4.v_cmd_mms(55) == 200 && out4.brake_mode(55) == 0, 'S4: non si ferma con ostacolo in movimento');
    assert(out4.w_cmd_mrads(55) >= 800, 'S4: sterza verso il primo sonar (SX, w > 0)');
    fprintf('[PASS] Scenario 4: Ostacolo in movimento L->F (v=%d mm/s, sterzata w=%d mrad/s senza stop)\n', ...
        out4.v_cmd_mms(55), out4.w_cmd_mrads(55));

    % -------------------------------------------------------------------------
    % SCENARIO 5: Rotazione 180 deg (CLICK_180) + Retromarcia diretta con levetta indietro (Spec. Sez. 4.4)
    % -------------------------------------------------------------------------
    N5 = 160; % 3.2 s
    in5 = make_default_inputs(N5, ts);
    in5.v_left_mms(:)  = int16(0);
    in5.v_right_mms(:) = int16(0);
    % k=15..19: impulso CLICK_180 (bit2 = 4) da fermo -> 80 cicli a +2000 mrad/s
    in5.joy_buttons(15:19)    = uint8(4);
    in5.h7_cmd_w_mrads(15:96) = int16(2000);
    % k=110..150: sola levetta indietro (-1000, joy_buttons=0, senza combo) -> -100 mm/s (NO 180 deg!)
    in5.joy_buttons(110:150)  = uint8(0);
    in5.joy_y(110:150)        = int16(-1000);
    in5.h7_cmd_v_mms(110:150) = int16(-100);
    out5 = run_one_sim(model_name, in5, ts);

    assert(out5.v_cmd_mms(40) == 0 && out5.w_cmd_mrads(40) == 2000, 'S5: rotazione 180 deg attiva');
    assert(out5.w_cmd_mrads(102) == 0, 'S5: rotazione 180 deg terminata dopo 80 cicli');
    assert(out5.v_cmd_mms(130) == -100 && out5.w_cmd_mrads(130) == 0 && out5.brake_mode(130) == 0, ...
        'S5: levetta indietro senza combo -> retromarcia diretta -100 mm/s (Spec. Sez. 4.4)');
    fprintf('[PASS] Scenario 5: Rotazione 180 deg (solo CLICK_180) + retromarcia con levetta indietro (-100 mm/s)\n');

    % -------------------------------------------------------------------------
    % SCENARIO 6: Boot senza joypad (resta MANUAL) + MANUAL<->AUTONOMOUS + perdita joypad + ToF/Cliff/Pitch
    % -------------------------------------------------------------------------
    N6 = 160; % 3.2 s
    in6 = make_default_inputs(N6, ts);
    in6.joy_health(1:10)   = uint8(0); % all'avvio joypad non ancora connesso -> DEVE restare MANUAL (v=0, w=0)!
    in6.joy_y(4:7)         = int16(800); % levetta con joy_health != 1 deve essere ignorata
    in6.joy_buttons(5:7)   = uint8(4);   % CLICK_180 con joy_health != 1 deve essere ignorato
    in6.h7_cmd_v_mms(1:14) = int16(0);
    % k=11..64: joy_health = 1 (joypad connesso -> joy_ever_seen = 1)
    % k=15..18: CLICK_AUTO (bit3=8) -> AUTONOMOUS (180 mm/s)
    in6.joy_buttons(15:18)  = uint8(8);
    % k=22..25: CLICK_180 (bit2=4) in AUTONOMOUS da fermo -> DEVE essere ignorato (Spec. Sez. 4.1)
    in6.joy_buttons(22:25)  = uint8(4);
    in6.h7_cmd_v_mms(15:44) = int16(180);
    % k=45..48: secondo CLICK_AUTO -> torna MANUAL (joy_y=0 -> v=0)
    in6.joy_buttons(45:48)  = uint8(8);
    in6.h7_cmd_v_mms(45:64) = int16(0);
    % k=65..89: joy_health = 0 (DISCONNECTED dopo connessione) -> forza AUTONOMOUS (NO E-Stop!)
    in6.joy_health(65:89)   = uint8(0);
    in6.h7_cmd_v_mms(65:89) = int16(180);
    % k=90..105: ToF <= 150 mm (120 mm) -> EMERGENCY
    in6.tof_min_mm(90:105)   = uint16(120);
    in6.h7_cmd_v_mms(90:105) = int16(0);
    in6.h7_cmd_v_mms(106:114)= int16(180);
    % k=115..130: cliff bit3 (tof_flags = 9 = valid|cliff) -> EMERGENCY
    in6.tof_flags(115:130)    = uint8(9);
    in6.h7_cmd_v_mms(115:130) = int16(0);
    in6.h7_cmd_v_mms(131:139) = int16(180);
    % k=140..155: pitch = 2300 cdeg (> 20 deg) -> EMERGENCY
    in6.pitch_cdeg(140:155)   = int16(2300);
    in6.h7_cmd_v_mms(140:155) = int16(0);
    in6.h7_cmd_v_mms(156:160) = int16(180);
    out6 = run_one_sim(model_name, in6, ts);

    assert(all(out6.drive_mode(1:10) == 0) && all(out6.v_cmd_mms(1:10) == 0) && all(out6.w_cmd_mrads(1:10) == 0), ...
        'S6: con joy_health!=1 all''avvio resta MANUAL e ignora levetta/click');
    assert(out6.drive_mode(30) == 1 && out6.v_cmd_mms(30) == 180 && all(out6.w_cmd_mrads(22:35) == 0), ...
        'S6: AUTONOMOUS via CLICK_AUTO e CLICK_180 ignorato in AUTONOMOUS (Spec. Sez. 4.1)');
    assert(out6.drive_mode(55) == 0 && out6.v_cmd_mms(55) == 0, 'S6: ritorno MANUAL via CLICK_AUTO');
    assert(out6.drive_mode(75) == 1 && out6.estop_req(75) == 0, 'S6: joypad perso dopo connessione -> AUTONOMOUS senza E-Stop');
    assert(out6.brake_mode(98) == 2 && out6.v_cmd_mms(98) == 0, 'S6: ToF <= 150 mm -> EMERGENCY');
    assert(out6.brake_mode(122) == 2 && out6.v_cmd_mms(122) == 0, 'S6: Cliff -> EMERGENCY');
    assert(out6.brake_mode(148) == 2 && out6.v_cmd_mms(148) == 0, 'S6: Pitch > 20 deg -> EMERGENCY');
    fprintf('[PASS] Scenario 6: Boot senza joypad (MANUAL) + MANUAL<->AUTONOMOUS + perdita joypad + ToF/Cliff/Pitch\n');

    % -------------------------------------------------------------------------
    % SCENARIO 7: DEGRADED_L1 (H7 isolata permanente) + DEGRADED_L2 (encoder + recupero)
    % -------------------------------------------------------------------------
    N7a = 220; % 4.4 s
    in7a = make_default_inputs(N7a, ts);
    in7a.joy_y(:)        = int16(1000);
    in7a.h7_cmd_v_mms(:) = int16(250);
    % k=20..21: breve glitch H7 di 2 cicli (40 ms < 100 ms) -> NON deve isolare H7!
    in7a.h7_alive(20:21) = uint8(0);
    % k=30..70: H7 smette di rispondere >= 100 ms (5 cicli) -> DEGRADED_L1, max 120 mm/s
    in7a.h7_alive(30:70) = uint8(0);
    % k=71..170: H7 torna viva, ma DEVE restare isolata (Spec. Sez. 4.5)!
    in7a.h7_alive(71:end) = uint8(1);
    % k=110..140: prova retromarcia con levetta indietro in DEGRADED -> vietata (v=0)
    in7a.joy_buttons(110:140) = uint8(0);
    in7a.joy_y(110:140)       = int16(-1000);
    % k=160..190: ostacolo a 950 mm in DEGRADED -> EMERGENCY (non dolce!)
    in7a.joy_buttons(160:190) = uint8(0);
    in7a.joy_y(160:190)       = int16(1000);
    in7a.sonar_front_mm(160:190) = uint16(950);
    out7a = run_one_sim(model_name, in7a, ts);

    assert(out7a.fsm_state(25) == 1 && out7a.h7_isolated(25) == 0, 'S7a: glitch H7 < 100 ms non deve isolare H7');
    assert(out7a.fsm_state(50) == 2 && out7a.op_mode(50) == 2 && out7a.h7_isolated(50) == 1, 'S7a: H7 silente >= 100 ms -> DEGRADED_L1');
    assert(out7a.v_cmd_mms(50) == 120, 'S7a: limite L1 = 120 mm/s');
    assert(out7a.fsm_state(100) == 2 && out7a.h7_isolated(100) == 1, 'S7a: H7 resta isolata fino a power-off');
    assert(out7a.v_cmd_mms(125) == 0, 'S7a: retromarcia vietata in DEGRADED');
    assert(out7a.brake_mode(175) == 2 && out7a.v_cmd_mms(175) == 0, 'S7a: ostacolo <=1000 mm in DEGRADED -> EMERGENCY');

    % Sub-run 7b: guasto encoder singolo -> DEGRADED_L2 (100 mm/s) + recupero dopo 1 s
    N7b = 180; % 3.6 s
    in7b = make_default_inputs(N7b, ts);
    in7b.joy_y(:) = int16(1000);
    in7b.h7_cmd_v_mms(:) = int16(250);
    in7b.sensor_fault_mask(30:80) = uint16(32); % bit5 = enc_L
    in7b.h7_cmd_v_mms(30:129) = int16(100);
    in7b.h7_mode(30:129) = uint8(2); % H7Mode::DEGRADED = 2 (omogeneo a fsm_state)
    out7b = run_one_sim(model_name, in7b, ts);

    assert(out7b.fsm_state(50) == 2 && out7b.op_mode(50) == 3 && out7b.v_cmd_mms(50) == 100 && out7b.h7_disagree_cnt(50) == 0, ...
        'S7b: encoder fault -> DEGRADED_L2 100 mm/s, h7_mode=2 omogeneo a fsm_state=2 (0 disaccordo)');
    assert(out7b.fsm_state(150) == 1 && out7b.op_mode(150) == 1 && out7b.v_cmd_mms(150) == 250, 'S7b: recupero OPERATIONAL dopo 1 s');

    % Sub-run 7c: guasto ToF da solo -> DEGRADED_L2 (100 mm/s, Spec. Sez. 4.6)
    N7c = 80; % 1.6 s
    in7c = make_default_inputs(N7c, ts);
    in7c.joy_y(:)                 = int16(1000);
    in7c.sensor_fault_mask(15:60) = uint16(8); % bit3 = ToF fault singolo
    in7c.tof_flags(15:60)         = uint8(32); % bit0=0 (non valido), bit5=sensor_fault
    out7c = run_one_sim(model_name, in7c, ts);
    assert(out7c.fsm_state(30) == 2 && out7c.op_mode(30) == 3 && out7c.degraded_level(30) == 2 && out7c.v_cmd_mms(30) == 100, ...
        'S7c: ToF guasto da solo -> DEGRADED_L2 (100 mm/s, Spec. Sez. 4.6)');

    % Sub-run 7d: 2 guasti non gravi eterogenei (batteria bassa + temperatura alta) -> DEGRADED_L2
    N7d = 220; % 4.4 s
    in7d = make_default_inputs(N7d, ts);
    in7d.joy_y(:)             = int16(1000);
    in7d.batt_pct(10:end)     = uint8(24);  % batt <= 25% per 2 s (k=10..109) -> L1 al ciclo 109
    in7d.temp_deci_c(30:end)  = int16(460); % temp >= 45 C per 3 s (k=30..179) -> L2 al ciclo 179
    out7d = run_one_sim(model_name, in7d, ts);
    assert(out7d.fsm_state(130) == 2 && out7d.op_mode(130) == 2 && out7d.degraded_level(130) == 1 && out7d.v_cmd_mms(130) == 120, ...
        'S7d: solo batteria bassa -> DEGRADED_L1 (120 mm/s)');
    assert(out7d.fsm_state(190) == 2 && out7d.op_mode(190) == 3 && out7d.degraded_level(190) == 2 && out7d.v_cmd_mms(190) == 100, ...
        'S7d: batteria bassa + temperatura alta (2 guasti eterogenei) -> DEGRADED_L2 (100 mm/s)');

    % Sub-run 7e: guida AUTONOMA in DEGRADED -> frena <= 1000 mm, ruota verso lato libero (parita DX), riparte (Spec. Sez. 4.6)
    N7e = 110; % 2.2 s
    in7e = make_default_inputs(N7e, ts);
    in7e.joy_buttons(5:7)       = uint8(8); % CLICK_AUTO -> AUTONOMOUS
    in7e.h7_alive(10:20)        = uint8(0); % isola H7 -> DEGRADED_L1 (120 mm/s)
    in7e.v_left_mms(20:45)      = int16(120);
    in7e.v_right_mms(20:45)     = int16(120);
    in7e.sonar_front_mm(30:75)  = uint16(900);  % ostacolo <= 1000 mm in AUTONOMOUS DEGRADED
    in7e.sonar_left_mm(30:75)   = uint16(1800); % parita 1800 == 1800 -> sceglie DESTRA (-1200 mrad/s)
    in7e.sonar_right_mm(30:75)  = uint16(1800);
    in7e.v_left_mms(46:end)     = int16(0);     % si ferma a k=46 -> inizia rotazione sul posto
    in7e.v_right_mms(46:end)    = int16(0);
    in7e.sonar_front_mm(76:end) = uint16(2200); % fronte libero -> riparte a 120 mm/s
    out7e = run_one_sim(model_name, in7e, ts);
    assert(out7e.fsm_state(25) == 2 && out7e.drive_mode(25) == 1 && out7e.v_cmd_mms(25) == 120, ...
        'S7e: AUTONOMOUS DEGRADED_L1 viaggia a 120 mm/s');
    assert(out7e.v_cmd_mms(38) == 0 && out7e.brake_mode(38) == 2, ...
        'S7e: ostacolo <= 1000 mm in AUTONOMOUS DEGRADED -> frenata emergenza finche in moto');
    assert(out7e.v_cmd_mms(60) == 0 && out7e.w_cmd_mrads(60) == -1200 && out7e.brake_mode(60) == 0, ...
        'S7e: da fermo in AUTONOMOUS DEGRADED ruota verso lato libero (parita DX -1200 mrad/s)');
    assert(out7e.v_cmd_mms(90) == 120 && out7e.w_cmd_mrads(90) == 0 && out7e.brake_mode(90) == 0, ...
        'S7e: a fronte libero in AUTONOMOUS DEGRADED riparte a 120 mm/s');

    % Sub-run 7f: piu sonar guasti contano come 1 guasto unico (Spec. Sez. 4.6 + PR #40 -> DEGRADED_L1, non L2)
    N7f = 50;
    in7f = make_default_inputs(N7f, ts);
    in7f.joy_y(:)                 = int16(1000);
    in7f.sensor_fault_mask(10:40) = uint16(6); % sonar SX + sonar DX guasti, ToF buono
    in7f.sonar_valid_mask(10:40)  = uint8(1);  % solo front valido
    out7f = run_one_sim(model_name, in7f, ts);
    assert(out7f.fsm_state(25) == 2 && out7f.degraded_level(25) == 1 && out7f.v_cmd_mms(25) == 120, ...
        'S7f: 2 sonar guasti con ToF buono contano come 1 guasto -> DEGRADED_L1 (120 mm/s)');

    % Sub-run 7g: AUTONOMOUS DEGRADED con sonar SX sano (>1000 mm) e sonar DX guasto (ToF OBS_RIGHT=0):
    %             DEVE preferire SX (+1200 mrad/s, sonar sano) rispetto al fallback ToF su DX!
    N7g = 45;
    in7g = make_default_inputs(N7g, ts);
    in7g.joy_buttons(3:4)        = uint8(8);  % CLICK_AUTO -> AUTONOMOUS
    in7g.sensor_fault_mask(5:40) = uint16(4); % sonar DX guasto (ToF buono -> DEGRADED_L1)
    in7g.sonar_valid_mask(5:40)  = uint8(3);  % F + L sani, R guasto
    in7g.sonar_front_mm(10:30)   = uint16(900);  % ostacolo <= 1000 mm da fermo
    in7g.sonar_left_mm(10:30)    = uint16(2000); % SX sano libero > 1000 mm
    in7g.tof_flags(10:30)        = uint8(1);     % ToF valido con OBS_LEFT=0, OBS_RIGHT=0
    out7g = run_one_sim(model_name, in7g, ts);
    assert(out7g.fsm_state(18) == 2 && out7g.drive_mode(18) == 1 && out7g.w_cmd_mrads(18) == 1200, ...
        'S7g: sonar SX sano ha priorita sul fallback ToF del sonar DX guasto (+1200 mrad/s)');
    assert(out7g.v_cmd_mms(36) == 120 && out7g.w_cmd_mrads(36) == 0, ...
        'S7g: riparte a 120 mm/s a fronte libero');

    % Sub-run 7h: Regressioni review PR #43:
    %   1) Sonar SX KO + 3 cicli tof_flags=0x00 (frame non valido, NO SENSOR_FAULT bit5) -> resta DEGRADED_L1, NO FAULT_STOP
    %   2) DEGRADED MANUAL da fermo (e in rotazione sul posto) con ostacolo <= 1000 mm -> blocca v>0 ma lascia ruotare
    %   3) OPERATIONAL MANUAL con ostacolo frontale 600 mm + levetta indietro -> retromarcia di disimpegno consentita (-100 mm/s)
    N7h = 60;
    in7h = make_default_inputs(N7h, ts);
    % k=5..14: OPERATIONAL MANUAL, ostacolo frontale 600 mm + retromarcia (joy_y=-1000) -> v=-100, brake=0
    in7h.sonar_front_mm(5:14)    = uint16(600);
    in7h.joy_y(5:14)             = int16(-1000);
    in7h.h7_cmd_v_mms(5:14)      = int16(-100);
    % k=20..50: Sonar SX guasto (DEGRADED_L1), con 3 cicli tof_flags=0x00 (k=25..27) -> NO rover_blind!
    in7h.sensor_fault_mask(20:50)= uint16(2); % bit1 = sonar_L KO
    in7h.sonar_valid_mask(20:50) = uint8(5);  % F + R validi, L KO
    in7h.tof_flags(25:27)        = uint8(0);  % 3 frame ToF non validi (bit0=0, bit5=0)
    % k=32..45: DEGRADED MANUAL con ostacolo frontale 900 mm, stick avanti+SX (joy_y=800, joy_x=-500)
    in7h.sonar_front_mm(32:45)   = uint16(900);
    in7h.joy_y(32:45)            = int16(800);
    in7h.joy_x(32:45)            = int16(-500); % w_ref = +1000 mrad/s
    in7h.v_left_mms(36:45)       = int16(-67);  % simula rover gia in rotazione sul posto (v_sum=0)
    in7h.v_right_mms(36:45)      = int16(67);
    out7h = run_one_sim(model_name, in7h, ts);
    assert(out7h.fsm_state(10) == 1 && out7h.v_cmd_mms(10) == -100 && out7h.brake_mode(10) == 0, ...
        'S7h: in OPERATIONAL MANUAL la retromarcia con ostacolo frontale 600 mm deve essere consentita');
    assert(out7h.fsm_state(26) == 2 && out7h.degraded_level(26) == 1 && out7h.estop_req(26) == 0 && out7h.fault_code(26) == 10, ...
        'S7h: sonar KO + tof_flags=0x00 (senza bit5 SENSOR_FAULT) deve restare DEGRADED_L1 (fc=10), NO rover_blind');
    assert(out7h.fsm_state(34) == 2 && out7h.v_cmd_mms(34) == 0 && out7h.w_cmd_mrads(34) == 1000 && out7h.brake_mode(34) == 0, ...
        'S7h: in DEGRADED MANUAL da fermo con ostacolo <=1000 mm blocca v>0 ma permette rotazione sul posto');
    assert(out7h.fsm_state(40) == 2 && out7h.v_cmd_mms(40) == 0 && out7h.w_cmd_mrads(40) == 1000 && out7h.brake_mode(40) == 0, ...
        'S7h: in DEGRADED MANUAL durante rotazione sul posto (v_L=-67, v_R=+67) continua a ruotare senza frenarsi');

    % Sub-run 7i: Rifiniture v1.4 post-PR #43:
    %   1) In moto avanti (+240 mm/s) con ostacolo 650/740 mm e levetta tirata indietro -> EMERGENCY BRAKE finche v_L+v_R > 30, poi retro -100
    %   2) Rotazione sul posto DEGRADED MANUAL asimmetrica (v_L=-50, v_R=+90 -> somma 40 <= 60) -> non frena
    %   3) tof_flags=0x20 da solo (sensor_fault_mask=0) -> DEGRADED_L2 (100 mm/s)
    %   4) Entrambi gli encoder guasti (sensor_fault_mask=96) -> FAULT_STOP grave (fault_code=5)
    N7i = 55;
    in7i = make_default_inputs(N7i, ts);
    % k=5..8: in moto avanti (+240/+240), ostacolo 650 mm + levetta indietro -> DEVE frenare (v=0, brake=2)
    in7i.sonar_front_mm(5:12)    = uint16(650);
    in7i.joy_y(5:12)             = int16(-1000);
    in7i.v_left_mms(5:8)         = int16(240);
    in7i.v_right_mms(5:8)        = int16(240);
    % k=9..12: fermo (0/0) -> ora consente retro -100, brake=0
    % k=15..18: in moto avanti (+240/+240), ostacolo statico 740 mm + levetta indietro -> DEVE frenare (v=0, brake=2)
    in7i.sonar_front_mm(15:22)   = uint16(740);
    in7i.joy_y(15:22)            = int16(-1000);
    in7i.v_left_mms(15:18)       = int16(240);
    in7i.v_right_mms(15:18)      = int16(240);
    % k=25..34: tof_flags=0x20 (senza sensor_fault_mask bit3) -> DEGRADED_L2 (100 mm/s)
    %           + rotazione asimmetrica DEGRADED MANUAL (-50/+90 -> sum=40 <= 60) con ostacolo 900 mm
    in7i.tof_flags(25:34)        = uint8(32);
    in7i.joy_y(25:28)            = int16(1000);
    in7i.sonar_front_mm(29:34)   = uint16(900);
    in7i.joy_y(29:34)            = int16(800);
    in7i.joy_x(29:34)            = int16(-500);
    in7i.v_left_mms(29:34)       = int16(-50);
    in7i.v_right_mms(29:34)      = int16(90);
    % k=40..55: entrambi gli encoder guasti (bit5+bit6=96) -> FAULT_STOP (fault_code=5)
    in7i.sensor_fault_mask(40:55)= uint16(96);
    out7i = run_one_sim(model_name, in7i, ts);
    assert(out7i.v_cmd_mms(7) == 0 && out7i.brake_mode(7) == 2, ...
        'S7i: a +240 mm/s con ostacolo 650 mm e levetta indietro deve frenare in emergenza');
    assert(out7i.v_cmd_mms(11) == -100 && out7i.brake_mode(11) == 0, ...
        'S7i: una volta fermo a 650 mm la retromarcia di disimpegno (-100) e consentita');
    assert(out7i.v_cmd_mms(17) == 0 && out7i.brake_mode(17) == 2, ...
        'S7i: a +240 mm/s con ostacolo 740 mm e levetta indietro deve frenare in emergenza');
    assert(out7i.v_cmd_mms(21) == -100 && out7i.brake_mode(21) == 0, ...
        'S7i: una volta fermo a 740 mm la retromarcia di disimpegno (-100) e consentita');
    assert(out7i.fsm_state(27) == 2 && out7i.degraded_level(27) == 2 && out7i.v_cmd_mms(27) == 100 && out7i.fault_code(27) == 10, ...
        'S7i: tof_flags bit5=0x20 standalone deve classificare DEGRADED_L2 (100 mm/s, fc=10 sensore)');
    assert(out7i.fsm_state(32) == 2 && out7i.v_cmd_mms(32) == 0 && out7i.w_cmd_mrads(32) == 1000 && out7i.brake_mode(32) == 0, ...
        'S7i: rotazione sul posto asimmetrica (-50/+90, sum=40<=60) in DEGRADED MANUAL continua senza frenare');
    assert(out7i.fsm_state(42) == 3 && out7i.estop_req(42) == 1 && out7i.fault_code(42) == 5, ...
        'S7i: entrambi gli encoder guasti (mask 96) -> guasto grave FAULT_STOP (fault_code=5)');

    % Sub-run 7j: entrambi gli encoder guasti via g0_fault_flags = 0x0C (sensor_fault_mask = 0) -> FAULT_STOP (fc=5)
    N7j = 12;
    in7j = make_default_inputs(N7j, ts);
    in7j.g0_fault_flags(5:12) = uint8(12);
    out7j = run_one_sim(model_name, in7j, ts);
    assert(out7j.fsm_state(6) == 3 && out7j.estop_req(6) == 1 && out7j.fault_code(6) == 5, ...
        'S7j: entrambi gli encoder guasti via g0_fault_flags=0x0C -> FAULT_STOP (fault_code=5)');

    fprintf('[PASS] Scenario 7: DEGRADED_L1/L2 + AUTO/MAN DEGRADED + ToF bit5 + retro in moto + doppio encoder grave\n');

    % -------------------------------------------------------------------------
    % SCENARIO 8: FAULT_STOP (Temp 55 C/5 s, Batt <=10%/2 s, E-Stop HW) + Consenso diagnostico H7<->G4
    % -------------------------------------------------------------------------
    % 8a: Temperatura 56.0 C (560) -> DEGRADED a 3 s (150), FAULT_STOP a 5 s (250)
    N8a = 320; % 6.4 s
    in8a = make_default_inputs(N8a, ts);
    in8a.joy_y(:) = int16(800);
    in8a.h7_cmd_v_mms(:) = int16(200);
    in8a.temp_deci_c(20:285) = int16(560);
    in8a.temp_deci_c(286:end) = int16(250); % raffredda dopo FAULT_STOP: deve restare in FAULT_STOP!
    out8a = run_one_sim(model_name, in8a, ts);
    assert(out8a.fsm_state(180) == 2, 'S8a: temp >= 45 C per 3 s -> DEGRADED');
    assert(out8a.fsm_state(275) == 3 && out8a.estop_req(275) == 1 && out8a.fault_code(275) == 4, 'S8a: temp >= 55 C per 5 s -> FAULT_STOP');
    assert(out8a.fsm_state(315) == 3 && out8a.estop_req(315) == 1, 'S8a: FAULT_STOP e terminale');

    % 8b: Batteria <= 10% (Spec. Sez. 4.6/4.10, allineata a H7):
    %     - calo a 8% per 1.98 s (99 cicli: k=10..108) -> NON deve fermare il rover (contatore resettato al ritorno a 85%)
    %     - calo a 8% per 2.00 s (100 cicli: k=121..220) -> FAULT_STOP esatto al 100o ciclo (k=220) e terminale
    N8b = 240; % 4.8 s
    in8b = make_default_inputs(N8b, ts);
    in8b.batt_pct(10:108)  = uint8(8); % 99 cicli = 1.98 s (< 2.00 s)
    in8b.batt_pct(121:220) = uint8(8); % 100 cicli = 2.00 s
    out8b = run_one_sim(model_name, in8b, ts);
    assert(out8b.fsm_state(108) ~= 3 && out8b.estop_req(108) == 0, ...
        'S8b: batt <= 10%% per 1.98 s (99 cicli) NON deve fermare il rover');
    assert(out8b.fsm_state(115) == 1 && out8b.estop_req(115) == 0, ...
        'S8b: al rientro sopra 10%% il contatore critico si azzera');
    assert(out8b.fsm_state(219) ~= 3 && out8b.estop_req(219) == 0, ...
        'S8b: al 99o ciclo del secondo calo (1.98 s) non deve ancora scattare FAULT_STOP');
    assert(out8b.fsm_state(220) == 3 && out8b.estop_req(220) == 1 && out8b.fault_code(220) == 3, ...
        'S8b: batt <= 10%% per 2.00 s (100 cicli) -> FAULT_STOP esatto al 100o ciclo');
    assert(out8b.fsm_state(235) == 3 && out8b.estop_req(235) == 1, 'S8b: FAULT_STOP terminale anche se batt risale');

    % 8c: Consenso H7 <-> G4 (Spec. Sez. 4.5): finche H7 e vivo vince H7;
    %     disaccordo su velocita o su h7_mode (~= fsm_state) SOLO contato/loggato, NO FAULT_STOP, NO isolamento H7
    N8c = 60;
    in8c = make_default_inputs(N8c, ts);
    in8c.joy_y(:)        = int16(1000);
    in8c.h7_cmd_v_mms(:) = int16(250);
    % k=20..30: H7 propone 0 mm/s mentre G4 calcola 250 mm/s (|dv|=250 > 30)
    in8c.h7_cmd_v_mms(20:30) = int16(0);
    % k=40..46: mismatch di modo H7Mode=2 (DEGRADED) vs fsm_state=1 (OPERATIONAL)
    in8c.h7_mode(40:46) = uint8(2);
    out8c = run_one_sim(model_name, in8c, ts);
    assert(out8c.h7_disagree_cnt(22) == 3 && out8c.h7_disagree_cnt(30) == 11, ...
        'S8c: disaccordo velocita conta cicli consecutivi');
    assert(out8c.fsm_state(30) == 1 && out8c.h7_isolated(30) == 0 && out8c.estop_req(30) == 0, ...
        'S8c: con H7 vivo il disaccordo non ferma il rover ne isola H7');
    assert(out8c.h7_disagree_cnt(35) == 0, 'S8c: contatore azzerato al riallineamento');
    assert(out8c.h7_disagree_cnt(42) == 3 && out8c.fsm_state(46) == 1 && out8c.h7_isolated(46) == 0, ...
        'S8c: mismatch h7_mode vs fsm_state loggato senza isolare H7');
    assert(out8c.h7_disagree_cnt(52) == 0, 'S8c: contatore azzerato dopo rientro mode_mismatch');

    % 8d: E-Stop HW immediato
    N8d = 40;
    in8d = make_default_inputs(N8d, ts);
    in8d.estop_hw(15:end) = uint8(1);
    out8d = run_one_sim(model_name, in8d, ts);
    assert(out8d.fsm_state(16) == 3 && out8d.estop_req(16) == 1 && out8d.fault_code(16) == 1, 'S8d: E-Stop HW immediato');
    % 8e: Isteresi batteria (24%/2s -> DEGRADED, 27% resta DEGRADED, 32%/2s + 1s -> OPERATIONAL)
    %     e rover cieco con H7 isolata + sonar anteriore KO -> FAULT_STOP (fault_code=6)
    N8e = 420; % 8.4 s
    in8e = make_default_inputs(N8e, ts);
    in8e.batt_pct(10:120)  = uint8(24); % <= 25% per 2.2 s -> DEGRADED_L1
    in8e.batt_pct(121:200) = uint8(27); % tra 25% e 30%: isteresi -> resta DEGRADED!
    in8e.batt_pct(201:end) = uint8(32); % >= 30% per 2 s + 1 s recupero -> OPERATIONAL
    out8e = run_one_sim(model_name, in8e, ts);
    assert(out8e.fsm_state(120) == 2 && out8e.fault_code(120) == 11, 'S8e: batt <= 25%% per 2 s -> DEGRADED_L1');
    assert(out8e.fsm_state(195) == 2, 'S8e: batt 27%% in banda isteresi resta DEGRADED');
    assert(out8e.fsm_state(380) == 1 && out8e.op_mode(380) == 1, 'S8e: batt >= 30%% per 2 s + 1 s -> OPERATIONAL');

    % 8f: Rover cieco con H7 isolata + sonar laterale SX perso (non solo frontale!) -> FAULT_STOP (fault_code=6)
    N8f = 50;
    in8f = make_default_inputs(N8f, ts);
    in8f.h7_alive(10:20) = uint8(0); % isola H7 dopo 5 cicli (k=14)
    in8f.sonar_valid_mask(25:end) = uint8(5); % perde sonar SX (bit1=0, frontale ancora OK!) con H7 gia isolata
    out8f = run_one_sim(model_name, in8f, ts);
    assert(out8f.fsm_state(20) == 2 && out8f.h7_isolated(20) == 1, 'S8f: H7 isolata -> DEGRADED_L1');
    assert(out8f.fsm_state(30) == 3 && out8f.fault_code(30) == 6 && out8f.estop_req(30) == 1, ...
        'S8f: H7 isolata + qualsiasi sonar KO (SX) -> rover cieco FAULT_STOP (Spec. Sez. 4.6)');

    % 8g: Monitor consenso attivo anche durante frenata ostacolo (G4 frena, H7 comanda v>0 -> loggato, NO FAULT_STOP)
    N8g = 50;
    in8g = make_default_inputs(N8g, ts);
    in8g.joy_y(:)             = int16(800);  % 200 mm/s
    in8g.h7_cmd_v_mms(:)      = int16(200);  % H7 continua a comandare 200 mm/s senza frenare
    in8g.sonar_front_mm(15:end) = uint16(900); % ostacolo 90 cm: G4 frena (v=0), H7 no -> conteggio disaccordo
    out8g = run_one_sim(model_name, in8g, ts);
    assert(out8g.h7_disagree_cnt(17) == 3 && out8g.h7_disagree_cnt(25) == 11, ...
        'S8g: disaccordo durante frenata ostacolo deve contare cicli consecutivi');
    assert(out8g.fsm_state(25) == 1 && out8g.h7_isolated(25) == 0 && out8g.estop_req(25) == 0, ...
        'S8g: disaccordo in frenata solo diagnostico (vince H7 finche vivo)');

    % 8h: Monitor consenso attivo anche durante emergenza ToF <= 150 mm (G4 frena, H7 comanda v>0 -> loggato, NO FAULT_STOP)
    N8h = 50;
    in8h = make_default_inputs(N8h, ts);
    in8h.joy_y(:)          = int16(800);
    in8h.h7_cmd_v_mms(:)   = int16(200);
    in8h.tof_min_mm(15:end)= uint16(120); % ToF 12 cm: G4 frena (v=0), H7 no -> conteggio disaccordo
    out8h = run_one_sim(model_name, in8h, ts);
    assert(out8h.h7_disagree_cnt(17) == 3 && out8h.fsm_state(25) == 1 && out8h.h7_isolated(25) == 0 && out8h.estop_req(25) == 0, ...
        'S8h: disaccordo durante emergenza ToF solo diagnostico (NO FAULT_STOP, NO isolamento)');

    % 8i: 3 guasti non gravi eterogenei (IMU + H7 isolata + batteria bassa) -> FAULT_STOP (fault_code=7)
    N8i = 150; % 3.0 s
    in8i = make_default_inputs(N8i, ts);
    in8i.sensor_fault_mask(10:end) = uint16(16); % 1 sensore guasto (IMU bit4, non acceca il rover)
    in8i.h7_alive(10:20)           = uint8(0);   % + H7 isolata al ciclo 14 -> 2 guasti non gravi (DEGRADED_L2)
    in8i.batt_pct(30:end)          = uint8(24);  % + batteria <= 25% per 2 s (k=30..129) -> 3o guasto non grave!
    out8i = run_one_sim(model_name, in8i, ts);
    assert(out8i.fsm_state(128) == 2 && out8i.op_mode(128) == 3 && out8i.degraded_level(128) == 2 && out8i.estop_req(128) == 0, ...
        'S8i: con 2 guasti non gravi eterogenei (IMU + H7 isolata) e in DEGRADED_L2');
    assert(out8i.fsm_state(129) == 3 && out8i.estop_req(129) == 1 && out8i.fault_code(129) == 7, ...
        'S8i: 3 guasti non gravi eterogenei (IMU + H7 + batt bassa) -> FAULT_STOP (fault_code=7)');

    fprintf('[PASS] Scenario 8: FAULT_STOP + batt 1.98/2.00 s + 3 guasti non gravi eterogenei + consenso diagnostico\n');

    % =========================================================================
    % Esportazione 3 figure PNG ad alta risoluzione
    % =========================================================================
    export_fig1(out1, in1, out2, in2, out3, in3, fullfile(fig_dir, 'fig1_obstacles_and_encoder_dir.png'));
    export_fig2(out4, out5, out6, in6, fullfile(fig_dir, 'fig2_moving_reverse_autonomous.png'));
    export_fig3(out7a, in7a, out8a, in8a, out8c, in8c, fullfile(fig_dir, 'fig3_degraded_h7_isolation_and_faults.png'));

    results = struct( ...
        's1', out1, 's2', out2, 's3', out3, 's4', out4, ...
        's5', out5, 's6', out6, 's7a', out7a, 's7b', out7b, ...
        's8a', out8a, 's8b', out8b, 's8c', out8c, 's8d', out8d);

    fprintf('=== Tutti gli 8 scenari g4_supervisor SUPERATI (100%% PASS) ===\n');
end

function inp = make_default_inputs(N, ts)
% MAKE_DEFAULT_INPUTS Crea ingressi nominali sicuri per N campioni.
    inp.t                 = (0:N-1)' * ts;
    inp.selftest_ok       = ones(N, 1, 'uint8');
    inp.estop_hw          = zeros(N, 1, 'uint8');
    inp.esp32_alive       = ones(N, 1, 'uint8');
    inp.h7_alive          = ones(N, 1, 'uint8');
    inp.joy_x             = zeros(N, 1, 'int16');
    inp.joy_y             = zeros(N, 1, 'int16');
    inp.joy_buttons       = zeros(N, 1, 'uint8');
    inp.joy_health        = ones(N, 1, 'uint8'); % 1 = OK
    inp.sonar_front_mm    = repmat(uint16(2500), N, 1);
    inp.sonar_left_mm     = repmat(uint16(2500), N, 1);
    inp.sonar_right_mm    = repmat(uint16(2500), N, 1);
    inp.sonar_valid_mask  = repmat(uint8(7), N, 1); % F|L|R
    inp.tof_min_mm        = repmat(uint16(1200), N, 1);
    inp.tof_flags         = ones(N, 1, 'uint8'); % bit0 = valid
    inp.pitch_cdeg        = zeros(N, 1, 'int16');
    inp.v_left_mms        = zeros(N, 1, 'int16');
    inp.v_right_mms       = zeros(N, 1, 'int16');
    inp.batt_pct          = repmat(uint8(85), N, 1);
    inp.temp_deci_c       = repmat(int16(280), N, 1); % 28.0 C
    inp.sensor_fault_mask = zeros(N, 1, 'uint16');
    inp.g0_fault_flags    = zeros(N, 1, 'uint8');
    inp.h7_cmd_v_mms      = zeros(N, 1, 'int16');
    inp.h7_cmd_w_mrads    = zeros(N, 1, 'int16');
    inp.h7_mode           = ones(N, 1, 'uint8'); % NORMAL
end

function out = run_one_sim(model_name, inp, ts)
% RUN_ONE_SIM Esegue una simulazione Simulink con Simulink.SimulationInput.
    names = {
        'selftest_ok', 'estop_hw', 'esp32_alive', 'h7_alive', ...
        'joy_x', 'joy_y', 'joy_buttons', 'joy_health', ...
        'sonar_front_mm', 'sonar_left_mm', 'sonar_right_mm', 'sonar_valid_mask', ...
        'tof_min_mm', 'tof_flags', 'pitch_cdeg', ...
        'v_left_mms', 'v_right_mms', 'batt_pct', 'temp_deci_c', ...
        'sensor_fault_mask', 'g0_fault_flags', ...
        'h7_cmd_v_mms', 'h7_cmd_w_mrads', 'h7_mode'
    };

    ds = Simulink.SimulationData.Dataset();
    for i = 1:numel(names)
        nm = names{i};
        ts_obj = timeseries(inp.(nm), inp.t);
        ts_obj.Name = nm;
        ds = ds.addElement(ts_obj, nm);
    end

    simIn = Simulink.SimulationInput(model_name);
    simIn = simIn.setModelParameter('StopTime', sprintf('%.6f', inp.t(end)));
    simIn = simIn.setModelParameter('SaveOutput', 'on', 'OutputSaveName', 'yout', ...
                                    'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');
    simIn = simIn.setExternalInput(ds);

    simOut = sim(simIn);
    yout = simOut.yout;

    out.t               = inp.t;
    out.v_cmd_mms       = int16(yout.getElement(1).Values.Data);
    out.w_cmd_mrads     = int16(yout.getElement(2).Values.Data);
    out.brake_mode      = uint8(yout.getElement(3).Values.Data);
    out.fsm_state       = uint8(yout.getElement(4).Values.Data);
    out.op_mode         = uint8(yout.getElement(5).Values.Data);
    out.drive_mode      = uint8(yout.getElement(6).Values.Data);
    out.degraded_level  = uint8(yout.getElement(7).Values.Data);
    out.h7_isolated     = uint8(yout.getElement(8).Values.Data);
    out.h7_disagree_cnt = uint8(yout.getElement(9).Values.Data);
    out.estop_req       = uint8(yout.getElement(10).Values.Data);
    out.fault_code      = uint8(yout.getElement(11).Values.Data);
    % Evita warning su ts non usato
    if ts < 0
        error('ts non valido');
    end
end

function export_fig1(out1, in1, out2, in2, out3, in3, out_png)
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1100 820]);

    subplot(3, 1, 1);
    yyaxis left;
    plot(out1.t, double(in1.v_left_mms), 'b--', 'LineWidth', 1.2); hold on;
    plot(out1.t, double(in1.v_right_mms), 'r-', 'LineWidth', 1.4);
    plot(out1.t, double(out1.v_cmd_mms), 'k-', 'LineWidth', 1.5);
    ylabel('Velocita [mm/s]'); ylim([-20 260]);
    yyaxis right;
    plot(out1.t, double(out1.w_cmd_mrads), 'm-', 'LineWidth', 1.6);
    ylabel('\omega_{cmd} [mrad/s]'); ylim([-50 450]);
    title('Scenario 1: Boot INIT->OPERATIONAL e Controllo Direzione Encoder-Based (v_R - v_L, NO bussola)');
    legend('v_L enc', 'v_R enc (deriva)', 'v_{cmd}', '\omega_{cmd} corr', 'Location', 'northwest');
    grid on;

    subplot(3, 1, 2);
    yyaxis left;
    plot(out2.t, double(in2.sonar_front_mm), 'b-', 'LineWidth', 1.4); hold on;
    yline(1000, 'g--', '1000 mm (dolce)');
    yline(750, 'r--', '750 mm (emergenza)');
    ylabel('Sonar F [mm]'); ylim([0 2700]);
    yyaxis right;
    stairs(out2.t, double(out2.v_cmd_mms), 'k-', 'LineWidth', 1.5); hold on;
    stairs(out2.t, double(out2.brake_mode) * 100, 'r:', 'LineWidth', 1.8);
    ylabel('v_{cmd} [mm/s] / brake*100'); ylim([-20 280]);
    title('Scenario 2: Ostacolo Statico Frontale (<=1000 mm SMOOTH, <=750 mm EMERGENCY)');
    legend('Sonar F', '1000 mm', '750 mm', 'v_{cmd}', 'brake*100', 'Location', 'northeast');
    grid on;

    subplot(3, 1, 3);
    yyaxis left;
    plot(out3.t, double(in3.sonar_front_mm), 'b-', 'LineWidth', 1.4); hold on;
    yline(700, 'r--', '700 mm');
    ylabel('Sonar F [mm]'); ylim([0 2700]);
    yyaxis right;
    stairs(out3.t, double(out3.v_cmd_mms), 'k-', 'LineWidth', 1.4); hold on;
    stairs(out3.t, double(out3.w_cmd_mrads), 'm-', 'LineWidth', 1.5);
    ylabel('v_{cmd} / \omega_{cmd}'); ylim([-100 1400]);
    xlabel('Tempo [s]');
    title('Scenario 3: Ostacolo Improvviso <700 mm -> Frenata Emergenza + Rotazione Lato Libero SX (+1200 mrad/s)');
    legend('Sonar F', '700 mm', 'v_{cmd} [mm/s]', '\omega_{cmd} [mrad/s]', 'Location', 'northeast');
    grid on;

    exportgraphics(f, out_png, 'Resolution', 200);
    close(f);
    fprintf('Esportata figura: %s\n', out_png);
end

function export_fig2(out4, out5, out6, in6, out_png)
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1100 820]);

    subplot(3, 1, 1);
    yyaxis left;
    stairs(out4.t, double(out4.v_cmd_mms), 'b-', 'LineWidth', 1.5);
    ylabel('v_{cmd} [mm/s]'); ylim([0 260]);
    yyaxis right;
    stairs(out4.t, double(out4.w_cmd_mrads), 'm-', 'LineWidth', 1.6);
    ylabel('\omega_{cmd} [mrad/s]'); ylim([-100 1000]);
    title('Scenario 4: Ostacolo in Movimento (1500..3000 mm, L->F) -> Sterzata SX Senza Fermarsi');
    legend('v_{cmd}', '\omega_{cmd}', 'Location', 'northeast');
    grid on;

    subplot(3, 1, 2);
    yyaxis left;
    stairs(out5.t, double(out5.v_cmd_mms), 'b-', 'LineWidth', 1.5);
    ylabel('v_{cmd} [mm/s]'); ylim([-140 60]);
    yyaxis right;
    stairs(out5.t, double(out5.w_cmd_mrads), 'm-', 'LineWidth', 1.5);
    ylabel('\omega_{cmd} [mrad/s]'); ylim([-200 2300]);
    title('Scenario 5: Rotazione 180 deg da Fermo (CLICK\_180) + Retromarcia Diretta (Levetta Indietro -100 mm/s)');
    legend('v_{cmd}', '\omega_{cmd}', 'Location', 'northeast');
    grid on;

    subplot(3, 1, 3);
    yyaxis left;
    stairs(out6.t, double(out6.drive_mode), 'b-', 'LineWidth', 1.5); hold on;
    stairs(out6.t, double(out6.brake_mode), 'r-', 'LineWidth', 1.5);
    stairs(out6.t, double(in6.joy_health), 'g--', 'LineWidth', 1.2);
    ylabel('Mode / Brake / Joy'); ylim([-0.2 2.5]);
    yyaxis right;
    stairs(out6.t, double(out6.v_cmd_mms), 'k-', 'LineWidth', 1.4);
    ylabel('v_{cmd} [mm/s]'); ylim([-20 220]);
    xlabel('Tempo [s]');
    title('Scenario 6: MANUAL<->AUTONOMOUS, Perdita Joypad (no E-Stop), Emergenze ToF / Cliff / Pitch');
    legend('drive\_mode (1=AUTO)', 'brake\_mode (2=EMERG)', 'joy\_health', 'v_{cmd}', 'Location', 'northwest');
    grid on;

    exportgraphics(f, out_png, 'Resolution', 200);
    close(f);
    fprintf('Esportata figura: %s\n', out_png);
end

function export_fig3(out7a, in7a, out8a, in8a, out8c, in8c, out_png)
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1100 820]);

    subplot(3, 1, 1);
    yyaxis left;
    stairs(out7a.t, double(out7a.fsm_state), 'b-', 'LineWidth', 1.6); hold on;
    stairs(out7a.t, double(out7a.h7_isolated), 'r--', 'LineWidth', 1.5);
    stairs(out7a.t, double(in7a.h7_alive), 'g:', 'LineWidth', 1.5);
    ylabel('FSM / H7 Flags'); ylim([-0.2 3.5]);
    yyaxis right;
    stairs(out7a.t, double(out7a.v_cmd_mms), 'k-', 'LineWidth', 1.4);
    ylabel('v_{cmd} [mm/s]'); ylim([-20 280]);
    title('Scenario 7: H7 Silente -> DEGRADED\_L1 (120 mm/s, No Retro, H7 Isolata Permanente)');
    legend('fsm\_state (2=DEG)', 'h7\_isolated', 'h7\_alive', 'v_{cmd}', 'Location', 'northeast');
    grid on;

    subplot(3, 1, 2);
    yyaxis left;
    plot(out8a.t, double(in8a.temp_deci_c) / 10.0, 'r-', 'LineWidth', 1.5); hold on;
    yline(45, 'm--', '45 C (3s)');
    yline(55, 'k--', '55 C (5s)');
    ylabel('Temp [C]'); ylim([20 62]);
    yyaxis right;
    stairs(out8a.t, double(out8a.fsm_state), 'b-', 'LineWidth', 1.6); hold on;
    stairs(out8a.t, double(out8a.estop_req) * 3, 'g--', 'LineWidth', 1.3);
    ylabel('fsm\_state / estop*3'); ylim([-0.2 3.6]);
    title('Scenario 8a: Derating Termico (45 C/3s -> DEGRADED, 55 C/5s -> FAULT\_STOP Terminale)');
    legend('Temp [C]', '45 C', '55 C', 'fsm\_state', 'estop\_req*3', 'Location', 'northwest');
    grid on;

    subplot(3, 1, 3);
    yyaxis left;
    stairs(out8c.t, double(in8c.h7_cmd_v_mms), 'g--', 'LineWidth', 1.4); hold on;
    stairs(out8c.t, double(out8c.v_cmd_mms), 'k-', 'LineWidth', 1.5);
    ylabel('v [mm/s]'); ylim([-20 280]);
    yyaxis right;
    stairs(out8c.t, double(out8c.h7_disagree_cnt), 'm-', 'LineWidth', 1.6); hold on;
    stairs(out8c.t, double(out8c.fsm_state), 'b:', 'LineWidth', 1.8);
    stairs(out8c.t, double(out8c.h7_isolated), 'r--', 'LineWidth', 1.4);
    ylabel('disagree\_cnt / fsm / iso'); ylim([-0.5 13]);
    xlabel('Tempo [s]');
    title('Scenario 8c: Consenso H7<->G4 (Spec. 4.5: H7 Vince, Disaccordo Solo Loggato, NO Isolamento/Stop)');
    legend('h7\_cmd\_v', 'g4 v\_cmd', 'disagree\_cnt', 'fsm\_state (1=OPER)', 'h7\_isolated (0)', 'Location', 'northwest');
    grid on;

    exportgraphics(f, out_png, 'Resolution', 200);
    close(f);
    fprintf('Esportata figura: %s\n', out_png);
end

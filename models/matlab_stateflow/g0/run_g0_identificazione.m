function ris = run_g0_identificazione()
%RUN_G0_IDENTIFICAZIONE Stima K e tau delle ruote dalle prove a gradino del G0.
%   Modello G(s) = K/(tau*s + 1) tra duty e velocità, stimato con tfest sui
%   conteggi cumulativi: K/(s*(tau*s + 1)) con il polo nell'origine fissato.
%   Sulla velocità del singolo periodo un conteggio vale 0,58 rad/s e
%   l'adattamento non direbbe niente.
%
%   Dati: CSV del banco in tests/integration/results/edc. Si usano i gradini
%   tra due livelli in moto dello stesso verso. Tutte le corse, zona morta
%   compresa, danno anche la retta velocità = K*(duty - attrito).
%
%   Prima dei dati veri lo script ritrova K e tau di una corsa simulata.
%   Tabelle e grafici in results/ (cartella locale).
%
%   Uso: ris = run_g0_identificazione();
%
% Mini Rover STEVAL-ROBKIT1
% Copyright (C) 2026 Mini Rover Team
% SPDX-License-Identifier: GPL-3.0-or-later

    qui = fileparts(mfilename('fullpath'));
    edc = fullfile(qui, '..', '..', '..', 'tests', 'integration', 'results', 'edc');
    dest = fullfile(qui, 'results');
    if ~exist(dest, 'dir')
        mkdir(dest);
    end

    corse = {'20261221_1217_g0_motor_step_openloop_6v.csv', true
             '20261222_1058_g0_motor_step_openloop_6v.csv', true
             '20261222_1104_g0_motor_velocita_6v.csv',      true
             '20261222_1100_g0_motor_zona_morta_6v.csv',    false
             '20261222_1102_g0_motor_zona_morta_6v.csv',    false};

    controllo_su_simulazione();

    gradini = [];
    retta = [];
    for c = 1:size(corse, 1)
        d = leggi_csv(fullfile(edc, corse{c, 1}));
        if corse{c, 2}
            gradini = [gradini; stima_gradini(d, c)]; %#ok<AGROW>
        end
        retta = [retta; punti_retta(d, c)]; %#ok<AGROW>
    end

    ris.gradini = struct2table(rmfield(gradini, 'dati'));
    ris.gruppi = riassumi_gruppi(gradini);
    ris.retta = riassumi_retta(retta);

    disp(ris.gradini);
    disp(ris.gruppi);
    disp(ris.retta);
    writetable(ris.gradini, fullfile(dest, 'identificazione_gradini.csv'));
    writetable(ris.gruppi, fullfile(dest, 'identificazione_gruppi.csv'));
    writetable(ris.retta, fullfile(dest, 'identificazione_retta.csv'));

    assert(all(ris.gradini.adattamento >= 90), 'Adattamento sotto il 90%.');

    grafico_adattamento(gradini, fullfile(dest, 'identificazione_adattamento.png'));
    grafico_dispersione(ris.gradini, fullfile(dest, 'identificazione_dispersione.png'));
    grafico_retta(retta, ris.retta, fullfile(dest, 'identificazione_retta.png'));
end

function d = leggi_csv(file)
    testo = fileread(file);
    % Con periodi limitati pwm_r_pct non è il duty applicato
    for campo = {'limitati_canale_a=0', 'saturati=0', 'stato=completa'}
        assert(contains(testo, campo{1}), '%s: manca %s', file, campo{1});
    end
    t = readmatrix(file, 'CommentStyle', '#');
    t = t(~isnan(t(:, 1)), :);
    d.ts = 0.01;
    assert(all(diff(t(:, 1)) == 10), 'Periodo diverso da 10 ms in %s', file);
    d.duty = t(:, 2:3) / 1000;              % decimi di % -> [-1, 1]
    d.ang = t(:, 4:5) * 2 * pi / 1092;      % ROVER_ENCODER_TICKS_PER_REV
end

function g = stima_gradini(d, corsa)
% La riga k contiene i conteggi del periodo che finisce in k e il duty
% applicato in quel periodo: il gradino comincia quindi alla riga prima.
    g = [];
    for r = 1:2
        u = d.duty(:, r);
        y = d.ang(:, r);
        cambi = [find(diff(u) ~= 0) + 1; numel(u) + 1];
        for i = 2:numel(cambi) - 1
            a = cambi(i) - 1;
            b = cambi(i + 1) - 1;
            u0 = u(a);
            u1 = u(a + 1);
            if u0 * u1 <= 0
                continue;
            end
            % Velocità iniziale dagli ultimi 0,6 s del livello precedente
            prima = (-60:0)';
            p = polyfit(prima, y(a + prima), 1);
            dopo = (0:b - a)';
            dy = [zeros(5, 1); y(a:b) - polyval(p, dopo)];
            du = [zeros(5, 1); (u1 - u0) * ones(size(dopo))];
            dati = iddata(dy, du, d.ts, 'InterSample', 'zoh');
            [k, tau, fit, res] = stima(dati);
            g = [g; struct('corsa', corsa, 'ruota', r, 'verso', sign(u1), ...
                'da', u0, 'a', u1, 'K', k, 'tau', tau, 'adattamento', fit, ...
                'residuo_max', res, 'dati', dati)]; %#ok<AGROW>
        end
    end
end

function [k, tau, fit, res] = stima(dati)
    m0 = idtf(9 / 0.06, [1, 1 / 0.06, 0]);
    m0.Structure.Denominator.Free = [false, true, false];
    m = tfest(dati, m0, tfestOptions('InitialCondition', 'zero'));
    tau = 1 / m.Denominator(2);
    k = m.Numerator(end) * tau;
    [y, f] = compare(dati, m, compareOptions('InitialCondition', 'z'));
    fit = f;
    res = max(abs(dati.OutputData - y.OutputData)) * 1092 / (2 * pi);   % conteggi
end

function t = riassumi_gruppi(g)
% Media ed estremi per ruota e verso. Un modello unico su più corse non serve:
% K cambia da una corsa all'altra e tau ne assorbirebbe la differenza.
    righe = [];
    for r = 1:2
        for v = [1, -1]
            s = g([g.ruota] == r & [g.verso] == v);
            righe = [righe; struct('ruota', r, 'verso', v, 'gradini', numel(s), ...
                'K_medio', mean([s.K]), 'K_min', min([s.K]), 'K_max', max([s.K]), ...
                'tau_medio', mean([s.tau]), 'tau_min', min([s.tau]), ...
                'tau_max', max([s.tau]), 'adattamento_min', min([s.adattamento]))]; %#ok<AGROW>
        end
    end
    t = struct2table(righe);
end

function q = punti_retta(d, corsa)
% Velocità media degli ultimi 0,3 s di ogni livello con la ruota in moto.
    q = [];
    for r = 1:2
        u = d.duty(:, r);
        y = d.ang(:, r);
        cambi = [find(diff(u) ~= 0) + 1; numel(u) + 1];
        for i = 1:numel(cambi) - 1
            b = cambi(i + 1) - 1;
            w = (y(b) - y(b - 30)) / (30 * d.ts);
            % Sotto 0,5 rad/s la ruota è ferma o si sta fermando; se le due metà
            % dell'intervallo sono diverse si sta ancora staccando
            salto = (y(b) - 2 * y(b - 15) + y(b - 30)) / (15 * d.ts);
            if u(b) * w > 0 && abs(w) > 0.5 && abs(salto) < 0.3
                q = [q; corsa, r, sign(u(b)), abs(u(b)), abs(w)]; %#ok<AGROW>
            end
        end
    end
end

function t = riassumi_retta(q)
    righe = [];
    for r = 1:2
        for v = [1, -1]
            s = q(q(:, 2) == r & q(:, 3) == v, 4:5);
            p = polyfit(s(:, 1), s(:, 2), 1);
            righe = [righe; struct('ruota', r, 'verso', v, 'punti', size(s, 1), ...
                'K', p(1), 'attrito', -p(2) / p(1), ...
                'scarto_max', max(abs(s(:, 2) - polyval(p, s(:, 1)))))]; %#ok<AGROW>
        end
    end
    t = struct2table(righe);
end

function controllo_su_simulazione()
% Corsa simulata con i livelli della prova a gradini, attrito e conteggi interi.
    k = 9.2;
    tau = 0.065;
    attrito = 0.095;
    liv = [0, 0.4, 0.6, 0.8, 0.6, 0.4, 0, -0.4, -0.6, -0.8, -0.6, -0.4, 0];
    u = [0; repelem(liv, 150)'];
    w = 0;
    ang = zeros(size(u));
    e = exp(-0.01 / tau);
    for n = 2:numel(u)
        regime = k * sign(u(n)) * max(abs(u(n)) - attrito, 0);
        ang(n) = ang(n - 1) + regime * 0.01 + (w - regime) * tau * (1 - e);
        w = regime + (w - regime) * e;
    end
    q = 2 * pi / 1092;
    d = struct('ts', 0.01, 'duty', [u, u], 'ang', floor([ang, ang + 0.5 * q] / q) * q);
    g = stima_gradini(d, 0);
    err_k = max(abs([g.K] / k - 1));
    err_tau = max(abs([g.tau] - tau));
    fprintf('Corsa simulata: errore massimo %.2f%% su K, %.1f ms su tau.\n', ...
        100 * err_k, 1000 * err_tau);
    assert(numel(g) == 16 && err_k < 0.02 && err_tau < 0.010, ...
        'La stima non ritrova i valori della corsa simulata.');
end

function grafico_adattamento(g, file)
% Prima corsa, gradini in avanti: conteggi misurati e modello nei primi 0,5 s.
    s = g([g.corsa] == 1 & [g.verso] == 1);
    f = figure('Visible', 'off', 'Theme', 'light', 'Position', [0, 0, 1100, 520]);
    tiledlayout(f, 2, 4, 'TileSpacing', 'compact');
    nomi = {'Sinistra', 'Destra'};
    for i = 1:numel(s)
        nexttile;
        y = s(i).dati.OutputData * 1092 / (2 * pi);
        t = ((0:numel(y) - 1)' - 5) * 0.01;
        x = max(t, 0);
        m = s(i).K * (s(i).a - s(i).da) * (x - s(i).tau * (1 - exp(-x / s(i).tau))) * 1092 / (2 * pi);
        plot(t, y, '.', 'Color', [0.60, 0.64, 0.70], 'MarkerSize', 8);
        hold on;
        plot(t, m, 'Color', colore(s(i).ruota), 'LineWidth', 1.4);
        grid on;
        box off;
        xlim([-0.05, 0.5]);
        title(strrep(sprintf('%s, da %.1f a %.1f', nomi{s(i).ruota}, s(i).da, s(i).a), '.', ','), ...
            'FontWeight', 'normal');
        if i > 4
            xlabel('tempo dal gradino [s]');
        end
        if mod(i, 4) == 1
            ylabel('variazione [conteggi]');
        end
    end
    legend({'misura', 'modello'}, 'Location', 'southwest', 'Box', 'off');
    exportgraphics(f, file, 'Resolution', 200);
    close(f);
end

function grafico_dispersione(t, file)
    f = figure('Visible', 'off', 'Theme', 'light', 'Position', [0, 0, 900, 380]);
    tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
    campi = {'K', 'tau'};
    nomi = {'K [rad/s per duty 1]', '\tau [s]'};
    for c = 1:2
        nexttile;
        hold on;
        for r = 1:2
            for v = [1, -1]
                s = t(t.ruota == r & t.verso == v, :);
                x = 2 * (r - 1) + (v < 0) + 1;
                sfalsa = linspace(-0.18, 0.18, height(s))';
                scatter(x + sfalsa, s.(campi{c}), 26, colore(r), 'filled');
                plot(x + [-0.3, 0.3], mean(s.(campi{c})) * [1, 1], 'k', 'LineWidth', 1.2);
            end
        end
        grid on;
        xlim([0.5, 4.5]);
        xticks(1:4);
        xticklabels({'sx avanti', 'sx indietro', 'dx avanti', 'dx indietro'});
        ylabel(nomi{c});
    end
    exportgraphics(f, file, 'Resolution', 200);
    close(f);
end

function grafico_retta(q, t, file)
    f = figure('Visible', 'off', 'Theme', 'light', 'Position', [0, 0, 900, 380]);
    tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
    nomi = {'Sinistra', 'Destra'};
    for r = 1:2
        nexttile;
        hold on;
        segni = {'o', '^'};
        stili = {'-', '--'};
        versi = [1, -1];
        h = gobjects(1, 2);
        for i = 1:2
            s = q(q(:, 2) == r & q(:, 3) == versi(i), 4:5);
            p = t(t.ruota == r & t.verso == versi(i), :);
            h(i) = scatter(s(:, 1), s(:, 2), 22, colore(r), segni{i});
            x = [p.attrito, 0.9];
            plot(x, p.K * (x - p.attrito), stili{i}, 'Color', colore(r), 'LineWidth', 1.2);
        end
        grid on;
        title(nomi{r}, 'FontWeight', 'normal');
        xlabel('duty');
        ylabel('velocità a regime [rad/s]');
        legend(h, {'avanti', 'indietro'}, 'Location', 'northwest', 'Box', 'off');
    end
    exportgraphics(f, file, 'Resolution', 200);
    close(f);
end

function c = colore(r)
    tavola = [0.16, 0.47, 0.84; 0.92, 0.41, 0.20];
    c = tavola(r, :);
end

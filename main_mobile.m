% MAIN_MOBILE  Progetto 2: pianificazione (PRM) e controllo di un robot
% mobile differenziale. Compatibile con MATLAB (nessun toolbox) e GNU Octave.
clear; close all; clc;
ANIMA = true;                       % false per saltare l'animazione
SALVA = true;                       % true per salvare i grafici in ./figure_png
p = parametri_mobile();
if SALVA && ~exist('figure_png', 'dir'), mkdir('figure_png'); end
col = [0.00 0.45 0.70; 0.84 0.37 0.00; 0.00 0.62 0.45];

%% 1. Pianificazione ------------------------------------------------------------
[percorso, info] = prm(p);
if isempty(percorso), error('Percorso non trovato: aumentare p.N o cambiare p.seme.'); end
archi = sum(sum(~isinf(info.W)))/2;
fprintf('PRM: %d nodi, %d archi, %d campioni estratti\n', size(info.nodi,1), archi, info.tentativi);
fprintf('Lunghezza: %.2f m (Dijkstra) -> %.2f m (dopo accorciamento)\n', info.lung_grezza, info.lunghezza);
disp('Waypoint [x y]:'); disp(percorso);

%% 2. Controllo e simulazione -----------------------------------------------------
simC = simula_mobile(percorso, 'continuo', p);
simW = simula_mobile(percorso, 'waypoint', p);
casi = {simC, simW};  desc = {'riferimento continuo', 'waypoint'};
fprintf('%-22s %8s %14s %14s %12s %12s %10s\n', 'Modo', 'T [s]', 'RMS perc [mm]', ...
        'max perc [mm]', 'franco [mm]', 'max|w| ruote', 'arrivo');
for j = 1:2
    c = casi{j};
    fprintf('%-22s %8.1f %14.1f %14.1f %12.0f %12.1f %10d\n', desc{j}, c.t(end), ...
        1000*sqrt(mean(c.err_perc.^2)), 1000*max(c.err_perc), 1000*min(c.franco), ...
        max(max(abs(c.ruote))), c.arrivato);
end
ef = simC.q(end,:)' - p.qf;
fprintf('Errore finale (continuo): %.1f mm, %.2f gradi\n', 1000*norm(ef(1:2)), abs(wrap_pi(ef(3)))*180/pi);

%% 3. Grafici ---------------------------------------------------------------------
f1 = figure('Color', 'w', 'Position', [80 80 860 800]); ax = axes('Parent', f1); disegna_ambiente(ax, p);
[I, J] = find(triu(~isinf(info.W)));
X = [info.nodi(I,1) info.nodi(J,1) nan(numel(I),1)]';
Y = [info.nodi(I,2) info.nodi(J,2) nan(numel(I),1)]';
plot(ax, X(:), Y(:), '-', 'Color', [0.75 0.82 0.90]);
plot(ax, info.nodi(3:end,1), info.nodi(3:end,2), '.', 'Color', [0.3 0.45 0.65], 'MarkerSize', 7);
h1 = plot(ax, info.grezzo(:,1), info.grezzo(:,2), '-', 'Color', col(2,:), 'LineWidth', 1.6);
h2 = plot(ax, percorso(:,1), percorso(:,2), 'k-o', 'LineWidth', 2, 'MarkerSize', 4);
legend(ax, [h1 h2], 'cammino di Dijkstra', 'dopo accorciamento', 'Location', 'southoutside');
title(ax, 'Roadmap PRM e percorso pianificato');

f2 = figure('Color', 'w', 'Position', [80 80 860 800]); ax = axes('Parent', f2); disegna_ambiente(ax, p);
h1 = plot(ax, percorso(:,1), percorso(:,2), 'k--', 'LineWidth', 1.4);
h2 = plot(ax, simC.q(:,1), simC.q(:,2), '-', 'Color', col(1,:), 'LineWidth', 1.8);
h3 = plot(ax, simW.q(:,1), simW.q(:,2), '-', 'Color', col(2,:), 'LineWidth', 1.4);
for t0 = 0:6:simC.t(end)
    disegna_robot_mobile(ax, simC.q(round(t0/p.dt) + 1, :), p);
end
legend(ax, [h1 h2 h3], 'pianificata', 'eseguita (continuo)', 'eseguita (waypoint)', 'Location', 'southoutside');
title(ax, 'Traiettoria pianificata ed eseguita');

f3 = figure('Color', 'w', 'Position', [80 80 860 720]);
subplot(2,1,1); hold on; grid on;
plot(simC.t, 1000*simC.err_perc, 'Color', col(1,:), 'LineWidth', 1.5);
plot(simW.t, 1000*simW.err_perc, 'Color', col(2,:), 'LineWidth', 1.5);
xlabel('t [s]'); ylabel('distanza dal percorso [mm]'); legend(desc, 'Location', 'northeast');
title('Errore di tracking');
subplot(2,1,2); hold on; grid on;
plot(simC.t, 1000*simC.err_rif, 'Color', col(1,:), 'LineWidth', 1.5);
plot(simC.t([1 end]), 1000*p.vrif/p.krho*[1 1], 'k--');
xlabel('t [s]'); ylabel('ritardo \rho [mm]');
legend('distanza dal punto mobile', 'valore teorico v_{rif}/k_\rho', 'Location', 'southeast');

f4 = figure('Color', 'w', 'Position', [80 80 860 720]);
for j = 1:2
    subplot(2,1,j); hold on; grid on;
    plot(casi{j}.t, casi{j}.ruote(:,1), 'Color', col(1,:), 'LineWidth', 1.4);
    plot(casi{j}.t, casi{j}.ruote(:,2), 'Color', col(2,:), 'LineWidth', 1.4);
    xlabel('t [s]'); ylabel('[rad/s]'); ylim(1.1*p.wmax*[-1 1]);
    legend('\omega_R', '\omega_L', 'Location', 'southwest');
    title(['Velocita'' delle ruote: ' desc{j}]);
end

if SALVA
    figs = [f1 f2 f3 f4];  nf = {'prm', 'traiettorie', 'errore', 'ruote'};
    for j = 1:4
        print(figs(j), fullfile('figure_png', [nf{j} '.png']), '-dpng', '-r150');
    end
end

%% 4. Animazione ------------------------------------------------------------------
if ANIMA, anima_mobile(simC, percorso, p); end

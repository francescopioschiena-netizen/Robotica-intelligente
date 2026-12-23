% MAIN_4R  Progetto 1: manipolatore planare 4R con gravita'.
% Esegue in sequenza: FK, IK, simulazione in anello chiuso, grafici, animazione.
% Compatibile con MATLAB (nessun toolbox) e con GNU Octave.
clear; close all; clc;
ANIMA = true;                       % false per saltare l'animazione
SALVA = true;                       % true per salvare i grafici in ./figure_png

params = parametri_4R();  L = params.L;
if SALVA && ~exist('figure_png', 'dir'), mkdir('figure_png'); end
nomi = {'\theta_1', '\theta_2', '\theta_3', '\theta_4'};
col  = [0.00 0.45 0.70; 0.84 0.37 0.00; 0.00 0.62 0.45; 0.80 0.47 0.65];

%% 1. Cinematica diretta ---------------------------------------------------
theta = [60; -45; -30; -40]*pi/180;
[T, x, y, phi] = fk_4R(theta, L);
disp('T = A1*A2*A3*A4 ='); disp(T);
fprintf('x = %.4f m, y = %.4f m, phi = %.1f gradi\n\n', x, y, phi*180/pi);
f1 = figure('Color', 'w');  ax = axes('Parent', f1);  hold(ax, 'on');
disegna_robot_4R(ax, theta, L);
axis(ax, 'equal'); axis(ax, [-0.2 1.4 -0.2 1.0]); grid(ax, 'on');
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
title(ax, 'Robot 4R e terne DH: \theta = (60, -45, -30, -40) gradi');

%% 2. Cinematica inversa: soluzioni multiple --------------------------------
[~, solA] = ik_4R(x, y, phi, L);            % psi scelto dalla funzione
[~, solB] = ik_4R(x, y, phi, L, -1, 0);     % stessa posa, psi = 0 imposto
sol = [solA, solB];
disp('Soluzioni IK rappresentative [gradi], una per colonna:'); disp(sol*180/pi);
f2 = figure('Color', 'w');  ax = axes('Parent', f2);  hold(ax, 'on');
h = zeros(1, size(sol, 2)); etich = cell(1, size(sol, 2));
for j = 1:size(sol, 2)
    disegna_robot_4R(ax, sol(:,j), L, col(j,:), false);
    h(j) = plot(ax, NaN, NaN, '-', 'Color', col(j,:), 'LineWidth', 4);
    if sol(2,j) < 0, tipo = 'alto'; else, tipo = 'basso'; end
    etich{j} = sprintf('gomito %s, \\psi = %.0f gradi', tipo, sum(sol(1:3,j))*180/pi);
end
axis(ax, 'equal'); axis(ax, [-0.4 1.6 -0.2 1.3]); grid(ax, 'on');
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); legend(ax, h, etich, 'Location', 'northeast');
title(ax, 'Stessa posa (x, y, \phi), configurazioni diverse');

%% 3. Simulazione in anello chiuso -------------------------------------------
traj = traiettoria_default();
t = (0:0.01:traj.T + 1)';
[q0, dq0] = traiettoria_4R(0, traj, L);
e0 = [8; -6; 5; -5]*pi/180;                 % errore iniziale voluto
X0 = [q0 - e0; dq0];

wn = 10;                                    % coppia calcolata: poli in -wn
cc = struct('tipo', 'coppia_calcolata', 'Kp', wn^2*eye(4), 'Kd', 2*wn*eye(4));
pd = struct('tipo', 'pd_gravita', 'Kp', diag([600 400 150 40]), 'Kd', diag([80 50 15 3]));

incerto = params;                           % modello del controllore errato:
incerto.m = 0.8*params.m;                   % masse e inerzie sottostimate 20%
incerto.I = 0.8*params.I;

simA = simula_4R(t, X0, traj, params, params,  cc);
simB = simula_4R(t, X0, traj, params, incerto, cc);
simC = simula_4R(t, X0, traj, params, params,  pd);
simD = simula_4R(t, X0, traj, params, incerto, pd);

% Con modello esatto l'errore deve seguire e(t) = e0*(1 + wn*t)*exp(-wn*t)
eteo = ((1 + wn*t).*exp(-wn*t))*e0';
fprintf('Scarto massimo errore simulato - teorico: %.1e rad\n\n', max(max(abs(simA.e - eteo))));

reg = t >= 1;                               % dopo il transitorio iniziale
casi = {simA, simB, simC, simD};
desc = {'Coppia calcolata, modello esatto', 'Coppia calcolata, masse -20%', 'PD + gravita, modello esatto', 'PD + gravita, masse -20%'};
fprintf('%-36s %14s %14s %14s %12s\n', 'Controllore', 'RMS err [mm]', 'max err [mm]', 'err finale', 'max|tau| [Nm]');
for j = 1:4
    c = casi{j};
    fprintf('%-36s %14.4f %14.4f %14.4f %12.1f\n', desc{j}, 1000*sqrt(mean(c.ep(reg).^2)), ...
            1000*max(c.ep(reg)), 1000*c.ep(end), max(max(abs(c.tau))));
end

%% 4. Grafici ------------------------------------------------------------------
f3 = figure('Color', 'w', 'Position', [80 80 860 640]);
for i = 1:4
    subplot(2, 2, i); hold on; grid on;
    plot(t, simA.qd(:,i)*180/pi, 'k--', 'LineWidth', 1.2);
    plot(t, simA.q(:,i)*180/pi, '-', 'Color', col(i,:), 'LineWidth', 1.6);
    xlabel('t [s]'); ylabel([nomi{i} ' [gradi]']);
    if i == 1, legend('riferimento', 'robot', 'Location', 'best'); end
end
f4 = figure('Color', 'w', 'Position', [80 80 860 720]);
subplot(2, 1, 1); hold on; grid on;
for i = 1:4, plot(t, simA.e(:,i)*180/pi, 'Color', col(i,:), 'LineWidth', 1.5); end
xlabel('t [s]'); ylabel('e [gradi]'); legend(nomi, 'Location', 'northeast'); xlim([0 8.5]);
title('Errore di giunto e(t), coppia calcolata');
subplot(2, 1, 2); hold on; grid on;
for i = 1:4, plot(t, simA.tau(:,i), 'Color', col(i,:), 'LineWidth', 1.5); end
xlabel('t [s]'); ylabel('\tau [Nm]');
legend({'\tau_1', '\tau_2', '\tau_3', '\tau_4'}, 'Location', 'northeast'); xlim([0 8.5]);
title('Coppie ai giunti \tau(t)');

f5 = figure('Color', 'w', 'Position', [80 80 860 640]); hold on; grid on;
for j = 1:4
    plot(t, 1000*max(casi{j}.ep, 1e-7), 'Color', col(j,:), 'LineWidth', 1.6);
end
set(gca, 'YScale', 'log'); ylim([1e-4 1e3]);
xlabel('t [s]'); ylabel('errore cartesiano [mm]'); legend(desc, 'Location', 'southoutside');
title('Confronto fra controllori');

f6 = figure('Color', 'w'); ax = axes('Parent', f6); hold(ax, 'on');
ist = [1 201 301 401];                      % t = 0, 2, 3, 4 s
for j = 1:numel(ist)
    gr = 0.80 - 0.2*(j - 1);
    disegna_robot_4R(ax, simA.q(ist(j),:), L, gr*[1 1 1], false);
end
disegna_robot_4R(ax, simA.q(ist(end),:), L);
plot(ax, simA.pd(:,1), simA.pd(:,2), 'k--', 'LineWidth', 1.2);
plot(ax, simA.p(:,1), simA.p(:,2), '-', 'Color', col(2,:), 'LineWidth', 1.5);
axis(ax, 'equal'); axis(ax, [-0.2 1.2 -0.1 1.0]); grid(ax, 'on');
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
title(ax, 'Robot a t = 0, 2, 3, 4 s (dal chiaro al blu) e traiettoria');

if SALVA
    figs = [f1 f2 f3 f4 f5 f6];
    nf = {'fk', 'ik', 'giunti', 'errore_coppie', 'confronto', 'sequenza'};
    for j = 1:numel(figs)
        print(figs(j), fullfile('figure_png', [nf{j} '.png']), '-dpng', '-r150');
    end
end

%% 5. Animazione ------------------------------------------------------------------
if ANIMA, anima_4R(simA, L); end

function anima_4R(sim, L, fps)
% ANIMA_4R  Animazione del robot con terne DH, traiettoria desiderata,
% target istantaneo e scia dell'organo terminale.
if nargin < 3, fps = 25; end
fig = figure('Name', 'Animazione 4R', 'Color', 'w');
ax  = axes('Parent', fig);
R   = sum(L);
passo = max(1, round(1/(fps*(sim.t(2) - sim.t(1)))));
for k = 1:passo:numel(sim.t)
    if ~ishandle(fig), return; end                % finestra chiusa dall'utente
    cla(ax);  hold(ax, 'on');
    plot(ax, sim.pd(:,1), sim.pd(:,2), 'k--', 'LineWidth', 1);
    plot(ax, sim.p(1:k,1), sim.p(1:k,2), '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.8);
    disegna_robot_4R(ax, sim.q(k,:), L);
    plot(ax, sim.pd(k,1), sim.pd(k,2), 'x', 'Color', [0.7 0 0.7], 'MarkerSize', 11, 'LineWidth', 2);
    axis(ax, 'equal');  axis(ax, [-0.4 R+0.1 -0.5 R-0.2]);  grid(ax, 'on');
    xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');
    title(ax, sprintf('t = %.2f s   errore = %.1f mm', sim.t(k), 1000*sim.ep(k)));
    drawnow;
    pause(1/fps);
end
end

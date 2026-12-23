function anima_mobile(sim, percorso, p, fps, accel)
% ANIMA_MOBILE  Animazione del moto (accel = quante volte piu' veloce del reale).
if nargin < 4, fps = 20; end
if nargin < 5, accel = 2; end
fig = figure('Name', 'Animazione robot mobile', 'Color', 'w');
ax = axes('Parent', fig);
passo = max(1, round(accel/(fps*p.dt)));
for k = [1:passo:numel(sim.t), numel(sim.t)]
    if ~ishandle(fig), return; end
    cla(ax);
    disegna_ambiente(ax, p);
    plot(ax, percorso(:,1), percorso(:,2), 'k--', 'LineWidth', 1);
    plot(ax, sim.q(1:k,1), sim.q(1:k,2), '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.8);
    disegna_robot_mobile(ax, sim.q(k,:), p);
    plot(ax, sim.rif(k,1), sim.rif(k,2), 'x', 'Color', [0.7 0 0.7], 'MarkerSize', 10, 'LineWidth', 2);
    title(ax, sprintf('t = %.1f s   v = %.2f m/s   omega = %.2f rad/s', sim.t(k), sim.v(k), sim.w(k)));
    drawnow;
    pause(1/fps);
end
end

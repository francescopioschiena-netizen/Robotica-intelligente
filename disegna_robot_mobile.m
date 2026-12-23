function disegna_robot_mobile(ax, q, p)
% DISEGNA_ROBOT_MOBILE  Corpo circolare, due ruote e direzione di marcia.
g = linspace(0, 2*pi, 40)';
Rz = [cos(q(3)) -sin(q(3)); sin(q(3)) cos(q(3))];
patch('Parent', ax, 'XData', q(1) + p.R*cos(g), 'YData', q(2) + p.R*sin(g), ...
      'FaceColor', [0.35 0.65 0.90], 'EdgeColor', [0.05 0.2 0.4]);
for lato = [-1 1]
    r = Rz*[-p.r p.r; lato*p.d/2 lato*p.d/2];
    plot(ax, q(1) + r(1,:), q(2) + r(2,:), 'k-', 'LineWidth', 4);
end
f = Rz*[0 p.R; 0 0];
plot(ax, q(1) + f(1,:), q(2) + f(2,:), '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 2.5);
end

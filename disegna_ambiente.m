function disegna_ambiente(ax, p)
% DISEGNA_AMBIENTE  Bordi, ostacoli, partenza (verde) e arrivo (rosso).
hold(ax, 'on');
g = linspace(0, 2*pi, 60);
for i = 1:numel(p.ostacoli)
    o = p.ostacoli{i};
    if strcmp(o.tipo, 'cerchio')
        V = [o.c(1) + o.rag*cos(g'), o.c(2) + o.rag*sin(g')];
    else
        V = o.V;
    end
    patch('Parent', ax, 'XData', V(:,1), 'YData', V(:,2), ...
          'FaceColor', [0.62 0.65 0.70], 'EdgeColor', [0.25 0.27 0.30]);
end
m = p.mondo;
plot(ax, m([1 2 2 1 1]), m([3 3 4 4 3]), 'k-', 'LineWidth', 1.5);
plot(ax, p.q0(1), p.q0(2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0 0.6 0.3], 'MarkerEdgeColor', 'k');
plot(ax, p.qf(1), p.qf(2), 's', 'MarkerSize', 10, 'MarkerFaceColor', [0.8 0.1 0.1], 'MarkerEdgeColor', 'k');
axis(ax, 'equal');  axis(ax, [m(1)-0.2 m(2)+0.2 m(3)-0.2 m(4)+0.2]);
xlabel(ax, 'x [m]');  ylabel(ax, 'y [m]');
end

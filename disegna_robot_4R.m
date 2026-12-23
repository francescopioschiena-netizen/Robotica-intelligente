function disegna_robot_4R(ax, theta, L, colore, terne)
% DISEGNA_ROBOT_4R  Disegna link, giunti e (se terne = true) le terne DH.
% Asse x_i in rosso, asse y_i in verde; z_i e' uscente dal piano.
if nargin < 4 || isempty(colore), colore = [0.12 0.35 0.65]; end
if nargin < 5, terne = true; end
[~, ~, ~, ~, Tj] = fk_4R(theta, L);
P = squeeze(Tj(1:2, 4, :));                       % 2x5: origini delle terne
plot(ax, P(1,:), P(2,:), '-', 'Color', colore, 'LineWidth', 5);
plot(ax, P(1,1:4), P(2,1:4), 'o', 'MarkerSize', 9, 'LineWidth', 1.5, ...
     'MarkerEdgeColor', [0.1 0.1 0.1], 'MarkerFaceColor', [1 1 1]);
plot(ax, P(1,5), P(2,5), 's', 'MarkerSize', 7, ...
     'MarkerEdgeColor', [0.1 0.1 0.1], 'MarkerFaceColor', [0.95 0.75 0.1]);
if terne
    s = 0.11;                                     % lunghezza degli assi [m]
    for i = 1:5
        o = Tj(1:2, 4, i);
        xa = o + s*Tj(1:2, 1, i);  ya = o + s*Tj(1:2, 2, i);
        plot(ax, [o(1) xa(1)], [o(2) xa(2)], 'r-', 'LineWidth', 1.8);
        plot(ax, [o(1) ya(1)], [o(2) ya(2)], '-', 'Color', [0 0.6 0.2], 'LineWidth', 1.8);
    end
end
end

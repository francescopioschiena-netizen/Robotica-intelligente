% CONFRONTO_SCENARI  Stesso percorso, guadagni e disturbi diversi.
clear; clc;
p = parametri_mobile();
percorso = prm(p);
nomi = {'Nominale (2 / 6)', 'Guadagni bassi (1 / 3)', 'Guadagni alti (4 / 12)', ...
        'Offset iniziale', 'Disturbo ruote 1 rad/s'};
P = {p, p, p, p, p};
P{2}.krho = 1;  P{2}.kalpha = 3;
P{3}.krho = 4;  P{3}.kalpha = 12;
P{4}.q0 = p.q0 + [-0.15; 0.15; pi/4];         % il percorso resta quello nominale
P{5}.rumore = 1;
fprintf('%-24s %7s %10s %10s %12s %12s %10s %7s\n', 'Scenario', 'T [s]', 'RMS [mm]', ...
        'max [mm]', 'margine [mm]', 'finale [mm]', 'max|w|', 'arrivo');
for j = 1:numel(P)
    c = simula_mobile(percorso, 'continuo', P{j});
    fprintf('%-24s %7.1f %10.1f %10.1f %12.0f %12.1f %10.1f %7d\n', nomi{j}, c.t(end), ...
        1000*sqrt(mean(c.err_perc.^2)), 1000*max(c.err_perc), 1000*min(c.franco), ...
        1000*norm(c.q(end,1:2)' - p.qf(1:2)), max(max(abs(c.ruote))), c.arrivato);
end

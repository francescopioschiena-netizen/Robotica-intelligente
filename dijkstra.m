function [percorso, costo] = dijkstra(W, a, b)
% DIJKSTRA  Cammino minimo da a a b; W(i,j) = peso dell'arco (inf = assente).
n = size(W, 1);
D = inf(n, 1);  D(a) = 0;
prec = zeros(n, 1);  chiuso = false(n, 1);
while true
    T = D;  T(chiuso) = inf;
    [dmin, u] = min(T);
    if isinf(dmin) || u == b, break; end
    chiuso(u) = true;
    nuovo = dmin + W(u,:)';
    migliora = ~chiuso & nuovo < D;
    D(migliora) = nuovo(migliora);
    prec(migliora) = u;
end
costo = D(b);
percorso = [];
if ~isinf(costo)
    percorso = b;
    while percorso(1) ~= a, percorso = [prec(percorso(1)); percorso]; end %#ok<AGROW>
end
end

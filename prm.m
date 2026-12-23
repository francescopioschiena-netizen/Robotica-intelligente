function [percorso, info] = prm(p)
% PRM  Probabilistic RoadMap nel piano, coerente col modello differenziale.
% Ogni arco e' percorribile con due moti elementari del robot differenziale:
%   rotazione sul posto (wR = -wL)  +  traslazione rettilinea (wR = wL).
% Il robot e' circolare: ruotando sul posto non cambia ingombro, quindi basta
% che il segmento disti dagli ostacoli almeno R + margine.
%   percorso : waypoint [x y] dopo l'accorciamento ([] se non trovato)
%   info     : nodi, archi, percorso grezzo, lunghezze
franco = p.R + p.margine;
s = p.seme;  m = p.mondo;

% 1) Campionamento casuale di punti collision-free (inizio e fine inclusi)
nodi = zeros(p.N + 2, 2);
nodi(1,:) = p.q0(1:2)';  nodi(2,:) = p.qf(1:2)';
n = 2;  tentativi = 0;
while n < p.N + 2
    [u1, s] = casuale(s);  [u2, s] = casuale(s);
    P = [m(1) + (m(2)-m(1))*u1, m(3) + (m(4)-m(3))*u2];
    tentativi = tentativi + 1;
    if distanza_ostacoli(P, P, p) >= franco
        n = n + 1;  nodi(n,:) = P;
    end
end

% 2) Collegamento di ogni nodo con i k piu' vicini, se l'arco e' libero
W = inf(n);                                  % matrice di adiacenza (pesi)
provato = false(n);
for i = 1:n
    dist = sqrt(sum((nodi - repmat(nodi(i,:), n, 1)).^2, 2));
    [~, ord] = sort(dist);
    for j = ord(2:min(p.k + 1, n))'
        if provato(i,j), continue; end
        provato(i,j) = true;  provato(j,i) = true;
        if distanza_ostacoli(nodi(i,:), nodi(j,:), p) >= franco
            W(i,j) = dist(j);  W(j,i) = dist(j);
        end
    end
end

% 3) Ricerca sul grafo
[ind, costo] = dijkstra(W, 1, 2);
info.nodi = nodi;  info.W = W;  info.tentativi = tentativi;
info.lung_grezza = costo;  info.grezzo = nodi(ind, :);
if isempty(ind)
    percorso = [];  info.lunghezza = inf;
    return
end

% 4) Accorciamento: dal punto corrente si salta al piu' lontano visibile
percorso = info.grezzo(1,:);  i = 1;  G = info.grezzo;
while i < size(G, 1)
    j = size(G, 1);
    while j > i + 1 && distanza_ostacoli(G(i,:), G(j,:), p) < franco
        j = j - 1;
    end
    percorso(end+1, :) = G(j,:); %#ok<AGROW>
    i = j;
end
info.lunghezza = sum(sqrt(sum(diff(percorso).^2, 2)));
end

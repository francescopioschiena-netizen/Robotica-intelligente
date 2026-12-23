% TEST_MOBILE  Verifiche numeriche del progetto 2.
clear; clc;
p = parametri_mobile();

% 1) Conversione (v, w) <-> ruote
s = 1; e = 0;
for k = 1:1000
    [a, s] = casuale(s); [b, s] = casuale(s);
    [wR, wL] = ruote_da_vw(2*a - 1, 6*b - 3, p);
    [v, w] = vw_da_ruote(wR, wL, p);
    e = max([e, abs(v - (2*a - 1)), abs(w - (6*b - 3))]);
end
fprintf('1) (v,w) -> ruote -> (v,w)                    max = %.1e\n', e);

% 2) RK4 contro soluzione esatta: arco di circonferenza con ruote costanti
wR = 9; wL = 5; [v, w] = vw_da_ruote(wR, wL, p); q = [0; 0; 0]; T = 10;
for k = 1:round(T/p.dt), q = passo_rk4(q, wR, wL, p.dt, p); end
esatta = [v/w*sin(w*T); v/w*(1 - cos(w*T)); w*T];
fprintf('2) RK4 vs arco esatto dopo %g s                err = %.1e\n', T, norm(q - esatta));

% 3) Distanza segmento-ostacoli contro campionamento fitto
s = 3; e = 0;
for k = 1:200
    u = zeros(1, 4); for i = 1:4, [u(i), s] = casuale(s); end
    A = [10*u(1) 8*u(2)]; B = [10*u(3) 8*u(4)];
    d = distanza_ostacoli(A, B, p); dc = inf;
    for z = linspace(0, 1, 400), P = A + z*(B - A); dc = min(dc, distanza_ostacoli(P, P, p)); end
    e = max(e, abs(max(d, 0) - max(dc, 0)));
end
fprintf('3) Distanza esatta vs campionata (passo <= 3 cm)  max = %.3f m\n', e);

% 4) Dijkstra contro Floyd-Warshall su grafi casuali
s = 5; e = 0;
for g = 1:30
    n = 15; W = inf(n);
    for i = 1:n, for j = i+1:n, [u, s] = casuale(s); if u < 0.25, W(i,j) = u; W(j,i) = u; end, end, end
    F = W; F(1:n+1:end) = 0;
    for h = 1:n, F = min(F, repmat(F(:,h), 1, n) + repmat(F(h,:), n, 1)); end
    [~, c] = dijkstra(W, 1, 2);
    if isinf(c) ~= isinf(F(1,2)), e = inf; elseif ~isinf(c), e = max(e, abs(c - F(1,2))); end
end
fprintf('4) Dijkstra vs Floyd-Warshall (30 grafi)      max = %.1e\n', e);

% 5) Robustezza del pianificatore: probabilita' di successo al variare di N
fprintf('5) PRM, 20 semi per ogni N:\n');
for N = [10 25 50 100 200]
    ok = 0; Ltot = 0; pp = p; pp.N = N;
    for seme = 101:120
        pp.seme = seme; [cam, info] = prm(pp);
        if ~isempty(cam), ok = ok + 1; Ltot = Ltot + info.lunghezza; end
    end
    fprintf('   N = %3d: successi %2d/20, lunghezza media %.2f m\n', N, ok, Ltot/max(ok, 1));
end

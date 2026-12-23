function sim = simula_mobile(percorso, modo, p)
% SIMULA_MOBILE  Simula il robot lungo il percorso (integrazione RK4).
%   modo = 'waypoint' : insegue un waypoint alla volta
%   modo = 'continuo' : insegue il punto mobile di riferimento_continuo
% All'arrivo il robot ruota sul posto fino all'orientamento finale.
n = round(p.Tmax/p.dt);
Q = zeros(n+1, 3);  U = zeros(n+1, 2);  P = zeros(n+1, 2);
q = p.q0;  iw = 2;  nw = size(percorso, 1);
sr = p.seme;                                  % seme del disturbo
fase = 1;                                     % 1 = moto, 2 = rotazione finale
arrivato = false;
for k = 1:n+1
    t = (k-1)*p.dt;
    if strcmp(modo, 'waypoint')
        while iw < nw && norm(percorso(iw,:)' - q(1:2)) < p.tolw, iw = iw + 1; end
        Pk = percorso(iw,:);
        ultimo = (iw == nw);
    else
        Pk = riferimento_continuo(t, percorso, p.vrif);
        ultimo = norm(Pk - percorso(end,:)) < 1e-9;
    end
    if fase == 1 && ultimo && norm(percorso(end,:)' - q(1:2)) < p.tolf, fase = 2; end
    if fase == 1
        [wR, wL] = controllore_mobile(q, Pk, p);
    else
        eth = wrap_pi(p.qf(3) - q(3));
        [wR, wL] = satura(0, p.kalpha*eth, p);
        if abs(eth) < 1e-3, wR = 0; wL = 0; arrivato = true; end
    end
    Q(k,:) = q';  U(k,:) = [wR wL];  P(k,:) = Pk;
    if arrivato, break; end
    if p.rumore > 0                           % disturbo gaussiano (Box-Muller)
        [u1, sr] = casuale(sr);  [u2, sr] = casuale(sr);
        g = p.rumore*sqrt(-2*log(u1));
        wR = wR + g*cos(2*pi*u2);  wL = wL + g*sin(2*pi*u2);
    end
    q = passo_rk4(q, wR, wL, p.dt, p);
end
Q = Q(1:k,:);  U = U(1:k,:);  P = P(1:k,:);
sim.t = (0:k-1)'*p.dt;  sim.q = Q;  sim.ruote = U;  sim.rif = P;
sim.arrivato = arrivato;
[sim.v, sim.w] = vw_da_ruote(U(:,1), U(:,2), p);
sim.err_rif = sqrt(sum((P - Q(:,1:2)).^2, 2));    % distanza dal riferimento
sim.err_perc = zeros(k, 1);                       % distanza dal percorso
sim.franco = zeros(k, 1);                         % spazio libero oltre il corpo
for i = 1:k
    d = inf;
    for j = 1:nw-1
        d = min(d, dist_punto_segmento(Q(i,1:2), percorso(j,:), percorso(j+1,:)));
    end
    sim.err_perc(i) = d;
    sim.franco(i) = distanza_ostacoli(Q(i,1:2), Q(i,1:2), p) - p.R;
end
end

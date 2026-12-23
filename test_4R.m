% TEST_4R  Verifiche numeriche di cinematica, dinamica e riferimento.
clear; clc;
p = parametri_4R();  L = p.L;
s = 12345;  N = 2000;                        % generatore riproducibile
U = zeros(4, N);
for k = 1:4*N, s = mod(16807*s, 2147483647);  U(k) = s/2147483647; end
Q = -pi + 2*pi*U;

% 1) FK: prodotto DH contro formule esplicite
err = 0;
for k = 1:N
    [~, x, y] = fk_4R(Q(:,k), L);
    a = cumsum(Q(:,k));
    err = max(err, norm([x - sum(L.*cos(a)); y - sum(L.*sin(a))]));
end
fprintf('1) FK: prodotto DH vs formule chiuse      max = %.1e m\n', err);

% 2) FK(IK(p)) = p su tutte le soluzioni restituite
errp = 0; errphi = 0; nsol = 0;
for k = 1:N
    [~, x, y, phi] = fk_4R(Q(:,k), L);
    [~, sol] = ik_4R(x, y, phi, L);
    for j = 1:size(sol, 2)
        [~, xs, ys, ps] = fk_4R(sol(:,j), L);
        errp   = max(errp, norm([xs - x; ys - y]));
        errphi = max(errphi, abs(wrap_pi(ps - phi)));
        nsol   = nsol + 1;
    end
end
fprintf('2) FK(IK(p)) - p: %d pose, %d soluzioni   max = %.1e m, %.1e rad\n', N, nsol, errp, errphi);

% 3) Con psi assegnato, IK ritrova la configurazione di partenza
err = 0;
for k = 1:N
    q = Q(:,k);
    [~, x, y, phi] = fk_4R(q, L);
    [~, sol] = ik_4R(x, y, phi, L, sign(q(2)), sum(q(1:3)));
    err = max(err, norm(wrap_pi(sol(:,1) - q)));
end
fprintf('3) IK(FK(q)) - q con psi assegnato        max = %.1e rad\n', err);

% 4) M simmetrica e definita positiva; dM/dt - 2C antisimmetrica; energia
sim = 0; lam = inf; anti = 0; en = 0; grav = 0; h = 1e-6;
for k = 1:200
    q = Q(:,k);  dq = Q(:,k+200);
    [M, C, G] = dynamics_4R(q, dq, p);
    sim  = max(sim, max(max(abs(M - M'))));
    lam  = min(lam, min(eig((M + M')/2)));
    Mp = dynamics_4R(q + h*dq, dq, p);  Mm = dynamics_4R(q - h*dq, dq, p);
    S = (Mp - Mm)/(2*h) - 2*C;
    anti = max(anti, max(max(abs(S + S'))));
    [~, T] = energia_4R(q, dq, p);
    en = max(en, abs(T - 0.5*dq'*M*dq)/T);
    for i = 1:4
        d = zeros(4,1); d(i) = h;
        [~, ~, Vp] = energia_4R(q + d, dq, p);  [~, ~, Vm] = energia_4R(q - d, dq, p);
        grav = max(grav, abs((Vp - Vm)/(2*h) - G(i)));
    end
end
fprintf('4) M: asimmetria max = %.1e, autovalore minimo = %.2e\n', sim, lam);
fprintf('   dM/dt - 2C antisimmetrica (diff. finite) max = %.1e\n', anti);
fprintf('   T = 1/2 dq''M dq, scarto relativo         max = %.1e\n', en);
fprintf('   G = dV/dq (diff. finite)                 max = %.1e Nm\n', grav);

% 5) Conservazione dell'energia: robot libero (tau = 0) sotto gravita'
opz = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[t, X] = ode45(@(t, X) robot_ode(t, X, @(t, q, dq) zeros(4,1), p), [0 3], [0.3; 0.4; -0.5; 0.2; 0; 0; 0; 0], opz);
E = zeros(numel(t), 1);  Tc = E;
for k = 1:numel(t), [E(k), Tc(k)] = energia_4R(X(k,1:4)', X(k,5:8)', p); end
fprintf('5) Caduta libera 3 s: deriva energia = %.1e J (energia cinetica max %.1f J)\n', max(abs(E - E(1))), max(Tc));

% 6) Riferimento: dq e ddq contro differenze finite
traj = traiettoria_default();
ev = 0; ea = 0; smin = inf; h = 1e-5;
for t = linspace(0.1, traj.T - 0.1, 200)
    [q, dq, ddq] = traiettoria_4R(t, traj, L);
    [qp, dqp] = traiettoria_4R(t + h, traj, L);
    [qm, dqm] = traiettoria_4R(t - h, traj, L);
    ev = max(ev, norm((qp - qm)/(2*h) - dq));
    ea = max(ea, norm((dqp - dqm)/(2*h) - ddq));
    smin = min(smin, abs(sin(q(2))));
end
fprintf('6) Riferimento: scarto dq = %.1e, ddq = %.1e, min|sin(theta2)| = %.2f\n', ev, ea, smin);

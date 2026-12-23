function sim = simula_4R(t, X0, traj, params, modello, ctrl)
% SIMULA_4R  Anello chiuso con ode45; ricostruisce errori e coppie.
%   params: robot reale     modello: parametri noti al controllore
coppia = @(tt, q, dq) controllore_4R(tt, q, dq, traj, modello, ctrl);
opz = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'MaxStep', 0.02);
[tt, X] = ode45(@(tt, X) robot_ode(tt, X, coppia, params), t, X0, opz);
n = numel(tt);
sim.t = tt(:);           sim.q = X(:, 1:4);       sim.dq = X(:, 5:8);
sim.qd = zeros(n, 4);    sim.e = zeros(n, 4);     sim.tau = zeros(n, 4);
sim.p = zeros(n, 2);     sim.pd = zeros(n, 2);
for k = 1:n
    [qd, ~, ~, pd] = traiettoria_4R(sim.t(k), traj, params.L);
    sim.qd(k,:)  = qd';
    sim.e(k,:)   = wrap_pi(qd' - sim.q(k,:));
    sim.tau(k,:) = coppia(sim.t(k), sim.q(k,:)', sim.dq(k,:)')';
    [~, x, y]    = fk_4R(sim.q(k,:), params.L);
    sim.p(k,:)   = [x, y];
    sim.pd(k,:)  = pd(1:2)';
end
sim.ep = sqrt(sum((sim.pd - sim.p).^2, 2));       % errore cartesiano [m]
end

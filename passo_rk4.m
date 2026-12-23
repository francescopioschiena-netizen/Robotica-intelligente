function q = passo_rk4(q, wR, wL, dt, p)
% PASSO_RK4  Un passo di Runge-Kutta 4 con velocita' delle ruote costanti.
k1 = modello_diff(q, wR, wL, p);
k2 = modello_diff(q + dt/2*k1, wR, wL, p);
k3 = modello_diff(q + dt/2*k2, wR, wL, p);
k4 = modello_diff(q + dt*k3, wR, wL, p);
q = q + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end

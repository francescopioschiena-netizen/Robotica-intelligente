function dX = robot_ode(t, X, coppia, params)
% ROBOT_ODE  Dinamica del robot in forma di stato, X = [q; dq].
%   coppia : funzione @(t, q, dq) che restituisce tau
q = X(1:4);  dq = X(5:8);
[M, C, G] = dynamics_4R(q, dq, params);
dX = [dq; M\(coppia(t, q, dq) - C*dq - G)];
end

function dq = modello_diff(q, wR, wL, p)
% MODELLO_DIFF  Equazioni di moto del robot differenziale.
[v, w] = vw_da_ruote(wR, wL, p);
dq = [v*cos(q(3)); v*sin(q(3)); w];
end

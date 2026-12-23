function [q, dq, ddq, p] = traiettoria_4R(t, traj, L)
% TRAIETTORIA_4R  Riferimento: circonferenza percorsa una volta in traj.T
% secondi, con legge oraria quintica (velocita' e accelerazione nulle agli
% estremi). phi (organo terminale) e psi (link 3) restano costanti.
%   q, dq, ddq : riferimento nello spazio dei giunti
%   p          : [x; y; phi] desiderati
% Con [x y phi psi] il compito ha 4 variabili: lo Jacobiano e' 4x4 e
% velocita' e accelerazioni dei giunti si ottengono in forma esatta.
tau = min(max(t/traj.T, 0), 1);
s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
ds  = (30*tau^2 - 60*tau^3 + 30*tau^4)/traj.T;
dds = (60*tau - 180*tau^2 + 120*tau^3)/traj.T^2;

g = traj.g0 + 2*pi*s;  dg = 2*pi*ds;  ddg = 2*pi*dds;
R = traj.R;
p   = [traj.centro(1) + R*cos(g); traj.centro(2) + R*sin(g); traj.phi];
dz  = [-R*sin(g)*dg; R*cos(g)*dg; 0; 0];
ddz = [-R*cos(g)*dg^2 - R*sin(g)*ddg; -R*sin(g)*dg^2 + R*cos(g)*ddg; 0; 0];

q = ik_4R(p(1), p(2), p(3), L, traj.gomito, traj.psi);

[J, dJ] = jacobiano_esteso(q, zeros(4,1), L);     %#ok<ASGLU>
dq = J\dz;
[J, dJ] = jacobiano_esteso(q, dq, L);
ddq = J\(ddz - dJ*dq);
end

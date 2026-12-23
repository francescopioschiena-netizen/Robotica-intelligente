function [wR, wL, v, w, rho, alpha] = controllore_mobile(q, P, p)
% CONTROLLORE_MOBILE  Legge cinematica verso il punto P:
%     v = min(k_rho*rho, vmax)*max(0, cos(alpha)),     omega = k_alpha*alpha
% rho = distanza dal punto, alpha = errore di direzione.
% Il fattore cos(alpha) vale 1 vicino alla direzione corretta (si ritrova
% v = k_rho*rho) e ferma l'avanzamento quando il punto e' di lato o dietro:
% il robot gira sul posto, come previsto dal pianificatore.
% Il limite vmax serve con bersagli lontani: senza, v saturerebbe le ruote, la
% saturazione ridurrebbe anche omega e il robot curverebbe troppo largo.
dx = P(1) - q(1);  dy = P(2) - q(2);
rho = sqrt(dx^2 + dy^2);
alpha = wrap_pi(atan2(dy, dx) - q(3));
v = min(p.krho*rho, p.vmax)*max(0, cos(alpha));
w = p.kalpha*alpha;
[wR, wL] = satura(v, w, p);
[v, w] = vw_da_ruote(wR, wL, p);
end

function [theta, soluzioni] = ik_4R(x, y, phi, L, gomito, psi)
% IK_4R  Cinematica inversa analitica del manipolatore planare 4R.
%   theta = ik_4R(x, y, phi, L)
%   [theta, soluzioni] = ik_4R(x, y, phi, L, gomito, psi)
%
%   gomito : -1 gomito alto (theta2 < 0, default), +1 gomito basso (theta2 > 0)
%   psi    : (opzionale) orientamento assoluto del link 3,
%            psi = theta1 + theta2 + theta3
%   theta     : 4x1, soluzione scelta
%   soluzioni : 4xN, soluzioni rappresentative (gomito alto/basso, rami di psi)
%
% NOTA. Il compito (x, y, phi) ha 3 vincoli e il robot 4 giunti: resta un
% grado di liberta' (ridondanza). Lo si fissa con psi. Se psi non e' dato, si
% sceglie la configurazione in cui il sotto-braccio (L1, L2) e' il piu' vicino
% possibile a theta2 = +-90 gradi, cioe' lontano dalle singolarita'.
if nargin < 5 || isempty(gomito), gomito = -1; end
if nargin < 6, psi = []; end
L1 = L(1); L2 = L(2); L3 = L(3); L4 = L(4);
tol = 1e-9;

% 1) Polso: estremo del link 3, a monte del link 4
xw = x - L4*cos(phi);
yw = y - L4*sin(phi);
rho  = sqrt(xw^2 + yw^2);
beta = atan2(yw, xw);

% 2) Scelta di psi (ridondanza)
if isempty(psi)
    dmin = max(abs(L1 - L2), abs(rho - L3));   % distanze ammissibili O-P2
    dmax = min(L1 + L2, rho + L3);
    if dmin > dmax + tol
        error('ik_4R:fuoriSpazio', 'Punto fuori dallo spazio di lavoro.');
    end
    d = min(max(sqrt(L1^2 + L2^2), dmin), dmax);
    if rho < tol
        delta = 0;                             % ogni psi e' equivalente
    else
        c = (rho^2 + L3^2 - d^2)/(2*rho*L3);
        delta = acos(min(max(c, -1), 1));
    end
    if delta < 1e-9
        rami_psi = beta;                       % i due rami coincidono
    else
        rami_psi = [beta - delta, beta + delta];
    end
else
    rami_psi = psi;
end

% 3) Per ogni psi: problema 2R sul punto P2 (estremo del link 2)
soluzioni = zeros(4, 0);
for p = rami_psi
    x2 = xw - L3*cos(p);
    y2 = yw - L3*sin(p);
    c2 = (x2^2 + y2^2 - L1^2 - L2^2)/(2*L1*L2);
    if abs(c2) > 1 + tol
        error('ik_4R:fuoriSpazio', 'Punto non raggiungibile con questo psi.');
    end
    c2 = min(max(c2, -1), 1);
    for g = [gomito, -gomito]                  % prima il gomito richiesto
        s2  = g*sqrt(1 - c2^2);
        th2 = atan2(s2, c2);
        th1 = atan2(y2, x2) - atan2(L2*s2, L1 + L2*c2);
        th3 = p - th1 - th2;
        th4 = phi - (th1 + th2 + th3);         % quarto giunto
        soluzioni(:, end+1) = wrap_pi([th1; th2; th3; th4]); %#ok<AGROW>
    end
end
theta = soluzioni(:, 1);
end

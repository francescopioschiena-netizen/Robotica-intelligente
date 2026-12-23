function [E, T, V] = energia_4R(theta, dtheta, params)
% ENERGIA_4R  Energia cinetica T, potenziale V e totale E = T + V,
% calcolate direttamente dal moto dei baricentri (senza usare M, C, G).
alpha  = cumsum(theta(:));
dalpha = cumsum(dtheta(:));
p = [0; 0];  v = [0; 0];           % posizione e velocita' del giunto k
T = 0;  V = 0;
for k = 1:4
    u  = [cos(alpha(k)); sin(alpha(k))];
    n  = [-sin(alpha(k)); cos(alpha(k))]*dalpha(k);
    pc = p + params.lc(k)*u;
    vc = v + params.lc(k)*n;
    T  = T + 0.5*params.m(k)*(vc'*vc) + 0.5*params.I(k)*dalpha(k)^2;
    V  = V + params.m(k)*params.g*pc(2);
    p  = p + params.L(k)*u;
    v  = v + params.L(k)*n;
end
E = T + V;
end

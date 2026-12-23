function [M, C, G] = dynamics_4R(theta, dtheta, params)
% DYNAMICS_4R  Modello dinamico M(q)*ddq + C(q,dq)*dq + G(q) = tau.
%   [M, C, G] = dynamics_4R(theta, dtheta, params)
%
% Si usano gli angoli assoluti dei link, alpha = S*q (S triangolare inferiore
% di uni). In queste coordinate la lagrangiana e' compatta:
%   Ma(i,j) = H(i,j)*cos(alpha_i - alpha_j)
%   Ca(i,j) = H(i,j)*sin(alpha_i - alpha_j)*dalpha_j
%   Ga(i)   = g*b(i)*cos(alpha_i)
% e si torna ai giunti con M = S'*Ma*S, C = S'*Ca*S, G = S'*Ga.
% C coincide con quella dei simboli di Christoffel (dM/dt - 2C antisimmetrica).
% Equivalenza con la derivazione simbolica: vedi derivazione_simbolica_4R.m
L = params.L(:);  lc = params.lc(:);
m = params.m(:);  I  = params.I(:);

% D(k,i): coefficiente del link i nella posizione del baricentro k
D = zeros(4);
for k = 1:4
    D(k, 1:k-1) = L(1:k-1)';
    D(k, k)     = lc(k);
end
H = D'*diag(m)*D + diag(I);        % coefficienti di inerzia (costanti)
b = D'*m;                          % coefficienti di gravita' (costanti)

S      = tril(ones(4));
alpha  = S*theta(:);
dalpha = S*dtheta(:);
dif    = repmat(alpha, 1, 4) - repmat(alpha', 4, 1);

M = S'*(H.*cos(dif))*S;
C = S'*(H.*sin(dif).*repmat(dalpha', 4, 1))*S;
G = S'*(params.g*b.*cos(alpha));
end

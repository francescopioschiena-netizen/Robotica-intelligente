function [T, x, y, phi, Tj] = fk_4R(theta, L)
% FK_4R  Cinematica diretta del manipolatore planare 4R.
%   [T, x, y, phi] = fk_4R(theta, L)
%   theta : 4 variabili di giunto [rad]      L : 4 lunghezze [m]
%   T     : trasformazione complessiva A1*A2*A3*A4
%   x, y  : posizione dell'organo terminale  phi : orientamento (somma dei theta)
%   Tj    : (opzionale) 4x4x5, Tj(:,:,i+1) = terna i rispetto alla base
T  = eye(4);
Tj = zeros(4, 4, 5);
Tj(:,:,1) = T;
for i = 1:4
    T = T*dh_matrix(theta(i), 0, L(i), 0);   % riga i della tabella DH
    Tj(:,:,i+1) = T;
end
x   = T(1,4);
y   = T(2,4);
phi = sum(theta);
end

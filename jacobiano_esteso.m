function [J, dJ] = jacobiano_esteso(q, dq, L)
% JACOBIANO_ESTESO  Jacobiano di z = [x; y; phi; psi] e sua derivata temporale.
% det(J) = +-L1*L2*sin(theta2): singolare solo a gomito disteso o ripiegato.
a  = cumsum(q(:));   da = cumsum(dq(:));   L = L(:);
J  = zeros(4);       dJ = zeros(4);
for j = 1:4
    J(1,j)  = -sum(L(j:4).*sin(a(j:4)));
    J(2,j)  =  sum(L(j:4).*cos(a(j:4)));
    dJ(1,j) = -sum(L(j:4).*cos(a(j:4)).*da(j:4));
    dJ(2,j) = -sum(L(j:4).*sin(a(j:4)).*da(j:4));
end
J(3,:) = [1 1 1 1];
J(4,:) = [1 1 1 0];
end

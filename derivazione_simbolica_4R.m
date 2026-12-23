% DERIVAZIONE_SIMBOLICA_4R  Eulero-Lagrange in forma simbolica.
% Richiede il Symbolic Math Toolbox (in Octave: pkg load symbolic).
% Ricava M(q), C(q,dq), G(q) dalle energie e le confronta con dynamics_4R.
clear; clc;
if exist('OCTAVE_VERSION', 'builtin'), pkg load symbolic; end

syms q1 q2 q3 q4 dq1 dq2 dq3 dq4 real
syms L1 L2 L3 L4 lc1 lc2 lc3 lc4 m1 m2 m3 m4 I1 I2 I3 I4 g positive
q  = [q1; q2; q3; q4];      dq = [dq1; dq2; dq3; dq4];
L  = [L1; L2; L3; L4];      lc = [lc1; lc2; lc3; lc4];
m  = [m1; m2; m3; m4];      I  = [I1; I2; I3; I4];

% --- Energie ---------------------------------------------------------------
T = sym(0);  V = sym(0);
px = sym(0); py = sym(0);  a = sym(0);  da = sym(0);
for k = 1:4
    a  = a + q(k);                          % angolo assoluto del link k
    da = da + dq(k);
    xc = px + lc(k)*cos(a);                 % baricentro k
    yc = py + lc(k)*sin(a);
    vx = jacobian(xc, q)*dq;
    vy = jacobian(yc, q)*dq;
    T  = T + m(k)*(vx^2 + vy^2)/2 + I(k)*da^2/2;
    V  = V + m(k)*g*yc;
    px = px + L(k)*cos(a);                  % giunto successivo
    py = py + L(k)*sin(a);
end

% --- Matrice di inerzia: T = 1/2*dq'*M*dq  =>  M = d2T/ddq2 -----------------
M = sym(zeros(4));
for i = 1:4
    for j = i:4
        M(i,j) = simplify(diff(diff(T, dq(i)), dq(j)));
        M(j,i) = M(i,j);
    end
end

% --- Coriolis e centrifughi: simboli di Christoffel di prima specie ---------
C = sym(zeros(4));
for i = 1:4
    for j = 1:4
        cij = sym(0);
        for k = 1:4
            cij = cij + (diff(M(i,j), q(k)) + diff(M(i,k), q(j)) ...
                         - diff(M(j,k), q(i)))*dq(k)/2;
        end
        C(i,j) = simplify(cij);
    end
end

% --- Gravita': G = (dV/dq)' ---------------------------------------------------
G = sym(zeros(4, 1));
for i = 1:4
    G(i) = simplify(diff(V, q(i)));
end

disp('M(q) =');      disp(M);
disp('C(q,dq) =');   disp(C);
disp('G(q) =');      disp(G);

% --- Confronto numerico con dynamics_4R in una configurazione generica -------
p   = parametri_4R();
qn  = [0.3; -0.7; 1.1; 0.4];
dqn = [0.5; -1.2; 0.8; 2.0];
simboli = [q; dq; L; lc; m; I; g];
valori  = [qn; dqn; p.L; p.lc; p.m; p.I; p.g];
valuta  = @(E) double(subs(E, num2cell_sym(simboli), num2cell(valori)));
[Mn, Cn, Gn] = dynamics_4R(qn, dqn, p);
fprintf('max |M_simb - M_num| = %.2e\n', max(max(abs(valuta(M) - Mn))));
fprintf('max |C_simb - C_num| = %.2e\n', max(max(abs(valuta(C) - Cn))));
fprintf('max |G_simb - G_num| = %.2e\n', max(abs(valuta(G) - Gn)));

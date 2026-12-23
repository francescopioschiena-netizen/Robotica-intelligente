function A = dh_matrix(theta, d, a, alpha)
% DH_MATRIX  Trasformazione omogenea (Denavit-Hartenberg standard):
%   A = Rot_z(theta) * Trasl_z(d) * Trasl_x(a) * Rot_x(alpha)
ct = cos(theta);  st = sin(theta);
ca = cos(alpha);  sa = sin(alpha);
A = [ct, -st*ca,  st*sa, a*ct;
     st,  ct*ca, -ct*sa, a*st;
      0,     sa,     ca,    d;
      0,      0,      0,    1];
end

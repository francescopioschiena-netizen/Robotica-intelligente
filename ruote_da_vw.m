function [wR, wL] = ruote_da_vw(v, w, p)
% RUOTE_DA_VW  Modello inverso: (v, omega) -> (omega_R, omega_L).
wR = (v + w*p.d/2)/p.r;
wL = (v - w*p.d/2)/p.r;
end

function [wR, wL] = satura(v, w, p)
% SATURA  Converte (v, omega) nelle ruote e rispetta |w_ruota| <= wmax
% scalando entrambe: il rapporto omega/v, cioe' la curvatura, non cambia.
[wR, wL] = ruote_da_vw(v, w, p);
f = max(abs([wR wL]))/p.wmax;
if f > 1, wR = wR/f;  wL = wL/f; end
end

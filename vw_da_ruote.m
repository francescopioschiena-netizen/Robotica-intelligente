function [v, w] = vw_da_ruote(wR, wL, p)
% VW_DA_RUOTE  Modello diretto: v = r/2*(wR + wL), omega = r/d*(wR - wL).
v = p.r/2*(wR + wL);
w = p.r/p.d*(wR - wL);
end

function [u, s] = casuale(s)
% CASUALE  Numero uniforme in (0,1) (generatore di Park-Miller).
% Scritto a mano perche' la sequenza sia identica in ogni versione di
% MATLAB/Octave: i risultati della relazione sono cosi' riproducibili.
s = mod(16807*s, 2147483647);
u = s/2147483647;
end

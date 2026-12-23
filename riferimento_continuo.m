function P = riferimento_continuo(t, percorso, vmax)
% RIFERIMENTO_CONTINUO  Punto che scorre sul percorso con profilo di
% velocita' trapezoidale (accelerazione vmax/1 s, parte e arriva da fermo).
seg = sqrt(sum(diff(percorso).^2, 2));
Sc = [0; cumsum(seg)];  S = Sc(end);
ta = 1;                                       % durata delle rampe [s]
if S < vmax*ta, vmax = S/ta; end
T = S/vmax + ta;                              % durata totale
t = min(max(t, 0), T);
if t < ta
    s = vmax*t^2/(2*ta);
elseif t <= T - ta
    s = vmax*(t - ta/2);
else
    s = S - vmax*(T - t)^2/(2*ta);
end
i = find(Sc(1:end-1) <= s, 1, 'last');
P = percorso(i,:) + (s - Sc(i))/seg(i)*(percorso(i+1,:) - percorso(i,:));
end

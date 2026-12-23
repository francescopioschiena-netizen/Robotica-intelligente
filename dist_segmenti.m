function d = dist_segmenti(A, B, C, D)
% DIST_SEGMENTI  Distanza minima fra i segmenti AB e CD (0 se si incrociano).
lato = @(P, Q, S) (Q(1)-P(1))*(S(2)-P(2)) - (Q(2)-P(2))*(S(1)-P(1));
if lato(A,B,C)*lato(A,B,D) < 0 && lato(C,D,A)*lato(C,D,B) < 0
    d = 0;
else
    d = min([dist_punto_segmento(A,C,D), dist_punto_segmento(B,C,D), ...
             dist_punto_segmento(C,A,B), dist_punto_segmento(D,A,B)]);
end
end

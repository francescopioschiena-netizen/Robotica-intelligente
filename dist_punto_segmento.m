function d = dist_punto_segmento(P, A, B)
% DIST_PUNTO_SEGMENTO  Distanza del punto P (1x2) dal segmento AB.
AB = B - A;  L2 = AB*AB';
if L2 == 0, s = 0; else, s = min(max((P - A)*AB'/L2, 0), 1); end
d = sqrt(sum((P - A - s*AB).^2));
end

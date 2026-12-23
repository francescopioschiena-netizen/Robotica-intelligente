function d = distanza_ostacoli(A, B, p)
% DISTANZA_OSTACOLI  Distanza esatta del segmento AB da ostacoli e bordi.
% Con A = B da' la distanza di un punto. E' 0 (o negativa) in collisione.
m = p.mondo;
d = min([A(1)-m(1), m(2)-A(1), A(2)-m(3), m(4)-A(2), ...
         B(1)-m(1), m(2)-B(1), B(2)-m(3), m(4)-B(2)]);
for i = 1:numel(p.ostacoli)
    o = p.ostacoli{i};
    if strcmp(o.tipo, 'cerchio')
        di = dist_punto_segmento(o.c, A, B) - o.rag;
    elseif inpolygon(A(1), A(2), o.V(:,1), o.V(:,2))
        di = 0;
    else
        di = inf;  n = size(o.V, 1);
        for j = 1:n
            di = min(di, dist_segmenti(A, B, o.V(j,:), o.V(mod(j,n)+1,:)));
        end
    end
    d = min(d, di);
end
end

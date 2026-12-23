function c = num2cell_sym(v)
% NUM2CELL_SYM  Vettore simbolico -> cell array di simboli scalari (per subs).
c = cell(numel(v), 1);
for i = 1:numel(v), c{i} = v(i); end
end

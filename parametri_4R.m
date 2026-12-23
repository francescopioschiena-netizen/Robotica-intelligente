function params = parametri_4R()
% PARAMETRI_4R  Parametri geometrici e inerziali del manipolatore 4R.
% Link assimilati ad aste omogenee: baricentro a meta' link e
% momento di inerzia baricentrico I = m*L^2/12.
params.L  = [0.50; 0.40; 0.30; 0.20];     % lunghezze dei link [m]
params.m  = [5.0; 4.0; 3.0; 1.5];         % masse [kg]
params.lc = params.L/2;                   % distanza giunto i - baricentro i [m]
params.I  = params.m.*params.L.^2/12;     % inerzie baricentriche [kg m^2]
params.g  = 9.81;                         % gravita' lungo -y [m/s^2]
end

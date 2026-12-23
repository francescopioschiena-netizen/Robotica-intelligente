function p = parametri_mobile()
% PARAMETRI_MOBILE  Robot, ambiente, pianificatore e controllore.
% --- Robot differenziale ---
p.r = 0.05;                     % raggio ruote [m]
p.d = 0.30;                     % distanza fra le ruote [m]
p.R = 0.20;                     % raggio d'ingombro (robot circolare) [m]
p.wmax = 16;                    % velocita' massima delle ruote [rad/s]
% --- Ambiente [xmin xmax ymin ymax] e configurazioni ---
p.mondo = [0 10 0 8];
p.q0 = [0.8; 0.8; 0];           % configurazione iniziale [x y theta]
p.qf = [9.2; 7.0; pi/2];        % configurazione finale
p.ostacoli = { ...
    struct('tipo', 'cerchio',  'c', [2.6 2.4], 'rag', 0.9), ...
    struct('tipo', 'cerchio',  'c', [7.4 5.6], 'rag', 0.8), ...
    struct('tipo', 'cerchio',  'c', [5.0 1.2], 'rag', 0.6), ...
    struct('tipo', 'poligono', 'V', [4.2 3.2; 6.0 3.0; 6.2 4.2; 4.6 4.6]), ...
    struct('tipo', 'poligono', 'V', [1.0 4.8; 3.0 4.4; 3.2 6.4; 2.2 6.8]), ...
    struct('tipo', 'poligono', 'V', [7.6 2.0; 9.0 1.6; 8.6 3.4])};
p.margine = 0.12;               % margine di sicurezza oltre l'ingombro [m]
% --- PRM ---
p.N = 200;                      % numero di campioni collision-free
p.k = 10;                       % vicini da collegare
p.seme = 7;                     % seme del generatore casuale
% --- Controllore v = k_rho*rho, w = k_alpha*alpha ---
p.krho = 2.0;                   % [1/s]
p.kalpha = 6.0;                 % [1/s]  (serve k_alpha > k_rho)
p.vmax = 0.45;                  % limite della velocita' di avanzamento [m/s]
p.vrif = 0.40;                  % velocita' del riferimento continuo [m/s]
p.tolw = 0.15;                  % raggio di commutazione dei waypoint [m]
p.tolf = 0.01;                  % tolleranza di arrivo [m]
p.dt = 0.01;                    % passo di integrazione e di controllo [s]
p.rumore = 0;                   % dev. standard del disturbo sulle ruote [rad/s]
p.Tmax = 120;                   % durata massima della simulazione [s]
end

function traj = traiettoria_default()
% TRAIETTORIA_DEFAULT  Parametri della circonferenza di riferimento.
traj.centro = [0.70; 0.15];     % centro [m]
traj.R      = 0.20;             % raggio [m]
traj.g0     = 0;                % angolo iniziale sulla circonferenza [rad]
traj.T      = 6;                % durata del giro [s]
traj.phi    = -pi/2;            % orientamento dell'organo terminale [rad]
traj.psi    = -pi/6;            % orientamento del link 3 [rad]
traj.gomito = -1;               % gomito alto
end

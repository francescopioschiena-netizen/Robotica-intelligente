function tau = controllore_4R(t, q, dq, traj, modello, ctrl)
% CONTROLLORE_4R  Coppie ai giunti.
%   ctrl.tipo = 'coppia_calcolata' :
%       tau = M(q)*(ddq_d + Kd*de + Kp*e) + C(q,dq)*dq + G(q)
%   ctrl.tipo = 'pd_gravita' :
%       tau = Kp*e + Kd*de + G(q)
%   modello: parametri usati dal controllore (possono differire da quelli reali)
[qd, dqd, ddqd] = traiettoria_4R(t, traj, modello.L);
e  = wrap_pi(qd - q);
de = dqd - dq;
[M, C, G] = dynamics_4R(q, dq, modello);
switch ctrl.tipo
    case 'coppia_calcolata'
        tau = M*(ddqd + ctrl.Kd*de + ctrl.Kp*e) + C*dq + G;
    case 'pd_gravita'
        tau = ctrl.Kp*e + ctrl.Kd*de + G;
    otherwise
        error('Controllore non riconosciuto.');
end
end

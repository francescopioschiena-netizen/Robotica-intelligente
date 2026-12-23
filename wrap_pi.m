function a = wrap_pi(a)
% WRAP_PI  Riporta gli angoli nell'intervallo (-pi, pi].
a = atan2(sin(a), cos(a));
end

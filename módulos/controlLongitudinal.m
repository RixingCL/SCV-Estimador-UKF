%% Controlador de velocidad longitudinal y ACC

function [Fx, mem] = controlLongitudinal(est, ref, p, mem)
vx = est.vx; % velocidad actual desde el estimador, por ahora asumida conocida

% ACC
d_des = p.d0 + p.h*vx; % distancia deseada, parada más velocidad por umbral de tiempo
e.gap = (ref.lead_X - est.X) - d_des; % error del espacio entre vehículos

% controlador según aceleraciones para alcanzar distancia o velocidad deseadas
%   modo velocidad
a_vel = p.Kv*(ref.v_set - vx); % control proporcional
%   modo distancia
a_gap = p.Kg*e.gap + p.Kd*(ref.lead_vx - vx); % control PD, proporcional al error y derivativo de diferencia de velocidades
%   conmutador
a_des = min(a_vel, a_gap); % selección de aceleración conservadora, evita exceso de velocidad y choque con coche líder


% control a bajo nivel, aceleración a fuerza
%   prealimentación/control anticipativo/feedforward ctrl
Fx = p.m*a_des; % 2L.Newton, definición sencilla de fuerza
Fx = Fx + 0.5*p.rho*p.Cd*p.Af*vx^2 + p.fr*p.m*p.g*sign(vx); % anticipación de resistencias conocidas estimadas

% saturación
Fx = min(max(Fx, -p.Fx_brake_max), p.Fx_drive_max); % evita tomar Fx calculadas fuera del rango que puede tomar el coche

% jerk/tasa de variación de la aceleración
dFx = p.jerk_max*p.m*p.dt; % variación máxima de la aceleración por paso de tiempo

Fx = mem.Fx_prev + max(min(Fx-mem.Fx_prev, dFx), -dFx); % nueva fuerza a partir de la guardada en la memoria más el incremento de la nueva calculada si dentro de rangos 
mem.Fx_prev = Fx; % guardo nueva fuerza en la memoria para próxima iteración

end
function [est, mem] = estimadorEstado_old(med, u, p, mem, dt)
% xh = [X; Y; psi; vx] estado estimado
% mem guarda xh y covarianza P
% predicción con IMU, corrección con GPS

% 1 - Estimación previa
xh = mem.xh;
P = mem.P;
X = xh(1); Y = xh(2); psi = xh(3); vx = xh(4);

% 2 - Predicción con IMU
r_med = med.gyro;       % vel. guiñada medida
ax_med = med.acc;       % accel. longitudinal medida
xh_pred = [
    X + vx*cos(psi)*dt;
    Y + vx*sin(psi)*dt;
    psi + r_med*dt    ;
    vx + ax_med*dt   ]; % vector de valores predecidas

% 2.1 - Linealización con Jacobiana
F = [1 0 -vx*sin(psi)*dt cos(psi)*dt;
    0 1 vx*cos(psi)*dt sin(psi)*dt ;
    0 0 1 0                        ;
    0 0 0 1                       ];
% 2.2 - Propagación covarianza
P_pred = F*P*F.' + p.Q;

% 3 - Correción con GPS
if med.hay_gps
    z = [med.gps_X; med.gps_Y]; % medida de posición

    % Actualización por Kalman
    H = [1 0 0 0; 0 1 0 0];     % matriz de observación para el GPS
    y = z - H*xh_pred;          % innovación
    S = H*P_pred*H.' + p.R;     % covarianza de innovación
    K = P_pred*H.'/S;           % ganancia de Kalman
    xh = xh_pred + K*y;         % estado corregido
    P = (eye(4)-K*H)*P_pred;    % covarianza corregida

else
    xh = xh_pred; P = P_pred;   % predicción sin GPS

end

mem.xh = xh; mem.P = P;

% Reempaquetado de info
est.X = xh(1);
est.Y = xh(2);
est.psi = xh(3);
est.vx = xh(4);
est.vy = 0;
est.r = med.gyro;

end
%%  Modelo del vehículo
%%%     Función que calcula el estado del vehículo en el siguiente paso temporal
%%%     A partir de un modelo de bicicleta

function z_next = pasoDinamico(z, u, p, dt)
Fx = u(1);      % fuerza longitudinal
delta = u(2);   % ángulo de dirección
X = z(1); Y =z(2); psi = z(3);  % posición bidimensional y ángulo de guiñada
vx = z(4); vy = z(5); r = z(6); % velocidades lineales y giro
L = p.ld + p.lt;        % batalla total del vehículo
vx_c = max(vx, 1.0);    % velocidad corregida para no dividir por 0 (ángulos de deriva)

% ángulos de deriva y fuerzas laterales
alpha_d = delta - (vy + p.ld*r)/vx_c;   % deriva delantera (dirección)
alpha_t = - (vy - p.lt*r)/vx_c;         % deriva trasera
Fyd = p.Cad*alpha_d; % modelo del neumático lineal 
Fyt = p.Cat*alpha_t; % modelo del neumático lineal

% Límite de adherencia (presupuesto mu·Fz por eje)
Fzd = p.m*p.g*p.lt/L;   % Fz delantero
Fzt = p.m*p.g*p.ld/L;   % Fz trasero
% Saturación eje delantero 
Fyd = max(min(Fyd, p.mu_d*Fzd), -p.mu_d*Fzd);
% Saturación eje trasero  
Fyt = max(min(Fyt, p.mu_t*Fzt), -p.mu_t*Fzt);
% Agarre longitudinal
Fx_max = p.mu_d*Fzd + p.mu_t*Fzt;
Fx = max(min(Fx, Fx_max), -Fx_max); % fuerza longitudinal, limitada a la máxima permitida por el agarre

% Dinámica longitudinal - resistencias al avance
Ra = 0.5*p.rho*p.Cd*p.Af*vx^2;      % aerodinámica
Rr  = p.fr*p.m*p.g*cos(p.theta);    % rodadura
Rg = p.m*p.g*sin(p.theta);          % gravedad 

% Ecuaciones del movimiento (chasis, CG)
ax_l = (Fx - Ra - sign(vx)*Rr- Rg) / p.m;   % ecuación del movimiento longitudinal (P1)
ax = ax_l + vy*r;   % P1 + acoplamiento (componente centripeta, cambio en la dirección del vector velocidad por el giro)
ay = (Fyd + Fyt)/p.m - vx*r;        % aceleración lateral
dr  = (p.ld*Fyd - p.lt*Fyt)/p.Iz;   % aceleración angular

% Integración y cinemática global
%   Valores de estado en el siguiente paso temporal
vx_next  = max(vx + ax*dt, 0);
vy_next  = vy + ay*dt;
r_next   = r  + dr*dt;
X_next   = X + (vx*cos(psi) - vy*sin(psi))*dt;
Y_next   = Y + (vx*sin(psi) + vy*cos(psi))*dt;
psi_next = psi + r*dt;
%   Nuevo vector de estado
z_next = [X_next; Y_next; psi_next; vx_next; vy_next; r_next];
end
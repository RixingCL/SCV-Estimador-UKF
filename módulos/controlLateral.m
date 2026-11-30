%% Controlador lateral basado en Puere Pursuit

function [delta, mem] = controlLateral(est, path, p, mem)
% Implementación: Pure Pursuit (Coulter, 1992)
% mem.idx = índice del último punto objetivo (progreso sobre el camino).
x = est.X;  y = est.Y;  psi = est.psi;  vx = est.vx;
L  = p.ld + p.lt;
Ld = p.Ld0 + p.kLd*max(vx,0); % distancia de anticipación

% Punto objetivo sobre el camino, ~Ld por delante (búsqueda con memoria) 
[tx, ty, mem.idx] = buscarPuntoAdelante(path, x, y, Ld, mem.idx);

% Geometría Pure Pursuit 
alpha = atan2(ty - y, tx - x) - psi; % ángulo al punto objetivo
alpha = atan2(sin(alpha), cos(alpha)); % normaliza a [-pi, pi]
delta = atan2(2*L*sin(alpha), Ld); % relación de Pure Pursuit

delta = max(min(delta, p.delta_max), -p.delta_max);
end

function [tx, ty, idx] = buscarPuntoAdelante(path, x, y, Ld, idx)
% Busca sobre el camino el primer punto a distancia >= Ld, avanzando desde idx
% (pista cerrada). Devuelve el punto objetivo y el índice actualizado.
N = size(path,1);
% Reancla al punto más cercano por si nos hemos desviado
d2 = (path(:,1)-x).^2 + (path(:,2)-y).^2;
[~, icerca] = min(d2);
idx = icerca;
% Avanza hasta acumular la distancia de anticipación
for step = 0:N
    j = mod(idx-1+step, N) + 1;
    if hypot(path(j,1)-x, path(j,2)-y) >= Ld
        tx = path(j,1);  ty = path(j,2);  idx = j;  return;
    end
end
% Si ningún punto está tan lejos, usa el más adelantado disponible
j = mod(idx-1+round(N/10), N) + 1;
tx = path(j,1);  ty = path(j,2);  idx = j;
end
%%  Control de frenado de emergencia, basado en TTC

function [stop, mem] = frenadoEmergencia(est, obst, p, mem)
% calcular TTC
dx = obst.X - est.X;
dy = obst.Y - est.Y;
rango = hypot(dx,dy); % distancia al obstáculo

% detección de obstáculo en rumbo de marcha
delante = (cos(est.psi)*dx + sin (est.psi)*dy) > 0;

v_cierre = est.vx;

if delante && v_cierre > 0.1
    ttc = rango/v_cierre;
else
    ttc = inf;
end

disparo = delante && (ttc < p.ttc_umbral); % si va a haber choque con el obstáculo / variable booleana
mem.latched = mem.latched || disparo;      % mantener AEB si se ha activado
stop = mem.latched;;

end
%% Funciones para la estimación de estados con UKF

function [est, mem] = estimadorEstado(med, u, p, mem, dt)
% Estado estimado xh = [X; Y; psi; vx; gyrobias]
%   Expansion del vector de estados para añadir el estado del sesgo del
%   girocopio. Semejantemente se expandiran covarianzas en P
% mem.n_gps, mem.n_rech, mem.rech = contadores del rechazo
    
    % Carga de parametros
    c = p.ukf;
    
    % Ampliacion de vector de estados y matriz de covarianzas, inicializacion
    % de contadores
    if ~isfield(mem, 'n_rech')   % Ejecuta solo si no esta inicializado, solo la primera vez
        if numel(mem.xh) == 4
            mem.xh = [mem.xh(:); 0];    % Estado inicial nulo para el sesgo, se asume desconocido
            mem.P  = blkdiag(mem.P, c.P_gyrobias0); % Expansion de matriz diagonal para incluir nueva covarianza
        end
        % Iniciar contadores:
        %   .n_gps = no. señales GPS recibidas total
        %   .n_rech = no. señales rechazadas total
        %   .rech = no. rechazadas consecutivas !!
        mem.n_gps = 0;  mem.n_rech = 0;
        mem.rech = 0;
    end
    
    % 1 - Estimacion previa
    xh = mem.xh(:);
    P  = mem.P;
    
    % 2 - Prediccion con IMU
    r_med  = med.gyro;                     % velocidad de guiñada medida [rad/s]
    ax_med = med.acc;                      % aceleración longitudinal [m/s^2]
    f = @(x) modeloProceso(x, r_med, ax_med, dt);   % guardado como funcion
    [xh, P] = ukfPredecir(f, xh, P, c.Q, c);        % algoritmo de prediccion
    
    % 3 - Correccion con GPS (solo cuando hay medida) y rechazo por NIS
    nis = NaN;  rechazada = false;  % Inicializar variables adicionales
    if med.hay_gps                  % Hay GPS
        mem.n_gps = mem.n_gps + 1;  % contador
        z = [med.gps_X; med.gps_Y];        % medida de posición
        h = @(x) x(1:2);                   % funcion equivalente a matriz de observacion
        [xh, P, nis, rechazada] = ukfCorregir(h, xh, P, z, p.R, c, mem.rech);
                                            % algoritmo de correccion
        if rechazada    % Rechazo por umbral NIS, contadores
            mem.n_rech = mem.n_rech + 1;
            mem.rech = mem.rech + 1;
        else
            mem.rech = 0;
        end
    end
    
    % Actualizar memoria
    mem.xh = xh;  mem.P = P;
    
    % Reempaquetado
    est.X   = xh(1);
    est.Y   = xh(2);
    est.psi = xh(3);
    est.vx  = xh(4);
    est.vy  = 0;
    est.r   = r_med - xh(5);    % Restar el sesgo estimado a la velocidad de guiñada
    % Campos adicionales
    est.nis = nis;
    est.gps_rechazado = rechazada;
    est.gyrobias = xh(5);
end

function x_next = modeloProceso(x, r_med, ax_med, dt)
% Modelo de proceso del estimador, incluyendo sesgo
    X = x(1);  Y = x(2);  psi = x(3);  vx = x(4);  gyrobias = x(5);
    x_next =   [X   + vx*cos(psi)*dt       ;
                Y   + vx*sin(psi)*dt       ;
                psi + (r_med - gyrobias)*dt;
                vx  + ax_med*dt            ;
                gyrobias]                  ;
end

function [x, P] = ukfPredecir(f, x, P, Q, c)
% Prediccion con UKF
    [Xs, Wm, Wc] = puntosSigma(x, P, c);                % Obtener puntos Sigma
    [~, x, P] = transformadaUnscented(f, Xs, Wm, Wc);   % Transformada con funcion del modelo
    P = (P + P.')/2 + Q;                    % Suma de ruido de proceso a la covarianza estimada
end

function [x, P, nis, rechazada] = ukfCorregir(h, x, P, z, R, c, rech)
% Corrección UKF con rechazo de medidas anómalas
    [Xs, Wm, Wc] = puntosSigma(x, P, c);
    [Zs, z_pred, Pz] = transformadaUnscented(h, Xs, Wm, Wc);
    S   = Pz + R;                           % covarianza de la innovación
    Pxz = ((Xs - x).*Wc)*(Zs - z_pred).';   % covarianza cruzada
    nu  = z - z_pred;                       % innovación
    nis = nu.'/S*nu;                        % innovación cuadrática normalizada
    
    rechazada = (nis > c.gate) && (rech < c.max_rech);
    if rechazada
        return;                             % medida anómala: no se corrige
    end
    
    K = Pxz/S;                              % ganancia de Kalman
    x = x + K*nu;                           % estado corregido
    P = P - K*S*K.';                        % covarianza corregida
    P = (P + P.')/2;                        % simetrizar (evita fallos en Cholesky)
end

function [Xs, Wm, Wc] = puntosSigma(x, P, c)
% Obtencion de 2n+1 puntos sigma y pesos
% Wm: pesos para la media
% Wc: pesos para la covarianza
    n   = numel(x);
    lam = c.alpha^2*(n + c.kappa) - n;
    S   = raizCov((n + lam)*P);
    Xs  = [x, x + S, x - S];
    Wm  = [lam/(n + lam), repmat(1/(2*(n + lam)), 1, 2*n)];
    Wc  = Wm;
    Wc(1) = Wm(1) + (1 - c.alpha^2 + c.beta);
end

function [Ys, m, C] = transformadaUnscented(fun, Xs, Wm, Wc)
% Transformada Unscented, reconstrucción de medias y covarianzas
    nP = size(Xs, 2);
    y1 = fun(Xs(:,1));
    Ys = zeros(numel(y1), nP);  Ys(:,1) = y1;
    for i = 2:nP
        Ys(:,i) = fun(Xs(:,i));
    end
    m = Ys*Wm.';
    d = Ys - m;
    C = (d.*Wc)*d.';
end

function S = raizCov(A)
% "Raiz cuadrada" de una covarianza (S·S' = A) mediante Cholesky
% Correccion por descomposicion en autovalores si falla
    A = (A + A.')/2;
    [S, flag] = chol(A, 'lower');
    if flag ~= 0
        [V, D] = eig(A);
        S = V*sqrt(max(D, 0));
    end
end
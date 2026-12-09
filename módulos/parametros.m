%%  Parametros del monoplaza de FormulaStudent
%%%     Struct con los parametros fisicos, adherencia, dinamicas, ACC,est.b_g
%%%     controlador, TTC, simulacion... del vehiculo

p = struct(); % definicion explicita (no es necesaria)

p.m    = 230;      % masa [kg]                              
p.g    = 9.81;     % gravedad [m/s^2]
p.rho  = 1.225;    % densidad del aire [kg/m^3]
p.Cd   = 1.0;      % coef. aerodinamico                       
p.Af   = 1.1;      % area frontal [m^2]                        
p.fr  = 0.022;    % coef. de resistencia a la rodadura       
p.Fx_drive_max = 2500;   % fuerza motriz maxima [N]           
p.Fx_brake_max = 5000;   % fuerza de frenado maxima [N]       
p.theta        = 0;      % inclinacion de la calzada [rad]

% adherencia por eje
p.mu_t = 1.5; 
p.mu_d = 0.95*p.mu_t; 

% dinamica lateral del vehiculo
p.ld = 0.765; % CG-eje delantero [m] % regla del FS drive es que la batalla tiene que ser superior a 1.525 m
p.lt = 0.765; % CG-eje trasero [m]
p.Iz = 130; % inercia en guiñada [kg·m^2]
p.Cad = 35000; % rigidez de deriva delantera [N/rad]
p.Cat = 50000; % rigidez de deriva trasera [N/rad]

% control longitudinal
p.d0  = 6;       % distancia minima parado [m]
p.h   = 1.5;     % tiempo de cabecera [s]                   
p.Kv  = 1.5;     % ganancia modo velocidad [1/s]            
p.Kg  = 0.4;     % ganancia modo distancia [1/s^2*m]    
p.Kd  = 1.0;     % ganancia sobre velocidad relativa [1/s]
p.jerk_max = 30; % limite de variacion de aceleracion (sobreaceleracion, sacudidas) [m/s^3]

% control lateral
p.Ld0 = 2.0; % anticipacion base [m]
p.kLd = 0.3; % anticipacion por velocidad [s]
p.delta_max = 0.5; % giro maximo de direccion [rad] (~29°)

% sensores
p.gps_sigma = 0.5;  % ruido GPS [m]
p.acc_sigma = 0.1;  % ruido acelerometro [m/s^2]
p.gyro_sigma = 0.01;% ruido giroscopio [rad/s]
p.gps_cada = 25;    % 20Hz/señal cada 25 pasos temporales
p.gps_corte = [];   % limites de periodo de perdida de GPS // vacio = sin corte
p.gyro_bias = 0.05;  % sesgo del giroscopio // idem para otros sensores // opcional

% matrices de ruido
p.Q = diag([0.02 0.02 0.005 0.1].^2);     % incertidumbre/ruido del proceso de prediccion
p.R = diag([p.gps_sigma p.gps_sigma].^2);   % ruido de medida (GPS)

% frenado de emergencia (TTC)
p.ttc_umbral = 2; % umbral de TTC [s]

% parametros propios de la simulacion [misma que P4 pero con obstaculo]
p.v_set = 8;    % velocidad objetivo [m/s] 
p.dt   = 0.002; % paso pequeño, estabilidad del modelo dinamico (euler)

% parametros adicionales de estimador ------------------------------------
%   UKF
p.ukf.alpha = 1;
p.ukf.beta  = 2;
p.ukf.kappa = 0;

%   Umbral NIS
p.ukf.prob_gate = 0.99; % probabilidad de aceptacion de medida valida
p.ukf.gate = 2*gammaincinv(p.ukf.prob_gate, 2/2);   % umbral NIS
p.ukf.max_rech = 10;    % maximos rechazos consecutivos
p.Q = diag([0.003 0.003 0.005 0.01].^2);     % ruido de proceso actualizado

%   Aproximacion del sesgo de giroscopio como estado
p.ukf.P_gyrobias0 = 0.05^2;     % varianza inicial del sesgo
p.ukf.gyrobias_noise = 2e-5;    % ruido
p.ukf.Q = blkdiag(p.Q, p.ukf.gyrobias_noise^2); % expansion de la matriz de ruido
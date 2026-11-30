function [centro, cono_izq, cono_der] = generarPista_TEST(ancho, tipo)
% GENERARPISTA_TEST  Pistas de prueba
%   [centro, cono_izq, cono_der] = generarPista_TEST(ancho, tipo)
%
%   ancho : ancho del carril [m] (3 m en las prácticas). Los conos van a ±ancho/2
%           de la línea central, igual que en generarPista de P5.
%   tipo  : 'p5'     -> pista de Autocross de la práctica (idéntica a generarPista)
%           'trebol' -> trébol de 4 hojas irregular (~254 m)
%           'eses'   -> recta de 75 m + giro 90° + vuelta en eses (~226 m)
%
%   Salidas
%     centro   : N x 2, línea central [X Y] (referencia para controlLateral)
%     cono_izq : N x 2, conos a la izquierda (azules)
%     cono_der : N x 2, conos a la derecha (amarillos)
%
%   Las tres pistas se recorren en sentido antihorario y empiezan en centro(1,:),
%   orientadas hacia centro(2,:), así que el z0 de la práctica sirve tal cual.
%   Las pistas nuevas tienen un punto cada ~0.9 m (P5: 240 puntos, ~0.89 m).

    if nargin < 2, tipo = 'p5'; end

    switch lower(tipo)
        case 'p5'
            N = 240;  s = linspace(0, 2*pi, N+1)';  s(end) = [];
            centro = [40*cos(s), 26*sin(s) + 6*sin(2*s)];
        case 'trebol'
            centro = remuestrear(pistaTrebol(), 0.9);
        case 'eses'
            centro = remuestrear(pistaEses(), 0.9);
        otherwise
            error('generarPista_TEST: tipo "%s" no reconocido (p5, trebol, eses).', tipo);
    end

    % Conos: misma construcción que generarPista de P5 (normal a la línea central)
    xc = centro(:,1);  yc = centro(:,2);
    dx = gradient(xc);  dy = gradient(yc);
    Ln = hypot(dx, dy);  nx = -dy./Ln;  ny = dx./Ln;
    cono_izq = [xc + (ancho/2)*nx, yc + (ancho/2)*ny];
    cono_der = [xc - (ancho/2)*nx, yc - (ancho/2)*ny];
end

%% ======================= Pista 1: trébol de 4 hojas =======================
function P = pistaTrebol()
% Cada hoja es un arco de circunferencia recorrido a la IZQUIERDA (curva abierta).
% Entre hojas, un arco recorrido a la DERECHA (curva cerrada), tangente a las dos
% hojas vecinas. Las hojas tienen tamaños y posiciones distintas (trébol irregular).
%
%   hojas(k,:) = [ángulo del centro (º), distancia del centro al origen (m), radio (m)]
%   Rt(k)      = radio de la unión entre la hoja k-1 y la hoja k (m)
%
% Las distancias están elegidas para que las uniones queden cerca del límite de
% tangencia y entren hacia el centro (12–15 m del origen). Si se cambian, debe
% cumplirse para cada par de hojas vecinas:
%   distancia entre centros < R_hoja_a + R_hoja_b + 2*Rt   (si no, no hay unión posible)
    hojas = [ 45  22.3  11.0;
             136  24.5  12.5;
             228  20.2  10.0;
             318  24.4  11.5];
    Rt = [5.0 5.5 5.0 5.5];

    n  = size(hojas, 1);
    Cl = hojas(:,2).*[cosd(hojas(:,1)), sind(hojas(:,1))];   % centros de las hojas
    Rl = hojas(:,3);

    % Centro de cada arco de unión: intersección de las circunferencias de radio
    % (R_hoja + Rt) alrededor de las dos hojas vecinas; se toma la solución exterior.
    Cj = zeros(n, 2);
    for k = 1:n
        km1 = mod(k-2, n) + 1;
        A = Cl(km1,:);  B = Cl(k,:);
        ra = Rl(km1) + Rt(k);  rb = Rl(k) + Rt(k);
        dAB = norm(B - A);
        if dAB >= ra + rb
            error('pistaTrebol: las hojas %d y %d están demasiado separadas para unirlas.', km1, k);
        end
        a = (ra^2 - rb^2 + dAB^2)/(2*dAB);
        h = sqrt(ra^2 - a^2);
        M = A + a*(B - A)/dAB;
        perp = [-(B(2) - A(2)), B(1) - A(1)]/dAB;
        s1 = M + h*perp;  s2 = M - h*perp;
        if norm(s1) > norm(s2), Cj(k,:) = s1; else, Cj(k,:) = s2; end
    end

    % Recorrido antihorario: unión k (giro a la derecha) -> hoja k (giro a la izquierda)
    P = zeros(0, 2);
    for k = 1:n
        km1 = mod(k-2, n) + 1;  kp1 = mod(k, n) + 1;
        cj = Cj(k,:);  r = Rt(k);  ca = Cl(km1,:);  cb = Cl(k,:);

        % Unión: de la tangencia con la hoja anterior a la tangencia con la hoja k (horario)
        t_in  = cj + r*(ca - cj)/norm(ca - cj);
        t_out = cj + r*(cb - cj)/norm(cb - cj);
        a0 = atan2(t_in(2)  - cj(2), t_in(1)  - cj(1));
        a1 = atan2(t_out(2) - cj(2), t_out(1) - cj(1));
        if a1 > a0, a1 = a1 - 2*pi; end
        th = linspace(a0, a1, 300)';
        P = [P; cj + r*[cos(th), sin(th)]]; %#ok<AGROW>

        % Hoja k: de la tangencia con la unión k a la tangencia con la unión k+1 (antihorario)
        cj2 = Cj(kp1,:);  r2 = Rt(kp1);
        t_in2 = cj2 + r2*(cb - cj2)/norm(cb - cj2);
        b0 = atan2(t_out(2) - cb(2), t_out(1) - cb(1));
        b1 = atan2(t_in2(2) - cb(2), t_in2(1) - cb(1));
        if b1 < b0, b1 = b1 + 2*pi; end
        th = linspace(b0, b1, 800)';
        P = [P; cb + Rl(k)*[cos(th), sin(th)]]; %#ok<AGROW>
    end

    % Salida en el punto más exterior de la primera hoja
    u = Cl(1,:)/norm(Cl(1,:));
    [~, i0] = max(P*u');
    P = circshift(P, -(i0 - 1), 1);
end

%% ================= Pista 2: recta + giro 90° + vuelta en eses =================
function P = pistaEses()
% Tramos (sentido antihorario, salida en el origen mirando a +X):
%   1) recta de Ls metros
%   2) giro 90° a la izquierda, cerrado (Rc)
%   3) subida recta corta (h_sub = H - Rc - R90)
%   4) giro 90° a la izquierda (R90): queda mirando a -X
%   5) S1 abierta  (derecha y luego izquierda): se aleja de la recta
%   6) S2 media    (izquierda y luego derecha): se acerca a la recta
%   7) S3 cerrada  (derecha y luego izquierda): vuelve a la línea de retorno (Y = H)
%   8) horquilla de 180° (radio H/2) hasta la salida
% Entre giros hay tramos rectos cortos de longitud g, calculada para cerrar la vuelta.
% El ángulo de S2 se calcula para que el desplazamiento lateral total sea nulo.
    Ls  = 75;          % recta inicial [m]
    H   = 20;          % separación entre la recta y la línea de retorno [m]
    Rc  = 5;           % giro de 90° cerrado al final de la recta [m]
    R90 = 8;           % giro de 90° hacia la S1 [m]
    S1  = [18 50];     % [radio (m), ángulo de cada arco (º)]
    S3  = [ 7 70];
    R2  = 11;          % radio de S2 [m]

    h_sub = H - Rc - R90;
    if h_sub < 0, error('pistaEses: H demasiado pequeño para los dos giros de 90°.'); end

    d1  = 2*S1(1)*(1 - cosd(S1(2)));                 % desplazamiento lateral de S1
    d3  = 2*S3(1)*(1 - cosd(S3(2)));                 % desplazamiento lateral de S3
    ph2 = acosd(1 - (d1 + d3)/(2*R2));               % ángulo de S2 que compensa ambos
    ese_x = @(R, ph) 2*R*sind(ph);                   % avance en X de una ese
    g = (Ls + Rc - R90 - (ese_x(S1(1),S1(2)) + ese_x(R2,ph2) + ese_x(S3(1),S3(2))))/4;
    if g < 0, error('pistaEses: las eses no caben en la recta; aumenta Ls.'); end
    Rh = H/2;

    % Una ese = dos arcos iguales de sentido contrario. sgn = +1: primero izquierda
    ese = @(R, ph, sgn) [R*deg2rad(ph),  sgn/R;
                         R*deg2rad(ph), -sgn/R];
    % Cada fila: [longitud (m), curvatura (1/m)]  (+ izquierda, - derecha, 0 recta)
    segs = [Ls          0;
            Rc*pi/2     1/Rc;
            h_sub       0;
            R90*pi/2    1/R90;
            g           0;
            ese(S1(1), S1(2), -1);
            g           0;
            ese(R2,    ph2,   +1);
            g           0;
            ese(S3(1), S3(2), -1);
            g           0;
            pi*Rh       1/Rh];

    P = integrarTramos([0 0 0], segs, 0.05);
    P(end,:) = [];      % el último punto coincide con la salida
end

function P = integrarTramos(e0, segs, ds)
% Encadena tramos de curvatura constante (rectas y arcos) de forma exacta.
% e0 = [x y rumbo] inicial; segs = [longitud, curvatura]; ds = paso de muestreo.
    x = e0(1);  y = e0(2);  th = e0(3);
    P = [x y];
    for i = 1:size(segs, 1)
        L = segs(i,1);  k = segs(i,2);
        n = max(ceil(L/ds), 1);  h = L/n;
        Q = zeros(n, 2);
        for j = 1:n
            if abs(k) < 1e-12
                x = x + h*cos(th);  y = y + h*sin(th);
            else
                th1 = th + k*h;
                x = x + (sin(th1) - sin(th))/k;
                y = y + (cos(th) - cos(th1))/k;
                th = th1;
            end
            Q(j,:) = [x y];
        end
        P = [P; Q]; %#ok<AGROW>
    end
end

%% ============================ Utilidades ============================
function c = remuestrear(P, ds)
% Reparte los puntos de una curva cerrada a distancias iguales (~ds) a lo largo de ella.
    P = [P; P(1,:)];
    d = hypot(diff(P(:,1)), diff(P(:,2)));
    ok = d > 1e-9;                       % elimina puntos repetidos (uniones entre arcos)
    P = P([true; ok], :);  d = d(ok);
    s = [0; cumsum(d)];
    L = s(end);  N = round(L/ds);
    si = linspace(0, L, N+1)';  si(end) = [];
    c = [interp1(s, P(:,1), si), interp1(s, P(:,2), si)];
end

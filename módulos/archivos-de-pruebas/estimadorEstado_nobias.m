function [est, mem] = estimadorEstado_nobias(med, u, p, mem, dt)
    c = p.ukf;
    if ~isfield(mem, 'n_gps')
        mem.n_gps = 0;  mem.n_rech = 0;  mem.rech = 0;
    end
    xh = mem.xh(:);
    P  = mem.P;
    r_med  = med.gyro - c.gyro_bias_cte;
    ax_med = med.acc;
    f = @(x) modeloProceso(x, r_med, ax_med, dt);
    [xh, P] = ukfPredecir(f, xh, P, p.Q, c);
    nis = NaN;  rechazada = false;
    if med.hay_gps
        mem.n_gps = mem.n_gps + 1;
        z = [med.gps_X; med.gps_Y];
        h = @(x) x(1:2);
        [xh, P, nis, rechazada] = ukfCorregir(h, xh, P, z, p.R, c, mem.rech);
        if rechazada
            mem.n_rech = mem.n_rech + 1;
            mem.rech = mem.rech + 1;
        else
            mem.rech = 0;
        end
    end

    mem.xh = xh;  mem.P = P;
    est.X   = xh(1);
    est.Y   = xh(2);
    est.psi = xh(3);
    est.vx  = xh(4);
    est.vy  = 0;
    est.r   = r_med;
    est.nis = nis;
    est.gps_rechazado = rechazada;
    est.b_g = c.gyro_bias_cte;
end

function x_pred = modeloProceso(x, r_med, ax_med, dt)
    X = x(1);  Y = x(2);  psi = x(3);  vx = x(4);
    x_pred = [X   + vx*cos(psi)*dt;
              Y   + vx*sin(psi)*dt;
              psi + r_med*dt;
              vx  + ax_med*dt];
end

function [x, P] = ukfPredecir(f, x, P, Q, c)
    [Xs, Wm, Wc] = puntosSigma(x, P, c);
    [~, x, P] = transformadaUnscented(f, Xs, Wm, Wc);
    P = (P + P.')/2 + Q;
end

function [x, P, nis, rechazada] = ukfCorregir(h, x, P, z, R, c, rech)
    [Xs, Wm, Wc] = puntosSigma(x, P, c);
    [Zs, z_pred, Pzz] = transformadaUnscented(h, Xs, Wm, Wc);
    S   = Pzz + R;
    Pxz = ((Xs - x).*Wc)*(Zs - z_pred).';
    nu  = z - z_pred;
    nis = nu.'/S*nu;

    rechazada = (nis > c.gate) && (rech < c.max_rech);
    if rechazada
        return;
    end

    K = Pxz/S;
    x = x + K*nu;
    P = P - K*S*K.';
    P = (P + P.')/2;
end

function [Xs, Wm, Wc] = puntosSigma(x, P, c)
    n   = numel(x);
    lam = c.alpha^2*(n + c.kappa) - n;
    S   = raizCov((n + lam)*P);
    Xs  = [x, x + S, x - S];
    Wm  = [lam/(n + lam), repmat(1/(2*(n + lam)), 1, 2*n)];
    Wc  = Wm;
    Wc(1) = Wm(1) + (1 - c.alpha^2 + c.beta);
end

function [Ys, m, C] = transformadaUnscented(fun, Xs, Wm, Wc)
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
    A = (A + A.')/2;
    [S, flag] = chol(A, 'lower');
    if flag ~= 0
        [V, D] = eig(A);
        S = V*sqrt(max(D, 0));
    end
end
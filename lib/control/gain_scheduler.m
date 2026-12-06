function rw = gain_scheduler(G_hat, rw_prev, p) %#codegen
%GAIN_SCHEDULER  Auto-resintonizacion del peso rw del MPC segun la
%                carga observada por el EKF (G del canal B / shunt).
%
%  El controlador "se re-sintoniza solo": lee la carga estimada G_hat y elige el
%  El controlador lee la carga estimada G_hat y elige el peso rw del MPC
%  interpolando una tabla escalonada rw(G) (pr.sched.*). Incluye:
%    - filtro EMA de G  -> histeresis (no perseguir el rizado del estimador),
%    - rate-limit de rw -> transicion SUAVE (no excitar el cero de fase no minima),
%    - saturacion [rw_min, rw_max] -> nunca sale del rango seguro.
%
%  Con pr.sched.enable=false devuelve el rw fijo de config (comportamiento actual)
%  Con pr.sched.enable=false devuelve el rw fijo de config.
%  Activar solo tras validar cada punto del mapa en Simulink.
%  DEPENDE DEL SHUNT: sin sensor, G no es observable -> G_hat no es fiable -> el
%  Depende del shunt: sin sensor, G no es observable y el schedule no tiene base.
%
%  Entradas:
%    G_hat    conductancia de carga estimada por el EKF [S] (= x(3) de iL_ekf)
%    rw_prev  rw del paso anterior [-] (para el rate-limit; pasar el retornado)
%    p        (opcional) struct de configuracion — si se omite usa boost_rt_constants
%  Salida:
%    rw       peso del MPC a usar este paso (H = phi_phi + rw*I)
%
%  Reinicio:  clear gain_scheduler


    if nargin < 3 || isempty(p)
        p = boost_rt_constants();
    end
    s = p.sched;

% --- OFF -> rw fijo de config ---
    if ~s.enable
        rw = p.rw;
        return;
    end

    if nargin < 2 || ~isfinite(rw_prev), rw_prev = p.rw; end

    % --- filtro EMA de G (histeresis) ---
    persistent G_lp
    if isempty(G_lp), G_lp = G_hat; end
    if isfinite(G_hat)
        n = s.G_lp_n; if n < 1, n = 1; end
        G_lp = G_lp + (G_hat - G_lp)/n;
    end

    % --- interpolacion lineal de la tabla rw(G) (codegen-safe, sin interp1) ---
    Gb = s.G_bp; rv = s.rw_val; m = numel(Gb);
    g = G_lp;
    if g <= Gb(1)
        rw_tab = rv(1);
    elseif g >= Gb(m)
        rw_tab = rv(m);
    else
        rw_tab = rv(m);
        for k = 1:m-1
            if g >= Gb(k) && g <= Gb(k+1)
                w = (g - Gb(k)) / (Gb(k+1) - Gb(k));
                rw_tab = rv(k) + w*(rv(k+1) - rv(k));
                break;
            end
        end
    end

    % --- saturacion al rango seguro ---
    if rw_tab < s.rw_min, rw_tab = s.rw_min; end
    if rw_tab > s.rw_max, rw_tab = s.rw_max; end

    % --- rate-limit (transicion suave) ---
    drw = rw_tab - rw_prev;
    if drw >  s.rw_rate, drw =  s.rw_rate; end
    if drw < -s.rw_rate, drw = -s.rw_rate; end
    rw = rw_prev + drw;
end

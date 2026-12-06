function pr = boost_rt_constants() %#codegen
%BOOST_RT_CONSTANTS  Parametros CONSTANTES, codegen-safe, para tiempo real.
%
%  Devuelve SOLO literales escalares, sin asserts, try/catch,
%  compute_equilibrium ni evalin/assignin: el code generator la inlinea como
%  constantes (sin acceso a workspace, sin memoria dinámica). Apta para
%  Simulink Coder / RT-LAB (OPAL-RT) y para C2000.
%
%  Sincronización: los valores numéricos deben coincidir con
%  boost_config_sim.m (fuente de parámetros de la simulación de escritorio).
%
    % ---- Planta (= boost_config_sim.m) ----
    pr.L    = 88e-6;
    pr.C    = 3300e-6;   % sincronizado con boost_config_sim.m
    pr.R    = 10.0;
    pr.rL   = 0.0;
    pr.Vin  = 12.0;
    pr.Ts   = 1.0/50e3;        % 20 us
    pr.Ron_mosfet = 1e-3;
    pr.Ron_diode  = 1e-3;

    % ---- Punto de operacion ----
    pr.Vref    = 24.0;
    pr.u_star  = 0.5;
    pr.iL_star = 4.8;
    pr.iL_min  = 0.0;
    pr.iL_max  = 9.6;
    pr.u_min   = 0.1;
    pr.u_max   = 0.9;

    % ---- Condicion inicial del predictor ----
    pr.iL0_pred = 4.8;
    pr.vC0_pred = 24.0;

    % ---- Habilitacion del EKF (sincronizado con boost_config_rt) ----
    pr.ekf_update_enable = true;

    % ---- EKF v3 ----
    pr.ekf.Vf_model       = 0.0;
    pr.ekf.sigma_iL_proc  = 0.08;    % suaviza iL_hat
    pr.ekf.sigma_vC_proc  = 0.01;
    % G evoluciona lento y la adaptación está desactivada: el acoplamiento
    % EKF<->MPC no se amplifica (sin ciclo límite).
    pr.ekf.sigma_G_proc   = 0.001;    % G lento
    pr.ekf.sigma_vC_meas  = 0.05;
    pr.ekf.sigma_iin_meas = 0.20;
    pr.ekf.vc_prefilter_n = 15;       % suaviza vC al EKF
    pr.ekf.adapt_enabled  = 0;        % sin adaptación de Q_G por innovación
    pr.ekf.adapt_vC_thresh= 0.01;
    pr.ekf.adapt_alphaG   = 0.0;
    pr.ekf.adapt_maxG     = 1.0;
    pr.ekf.R_load_max     = 16.7;
    pr.ekf.R_load_min     = 3.0;
    pr.ekf.use_shunt      = false;    % sensorless puro (sin medicion de corriente)
    % Ancla de balance de potencia (solo sensorless): liga iL a la carga via
    % Pin=Pout (iL=G*vC^2/Vin) para que iL_hat no riele al piso en lazo cerrado.
    pr.ekf.anchor_w       = 0.6;      % peso del ancla (0=off)
    pr.ekf.R_anchor       = 4.0;      % [A] desv. de la pseudo-medida (alto=suave)
    % Backstop: acota la ganancia de Kalman en el canal de carga G (la carga
    % es casi no observable desde vC en régimen). inf = desactivado.
    pr.ekf.K_G_max        = inf;      % backstop
    % Retardo neto de cómputo en pasos de Ts (0 = sin retardo extra).
    pr.ekf.delay_steps    = 0;

    % ---- Limitador de sobrecorriente (modo CC) con el iL estimado (v3) ----
    % Estructura CV/CC: por debajo de iL_cc no toca el duty (regulación
    % intacta); por encima hace foldback proporcional para acotar iL; trip
    % duro con histéresis si supera iL_hard.
    %   iL_cc: umbral CC, por encima del iL de régimen a plena carga y por
    %          debajo del pico de inrush para recortarlo.
    %   Kp_cc: agresividad del foldback [duty/A].
    % Nota: respaldo de software; la protección primaria en hardware real
    % debe ser por hardware sobre la corriente del switch.
    pr.prot.enable  = true;
    pr.prot.iL_cc   = 10.0;   % [A] umbral constant-current (foldback suave)
    pr.prot.Kp_cc   = 0.06;   % [duty/A] foldback proporcional suave
    pr.prot.iL_hard = 14.0;   % [A] trip duro = backstop de falla
    pr.prot.d_drop  = 0.20;   % [-] recorte de duty en trip duro

    % ---- Lazo interno de corriente (PI continuo) ----
    pr.hybrid.current.enable = false;
    pr.hybrid.current.Kp = 0.05;
    pr.hybrid.current.Ki = 0.0;
    pr.hybrid.current.I_limit = 0.0;
    pr.hybrid.current.delta_max = 0.05;
    pr.hybrid.current.voltage_deadband = 1.0;

    % ---- Peso del MPC (sincronizado con boost_config_sim: p.rw) ----
    pr.rw = 0.05;   % peso sobre Delta u en H = phi_phi + rw*I (default fijo)

    % ---- Control dual: MPC multi-salida (sincronizado con boost_config_sim) ----
    pr.Q_iL = 2.0; pr.Q_vC = 1.0; pr.iL_ref = 4.8;

    % ---- Auto-resintonización por carga (gain-scheduling) ----
    % El controlador ajusta su peso rw según la carga observada (G del EKF).
    % Tabla escalonada rw(G): el scheduler (lib/control/gain_scheduler.m)
    % interpola linealmente, con rate-limit e histéresis. Deshabilitado por
    % defecto; el control es estable con rw fijo.
    pr.sched.enable   = false;                       % OFF por defecto
    pr.sched.G_bp     = [0.0599 0.100 0.167 0.250 0.3333];  % breakpoints de carga [S]
    pr.sched.rw_val   = [0.080  0.060 0.050 0.040 0.030];   % rw por breakpoint
    pr.sched.rw_min   = 0.02;      % piso de rw (agresividad maxima permitida)
    pr.sched.rw_max   = 0.20;      % techo de rw (suavidad maxima)
    pr.sched.rw_rate  = 0.01;      % [1/paso] rate-limit del cambio de rw
    pr.sched.G_lp_n   = 200;       % filtro EMA de G (histeresis: no perseguir ruido)

    % ---- Selección automática de fuente de corriente (sensor vs. predicción) ----
    % Valida la salud del sensor (shunt de entrada, i_in==iL en un boost):
    % si pasa se usa la medida; si falla o no hay sensor, cae a la predicción
    % sensorless. Adopción lenta (n_confirm), abandono rápido (n_drop).
    % Nota: win_n debe ser constante (fija el tamaño del buffer para codegen).
    pr.sens.enable          = true;   % deteccion automatica activa
    pr.sens.win_n           = 8;      % [muestras] ventana del detector "pegado"
    pr.sens.i_min           = -1.0;   % [A] rango fisico inferior (margen de ruido)
    pr.sens.i_max           = 15.0;   % [A] rango fisico superior (> iL_hard=14)
    pr.sens.max_resid       = 8.0;    % [A] banda de plausibilidad |i_meas - iL_pred|
    pr.sens.stuck_range_min = 0.02;   % [A] rango p-p: sensor "plano" vs. prediccion que se mueve
    pr.sens.n_confirm       = 50;     % [muestras] sanas consecutivas para adoptar sensor
    pr.sens.n_drop          = 5;      % [muestras] malas consecutivas para abandonar sensor
end

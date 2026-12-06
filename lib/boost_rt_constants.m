function pr = boost_rt_constants() %#codegen
%BOOST_RT_CONSTANTS  Parametros CONSTANTES, codegen-safe, para tiempo real (OPAL/C2000).
%
%  Reemplaza el uso de boost_config_sim() y de evalin('base','p') DENTRO de las
%  funciones que corren en el lazo (EKF, wrapper MPC, supervisor). A diferencia
%  de boost_config_sim.m, esta funcion:
%    - NO tiene asserts, try/catch, compute_equilibrium ni evalin/assignin.
%    - Devuelve SOLO literales escalares -> el code generator la inlinea como
%      constantes (sin acceso a workspace, sin memoria dinamica).
%    - Es apta para Simulink Coder / RT-LAB (OPAL-RT) y para C2000.
%
%  SINCRONIZACION (IMPORTANTE): los valores numericos DEBEN coincidir con
%  boost_config_sim.m (fuente de verdad para la SIMULACION de escritorio). Si
%  cambias un parametro en boost_config_sim.m, replicalo aqui. Lista corta y
%  estable (planta + EKF + protaccion); el riesgo de deriva es bajo.
%
%  Autor: EsquemaCircuitalPredictivo — Universidad Distrital FJC, 2026

    % ---- Planta (= boost_config_sim.m) ----
    pr.L    = 88e-6;
    pr.C    = 3300e-6;   % sincronizado con boost_config_sim.m (1800->3300)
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

    % ---- EKF v3 (sintonia validada vs iL real) ----
    pr.ekf.Vf_model       = 0.0;
    pr.ekf.sigma_iL_proc  = 0.08;    % suaviza iL_hat (era 0.30, reducido para atenuar ripple)
    pr.ekf.sigma_vC_proc  = 0.01;
    % Sintonia SUAVE para el lazo acoplado EKF+MPC (plan_v3_inloop, Fase A):
    % G evoluciona LENTO y la adaptacion agresiva se desactiva -> iL_hat no
    % "salta" -> el MPC no amplifica el acoplamiento -> sin ciclo limite.
    pr.ekf.sigma_G_proc   = 0.001;    % G LENTO (era 0.005)
    pr.ekf.sigma_vC_meas  = 0.05;
    pr.ekf.sigma_iin_meas = 0.20;
    pr.ekf.vc_prefilter_n = 15;       % suaviza vC al EKF (era 5)
    pr.ekf.adapt_enabled  = 0;        % SIN adaptacion de Q_G por innovacion: la
    pr.ekf.adapt_vC_thresh= 0.01;     % adaptacion agresiva amplificaba el
    pr.ekf.adapt_alphaG   = 0.0;      % acoplamiento EKF<->MPC -> ciclo limite.
    pr.ekf.adapt_maxG     = 1.0;      % (plan_v3_inloop Fase A: confirmado en sim)
    pr.ekf.R_load_max     = 16.7;
    pr.ekf.R_load_min     = 3.0;
    pr.ekf.use_shunt      = false;    % sensorless puro (sin medicion de corriente)
    % Ancla de balance de potencia (SOLO sensorless): liga iL a la carga via
    % Pin=Pout (iL=G*vC^2/Vin) para que iL_hat no riele al piso en lazo cerrado.
    % anchor_w=0 -> comportamiento previo; validado ekf_bench 2026-07-23.
    % DEFAULT OFF (0): preserva el comportamiento C1 validado en Simulink. El
    % ancla reduce el sesgo sensorless pero NO se debe activar en lazo sin
    % re-validar estabilidad (iter_metrics, VERDICT=true). Sube a 0.6 para probar.
    pr.ekf.anchor_w       = 0.6;      % peso del ancla (0=off, 0.6=validado en banco)
    pr.ekf.R_anchor       = 4.0;      % [A] desv. de la pseudo-medida (alto=suave)
    % Fase D (plan_v3_inloop): acotado de la ganancia de Kalman en el canal de
    % carga G. La carga es casi NO observable desde vC en regimen
    % (analysis_v3_inloop: cond(O)~6e6, polo del error en |z|=1) -> si S se
    % mal-condiciona, K(3) se dispara e inyecta un salto en G. Clamp duro de
    % |K(3)| <= K_G_max garantiza |dG/paso| acotado. MEDIDO (regresion): con la
    % sintonia suave C1, G ya es marginal/lento (analysis: tau=1718 ms), asi que
    % un clamp activo (0.02) SOLO empeora el sesgo de iL_hat sin ganar estabilidad
    % (el lazo ya es estable) -> undershoot 0.24->0.30 V. Por eso inf=DESACTIVADO
    % por defecto: el mecanismo queda disponible para OTROS puntos de operacion o
    % si se reactiva la adaptacion (donde S si se mal-condiciona). En OPAL/HW con
    % shunt (use_shunt=true) un valor finito (~0.01) acota picos de G en escalon.
    pr.ekf.K_G_max        = inf;      % DESACTIVADO (backstop; ver nota arriba)
    % Fase C (plan_v3_inloop): retardo neto de computo en pasos de Ts. El EKF ya
    % predice 1 paso con d_prev; delay_steps>0 propaga iL_hat extra pasos para
    % alinear con el instante de actuacion (PWM+ADC+DSP). 0 = sin retardo extra
    % (validado; el desfase actual es <=1 paso, ya cubierto por d_prev).
    pr.ekf.delay_steps    = 0;

    % ---- Limitador de sobrecorriente (modo CC) con el iL PRECISO (v3) ----
    % Estructura CV/CC: por debajo de iL_cc no toca el duty (regulacion
    % intacta); por encima hace foldback proporcional para acotar iL; trip
    % duro con histeresis si supera iL_hard.
    %   iL_cc: umbral CC. Por ENCIMA del iL de regimen a plena carga (~9 A,
    %          el rizado promedio del estimador no lo cruza) y por DEBAJO del
    %          pico de inrush (~12 A) para RECORTARLO. Bajarlo hacia 9.6
    %          (limite de diseno) acota mas iL pero hunde mas vC en el escalon.
    %   Kp_cc: agresividad del foldback [duty/A]. Subir = recorte mas firme,
    %          pero demasiado puede oscilar en el limite (probar en sim).
    % NOTA: respaldo de software; en HW real la OCP primaria DEBE ser por
    % hardware sobre la corriente del switch (no negociable).
    % Sintonia SUAVE (2 corridas: Kp=0.06 estable y sin chatter; Kp=0.20 hizo
    % CHATTER en el duty -> oscilacion por el retardo del estimador promediado,
    % SIN capar mejor el pico). El software con v3 (promediado+laguado) NO puede
    % hacer proteccion de pico rapida: eso es HW (ver docs/OPAL_RT_readiness.md).
    %   - foldback suave: recorte modesto del pico SIN chatter.
    %   - iL_hard=14: trip duro = BACKSTOP de FALLA REAL, por encima del pico
    %     normal de inrush (~11-12 A) para NO bang-bang en cada escalon.
    pr.prot.enable  = true;
    pr.prot.iL_cc   = 10.0;   % [A] umbral constant-current (foldback suave)
    pr.prot.Kp_cc   = 0.06;   % [duty/A] foldback proporcional suave (sin chatter)
    pr.prot.iL_hard = 14.0;   % [A] trip duro = backstop de falla (no pico normal)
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

    % ---- Auto-resintonizacion por carga (gain-scheduling, ST-2 del plan) --------
    % El controlador ajusta su peso rw segun la carga OBSERVADA (G del EKF con
    % shunt). Tabla escalonada rw(G): breakpoints en G [S] y valores rw. El
    % scheduler (lib/control/gain_scheduler.m) interpola linealmente, con
    % rate-limit e histeresis para no excitar el cero RHP.
    % DEFAULT OFF: el analisis small-signal muestra que el control es ESTABLE en
    % todo el rango con rw fijo -> el schedule es de RENDIMIENTO, no de estabilidad;
    % activar SOLO tras validar en Simulink (iter_metrics, VERDICT=true por carga).
    % Valores SEMILLA (a validar): mas suave a carga ligera (menos autoridad util,
    % el cero RHP limita BW), mas agresivo a carga pesada. G bajo->R alto->carga ligera.
    pr.sched.enable   = false;                       % OFF hasta validar en Simulink
    pr.sched.G_bp     = [0.0599 0.100 0.167 0.250 0.3333];  % breakpoints de carga [S]
    pr.sched.rw_val   = [0.080  0.060 0.050 0.040 0.030];   % rw por breakpoint (SEMILLA)
    pr.sched.rw_min   = 0.02;      % piso de rw (agresividad maxima permitida)
    pr.sched.rw_max   = 0.20;      % techo de rw (suavidad maxima)
    pr.sched.rw_rate  = 0.01;      % [1/paso] rate-limit del cambio de rw
    pr.sched.G_lp_n   = 200;       % filtro EMA de G (histeresis: no perseguir ruido)

    % ---- Seleccion automatica de fuente de corriente (sensor vs. prediccion) ----
    % Validacion de salud del sensor (shunt de entrada, i_in==iL en un boost). Si
    % PASA -> se usa la medida (canal B del EKF); si falla o no hay sensor -> cae a
    % la prediccion sensorless. Adopcion LENTA (n_confirm), abandono RAPIDO (n_drop).
    % NOTA: win_n debe ser CONSTANTE (fija el tamano del buffer para codegen).
    pr.sens.enable          = true;   % deteccion automatica activa
    pr.sens.win_n           = 8;      % [muestras] ventana del detector "pegado"
    pr.sens.i_min           = -1.0;   % [A] rango fisico inferior (margen de ruido)
    pr.sens.i_max           = 15.0;   % [A] rango fisico superior (> iL_hard=14)
    pr.sens.max_resid       = 8.0;    % [A] banda de plausibilidad |i_meas - iL_pred|
    pr.sens.stuck_range_min = 0.02;   % [A] rango p-p: sensor "plano" vs. prediccion que se mueve
    pr.sens.n_confirm       = 50;     % [muestras] sanas consecutivas para adoptar sensor
    pr.sens.n_drop          = 5;      % [muestras] malas consecutivas para abandonar sensor
end

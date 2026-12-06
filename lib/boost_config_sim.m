function p = boost_config_sim()
%BOOST_CONFIG_SIM  Parámetros físicos, de control y MPC del convertidor.
%
%  Devuelve una estructura 'p' con los parámetros físicos, de control,
%  restricciones, pesos MPC y condiciones iniciales. Punto de operación
%  canónico: Vref=24V, D*=0.5.
%
%  Fuente única de parámetros: las demás funciones (linearize_boost,
%  build_mpc_matrices, mpc_step_sim, ...) leen sus valores de aquí.

% ---------------------------------------------------------------------
% 1) PARÁMETROS FÍSICOS DEL CONVERTIDOR
% ---------------------------------------------------------------------
p.L    = 88e-6;        % [H]   Inductancia principal
p.C    = 3300e-6;      % [F]   Capacitancia de salida (el pico de vC escala ~1/C)
                       % y acota los transitorios de escalón.
p.R    = 10;           % [Ohm] Resistencia de carga nominal
p.rL   = 0;            % [Ohm] Resistencia serie parásita inductor  (modelo ideal)
p.Vin  = 12;           % [V]   Tensión de entrada nominal
p.fsw  = 50e3;         % [Hz]  Frecuencia de conmutación (canónica)
p.Ts   = 1/p.fsw;      % [s]   Período de muestreo = 20 us
p.Vf_diode = 0.3;    % [V]   Caída de tensión del diodo (modelo simplificado)
% ---------------------------------------------------------------------
% 2) PUNTO DE OPERACIÓN CANÓNICO
% ---------------------------------------------------------------------
% Vref=24V y D*=0.5 se derivan de Vref = Vin/(1-D*) con Vin=12V.
p.Vref     = 24;                          % [V]  Tensión de salida canónica
p.D_star   = 1 - p.Vin / p.Vref;          % 0.5  — ciclo de trabajo de equilibrio
p.Dp_star  = 1 - p.D_star;                % 0.5  — complemento
p.u_star   = p.D_star;                    % control en equilibrio
p.iL_star  = p.Vin / (p.Dp_star^2 * p.R); % 4.8 A — corriente inductora equilibrio
p.x_star   = [p.iL_star; p.Vref];         % estado de equilibrio

% ---------------------------------------------------------------------
% 3) PARÁMETROS MPC - EQUILIBRIO
% Parámetros MPC conservadores
p.Np   = 75;           % [-] Horizonte predicción
p.Nc   = 3;            % [-] Horizonte control

% Peso R sobre Δu. El QP en RT es qp_cd_box (caja, sin restricciones de
% salida/iL): el peso de salida está implícito en phi_phi=F'F.
p.rw   = 0.05;          % [-] Peso control (Δu) — usado por pi_mpc_controller

% ---- Control dual: MPC multi-salida (voltaje + corriente) ----
p.Q_iL   = 2.0;         % [-] Peso MPC sobre error de iL (relativo a Q_vC)
p.Q_vC   = 1.0;         % [-] Peso MPC sobre error de vC (referencia)
p.iL_ref = p.iL_star;   % [A] Referencia de corriente (calculada por PI voltaje)

% ---- Gain scheduling (sincronizado con boost_rt_constants) ----
p.sched.enable   = false;                       % OFF hasta validar en Simulink
p.sched.G_bp     = [0.0599 0.100 0.167 0.250 0.3333];  % breakpoints de carga [S]
p.sched.rw_val   = [0.080  0.060 0.050 0.040 0.030];   % rw por breakpoint
p.sched.rw_min   = 0.02;      % piso de rw (agresividad max)
p.sched.rw_max   = 0.20;      % techo de rw (suavidad max)
p.sched.rw_rate  = 0.01;      % [1/paso] rate-limit del cambio de rw
p.sched.G_lp_n   = 200;       % filtro EMA de G (histeresis)

% ---------------------------------------------------------------------
% 4) RESTRICCIONES FÍSICAS
% ---------------------------------------------------------------------
       % Limites de duty físico (más conservadores para estabilidad)
       p.u_min   = 0.1;              % duty mínimo
       p.u_max   = 0.9;              % duty máximo — margen CCM/saturación
p.iL_min  = 0.0;              % condición CCM: iL >= 0
p.iL_max  = 9.80;                % [A] techo de iL_ref.  Equilibrio ON con
                                 %  perdidas de diodo: 9.72 A para vC=24.0
                                 %  (ver boost_config_rt.m)

% ---------------------------------------------------------------------
% 5) OBSERVADOR GPIO
% ---------------------------------------------------------------------
p.lambda_obs = 1000;         % ganancia observador de corriente de carga
p.gamma_obs  = 1000;         % ganancia observador de tensión de entrada
p.Vin_min    = 5;            % [V] límite físico inferior de Vin
p.Vin_max    = 20;           % [V] límite físico superior de Vin

% ---------------------------------------------------------------------
% 6) CONDICIÓN INICIAL Y HORIZONTE DE SIMULACIÓN
% ---------------------------------------------------------------------
% x0 = [iL0; vC0] = [0; Vin]: inductor en reposo y capacitor pre-cargado
% pasivamente a Vin a través del diodo (estado físico antes del arranque).
p.iL0  = 0.0;                % [A]
p.vC0  = p.Vin;              % [V]
p.x0   = [p.iL0; p.vC0];

% Condición inicial del PREDICTOR EKF: arranca la planta en [iL_star, Vref]
% para evitar la zona DCM (donde el modelo bilineal del EKF no es válido).
p.iL0_pred = p.iL_star;      % [A]  arranque CCM del predictor
p.vC0_pred = p.Vref;         % [V]  arranque del condensador en SP

p.Tstop          = 0.10;     % [s] duración simulación conmutada (Simulink)

% ---------------------------------------------------------------------
% Parámetros por defecto para el controlador híbrido (PI + MPC)
% Estos valores pueden ser sobreescritos en tiempo de ejecución.
% Modo MPC-DIRECTO (sin lazo interno de corriente): un lazo interno de
% corriente rápido sobre la corriente predicha oscila por el cero RHP.
p.hybrid.use_inner_loop = false;
p.hybrid.inner.Kp = 0.30;
p.hybrid.inner.Ki = 0.22;
p.hybrid.inner.I_limit = 20.0;
% Acoplamiento tension->corriente: con la planta mas lenta el lazo de
% tension admite mas ganancia antes del limite del cero RHP (28.4
% krad/s, invariante con C).


p.hybrid.voltage_to_current_gain = 1.2;   % acoplamiento tensión->corriente
p.hybrid.I_limit = 0.5;                    % limite del integrador PI (anti-windup)
       % Límite de variación por muestra (rate limiter)
       p.hybrid.final_delta_max = 0.08;
       p.hybrid.delta_max = 0.08;    % límite de variación por muestra (delta_u)
% Ajustes conservadores de control para reducir overshoot y picos
p.hybrid.ff_gain = 0.12;       % feedforward de perturbacion
p.hybrid.Kp = 0.75;
p.hybrid.Ki = 3.00;            % integral sobre error de vC (24V exacto)
p.hybrid.Kd = 0.00;            % sin derivado (amplifica rizado de switching)
% Detector de perturbación desactivado: el MPC rechaza la perturbación con
% la realimentación de vC.
p.hybrid.disable_disturbance_detector = true;
% Acción predictiva de emergencia
p.hybrid.enable_predictive_emergency = true;
% Debug flags (activar para imprimir información diagnóstica)
p.hybrid.debug_mpc = false;
p.hybrid.debug_disturbance = false;
% Observador: umbral para el residuo en derivada (gpio_observer.residuo_vC).
% Detecta cambios abruptos en dvC/dt antes de que la tensión alcance 24.2 V.
p.hybrid.obs_dv_threshold = 600;   % [V/s] umbral de disparo por derivada
p.hybrid.obs_dv_trigger_enable = true;
% Aumentar la velocidad de colocación de polos del observador interno
% (p.hybrid.obs_speedup se usa en mpc_controller para definir polos)
p.hybrid.obs_speedup = 5;
% Tiempo de caída objetivo del observador (prioridad sobre obs_speedup si está definido)
p.hybrid.obs_tau = 20e-6; % 20 microsegundos objetivo
% Severidad mínima para que el MPC reciba boost de agresividad
p.hybrid.disturbance_boost_min_severity = 0.005;
% Umbrales del detector cerca del setpoint (|vC-Vref| < 0.5 V)
p.hybrid.det_umbral_near = 0.01;   % [V] residuo modelo lineal
p.hybrid.det_dvv_near    = 0.012;  % [V] cambio de vC entre muestras
% Integral de tensión en la referencia de corriente (Kvi): el lazo interior
% descarta u_PI, así que la integral externa actúa vía iL_ref y absorbe el
% sesgo del estimador.
p.hybrid.Kvi = 350;                % [A/(V*s)]
% Preservación de memoria integral: los resets totales borraban la corrección
% de offset acumulada en cada perturbación.
p.hybrid.sat_int_keep   = 0.7;     % fracción conservada al saturar
p.hybrid.emerg_int_keep = 0.98;    % fracción conservada durante emergencia
% No reducir las ganancias del lazo interior durante perturbaciones.
p.hybrid.no_inner_descale = true;
% Rampa adaptativa de iL_ref (se escala con la severidad detectada).
p.hybrid.inner.ramp_sev_boost = 30;
% Límite/rampa de referencia de corriente para el lazo interior (A/s).
p.hybrid.inner.iL_ref_rate_max = 300; % [A/s]

% Suavizado exponencial de la medida iL usado SOLO dentro del lazo interior
% (alpha pequeño -> más suavizado). Valor por defecto 0 = deshabilitado.
p.hybrid.inner.iL_filter_alpha = 0.0; % [0..1] -> deshabilitar suavizado para mayor reactividad

% Parámetros de seguridad para el lazo interior
% Límite suave de corriente para evitar picos que dañen el hardware
p.hybrid.inner.iL_safety_limit = 0.95 * p.iL_max; % [A] referencia segura
p.hybrid.inner.iL_drop = 0.10; % caída de duty a aplicar (absoluta) cuando se excede iL_safety_limit

% Safety limiter de corriente (NO tracking). El MPC con Cc=[1,0;0,1]
% ya controla iL a traves de iL_ref. Este solo reduce duty si iL > iL_safety_limit.
p.hybrid.current.enable = false;            % deshabilitado: MPC maneja regulacion
p.hybrid.current.Kp = 0.05;                % [duty/A] proporcional al exceso
p.hybrid.current.Ki = 0.0;                 % [duty/(A*s)] sin integral (safety limiter)
p.hybrid.current.I_limit = 0.0;            % [A*s] sin integral
p.hybrid.current.delta_max = 0.05;         % [duty] reduccion max por muestra
p.hybrid.current.voltage_deadband = 1.0;   % [V] (no usado en safety limiter)

% EKF update en lazo cerrado
p.ekf_update_enable = true;

% ---------------------------------------------------------------------
% 6b) Estimador de corriente: EKF v3 sensorless (único predictor)
% ---------------------------------------------------------------------
% El bloque iL_Predictor usa el EKF v3 de 3 estados [iL; vC; G]
% (G=1/R_carga estimada en línea). El MPC regula 24 V con la corriente
% predicha por v3 (sensorless, solo vC y duty), en modo MPC-DIRECTO
% (p.hybrid.use_inner_loop=false): el MPC usa el estado [iL_v3; vC] y
% entrega el duty directamente.
p.ekf.Vf_model        = 0.0;      % [V] Vf del MODELO (no el del diodo del .slx);
                                  % Dp*Vf=0.15V creaba un sesgo en iL_hat.
p.ekf.sigma_iL_proc   = 0.08;     % [A]  suaviza iL_hat
p.ekf.sigma_vC_proc   = 0.01;     % [V]
p.ekf.sigma_G_proc    = 0.001;    % [S] G lento
p.ekf.sigma_vC_meas   = 0.05;     % [V]  rizado real de vC ~0.1V -> R mayor
p.ekf.vc_prefilter_n  = 15;       % EMA de vC mas suave (no perseguir ruido)
% Adaptación de la carga: solo observable en el transitorio del escalón
% (en régimen vC y d son iguales para cualquier carga).
p.ekf.adapt_enabled   = false;
p.ekf.adapt_vC_thresh = 0.01;     % [V]
p.ekf.adapt_alphaG    = 0.0;
p.ekf.adapt_maxG      = 1.0;
% Shunt de corriente de entrada (opcional): en un boost i_in == iL, por lo
% que una segunda medida hace la carga totalmente observable.
% [Deprecado] p.ekf.use_shunt: la selección de fuente la decide en línea
% p.sens.* + sensor_health_check.
p.ekf.use_shunt       = false;    % (deprecado) — ver p.sens mas abajo
p.ekf.sigma_iin_meas  = 0.20;     % [A] ruido del canal de corriente opcional del EKF
% Ancla de balance de potencia (solo sensorless): iL=G*vC^2/Vin como
% pseudo-medida suave; evita que iL_hat riele al piso en lazo cerrado.
% Sincronizar con boost_rt_constants.m.
p.ekf.anchor_w        = 0.6;      % peso del ancla (0=off)
p.ekf.R_anchor        = 4.0;      % [A] desv. de la pseudo-medida (alto=suave)
% Backstops de robustez del observador. K_G_max acota la ganancia de Kalman
% en G (carga casi no observable). Sincronizar con boost_rt_constants.m.
p.ekf.K_G_max         = 1e6;      % clamp de |K(3)|; 1e6 y no inf porque la TLC
                                  % rechaza campos no finitos en parámetros estructurales.
p.ekf.delay_steps     = 0;        % retardo neto de computo [pasos de Ts]
% Límites de carga (seguridad anti-runaway): acotan G al rango real
p.ekf.R_load_max      = 16.7;     % [ohm] carga mas ligera -> Gmin
p.ekf.R_load_min      = 3.0;      % [ohm] carga mas pesada -> Gmax (holgura)
% Selección automática de fuente de corriente: valida la salud del sensor
% (shunt de entrada, i_in==iL) y decide en línea; sincronizar con
% boost_rt_constants.m.
p.sens.enable          = true;    % deteccion automatica activa
p.sens.win_n           = 8;       % [muestras] ventana del detector "pegado" (CONSTANTE)
p.sens.i_min           = -1.0;    % [A] rango fisico inferior
p.sens.i_max           = 15.0;    % [A] rango fisico superior (> iL_hard=14)
p.sens.max_resid       = 8.0;     % [A] banda de plausibilidad |i_meas - iL_pred|
p.sens.stuck_range_min = 0.02;    % [A] rango p-p: sensor "plano" vs. prediccion que se mueve
p.sens.n_confirm       = 50;      % [muestras] sanas para adoptar sensor (~1 ms @50k)
p.sens.n_drop          = 5;       % [muestras] malas para abandonar sensor (~0.1 ms)
% Pérdidas serie del modelo interno del EKF: deben igualar las del circuito
% Simscape para que G no absorba el sesgo.
p.Ron_mosfet          = 1e-3;     % [ohm] Ron del MOSFET
p.Ron_diode           = 1e-3;     % [ohm] Ron del diodo D1

% ---------------------------------------------------------------------
% 6c) LAZO DE CORRIENTE (cascada V -> I) — sincronizado con boost_config_rt
% ---------------------------------------------------------------------
%  Valores idénticos a boost_config_rt.m para que escritorio y target
%  corran el mismo controlador.
p.current.enable=true;          % false -> comportamiento original (MPC directo)
p.current.Kp=0.200;            % [duty/A]  proporcional del lazo de corriente
p.current.Ki=300.0;             % [duty/(A*s)] integral del lazo de corriente
p.current.I_lim=0.00002;        % [A*s] anti-windup (Ki*I_lim = 0.006 duty)
p.current.tau_leak=0.01;        % [s] fuga del integrador (unwind rapido)
p.current.e_dead=0.02;          % [A] banda muerta: integra solo si |e|>0.02
p.current.quant_aware=false;    % false = base fija u_star (=0.5)
p.current.Kpv=3.00;             % [A/V]  PI de voltaje -> iL_ref
p.current.Kvi=400.0;            % [A/(V*s)] integral del PI de voltaje
p.current.Iv_lim=0.005;         % [V*s] anti-windup (+-1.5 A de momento)
p.current.alpha_mpc=0.0;        % [-] peso del MPC en el duty (0 = solo cascada)
p.current.rl_inc=0.15;          % [A/paso] subida maxima de iL_ref (7500 A/s)
p.current.rl_dec=0.20;          % [A/paso] bajada maxima de iL_ref (10000 A/s)
p.current.d_ceiling_enable=false;
p.current.d_ceiling=0.85;       % techo de duty
p.current.ceiling_margin=2.0;   % [A] solo si iL > iL_ref + margen
p.current.d_floor_enable=false;
p.current.d_floor=0.20;         % suelo de duty
p.current.floor_margin=1.0;     % [V] solo si vC > Vref + margen

% ---------------------------------------------------------------------
% 7) VERIFICACIONES AUTOMÁTICAS DE COHERENCIA
% ---------------------------------------------------------------------
assert(p.Vref > p.Vin, 'boost_config_sim: Vref debe ser > Vin (condicion boost)');
assert(p.Nc  <= p.Np,  'boost_config_sim: Nc debe ser <= Np');
assert(p.u_star > p.u_min && p.u_star < p.u_max, ...
       'boost_config_sim: u* fuera de rango fisico');
assert(abs(p.D_star - 0.5) < 1e-12, ...
       'boost_config_sim: D* no coincide con canonico 0.5 — revisar Vref/Vin');

% Inicializar x0/u0 con el punto de equilibrio que incluye la carga activa
try
       [x_eq, u_eq] = compute_equilibrium(p.Vref, p);
       p.x0 = x_eq;
       p.u0 = u_eq;
catch
       % mantener valores por defecto si compute_equilibrium falla
       if ~isfield(p, 'x0'), p.x0 = [p.iL0; p.vC0]; end
       if ~isfield(p, 'u0'), p.u0 = p.u_star; end
end

end

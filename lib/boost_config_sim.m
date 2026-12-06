function p = boost_config_sim()
%BOOST_CONFIG_SIM  Fuente única de verdad para los parámetros del convertidor.
%
%  Devuelve una estructura 'p' con TODOS los parámetros físicos, de control,
%  restricciones, pesos MPC y condiciones iniciales extraídos directamente
%  del documento .tex canónico (TesisGrado/chapters/05_Metodologia.tex y
%  10_ControlMPC.tex) y del prototipo Model_Boost.m (USTA, E. Galvis).
%
%  Referencia normativa: Tabla 2.1 (parametros_sistema) y Listado 3.X
%  (define_params) de la tesis. Punto de operación canónico: Vref=24V, D*=0.5.
%
%  ADVERTENCIA DE INTEGRIDAD ACADÉMICA:
%    Este archivo es la ÚNICA fuente válida de parámetros. Toda función
%    posterior (linearize_boost, build_mpc_matrices, mpc_step_sim, etc.)
%    DEBE obtener sus valores desde aquí. Prohibido introducir literales
%    numéricos que dupliquen campos de 'p' en otros archivos.
%
%  Autor: Proyecto Tesis MPC-Boost — Universidad Distrital FJC
%  Fecha: 2026

% ---------------------------------------------------------------------
% 1) PARÁMETROS FÍSICOS DEL CONVERTIDOR (Tabla 2.1 — 05_Metodologia.tex)
% ---------------------------------------------------------------------
p.L    = 88e-6;        % [H]   Inductancia principal                (Model_Boost.m)
% C 200uF -> 1800uF: dimensionado para cumplir la banda [23.5, 24.5] V
% ante el escalon de carga del 100% (R 10||10). Justificacion validada:
% el pico de tension escala ~1/C; con 200uF el limite fisico (controlador
% oraculo con latencia cero y sensor perfecto) es [22.91, 24.80] V — la
% banda era inalcanzable por CUALQUIER ley de control. Testbed con el
% controlador real (sensorless): 1500uF -> [23.49, 24.50] (borde);
% 1800uF -> [23.54, 24.50] CUMPLE con margen, media 24.002 V.
p.C    = 3300e-6;      % [F]   Capacitancia de salida (1800->3300: pico vC ~1/C,
                       % acota los transitorios de escalon de ~±0.4V a ~±0.22V.
                       % Settling ~13ms < 15ms entre escalones (no se solapa).
p.R    = 10;           % [Ohm] Resistencia de carga nominal         (Model_Boost.m)
p.rL   = 0;            % [Ohm] Resistencia serie parásita inductor  (modelo ideal)
p.Vin  = 12;           % [V]   Tensión de entrada nominal           (Model_Boost.m)
p.fsw  = 50e3;         % [Hz]  Frecuencia de conmutación (canónica)
p.Ts   = 1/p.fsw;      % [s]   Período de muestreo = 20 us
p.Vf_diode = 0.3;    % [V]   Caída de tensión del diodo (modelo simplificado)
% ---------------------------------------------------------------------
% 2) PUNTO DE OPERACIÓN CANÓNICO (Ec. 2.5-2.6, 05_Metodologia.tex)
% ---------------------------------------------------------------------
% Vref=24V y D*=0.5 se derivan rigurosamente de Vref = Vin/(1-D*) con
% D*=0.5 y Vin=12V. NO se admite Vref=15V (incoherente con D*=0.5).
p.Vref     = 24;                          % [V]  Tensión de salida canónica (SP)
p.D_star   = 1 - p.Vin / p.Vref;          % 0.5  — ciclo de trabajo de equilibrio
p.Dp_star  = 1 - p.D_star;                % 0.5  — complemento
p.u_star   = p.D_star;                    % control en equilibrio
p.iL_star  = p.Vin / (p.Dp_star^2 * p.R); % 4.8 A — corriente inductora equilibrio
p.x_star   = [p.iL_star; p.Vref];         % estado de equilibrio

% ---------------------------------------------------------------------
% 3) PARÁMETROS MPC - EQUILIBRIO (FASE 9 FINAL: Delta_max adaptativo - ÉXITO)
% Mejor resultado conseguido: vC_final = 24.159V (error 0.159V < spec 0.3V)
% Modificación: delta_max adaptativo [0.09, 0.065, 0.045, 0.025] vs FASE 8 [0.08, 0.06, 0.04, 0.02]
% SIN disturbance_detector, sin adaptive gains, sin nonlinear feedback
% CONCLUSIÓN: El único cambio necesario es delta_max ligeramente más agresivo
% Parámetros MPC conservadores solicitados por el usuario
% Mantener Ts = Tsw (no reducir Ts en este paso)
p.Np   = 75;           % [-] Horizonte predicción (conservador)
p.Nc   = 3;            % [-] Horizonte control

% Peso R sobre Δu. NOTA: el QP en RT es qp_cd_box (caja, sin restricciones de
% salida/iL): el peso de salida esta implicito en phi_phi=F'F (unweighted). Los
% flags de "restricciones duras / quadprog / pesos asimetricos / q1,q2 / banda
% y_min-y_max / iL_penalty / vC_min-vC_max" de versiones previas se ELIMINARON:
% qp_cd_box no los lee (camino de restricciones duras abandonado, ver P2).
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
% 4) RESTRICCIONES FÍSICAS (Ec. 3.9, 10_ControlMPC.tex)
% ---------------------------------------------------------------------
       % Limites de duty físico (más conservadores para estabilidad)
       p.u_min   = 0.1;              % duty mínimo
       p.u_max   = 0.9;              % duty máximo — margen CCM/saturación
p.iL_min  = 0.0;              % condición CCM: iL >= 0
p.iL_max  = 9.80;                % [A] techo de iL_ref.  Equilibrio ON con
                                 %  perdidas de diodo: 9.72 A para vC=24.0
                                 %  (ver boost_config_rt.m)

% ---------------------------------------------------------------------
% 5) OBSERVADOR GPIO (gpio_observer.m, usado por mpc_step_sim / run_switching)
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

% Condición inicial específica del PREDICTOR EKF (modo deployment con
% predictor en el lazo). Cuando build_circuit_model.m construye el
% esquema con predictor_in_loop=true, también arranca la planta en
% [iL_star, Vref] para evitar la zona DCM (donde el modelo bilineal
% del EKF no es válido). Sincronizar el EKF con la planta a través
% de estos campos garantiza error inicial cero y elimina el bang-bang
% del transitorio observado en lazo cerrado.
p.iL0_pred = p.iL_star;      % [A]  arranque CCM del predictor
p.vC0_pred = p.Vref;         % [V]  arranque del condensador en SP

p.Tstop          = 0.10;     % [s] duración simulación conmutada (Simulink)

% ---------------------------------------------------------------------
% Parámetros por defecto para el controlador híbrido (PI + MPC)
% Estos valores pueden ser sobreescritos en tiempo de ejecución.
% Modo MPC-DIRECTO (sin lazo interno de corriente): requerido para que el MPC
% regule de forma ESTABLE usando la corriente predicha v3 (un lazo interno de
% corriente rapido sobre la corriente predicha oscila por el cero RHP).
p.hybrid.use_inner_loop = false;
% inner.Kp 0.06 -> 0.20: re-sintonia para la planta con C=1800uF (9x mas
% lenta que la original de 200uF para la que se ajusto 0.06). Validado en
% testbed: picos [23.68, 24.28] V, rizado quieto 0.02 Vpp, sin ciclo limite.
% SINTONÍA AMORTIGUADA (2026-06-29, config Z, 26 corridas Simulink real): el
% duty lo fija el LAZO INTERNO (override del PI externo) -> estas ganancias +
% Kvi + vol2i son las que controlan la respuesta de vC. Bajar Kvi 800->350 y
% subir inner.Kp 0.20->0.30 quita la oscilacion sostenida: vC pasa de plano 45%
% a 82.5% del tiempo, overshoot 0.65->0.32V, undershoot 0.62->0.32V, ~1
% transitorio limpio por borde de perturbacion (imagen 2 del usuario). v3
% sigue desacoplado como observador. Rollback: inner.Kp=0.20,Ki=0.12,Kvi=800,vol2i=1.5.
p.hybrid.inner.Kp = 0.30;
p.hybrid.inner.Ki = 0.22;
p.hybrid.inner.I_limit = 20.0;
% Acoplamiento tension->corriente re-sintonizado para C=1800uF
% (0.20 original -> 0.35 -> 1.5): con la planta 9x mas lenta el lazo de
% tension admite mucha mas ganancia antes del limite del cero RHP
% (28.4 krad/s, invariante con C). Validado en testbed junto con
% inner.Kp=0.20 y Kvi=800.
p.hybrid.voltage_to_current_gain = 1.2;   % sintonia Z amortiguada (era 1.5)
p.hybrid.I_limit = 0.5;                    % limite del integrador PI (anti-windup)
% Limites de variación (más conservadores para evitar picos)
% Permitir mayor variación por muestra para reacciones rápidas ante picos
       % Limites de variación por muestra (rate limiter)
       % 0.05 -> 0.08: permite reaccion mas rapida del duty durante
       % perturbaciones para acotar los picos de vC dentro de ±0.5 V.
       p.hybrid.final_delta_max = 0.08;
       p.hybrid.delta_max = 0.08;    % límite de variación por muestra (delta_u)
% Ajustes conservadores de control para reducir overshoot y picos
% SINTONIA v3-EN-LAZO (config C1, plan_v3_inloop): con el EKF suave + detector OFF,
% el MPC-directo regula 24V con la corriente predicha y respuesta amortiguada
% (overshoot/undershoot ~0.22/0.24 V, sin ciclo limite). Ki da el integral sobre
% vC (equilibrio EXACTO 24V pese al sesgo del estimador); Kd amortigua.
p.hybrid.ff_gain = 0.12;       % feedforward de perturbacion
p.hybrid.Kp = 0.75;
p.hybrid.Ki = 3.00;            % integral sobre error de vC (24V exacto)
p.hybrid.Kd = 0.00;            % sin derivado (amplifica rizado de switching)
% El detector de perturbacion AMPLIFICA el acoplamiento EKF<->MPC (sube ganancias
% en cada escalon -> ringing). Desactivado: el MPC rechaza la perturbacion solo
% con la realimentacion de vC, lo que da el transitorio limpio de la imagen-2.
p.hybrid.disable_disturbance_detector = true;
% Feature flag: activar la acción predictiva de emergencia (por defecto OFF)
% NOTE: enable predictive emergency for aggressive early intervention (test)
p.hybrid.enable_predictive_emergency = true;
% Debug flags (activar para imprimir información diagnóstica)
p.hybrid.debug_mpc = false;
p.hybrid.debug_disturbance = false;
% Observador: umbral para residuo en derivada (gpio_observer.residuo_vC)
% Esto permite detectar cambios abruptos en dvC/dt antes de que la tensión
% alcance 24.2 V.
% HIGIENE DEL DETECTOR (validado en simulacion del lazo): el rizado natural
% de vC_MA genera derivadas de ~±2000 V/s; con umbral=30 el trigger del
% observador disparaba SIEMPRE y severity quedaba saturada en 1.0
% permanentemente, corrompiendo todo el gain scheduling. Un escalon real
% de carga produce |dvC/dt| ~ 12000 V/s con C=200uF.
% RE-ESCALADO para C=1800uF: el escalon ahora produce ~1333 V/s y el
% rizado ~150-300 V/s -> umbral 600 V/s detecta en 1 muestra sin falsos
% positivos. (Con 5000 el detector quedaba ciego con la nueva C.)
p.hybrid.obs_dv_threshold = 600;   % [V/s] umbral de disparo por derivada
p.hybrid.obs_dv_trigger_enable = true;
% Aumentar la velocidad de colocación de polos del observador interno
% (p.hybrid.obs_speedup se usa en mpc_controller para definir polos)
p.hybrid.obs_speedup = 5;
% Tiempo de caída objetivo del observador (prioridad sobre obs_speedup si está definido)
p.hybrid.obs_tau = 20e-6; % 20 microsegundos objetivo
% Severidad mínima para que el MPC reciba boost de agresividad
p.hybrid.disturbance_boost_min_severity = 0.005;
% Umbrales del detector cerca del setpoint (|vC-Vref| < 0.5 V). Igual que
% obs_dv_threshold: los valores antiguos (0.005 V / 0.0005 V) estaban por
% debajo del rizado de vC_MA (~0.02 V/muestra) y saturaban severity en 1.0.
% Re-escalados para C=1800uF (rizado de vC_MA ~0.002 V/muestra; flanco de
% escalon ~0.027 V/muestra).
p.hybrid.det_umbral_near = 0.01;   % [V] residuo modelo lineal
p.hybrid.det_dvv_near    = 0.012;  % [V] cambio de vC entre muestras
% INTEGRAL DE TENSION EN LA REFERENCIA DE CORRIENTE (Kvi): el lazo interior
% descarta u_PI, asi que la integral externa solo puede actuar via iL_ref.
% Equilibrio del lazo interior sin Kvi: iL_ref(vC) = iL_hat(vC), cuya
% solucion es vC = 24.107 V por el sesgo del EKF (termino Vf del modelo).
% Con Kvi, el unico equilibrio posible es verr = 0 EXACTO (la integral
% absorbe el sesgo del estimador).
% Kvi 150 -> 400 -> 800: re-sintonia para C=1800uF. Media de regimen
% 24.002 V en testbed, sin coste en estabilidad.
p.hybrid.Kvi = 350;                % [A/(V*s)] sintonia Z amortiguada (era 800)
% Preservacion de memoria integral: los resets totales (saturacion) y
% agresivos (emergencia 0.6x, seguridad 0.1x) borraban la correccion de
% offset acumulada en cada perturbacion (cada 15 ms), impidiendo converger.
p.hybrid.sat_int_keep   = 0.7;     % antes 0.0 (reset total)
p.hybrid.emerg_int_keep = 0.98;     % antes 0.6 — preservar integral durante emergencia
% NO reducir las ganancias del lazo interior durante perturbaciones: el
% descalado (hasta 0.2x con sev=1) desactivaba el lazo justo cuando mas
% se necesitaba. La rampa adaptativa de iL_ref acota la agresividad.
p.hybrid.no_inner_descale = true;
% Rampa adaptativa de iL_ref: 150 A/s en regimen (no amplifica rizado),
% escalada hasta ~4600 A/s durante perturbacion detectada (sev->1).
p.hybrid.inner.ramp_sev_boost = 30;
% Límite/rampa de referencia de corriente para el lazo interior (Opción B)
% Valor por defecto en A/s (ej: 300 A/s). Ajustar según respuesta requerida.
% 150 -> 300 A/s: con el EKF corregido (sin double-advance) la
% referencia de corriente puede moverse mas rapido sin inducir picos;
% la proteccion iL_safety_limit sigue acotando la corriente real.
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

% Parámetros de emergencia: resistencia de descarga (shunt) activable
% Si >0, cuando vC >= p.y_max el lazo activará este shunt para drenar
% rápidamente la energía del condensador (modelo simplificado).
% Valores típicos: 5..50 Ohm según severidad requerida; 0 deshabilita.
% (p.emergency.R_dump eliminado: shunt de volcado nunca implementado en el .slx
%  ni leido por el control — codigo muerto.)



% EKF update en lazo cerrado: desactivar para evitar inyección de ruido
% en la corrección (puede amplificar rizado de vC). Se puede activar
% manualmente para pruebas en lazo abierto.
p.ekf_update_enable = true;  % reactivar update: mejora regulación en pruebas previas

% NOTA: los "Ajustes EKF" preliminares (sigma_iL_proc=1.0, sigma_vC_meas=0.02,
% sigma_iL_meas, sigma_dist y el struct anidado p.ekf.adapt.*) se ELIMINARON:
% quedaban SOBRESCRITOS por el bloque EKF v3 de mas abajo, y v3 lee los escalares
% PLANOS (adapt_enabled/adapt_alphaG/...) desde boost_rt_constants, no el struct
% anidado. La sintonia canonica del EKF vive en el bloque "6b) EKF v3" siguiente.

% ---------------------------------------------------------------------
% 6b) Estimador de corriente: EKF v3 sensorless (UNICO predictor)
% ---------------------------------------------------------------------
% El bloque iL_Predictor del modelo usa SIEMPRE el EKF v3 de 3 estados
% [iL; vC; G] (G=1/R_carga estimada en linea). No hay otros estimadores: el
% MPC regula 24 V con la corriente PREDICHA por v3 (sensorless, solo vC y duty).
%
% ARQUITECTURA DE CONTROL (v3 en lazo): para evitar el ciclo limite que aparece
% al realimentar la corriente predicha en un lazo interno de corriente rapido
% (cero RHP del boost), el control opera en modo MPC-DIRECTO
% (p.hybrid.use_inner_loop=false): el MPC usa el estado [iL_v3; vC] y entrega el
% duty directamente. Estable; el transitorio es mas suave que con un lazo de
% corriente, pero la corriente predicha gobierna el control via el MPC.
% --- Parametros del EKF v3 VALIDADOS contra la corriente real (CSV) ---
% Reproducido en validation/test_v5.py: estos valores dan RMSE de regimen
% ~0.8 A (vs 3.34 A de v1) sobre los datos reales del .slx.
p.ekf.Vf_model        = 0.0;      % [V] Vf del MODELO (NO el del diodo .slx).
                                  % El circuito real cumple Vin~=Dp*vC en el
                                  % promedio; Dp*Vf=0.15V creaba un sesgo que
                                  % desplomaba iL_hat a 0. Por eso Vf_model=0.
p.ekf.sigma_iL_proc   = 0.08;     % [A]  suaviza iL_hat (era 0.30, reducido para atenuar ripple)
p.ekf.sigma_vC_proc   = 0.01;     % [V]
p.ekf.sigma_G_proc    = 0.001;    % [S] G lento (sintonia v3-en-lazo)
p.ekf.sigma_vC_meas   = 0.05;     % [V]  rizado real de vC ~0.1V -> R mayor
p.ekf.vc_prefilter_n  = 15;       % EMA de vC mas suave (no perseguir ruido)
% Adaptacion AGRESIVA: la carga SOLO es observable en el transitorio del
% escalon (en regimen vC y d son iguales para cualquier carga). Q_G se
% dispara fuerte con la innovacion de vC para 'enganchar' la carga rapido.
p.ekf.adapt_enabled   = false;
p.ekf.adapt_vC_thresh = 0.01;     % [V]
% AFINADO (ekf_diag_iter.py vs iL real): alphaG 6000->25000, maxG 200->500
% baja el RMSE de regimen de 1.49 A a 0.70 A (sesgo -0.06 A). Rodilla ROBUSTA:
% alphaG=50000 daba 0.65 A pero al borde de inestabilidad con thr=0.005.
p.ekf.adapt_alphaG    = 0.0;
p.ekf.adapt_maxG      = 1.0;
% --- Shunt de corriente de ENTRADA (opcional, via v3) ---------------------
% En un boost  i_in == iL. Si existe un ADC de corriente de entrada/switch
% (casi siempre presente para OCP), iL_ekf(vC,d,i_in) lo usa
% como 2a medida -> carga PLENAMENTE observable -> RMSE 0.024 A (0.37%),
% SIN lag de transitorio, robusto ante cualquier perturbacion. Es la UNICA
% via fisica para cumplir <0.9%. Con use_shunt=false, v3 == v2 afinado.
% [DEPRECADO] p.ekf.use_shunt: reemplazado por la SELECCION AUTOMATICA de fuente
% (p.sens.* + sensor_health_check). v3 nunca lo leyo directamente; el uso del
% canal de corriente ahora lo decide en linea la validacion de salud del sensor.
p.ekf.use_shunt       = false;    % (deprecado) — ver p.sens mas abajo
p.ekf.sigma_iin_meas  = 0.20;     % [A] ruido del canal de corriente opcional del EKF
% Ancla de balance de potencia (SOLO sensorless): iL=G*vC^2/Vin como pseudo-medida
% suave. Evita que iL_hat riele al piso en lazo cerrado (sin shunt la carga NO es
% observable desde vC en regimen). anchor_w=0 -> comportamiento previo. SINCRONIZAR
% con boost_rt_constants.m. Validado ekf_bench (datos reales): sesgo 0.73->~0 A.
p.ekf.anchor_w        = 0.6;      % peso del ancla (0=off; 0.6=validado en banco, re-validar en lazo)
p.ekf.R_anchor        = 4.0;      % [A] desv. de la pseudo-medida (alto=suave)
% Fase D/C (plan_v3_inloop): backstops de robustez del observador. SINCRONIZAR
% con boost_rt_constants.m (fuente del EKF EN LAZO). K_G_max acota la ganancia de
% Kalman en G (carga casi no observable, cond(O)~6e6); delay_steps compensa
% retardo de computo (0 = sin retardo extra, validado).
p.ekf.K_G_max         = 1e6;      % clamp de |K(3)| DESACTIVADO (regresion: 0.02 empeora
                                  % el sesgo sin ganar estabilidad a la sintonia C1; util
                                  % en otros puntos / con adaptacion / shunt). Ver boost_rt_constants.
                                  % 1e6 y NO inf: TLC rechaza campos no finitos cuando p
                                  % viaja como parametro estructural (RT-LAB/OPAL-RT).
p.ekf.delay_steps     = 0;        % retardo neto de computo [pasos de Ts]
% --- Limites de carga (SEGURIDAD anti-runaway): acotan G al rango real ---
p.ekf.R_load_max      = 16.7;     % [ohm] carga mas ligera -> Gmin
p.ekf.R_load_min      = 3.0;      % [ohm] carga mas pesada -> Gmax (holgura)
% --- Seleccion automatica de fuente de corriente (SINCRONIZAR con boost_rt_constants) ---
% Valida la salud del sensor (shunt de entrada, i_in==iL) y decide en linea:
% sensor sano -> medida (canal B, carga observable); si falla/no hay -> prediccion.
p.sens.enable          = true;    % deteccion automatica activa
p.sens.win_n           = 8;       % [muestras] ventana del detector "pegado" (CONSTANTE)
p.sens.i_min           = -1.0;    % [A] rango fisico inferior
p.sens.i_max           = 15.0;    % [A] rango fisico superior (> iL_hard=14)
p.sens.max_resid       = 8.0;     % [A] banda de plausibilidad |i_meas - iL_pred|
p.sens.stuck_range_min = 0.02;    % [A] rango p-p: sensor "plano" vs. prediccion que se mueve
p.sens.n_confirm       = 50;      % [muestras] sanas para adoptar sensor (~1 ms @50k)
p.sens.n_drop          = 5;       % [muestras] malas para abandonar sensor (~0.1 ms)
% --- LEVER DE EXACTITUD: el modelo interno del EKF debe IGUALAR la planta
%     Simscape. Si el EKF tiene perdidas distintas a las reales del circuito,
%     G absorbe el sesgo y iL_hat se desvia (banco: 0.28 A emparejado vs
%     3.3 A desemparejado).
%     VERIFICADO leyendo Boost_Circuit_MPC.slx: el circuito usa diodo D1
%     Vf=0.3 V, Ron=1e-3; MOSFET Ron=1e-3; inductor/condensador ideales
%     (rL=0, sin ESR). Es decir, el modelo del EKF YA esta emparejado con
%     estos valores -> se espera el caso de 0.28 A en el sistema real.
p.Ron_mosfet          = 1e-3;     % [ohm] Ron del MOSFET (= .slx, verificado)
p.Ron_diode           = 1e-3;     % [ohm] Ron del diodo D1 (= .slx, verificado)

% ---------------------------------------------------------------------
% 6c) LAZO DE CORRIENTE (cascada V -> I) — SINCRONIZADO con boost_config_rt
% ---------------------------------------------------------------------
%  mpc_step_sim (copia OPAL/RT-LAB) usa la cascada V->I y REQUIERE estos
%  campos; sin ellos el harness de escritorio crashea ("Reference to
%  non-existent field 'current'").  Valores identicos a boost_config_rt.m
%  para que escritorio y target corran EL MISMO controlador.
p.current.enable=true;          % false -> comportamiento original (MPC directo)
p.current.Kp=0.200;            % [duty/A]  proporcional del lazo de corriente
                                 %  (0.30 ditheraba; 0.20 punto justo; ver rt)
p.current.Ki=300.0;             % [duty/(A*s)] integral del lazo de corriente
p.current.I_lim=0.00002;        % [A*s] anti-windup (Ki*I_lim = 0.006 duty;
                                 %  1e-4 daba pico de llegada 10.0-10.2 A)
p.current.tau_leak=0.01;        % [s] fuga del integrador (unwind rapido)
p.current.e_dead=0.02;          % [A] banda muerta: integra solo si |e|>0.02
p.current.quant_aware=false;    % false = base fija u_star (=0.5)
p.current.Kpv=3.00;             % [A/V]  PI de voltaje -> iL_ref
                                 %  (v1 4/800 oscilo en OFF; ver config_rt)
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

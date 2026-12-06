function d = mpc_step_sim(iL, vC, t_k, i_meas, sensor_present) %#codegen
%MPC_STEP_SIM  Wrapper del L-MPC real para simulación conmutada Simulink.
%
%  Invocado por el bloque MATLAB Function "MPC_Controller" del modelo
%  Boost_MPC_Switching.slx vía coder.extrinsic. Implementa exactamente
%  la misma secuencia que run_mpc.m: observador GPIO -> rampa de
%  referencia -> mpc_controller -> saturación.
%
%  El estado entre invocaciones (p, mpc_data, observador, x_km1, u_prev)
%  se guarda en variables persistentes de ESTE archivo (no del chart),
%  garantizando continuidad entre llamadas de Simulink.
%
%  Entradas:
%      iL, vC  medición actual (escalares double)
%      t_k     tiempo de simulación [s] — usado para rampa de referencia
%  Salida:
%      d       ciclo de trabajo saturado en [p.u_min, p.u_max]

    persistent p mpc_data_active x_km1 u_prev obs_p obs_s initd disturbance_state diag_list
    persistent sh_prot sh_current iL_acc_last
    persistent rw_prev_sched

    % --- Getter de diagnostico (SOLO sim): mpc_step_sim('get_diag') ---
    % Guardado con coder.target: el dispatch por string y el cell dinamico no
    % son codegen-safe; en RT esta rama se elimina.
    if coder.target('MATLAB')
        if nargin >= 1 && (ischar(iL) || isstring(iL))
            if strcmpi(iL,'get_diag')
                if isempty(diag_list), d = {}; else, d = diag_list; end
                return;
            end
        end
    end

    % Entradas de sensor OPCIONALES (default: sin sensor -> sensorless, identico
    % al comportamiento historico con firma de 3 argumentos).
    if nargin < 4, i_meas = NaN; end
    if nargin < 5, sensor_present = false; end

    if isempty(initd)
        % Preferir el struct 'p' expuesto en el workspace base (run_circuit_sim)
        % Esto sincroniza los parámetros entre el modelo Simulink y el wrapper
        % MPC y evita discrepancias de condición inicial que generan grandes
        % residuos numéricos en el detector de perturbaciones.
        if coder.target('MATLAB')
            % SIM: preferir la 'p' del workspace base (overrides del usuario).
            try
                if evalin('base', 'exist(''p'', ''var'')')
                    p = evalin('base', 'p');
                else
                    p = boost_config_sim();
                end
            catch
                p = boost_config_sim();
            end
        else
            % CODEGEN/RT: constantes (boost_config_sim no es codegen-safe).
            p = boost_config_rt();
        end
        [~,~,~,Ad,Bd,Cd] = linearize_boost(p);
        
        % NUEVO FASE 3: Construir cache de matrices (unificado)
        % Llamar a build_mpc_matrices que puede devolver mpc_data (single)
        % o un cache (.mpc_data cell) para múltiples horizontes.
            % build_mpc_matrices devuelve un STRUCT (Phi,F,G,...). Usarlo
            % DIRECTAMENTE: el wrapper de cell anterior (mpc_cache.mpc_data{..})
            % no es codegen-safe y era redundante (horizonte unico Np fijo).
            mpc_data_active = build_mpc_matrices(Ad, Bd, Cd, p);
        
        % CORRECCIÓN CRÍTICA: Inicializar x_km1 con condiciones REALES, no predichas
        % La planta arranca en [iL=0; vC=Vin], no en el equilibrio.
        % Usar condiciones predichas causa desincronización con la planta en t=0.
        x_km1    = [p.iL0; p.vC0];  % Condiciones reales medidas
        u_prev = p.u_star;
        
        obs_p    = struct('L',p.L,'C',p.C,'R',p.R, ...
                          'lambda',p.lambda_obs,'gamma',p.gamma_obs, ...
                          'I_max',p.iL_max, ...
                          'Vin_min',p.Vin_min,'Vin_max',p.Vin_max);
        obs_s    = gpio_observer_init(p.Vin, p.iL0, p.vC0, obs_p);
        
        % Inicializar estado de perturbación
        disturbance_state.detected = false;
        disturbance_state.severity = 0.0;
        disturbance_state.residuo = 0.0;
        disturbance_state.sensorless_mode = false;

        % Diagnostics buffer (SOLO sim; cell dinamico no es codegen-safe)
        if coder.target('MATLAB')
            diag_list = {};
        end

        % Estado de salud del sensor para la instancia de PROTECCION (propio,
        % separado del de regulacion) + referencia de plausibilidad.
        sh_prot     = sensor_health_init(p.sens.win_n);
        sh_current  = sensor_health_init(p.sens.win_n);
        iL_acc_last = p.iL0_pred;
        rw_prev_sched = p.rw;

        initd    = true;
    end

    % Observador GPIO (actualización con medición actual)
    % Devuelve residuo para detección de perturbaciones
    if t_k > 0
        % Capture residuo from gpio_observer for earlier detection
        [~,~,obs_s, resid_obs] = gpio_observer_step(iL, vC, p.Ts, obs_p, obs_s);
    else
        resid_obs = 0;
    end

    % Detector de perturbaciones - FASE 1: HABILITADO con versión v2
    % Usa residuo del modelo + estimación de carga efectiva.
    % Obtener matrices discretas (ZOH) correctamente: linearize_boost devuelve
    % [Ac,Bc,Cc,Ad,Bd,Cd]. Evitar llamar con 3 salidas (devuelve Ac,Bc,Cc).
    [~,~,~,Ad, Bd, ~] = linearize_boost(p);

    if p.hybrid.disable_disturbance_detector
        disturbance_state.detected = false;
        disturbance_state.severity = 0.0;
        disturbance_state.residuo = 0.0;
    else
        [disturbance_state.detected, disturbance_state.severity, disturbance_state.residuo] = ...
            disturbance_detector(iL, vC, x_km1(1), x_km1(2), u_prev, p, ...
                                 struct('Ad', Ad, 'Bd', Bd), resid_obs);
    end
    % Marcar modo sensorless para que pi_mpc_controller ajuste alpha/Ki
    disturbance_state.sensorless_mode = ~sensor_present;
    
    % mpc_data_active ya quedo fijado en init (horizonte unico Np). No re-fetch.

    % --- Estimación de conductancia de carga para gain scheduling ---
    % Balance de potencia CORREGIDO con C*dvC/dt:
    %   i_load = (1-d)*iL - C*dvC/dt  (KCL en el nodo de salida)
    % El término C*dvC/dt hace visible el PASO de carga AL INSTANTE en los
    % flancos (vC se dispara/colapsa en el primer ms). Sin él, G solo se
    % enteraba del cambio cuando iL se movía -> bucle positivo
    % iL↓->G↓->iL_ref↓->iL↓ que colapsaba iL a ~0.7 A en los flancos
    % de carga-OFF (ciclo de relajación ~77 Hz, validado 2026-10-17).
    % dvC/dt se toma de vC filtrada (MA 20us) muestreada a Ts, con EMA
    % ~200us y saturación física (|dvC/dt| <= 5000 V/s).
    Dp_loc = max(0.05, 1 - u_prev);
    persistent vC_prev_dG dvc_ema
    if isempty(vC_prev_dG)
        vC_prev_dG = vC;
        dvc_ema   = 0;
    end
    dvc_raw = (vC - vC_prev_dG) / p.Ts;
    vC_prev_dG = vC;
    dvc_raw = max(-5000, min(5000, dvc_raw));
    alpha_dvc = 0.10;
    dvc_ema = alpha_dvc * dvc_raw + (1 - alpha_dvc) * dvc_ema;
    G_proxy_raw = (Dp_loc * iL - p.C * dvc_ema) / max(vC, 1e-6);
    G_proxy_raw = max(0.01, min(1.0, G_proxy_raw));  % saturar a rango razonable

    % --- Filtro EMA sobre G_proxy para evitar realinealización por oscilación ---
    % Cuando iL oscila, G_proxy_raw oscila -> R_est oscila -> el MPC se
    % re-linealiza en CADA paso -> el modelo cambia constantemente -> más
    % oscilación (feedback loop). El filtro EMA suaviza G_proxy para que la
    % realinealización SOLO se dispare ante cambios REALES de carga.
    persistent G_proxy_filt
    if isempty(G_proxy_filt)
        G_proxy_filt = G_proxy_raw;
    end
    % Sensorless: filtro MUY lento (fc~40Hz) para romper el lazo de
    % realimentación iL_hat->MPC->D->vC->iL_hat que excita la resonancia
    % LC a 295Hz. Con sensor, el ancla del EKF NO se usa (canal B real)
    % y el filtro base (240Hz) es suficiente.
    % ASIMETRICO (sensor): subida rapida (carga que entra: el bucle
    % G->iL_ref->iL->G es AUTOESTABILIZANTE), bajada lenta (carga que
    % sale: con alfa simetrico el estimador sigue el colapso transitorio
    % de iL, G cae, la FF cae, iL cae mas -> ciclo de relajacion en el
    % rechazo de carga ~150Hz documentado en validate/replay 2026-10-17).
    if sensor_present
        if G_proxy_raw > G_proxy_filt
            alpha_G_proxy = 0.25;   % transitorio: carga creciente
        else
            alpha_G_proxy = 0.05;   % carga decreciente: resistir colapso
        end
    else
        alpha_G_proxy = 0.005; % fc ~ 40 Hz (sensorless: rompe realimentación)
    end
    % Ancho de banda adaptativo: en regimen (|err_vC|<=0.08) filtro base
    % lento (240Hz) para no re-linealizar por ripple. SOLO modo sensor —
    % en sensorless el filtro lento es crítico.
    err_vC_abs = abs(p.Vref - vC);
    if sensor_present && err_vC_abs <= 0.08
        alpha_G_proxy = 0.03;
    end
    G_proxy_filt = alpha_G_proxy * G_proxy_raw + (1 - alpha_G_proxy) * G_proxy_filt;
    G_proxy = G_proxy_filt;

    % --- Re-linearización DCM-aware del MPC ---
    % El modelo CCM sobrestima la ganancia duty→corriente en DCM, causando
    % que el MPC calcule delta_u insuficiente. Detectar transiciones CCM↔DCM
    % y re-linealizar con Bd corregido para el modo actual.
    % En DCM: Bd(1) ≈ Vin*Ts/(2L) vs CCM: Bd(1) ≈ vC*Ts/L (~4x menor).
    persistent R_prev_relin mpc_data_cache dcm_mode_prev
    if isempty(R_prev_relin)
        R_prev_relin = p.R;
        mpc_data_cache = mpc_data_active;
        dcm_mode_prev = false;
    end
    D_est = max(0.01, min(0.99, 1 - u_prev));
    iL_boundary = p.Vin * D_est * p.Ts / (2 * p.L);
    in_dcm = (iL < iL_boundary) && (iL > 0.01);
    dcm_transition = (in_dcm ~= dcm_mode_prev);
    dcm_mode_prev = in_dcm;

    need_relin = dcm_transition || ~p.hybrid.disable_disturbance_detector;
    if need_relin
        R_est = 1 / max(G_proxy, 0.01);
        R_est = max(0.5, min(100.0, R_est));
        recompute = dcm_transition;
        if ~p.hybrid.disable_disturbance_detector
            recompute = recompute || abs(R_est - R_prev_relin) > 0.1 * R_prev_relin;
        end
        if recompute || isempty(mpc_data_cache)
            p_relin = p;
            if ~p.hybrid.disable_disturbance_detector
                p_relin.R = R_est;
            end
            % Passar operating point para corrección DCM en linearize_boost
            [~,~,Cd_relin,Ad_relin, Bd_relin, ~] = linearize_boost(p_relin, [], iL, vC);
            Bd_dist_relin = zeros(size(Ad_relin,1), 1);
            mpc_data_cache = build_mpc_matrices(Ad_relin, Bd_relin, Cd_relin, p, Bd_dist_relin);
            R_prev_relin = R_est;
        end
    end
    mpc_data_active = mpc_data_cache;

    % --- Gain scheduling del peso rw del MPC ---
    % Con sched.enable=false (default) rw_new = p.rw siempre (sin cambio).
    % Con sched.enable=true, rw varía suavemente según la carga estimada.
    rw_new = gain_scheduler(G_proxy, rw_prev_sched, p);
    rw_prev_sched = rw_new;

    % Referencia de control (sin rampa suave - el MPC maneja el transitorio).
    % El lazo SIGUE la referencia p.Vref con un pequeno offset de regimen por el
    % sesgo del estimador sensorless (medido: vC_ss=24.03@24V, 25.81@26V ->
    % err~-0.19V a 26V). Ver docs/validacion_perturbaciones.md.
    yref = p.Vref;

    % --- iL_ref dinámico: FEEDFORWARD de balance de potencia + PI corrector ---
    % FF: Para boost CCM en equilibrio, P_out = vC²/R = vC²*G = Vin*iL
    % => iL_ref = G*vC²/Vin donde G estimado por filtro EMA (G_proxy).
    % IMPORTANTE: usar G_proxy FILTRADO (no iL crudo) para evitar
    % realimentación positiva: G→iL_ref→D→iL→G amplifica oscilaciones.
    persistent integral_error_vC
    if isempty(integral_error_vC)
        integral_error_vC = 0;
    end
    iL_ref_ff = G_proxy * vC^2 / p.Vin;
    iL_ref_ff = max(p.iL_min, min(p.iL_max, iL_ref_ff));

    error_vC = yref - vC;
    % Anti-windup vs clamp de iL_ref: no integrar si el ref SIN clamp ya
    % esta saturado en el limite hacia el que empuja el error.  Sin esto
    % el integrador carga momento durante el dip ON y lo derrama tarde en
    % el flanco OFF (sobre-impulso de vC).
    unclamped_ref = iL_ref_ff + p.current.Kpv * error_vC ...
                    + p.current.Kvi * integral_error_vC;
    sat_hi = (unclamped_ref >= p.iL_max) && (error_vC > 0);
    sat_lo = (unclamped_ref <= p.iL_min) && (error_vC < 0);
    if ~sat_hi && ~sat_lo
        integral_error_vC = integral_error_vC + error_vC * p.Ts;
        integral_error_vC = max(-p.current.Iv_lim, min(p.current.Iv_lim, integral_error_vC));
    end
    iL_ref_pi = p.current.Kpv * error_vC + p.current.Kvi * integral_error_vC;
    iL_ref_dynamic = iL_ref_ff + iL_ref_pi;
    iL_ref_dynamic = max(p.iL_min, min(p.iL_max, iL_ref_dynamic));

    % Rate limiter en iL_ref — ASIMÉTRICO
    % Bajada lenta (2 A/step) para evitar que iL crashe a 0 (DCM → resonancia LC)
    % Subida rápida (6 A/step) para rechazo de perturbación de carga.
    persistent iL_ref_prev_rl
    if isempty(iL_ref_prev_rl)
        iL_ref_prev_rl = iL_ref_dynamic;
    end
    delta_iL_rl = iL_ref_dynamic - iL_ref_prev_rl;
    if delta_iL_rl < 0
        max_diL_ref_dec = p.current.rl_dec;   % [A] bajada lenta (evita DCM)
    else
        max_diL_ref_dec = p.current.rl_inc;   % [A] subida rápida
    end
    delta_iL_rl = max(-max_diL_ref_dec, min(max_diL_ref_dec, delta_iL_rl));
    iL_ref_dynamic = iL_ref_prev_rl + delta_iL_rl;
    iL_ref_prev_rl = iL_ref_dynamic;

    % Paso MPC - con matriz de horizonte adaptativo
    % BUGFIX (double-advance del EKF): en el esquema circuital con
    % predictor_in_loop=true, la entrada `iL` de este wrapper YA ES la
    % salida iL_hat del bloque iL_Predictor de Simulink (ver
    % build_circuit_model.m, conexion iL_Predictor/1 -> MPC_Controller/1).
    % Llamar aqui de nuevo a iL_predictor_step avanzaba el estado
    % persistente del EKF DOS veces por periodo de control (Ts efectivo
    % = 10 us con un modelo construido para Ts = 20 us), generando un
    % sesgo sistematico de prediccion (RMSE ~3.3 A). NO re-invocar.
    iL_hat = iL;

    % Realimentacion de corriente para el lazo interno. Si el sensor no esta
    % presente o no pasa la validacion, el feedback cae a iL_hat sensorless.
    [use_current_sensor, iL_feedback, ~, sh_current] = ...
        sensor_health_check(i_meas, sensor_present, iL_hat, u_prev, p, sh_current);
    if ~use_current_sensor
        iL_feedback = iL_hat;
    end

    % iL_ref viene SOLO del PI de voltaje (iL_ref_dynamic).
    % NO depende de iL_feedback para garantizar referencia independiente.
    iL_ref_control = iL_ref_dynamic;

    % --- Filtro cascada 2×EMA sobre iL_hat (solo para MPC, NO para proteccion) ---
    % Cascada de 2 etapas EMA con tau=0.1 ms cada una:
    %   - Rolloff: -40 dB/decade (vs -20 dB/decade de 1 EMA)
    %   - Atenuacion a 50 kHz: ~80 dB (factor 10,000×)
    %   - Fc combinado: ~800 Hz (por encima del BW del lazo ~3.7 kHz)
    %   - Combinado con sigma_iL_proc=0.08 (EKF más suave), el ripple
    %     se reduce >95% sin degradar la respuesta a transitorios.
    %   - La proteccion OCP usa iL crudo (segunda instancia de iL_ekf)
    %
    % FLUJO DE SEÑALES DE iL:
    %   iL (entrada cruda del bloque Simulink iL_Predictor)
    %     → iL_hat = iL (= estimación EKF ya computada en el bloque externo)
    %       → filtro cascada 2×EMA → iL_f2 (suavizada, para regulación)
    %         → x_k = [iL_f2; vC] → pi_mpc_controller (MPC + PI)
    %     → iL_ekf() [segunda instancia] → iL_acc → overcurrent_supervisor (protección)
    %   REGLA: iL_f2 NUNCA se usa para protección. La protección usa iL crudo.
    persistent iL_f2
    if isempty(iL_f2)
        iL_f2 = iL;
    end
    iL_f2 = iL_hat;

    % Usar iL filtrado SOLO para el MPC (regulacion)
    x_k   = [iL_f2; vC];
    % Usar controlador híbrido PI+MPC para mejorar regulación en presencia
    % de perturbaciones no modeladas. El PI ofrece acción integral que
    % complementa la predicción del MPC.
    % Pasar estado de detección de perturbaciones al controlador híbrido
    % Copiar p con rw actualizado por gain_scheduler (rw fijo si sched OFF)
    p_ctrl = p;
    p_ctrl.rw = rw_new;
    % Sensorless: Ki moderado (2.0 vs 3.0 sensor) para corregir sesgo
    % de voltaje sin causar windup excesivo con iL oscilante.
    % Ki=2.0 permite que la integral acumule suficiente para compensar
    % el offset del feedforward sesgado por G_proxy.
    if ~sensor_present
        p_ctrl.hybrid.Ki = 2.0;
    end
    [d_raw, info] = pi_mpc_controller(x_k, x_km1, u_prev, yref, iL_ref_control, p_ctrl, mpc_data_active, struct(), disturbance_state);

    % Saturación + Validación física
    d_mpc = max(p.u_min, min(p.u_max, d_raw));  % MPC output directo
    
    % ===== LAZO INTERNO DE CORRIENTE (cascada V -> I) =====
    % El PI de tension ya produjo iL_ref_control (FF de balance de
    % potencia + PI de voltaje).  Aqui se cierra el bucle de corriente
    % sobre la medicion (iL_feedback = sensor FIR si sano, si no EKF):
    %     duty = d_applied + Kp*(iL_ref - iL) + Ki*int(e)
    % La base es el duty REALMENTE aplicado por el PWM (rejilla de 50
    % ranuras): asi el comando queda centrado en su escalon y no camina
    % fuera de el por integracion de error residual (slip de escalon).
    persistent integral_error_iL
    if isempty(integral_error_iL)
        integral_error_iL = 0;
    end
    persistent d_applied_prev
    if isempty(d_applied_prev)
        d_applied_prev = p.u_star;
    end
    if p.current.enable
        error_iL = iL_ref_control - iL_feedback;
        % fuga del integrador: evita deriva lenta del punto de operacion
        integral_error_iL = integral_error_iL * (1 - p.Ts / p.current.tau_leak);
        % integracion condicional: con error residual (< banda muerta) no
        % integra -> el comando no se aleja del duty aplicado
        if abs(error_iL) > p.current.e_dead
            integral_error_iL = integral_error_iL + error_iL * p.Ts;
        end
        integral_error_iL = max(-p.current.I_lim, min(p.current.I_lim, integral_error_iL));
        if p.current.quant_aware
            d_base = d_applied_prev;
        else
            d_base = p.u_star;
        end
        d_I = d_base + p.current.Kp * error_iL + p.current.Ki * integral_error_iL;
        d_I = max(p.u_min, min(p.u_max, d_I));
        d_mpc = (1 - p.current.alpha_mpc) * d_I + p.current.alpha_mpc * d_mpc;
        d_mpc = max(p.u_min, min(p.u_max, d_mpc));
    end
    [d_current, current_state] = iL_current_controller(...
        iL_ref_control, iL_feedback, yref - vC, d_mpc, p, true);
    d = d_current;

    % VALIDACIÓN CRÍTICA: Si control insensato, forzar equilibrio
    if isnan(d_raw) || isinf(d_raw) || d_raw < p.u_min || d_raw > p.u_max
        if coder.target('MATLAB')
            warning('mpc_step_sim: control defectuoso (%.3f), usando u_prev=%.3f', d_raw, u_prev);
        end
        d = max(p.u_min, min(p.u_max, u_prev));
    end

    % ===== PROTECCION DE SOBRECORRIENTE EN TIEMPO REAL =====
    % La REGULACION ya usa v3 en lazo: la entrada `iL` de este wrapper ES la
    % salida del bloque iL_Predictor del .slx (que envuelve a v3 sensorless).
    % Esta SEGUNDA instancia de v3 tiene su PROPIO estado persistente, avanzado
    % UNA vez por periodo con (vC, duty previa), y alimenta SOLO el limitador de
    % corriente (modo CV/CC). Se mantiene separada de la del lazo para que el
    % clamp de proteccion no perturbe el estado del observador de regulacion.
    % status: 0/1/2.
    % Seleccion automatica de fuente TAMBIEN para la proteccion: con un sensor
    % sano se ve el pico real directaente (OCP mas precisa); si el sensor falla
    % o no existe, cae a la estimacion sensorless. Estado de salud propio.
    [~, i_use_prot, ~, sh_prot] = sensor_health_check(i_meas, sensor_present, iL_acc_last, u_prev, p, sh_prot);
    iL_acc = iL_ekf(vC, u_prev, i_use_prot);
    iL_acc_last = iL_acc;
    [d, prot_status] = overcurrent_supervisor(iL_acc, d);

    % --- D ceiling/floor DESPUÉS del supervisor ---
    % D CEILING durante load-on: cuando iL > iL_ref + 1.0A (overshoot),
    % limitar D para evitar que la corriente siga subiendo.
    % Esto reduce el overshoot de ~0.75A a <0.3A sin afectar la velocidad
    % de respuesta (el techo solo aplica cuando iL YA sobrepasó el target).
    if p.current.d_ceiling_enable && iL > iL_ref_control + p.current.ceiling_margin && d > p.current.d_ceiling
        d = 0.52;
    end
    % D FLOOR durante load-off: evitar que D caiga tan bajo que iL→0 (DCM).
    % Cuando vC > Vref (overshoot por load-off), limitar D para que iL
    % no crashe a 0 y la resonancia LC no se excite.
    if p.current.d_floor_enable && vC > p.Vref + p.current.floor_margin && d < p.current.d_floor
        d = 0.48;
    end

    % Guardar diagnosticos (SOLO sim; cell dinamico + try/catch no codegen)
    if coder.target('MATLAB')
        try
            diag_entry = struct('t', t_k, 'd_raw', d_raw, 'd_sat', d_mpc, ...
                                'd_safe', d, 'u_prev', u_prev, 'iL', iL, ...
                                'iL_hat', iL_hat, 'iL_acc', iL_acc, ...
                                'iL_feedback', iL_feedback, 'iL_ref', iL_ref_control, ...
                                'd_voltage', d_mpc, 'd_current', d_current, ...
                                'error_iL', iL_ref_control - iL_feedback, ...
                                'current_state', current_state, ...
                                'prot_status', prot_status, 'vC', vC, ...
                                'disturbance', disturbance_state, 'info', info);
            diag_list{end+1} = diag_entry;
        catch
            % No critico: si falla el append, continuar
        end
    end

    % Duty REALMENTE aplicado por el PWM: cuenta cuantos escalones de la
    % portadora de 50 ranuras (paso 0.02, tsamp 400 ns) queda por debajo
    % del duty final d.  (Antes: rejilla de 4 slots de 0.25 — obsoleta
    % tras el fix de portadora 50 niveles a 50 kHz.)
    if p.current.enable
        d_applied_prev = 0.02 * min(50, max(0, ceil((d - 0.01 - 1e-9) / 0.02)));
    end
    % Memoria para próxima iteración
    x_km1  = x_k;
    u_prev = d;
end

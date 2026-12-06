function d = mpc_step_sim(iL, vC, t_k, i_meas, sensor_present) %#codegen
%MPC_STEP_SIM  Wrapper del L-MPC real para simulación conmutada Simulink.
%
%  Invocado por el bloque MATLAB Function "MPC_Controller" del modelo
%  Boost_Circuit_MPC.slx vía coder.extrinsic. Implementa la secuencia
%  observador GPIO -> rampa de referencia -> mpc_controller -> saturación.
%
%  El estado entre invocaciones (p, mpc_data, observador, x_km1, u_prev)
%  se guarda en variables persistentes de ESTE archivo, garantizando
%  continuidad entre llamadas de Simulink.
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

    % Entradas de sensor opcionales (default: sin sensor -> sensorless).
    if nargin < 4, i_meas = NaN; end
    if nargin < 5, sensor_present = false; end

    if isempty(initd)
        % Preferir el struct 'p' expuesto en el workspace base (run_circuit_sim)
        % para sincronizar los parámetros entre el modelo Simulink y el wrapper.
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
        
        % Construir el cache de matrices MPC
        % build_mpc_matrices devuelve un struct (Phi, F, G, ...); usarlo
        % directamente (horizonte único Np fijo).
            mpc_data_active = build_mpc_matrices(Ad, Bd, Cd, p);
        
        % Inicializar x_km1 con las condiciones REALES de la planta
        % (arranca en [iL=0; vC=Vin], no en el equilibrio).
        x_km1    = [p.iL0; p.vC0];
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

    % Observador GPIO (actualización con medición actual);
    % devuelve el residuo para detección de perturbaciones
    if t_k > 0
        [~,~,obs_s, resid_obs] = gpio_observer_step(iL, vC, p.Ts, obs_p, obs_s);
    else
        resid_obs = 0;
    end

    % Detector de perturbaciones: residuo del modelo + estimación de carga.
    % linearize_boost devuelve [Ac,Bc,Cc,Ad,Bd,Cd]; pedir 5 salidas da
    % las discretas (ZOH).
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
    % Balance de potencia con C*dvC/dt (KCL en el nodo de salida):
    %   i_load = (1-d)*iL - C*dvC/dt
    % El término C*dvC/dt hace visible el paso de carga al instante en los
    % flancos. dvC/dt se toma de vC filtrada, muestreada a Ts, con EMA y
    % saturación física.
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

    % --- Filtro EMA sobre G_proxy para evitar re-linealización por oscilación ---
    % Si G_proxy oscila, R_est oscila y el MPC se re-linealiza en cada paso
    % (más oscilación). El filtro EMA lo suaviza para que la re-linealización
    % solo se dispare ante cambios reales de carga.
    persistent G_proxy_filt
    if isempty(G_proxy_filt)
        G_proxy_filt = G_proxy_raw;
    end
    % Sensorless: filtro lento (fc~40Hz) para romper el lazo
    % iL_hat->MPC->D->vC->iL_hat que excita la resonancia LC.
    % Con sensor el filtro es asimétrico: subida rápida (la carga que entra
    % es autoestabilizante), bajada lenta (resiste el colapso transitorio
    % de iL en la carga que sale).
    if sensor_present
        if G_proxy_raw > G_proxy_filt
            alpha_G_proxy = 0.25;   % transitorio: carga creciente
        else
            alpha_G_proxy = 0.05;   % carga decreciente: resistir colapso
        end
    else
        alpha_G_proxy = 0.005; % fc ~ 40 Hz (sensorless: rompe realimentación)
    end
    % Ancho de banda adaptativo: en régimen (|err_vC|<=0.08) filtro base
    % lento (240Hz) para no re-linealizar por ripple. Solo modo sensor.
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

    % Referencia de control (sin rampa suave; el MPC maneja el transitorio).
    yref = p.Vref;

    % --- iL_ref dinámico: feedforward de balance de potencia + PI corrector ---
    % FF: para boost CCM en equilibrio, P_out = vC²/R = vC²*G = Vin*iL
    % => iL_ref = G*vC²/Vin con G estimado por filtro EMA (G_proxy filtrado,
    % no iL crudo, para evitar realimentación positiva G→iL_ref→D→iL→G).
    persistent integral_error_vC
    if isempty(integral_error_vC)
        integral_error_vC = 0;
    end
    iL_ref_ff = G_proxy * vC^2 / p.Vin;
    iL_ref_ff = max(p.iL_min, min(p.iL_max, iL_ref_ff));

    error_vC = yref - vC;
    % Anti-windup vs clamp de iL_ref: no integrar si el ref sin clamp ya
    % está saturado en el límite hacia el que empuja el error.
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

    % Paso MPC.
    % iL_hat es la salida iL_hat del bloque iL_Predictor de Simulink: NO
    % re-invocar iL_predictor_step aquí (avanzaría el estado persistente del
    % EKF dos veces por periodo de control).
    iL_hat = iL;

    % Realimentación de corriente para el lazo interno. Si el sensor no está
    % presente o no pasa la validación, el feedback cae a iL_hat sensorless.
    [use_current_sensor, iL_feedback, ~, sh_current] = ...
        sensor_health_check(i_meas, sensor_present, iL_hat, u_prev, p, sh_current);
    if ~use_current_sensor
        iL_feedback = iL_hat;
    end

    % iL_ref viene SOLO del PI de voltaje (iL_ref_dynamic).
    % NO depende de iL_feedback para garantizar referencia independiente.
    iL_ref_control = iL_ref_dynamic;

    % --- Filtro cascada 2×EMA sobre iL_hat (solo para MPC, NO para protección) ---
    % 2 etapas EMA con tau=0.1 ms: rolloff -40 dB/decade, Fc combinado
    % ~800 Hz; la protección OCP usa iL crudo.
    %
    % Flujo de señales de iL:
    %   iL (entrada del bloque iL_Predictor)
    %     → iL_hat = iL (estimación EKF del bloque externo)
    %       → filtro cascada 2×EMA → iL_f2 → x_k = [iL_f2; vC] → pi_mpc_controller
    %     → iL_ekf() [segunda instancia] → iL_acc → overcurrent_supervisor
    %   Regla: iL_f2 nunca se usa para protección.
    persistent iL_f2
    if isempty(iL_f2)
        iL_f2 = iL;
    end
    iL_f2 = iL_hat;

    % Usar iL filtrado SOLO para el MPC (regulación)
    x_k   = [iL_f2; vC];
    % Controlador híbrido PI+MPC: el PI aporta acción integral que
    % complementa la predicción del MPC.
    % Pasar estado de detección de perturbaciones al controlador híbrido
    % Copiar p con rw actualizado por gain_scheduler (rw fijo si sched OFF)
    p_ctrl = p;
    p_ctrl.rw = rw_new;
    % Sensorless: Ki moderado (2.0 vs 3.0 con sensor) para corregir el sesgo
    % de voltaje sin causar windup excesivo con iL oscilante.
    if ~sensor_present
        p_ctrl.hybrid.Ki = 2.0;
    end
    [d_raw, info] = pi_mpc_controller(x_k, x_km1, u_prev, yref, iL_ref_control, p_ctrl, mpc_data_active, struct(), disturbance_state);

    % Saturación + Validación física
    d_mpc = max(p.u_min, min(p.u_max, d_raw));  % MPC output directo
    
    % ===== Lazo interno de corriente (cascada V -> I) =====
    % El PI de tensión ya produjo iL_ref_control; aquí se cierra el bucle
    % de corriente sobre iL_feedback (sensor si sano, si no EKF):
    %     duty = d_applied + Kp*(iL_ref - iL) + Ki*int(e)
    % La base es el duty realmente aplicado por el PWM (rejilla de 50
    % ranuras), para que el comando quede centrado en su escalón.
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

    % Validación: si el control es insensato, forzar el equilibrio
    if isnan(d_raw) || isinf(d_raw) || d_raw < p.u_min || d_raw > p.u_max
        if coder.target('MATLAB')
            warning('mpc_step_sim: control defectuoso (%.3f), usando u_prev=%.3f', d_raw, u_prev);
        end
        d = max(p.u_min, min(p.u_max, u_prev));
    end

    % ===== Protección de sobrecorriente en tiempo real =====
    % Segunda instancia de v3 con su propio estado persistente, avanzada una
    % vez por periodo y alimentando solo el limitador de corriente (modo
    % CV/CC). Se mantiene separada de la del lazo para que el clamp de
    % protección no perturbe el estado del observador de regulación.
    % status: 0/1/2.
    % La selección automática de fuente también aplica a la protección:
    % con un sensor sano se ve el pico real; si falla o no existe, cae a
    % la estimación sensorless. Estado de salud propio.
    [~, i_use_prot, ~, sh_prot] = sensor_health_check(i_meas, sensor_present, iL_acc_last, u_prev, p, sh_prot);
    iL_acc = iL_ekf(vC, u_prev, i_use_prot);
    iL_acc_last = iL_acc;
    [d, prot_status] = overcurrent_supervisor(iL_acc, d);

    % --- D ceiling/floor después del supervisor ---
    % D ceiling durante load-on: cuando iL > iL_ref + margen, limitar D
    % para evitar que la corriente siga subiendo.
    if p.current.d_ceiling_enable && iL > iL_ref_control + p.current.ceiling_margin && d > p.current.d_ceiling
        d = 0.52;
    end
    % D floor durante load-off: evitar que D caiga tan bajo que iL→0 (DCM)
    % y se excite la resonancia LC.
    if p.current.d_floor_enable && vC > p.Vref + p.current.floor_margin && d < p.current.d_floor
        d = 0.48;
    end

    % Guardar diagnósticos (solo sim; cell dinámico + try/catch no codegen)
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
            % No crítico: si falla el append, continuar
        end
    end

    % Duty realmente aplicado por el PWM: cuenta cuántos escalones de la
    % portadora de 50 ranuras (paso 0.02) queda por debajo del duty final d.
    if p.current.enable
        d_applied_prev = 0.02 * min(50, max(0, ceil((d - 0.01 - 1e-9) / 0.02)));
    end
    % Memoria para próxima iteración
    x_km1  = x_k;
    u_prev = d;
end

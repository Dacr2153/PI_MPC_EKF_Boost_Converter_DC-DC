function [u_k, info] = pi_mpc_controller(x_k, x_km1, u_prev, y_ref, iL_ref, p, mpc_data, ki_state, disturbance_state) %#codegen
%PI_MPC_CONTROLLER  Controlador PI + MPC (modo MPC-DIRECTO) para boost.
%  Version extendida con lectura de ganancias desde `p.hybrid` y diagnosticos.
%
%  ARQUITECTURA: modo MPC-DIRECTO con control dual (voltaje + corriente).
%  El PI externo sobre vC produce u_PI; el MPC resuelve el QP de caja
%  prediciendo ambas salidas (iL, vC) con el modelo aumentado.
%  iL_ref se calcula dinámicamente desde el PI de voltaje.

    % Parámetros del PI (desde p.hybrid)
    Kp = p.hybrid.Kp;
    Ki = p.hybrid.Ki;
    Kd = p.hybrid.Kd;

    % Persistentes para detección de saturación y bloqueo temporal del MPC
    persistent integral_error error_km1 iter_count sat_count mpc_disable_until mpc_boost_cd mpc_boost_delta emergency_cd emergency_limit;
    if isempty(integral_error)
        integral_error = 0;
        error_km1 = y_ref - x_k(2);
        iter_count = 0;
        sat_count = 0;
        mpc_disable_until = 0;
        mpc_boost_cd = 0;
        mpc_boost_delta = 0;
        emergency_cd = 0;
        emergency_limit = p.u_min;
    end
    iter_count = iter_count + 1;

    y_k = x_k(2);
    error_k = y_ref - y_k;

    derror_dt = (error_k - error_km1) / p.Ts;
    delta_error = derror_dt * p.Ts;
    error_km1 = error_k;

    I_lim = p.hybrid.I_limit;

    cand_integral = integral_error + error_k * p.Ts;
    cand_integral = max(-I_lim, min(I_lim, cand_integral));
    u_PI_cand = p.u_star + Kp * error_k + Ki * cand_integral + Kd * delta_error;
    if (u_PI_cand > p.u_max && error_k > 0)
    elseif (u_PI_cand < p.u_min && error_k < 0)
    else
        integral_error = cand_integral;
    end

    % ===== CONTROLADOR PI =====
    sev = disturbance_state.severity;
    max_scale = 1.0;
    scale = min(max_scale, 1 + 2 * sev);
    Kp_loc = Kp * scale;
    Ki_loc = Ki * scale;
    Kd_loc = Kd * max(0.5, scale);

    ff_gain = p.hybrid.ff_gain;
    D_eq = max(0.01, min(0.99, p.u_star));
    dv_dD = p.Vin / (1 - D_eq)^2;
    raw_u_ff = - (y_k - y_ref) / dv_dD;
    u_ff = ff_gain * raw_u_ff;
    u_ff = u_ff * min(1, 1 + disturbance_state.severity);
    u_ff = max(-0.2, min(0.2, u_ff));

    u_PI = p.u_star + Kp_loc * error_k + Ki_loc * integral_error + Kd_loc * delta_error + u_ff;
    u_PI = max(p.u_min, min(p.u_max, u_PI));

    % --- Acción predictiva de emergencia ---
    if p.hybrid.enable_predictive_emergency
        if isempty(emergency_cd), emergency_cd = 0; end
        if isempty(emergency_limit), emergency_limit = p.u_min; end

        dvC_dt_pred = ((1 - u_prev) * x_k(1) - x_k(2) / p.R) / p.C;
        vC_pred = x_k(2) + p.Ts * dvC_dt_pred;
        resid_obs_val = disturbance_state.residuo;
        sev_val = disturbance_state.severity;

        predictive_margin = 0.15;
        can_trigger = (vC_pred > p.Vref + predictive_margin) && (dvC_dt_pred > 0) && (sev_val > 0.50);
        if can_trigger && emergency_cd == 0
            drop = min(0.03, 0.5 * p.hybrid.final_delta_max);
            emergency_limit = max(p.u_min, u_prev - drop);
            emergency_cd = max(1, ceil(0.002 / p.Ts));
            integral_error = integral_error * p.hybrid.emerg_int_keep;
        end

        if emergency_cd > 0
            u_PI = min(u_PI, emergency_limit);
            emergency_cd = emergency_cd - 1;
        end
    end

    % Inicializar info con todos los campos posibles
    info = struct();
    info.status = 'unknown';
    info.mpc_skip_reason = '';
    info.u_PI = 0;
    info.u_MPC = 0;
    info.delta_u_mpc = 0;
    info.error = 0;
    info.integral_error = 0;
    info.norm_f_k = 0;
    info.condH = 0;
    info.saturation_reset = false;
    info.disturbance_severity = 0;
    info.mpc_solver_fail = false;

    if iter_count < mpc_disable_until
        u_k = u_PI;
        info.u_PI = u_PI;
        info.status = 'mpc_forced_off';
        return;
    end

    % ===== CONTROLADOR MPC (OPCIONAL SI ERROR SIGNIFICATIVO) =====
    if true % MPC siempre activo — amortigua resonancia LC en régimen
        e_iL = x_k(1) - iL_ref;           % error de corriente: iL - iL_ref
        e_vC = x_k(2) - y_ref;            % error de voltaje: vC - Vref
        xi_k = [e_iL; e_vC];              % [e_iL; e_vC] (2×1) — error de tracking
        abs_e_iL = abs(e_iL);

        if x_k(1) < 0.5 && e_iL < -2.0
            u_k = min(p.u_max, u_prev + 0.10);
            info.u_PI = u_PI;
            info.u_MPC = 0;
            info.delta_u_mpc = 0.10;
            info.error = error_k;
            info.status = 'dcm_bootstrap';
            return;
        end

        Nc = mpc_data.Nc;
        H = full(mpc_data.phi_phi) + p.rw * eye(Nc);
        reg = 1e-6 * max(trace(H)/Nc, 1.0);
        H = H + reg * eye(Nc);
        H = (H + H') / 2;
        f_k = mpc_data.phi_F * xi_k;

        norm_fk = norm(f_k);
        if norm_fk > 1e6 || any(isnan(f_k))
            info.mpc_skip_reason = 'f_k_bad';
            u_k = u_PI;
            info.status = 'mpc_skipped';
            info.norm_f_k = norm_fk;
            return;
        end

        condH = cond(H);
        if ~isfinite(condH) || condH > 1e8
            info.mpc_skip_reason = 'H_illconditioned';
            u_k = u_PI;
            info.status = 'mpc_skipped_cond';
            info.condH = condH;
            return;
        end

        delta_max = p.hybrid.delta_max;

        if disturbance_state.detected
            sev_boost = disturbance_state.severity;
            min_sev = p.hybrid.disturbance_boost_min_severity;
            if sev_boost >= min_sev
                if mpc_boost_cd <= 0
                    mpc_boost_cd = max(1, ceil(0.0002 / p.Ts));
                    mpc_boost_delta = min(0.25, 0.5 * p.hybrid.final_delta_max + 0.2);
                end
            end
        end
        if mpc_boost_cd > 0
            delta_max = max(delta_max, mpc_boost_delta);
            mpc_boost_cd = mpc_boost_cd - 1;
        end
        if disturbance_state.detected
            sev_boost = disturbance_state.severity;
            min_sev = p.hybrid.disturbance_boost_min_severity;
            if sev_boost > min_sev
                boost_factor = 1 + 4.0 * sev_boost;
                delta_max = min(0.4, delta_max * boost_factor);
            end
        end

        lb = -delta_max * ones(Nc, 1);
        ub =  delta_max * ones(Nc, 1);
        lb(1) = max(lb(1), p.u_min - u_prev);
        ub(1) = min(ub(1), p.u_max - u_prev);

        dU = qp_cd_box(H, f_k, lb, ub);
        if any(~isfinite(dU))
            info.mpc_solver_fail = true;
            u_k = u_PI;
            info.status = 'qp_fail';
            return;
        end
        delta_u_mpc = dU(1);
        u_MPC = max(p.u_min, min(p.u_max, u_prev + delta_u_mpc));

        delta_threshold = max(0.08, 2.0 * delta_max);
        if abs(delta_u_mpc) > delta_threshold
            info.mpc_skip_reason = 'delta_too_large';
            u_k = u_PI;
            info.status = 'mpc_skipped_delta';
            info.delta_u_mpc = delta_u_mpc;
            info.u_MPC = u_MPC;
            return;
        end

        % Alpha adaptativo: MPC tiene más authority durante transitorios
        % de corriente, PI domina en régimen para estabilidad de voltaje.
        % Sensorless: cap a 0.60 — suficiente autoridad MPC para rastrear
        % iL con el EKF sesgado, pero no tanto como para excitar resonancia.
        is_sensorless = isfield(disturbance_state, 'sensorless_mode') && disturbance_state.sensorless_mode;
        alpha_base = 0.15;
        if is_sensorless, alpha_base = 0.12; end
        if e_iL < -2.0
            alpha = 0.85;
        elseif e_iL < -1.0
            alpha = 0.65;
        elseif e_iL > 2.0
            alpha = 0.85;
        elseif e_iL > 1.0
            alpha = 0.65;
        elseif abs(error_k) > 0.5
            alpha = 0.50;
        elseif abs(error_k) > 0.12
            alpha = 0.40;
        else
            alpha = alpha_base;
        end
        % Sensorless: limitar alpha para no excitar resonancia LC
        if is_sensorless
            alpha = min(alpha, 0.60);
        end

        sev = disturbance_state.severity;
        if sev > 0
            alpha = max(alpha, min(0.95, 0.25 + 0.7 * sev));
        end
        info.disturbance_severity = sev;

        u_k = (1 - alpha) * u_PI + alpha * u_MPC;

        final_max = p.hybrid.final_delta_max;
        delta_final = u_k - u_prev;
        if delta_final > final_max, delta_final = final_max; end
        if delta_final < -final_max, delta_final = -final_max; end
        u_k = u_prev + delta_final;

        info.u_PI = u_PI;
        info.u_MPC = u_MPC;
        info.delta_u_mpc = delta_u_mpc;
        info.error = error_k;
        info.integral_error = integral_error;
        info.norm_f_k = norm_fk;
        info.condH = condH;
        info.status = 'pi_mpc_ok';
    end

    u_k = max(p.u_min, min(p.u_max, u_k));

    if u_k >= p.u_max - 1e-9 || u_k <= p.u_min + 1e-9
        sat_count = sat_count + 1;
    else
        sat_count = max(0, sat_count - 1);
    end
    sat_threshold = max(6, round(0.005 / p.Ts));
    if sat_count >= sat_threshold
        integral_error = integral_error * p.hybrid.sat_int_keep;
        info.saturation_reset = true;
        info.status = 'saturation_reset';
    end

    ki_state = struct('integral_error', integral_error, 'error_km1', error_km1);

end

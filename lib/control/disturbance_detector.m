function [disturbance_detected, severity, residuo, R_eff, Load_magnitude] = disturbance_detector(iL, vC, iL_prev, vC_prev, u_prev, p, ekf, residuo_obs) %#codegen
%DISTURBANCE_DETECTOR  Detección robusta de perturbaciones no modeladas.
%
%  Compara la evolución del sistema real vs predicción del modelo lineal.
%  Si la divergencia excede umbrales, declara perturbación activa.
%
%  ENTRADAS:
%    iL, vC        — mediciones actuales (Ts anterior)
%    iL_prev, vC_prev — mediciones hace 1 período
%    u_prev        — duty aplicado hace 1 período
%    p             — struct de boost_config_sim
%    ekf           — struct EKF (contiene Ad, Bd, x actual, etc.)
%    residuo_obs   — residuo del observador GPIO (0 si no disponible)
%
%  SALIDAS:
%    disturbance_detected  — logical: true si hay perturbación
%    severity              — double [0,1]: magnitud relativa
%    residuo               — double: |vC_real - vC_predicha| en volts
%    R_eff                 — resistencia efectiva estimada
%    Load_magnitude        — magnitud de carga normalizada [0,1]

    % --- 1. Recuperar matrices del modelo lineal ----
    if isempty(ekf.Ad)
        [~,~,~,Ad, Bd, ~] = linearize_boost(p);
    else
        Ad = ekf.Ad;
        Bd = ekf.Bd;
    end

    % --- 2. Predicción del modelo lineal (1 paso) ----
    x_prev = [iL_prev; vC_prev];
    x_pred = Ad * x_prev + Bd * u_prev;
    vC_pred = x_pred(2);
    iL_pred = x_pred(1);

    % --- 3. Residuo y métricas auxiliares ----
    residuo_vC = abs(vC - vC_pred);
    residuo = residuo_vC;

    % --- 3b. Residuo del observador GPIO (si disponible) ----
    if residuo_obs ~= 0
        resid_from_obs = abs(residuo_obs) * p.Ts;
        residuo = max(residuo, resid_from_obs);
    end

    % Tasa de cambio de vC
    dvV = vC - vC_prev;
    abs_dvV = abs(dvV);

    % Estimación de resistencia efectiva y magnitud de carga
    tiny = 1e-6;
    if iL > tiny
        Dp_loc = max(0.05, 1 - u_prev);
        R_eff = vC / (Dp_loc * iL + tiny);
    else
        R_eff = p.R;
    end
    if R_eff < 0.5 * p.R || R_eff > 3 * p.R
        R_eff = p.R;
    end
    load_ratio = p.R / R_eff;
    Load_magnitude = max(0, min(1.0, load_ratio - 1));

    % --- 4. Umbrales adaptativos ----
    error_vC = abs(vC - p.Vref);

    if error_vC > 2.0
        umbral = 0.25; umbral_dvV = 0.020; alpha_smooth_default = 0.5;
    elseif error_vC > 1.0
        umbral = 0.12; umbral_dvV = 0.012; alpha_smooth_default = 0.65;
    elseif error_vC > 0.5
        umbral = 0.07; umbral_dvV = 0.008; alpha_smooth_default = 0.75;
    else
        umbral = p.hybrid.det_umbral_near;
        umbral_dvV = p.hybrid.det_dvv_near;
        alpha_smooth_default = 0.25;
    end

    % --- 5. Criterios de detección ----
    criterion_residuo = (residuo_vC > umbral);
    criterion_dv      = (abs_dvV > umbral_dvV);
    criterion_load    = (Load_magnitude > 0.15);
    criterion_obs = false; severity_obs = 0.0;
    if residuo_obs ~= 0 && p.hybrid.obs_dv_trigger_enable
        thr_obs = p.hybrid.obs_dv_threshold;
        if residuo_obs > thr_obs
            criterion_obs = true;
            severity_obs = min(1.0, residuo_obs / (2 * max(1, thr_obs)));
        end
    end
    disturbance_detected = criterion_residuo || criterion_dv || criterion_load || criterion_obs;

    % --- 6. Cálculo de severidad combinada (0..1) ----
    if residuo <= umbral
        severity_from_residuo = 0;
    else
        severity_from_residuo = min(1.0, (residuo - umbral) / 0.3);
    end
    if abs_dvV <= umbral_dvV
        sev_dv = 0;
    else
        sev_dv = min(1.0, (abs_dvV - umbral_dvV) / (10 * umbral_dvV));
    end
    sev_load = Load_magnitude;

    severity_raw = max([severity_from_residuo, sev_dv, sev_load, severity_obs]);

    persistent severity_prev last_print_time
    if isempty(severity_prev), severity_prev = 0.0; end
    if disturbance_detected && severity_prev < 0.2
        alpha_smooth = 0.12;
    elseif ~disturbance_detected && severity_prev > 0.2
        alpha_smooth = 0.9;
    else
        alpha_smooth = alpha_smooth_default;
    end
    severity = alpha_smooth * severity_raw + (1 - alpha_smooth) * severity_prev;
    severity = max(0, min(1, severity));
    severity_prev = severity;

    % --- 7. Debug opcional (solo MATLAB, se elimina en codegen RT) ----
    if coder.target('MATLAB')
        debug_on = p.hybrid.debug_disturbance;
        if debug_on
            fn = which('disturbance_detector');
            if isempty(last_print_time) || (now - last_print_time) * 24*3600 > 0.2
                fprintf('[disturbance_detector] file=%s residuo_vC=%.6f V vC=%.6f vC_pred=%.6f dvV=%.6g\n', fn, residuo_vC, vC, vC_pred, dvV);
                last_print_time = now;
            end
        end
    end

end

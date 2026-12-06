function [d_cmd, state] = iL_current_controller(iL_ref, iL_fb, v_error, d_voltage, p, enable) %#codegen
%IL_CURRENT_CONTROLLER  Safety limiter (NO tracking).
%
%  El MPC con Cc=[1,0;0,1] ya controla AMBAS salidas (vC e iL).
%  Este controller solo reduce duty si iL excede iL_safety_limit.
%  En operacion normal (iL < iL_safety_limit), retorna d_voltage sin cambios.
%
%  Entradas:
%      iL_ref   referencia de corriente [A] (solo para diagnostico)
%      iL_fb    corriente medida/estimada [A] (sensor o iL_hat)
%      v_error  error de tension Vref - vC [V] (no usado)
%      d_voltage duty del lazo de voltaje (MPC+PI)
%      p        parametros
%      enable   habilitar controlador (true/false)
%
%  Salidas:
%      d_cmd    duty (igual a d_voltage en operacion normal)
%      state    struct con diagnosticos

    current = p.hybrid.current;
    d_cmd = d_voltage;
    state = struct('enabled', false, 'iL_ref', iL_ref, 'iL_fb', iL_fb, ...
                   'error', iL_ref - iL_fb, 'delta_d', 0.0);

    if ~enable || ~current.enable || ~isfinite(iL_fb)
        return;
    end

    % Safety limiter: reducir duty SOLO si iL > iL_safety_limit
    iL_safety = p.hybrid.inner.iL_safety_limit;
    if iL_fb > iL_safety
        % Reducir duty proporcionalmente al exceso
        excess = iL_fb - iL_safety;
        delta_d = -min(current.delta_max, current.Kp * excess);
        d_cmd = max(p.u_min, min(p.u_max, d_voltage + delta_d));
    end

    state.enabled = true;
    state.delta_d = d_cmd - d_voltage;
end

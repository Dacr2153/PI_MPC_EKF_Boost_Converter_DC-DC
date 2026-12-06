function [I_dc_hat, Vin_hat, obs_state, residuo_vC] = gpio_observer_step(iL, vC, Ts, params, obs_state) %#codegen
%GPIO_OBSERVER_STEP  Paso de actualización del observador GPIO.
%
%  [I_dc_hat, Vin_hat, obs_state, residuo_vC] = gpio_observer_step(iL, vC, Ts, params, obs_state)
%
%  ENTRADAS:
%    iL        — corriente del inductor [A]
%    vC        — tensión del capacitor [V]
%    Ts        — periodo de muestreo [s]
%    params    — struct con .L, .C, .R, .lambda, .gamma, .I_max, .Vin_min, .Vin_max
%    obs_state — struct de gpio_observer_init o paso previo
%
%  SALIDAS:
%    I_dc_hat   — corriente de carga estimada [A]
%    Vin_hat    — tensión de entrada estimada [V]
%    obs_state  — estado actualizado
%    residuo_vC — residuo para detección de perturbaciones

    % Derivadas discretas aproximadas
    dvC_dt = (vC - obs_state.vC_prev) / Ts;
    diL_dt = (iL - obs_state.iL_prev) / Ts;

    % Limitar derivadas para robustez numérica
    dvC_max = 1e6;
    diL_max = 1e6;
    dvC_dt = max(-dvC_max, min(dvC_max, dvC_dt));
    diL_dt = max(-diL_max, min(diL_max, diL_dt));

    % Observador de corriente de carga
    obs_state.beta = obs_state.beta - params.lambda * params.C * dvC_dt * Ts;
    I_dc_hat = obs_state.beta - params.lambda * params.C * vC;
    I_dc_hat = max(0, min(params.I_max, I_dc_hat));

    % Observador de tensión de entrada
    obs_state.alpha = obs_state.alpha - params.gamma * params.L * diL_dt * Ts;
    Vin_hat = obs_state.alpha - params.gamma * params.L * iL;
    Vin_hat = max(params.Vin_min, min(params.Vin_max, Vin_hat));

    % Actualizar estados previos
    obs_state.vC_prev  = vC;
    obs_state.iL_prev  = iL;
    obs_state.I_dc_hat = I_dc_hat;
    obs_state.Vin_hat  = Vin_hat;

    % Residuo para detección de perturbaciones
    d_prev = obs_state.d_prev;
    Dp = 1 - d_prev;
    dvC_dt_expected = (Dp * iL - vC / params.R) / params.C;
    residuo_vC = abs(dvC_dt - dvC_dt_expected);
    obs_state.residuo_vC = residuo_vC;

end

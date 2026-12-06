function obs_state = gpio_observer_init(Vin_nom, iL_init, vC_init, params) %#codegen
%GPIO_OBSERVER_INIT  Inicializa el estado del observador GPIO.
%
%  obs_state = gpio_observer_init(Vin_nom, iL_init, vC_init, params)
%
%  ENTRADAS:
%    Vin_nom  — tensión de entrada nominal [V]
%    iL_init  — corriente inicial del inductor [A]
%    vC_init  — tensión inicial del capacitor [V]
%    params   — struct con .R, .lambda, .gamma, .C, .L
%
%  SALIDA:
%    obs_state — struct con estados internos del observador

    I_dc_init = vC_init / params.R;

    obs_state.vC_prev    = vC_init;
    obs_state.iL_prev    = iL_init;
    obs_state.beta       = I_dc_init + params.lambda * params.C * vC_init;
    obs_state.alpha      = Vin_nom   + params.gamma  * params.L * iL_init;
    obs_state.I_dc_hat   = I_dc_init;
    obs_state.Vin_hat    = Vin_nom;
    obs_state.d_prev     = 0.5;
    obs_state.residuo_vC = 0.0;

end

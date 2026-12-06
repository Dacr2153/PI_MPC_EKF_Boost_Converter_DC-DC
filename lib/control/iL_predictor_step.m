function iL_hat = iL_predictor_step(vC_meas, d_prev, i_meas, sensor_present) %#codegen
%IL_PREDICTOR_STEP  Estimador de iL con selección automática de fuente.
%
%  Punto de entrada del bloque "iL_Predictor" del modelo Simulink. Estima la
%  corriente promediada del inductor y decide en línea su fuente:
%
%    - Si hay un sensor de corriente cableado (sensor_present) y su lectura
%      pasa la validación de salud (sensor_health_check) -> se usa la medida
%      (canal B del EKF v3: [vC; i_in], carga plenamente observable).
%    - Si no hay sensor, no está presente, o la validación falla -> se cae
%      a la predicción sensorless (canal A del EKF v3: solo vC).
%
%  Así el mismo código opera en ambos estados (con y sin sensor) sin cambios
%  de configuración.
%
%  Compatibilidad: las entradas 3 y 4 son opcionales. Llamado con 2
%  argumentos el comportamiento es idéntico (sensor_present=false ->
%  i_use=NaN -> EKF en modo solo-vC).
%
%  Entradas:
%    vC_meas         tensión de salida medida [V]
%    d_prev          duty del periodo anterior [-]
%    i_meas          (opcional) lectura del sensor de corriente [A] (NaN si no hay)
%    sensor_present  (opcional) flag de hardware: sensor cableado (default false)
%  Salida:
%    iL_hat   estimación de la corriente del inductor [A]
%
%  Reinicio:  clear iL_predictor_step iL_ekf sensor_health_check

    if nargin < 3, i_meas = NaN; end
    if nargin < 4, sensor_present = false; end

    p = boost_rt_constants();

    persistent sh iL_last
    if isempty(sh)
        sh = sensor_health_init(p.sens.win_n);
        iL_last = p.iL0_pred;   % referencia inicial de plausibilidad
    end

    % Referencia de plausibilidad del sensor = última estimación de iL (un
    % paso de retraso). Evita re-invocar el EKF, que avanzaría su estado
    % dos veces por periodo.
    [~, i_use, ~, sh] = sensor_health_check(i_meas, sensor_present, iL_last, d_prev, p, sh);

    iL_hat  = iL_ekf(vC_meas, d_prev, i_use);
    iL_last = iL_hat;
end

function iL_hat = iL_predictor_step(vC_meas, d_prev, i_meas, sensor_present) %#codegen
%IL_PREDICTOR_STEP  Estimador de iL con SELECCION AUTOMATICA de fuente.
%
%  Punto de entrada del bloque "iL_Predictor" del modelo Simulink. Estima la
%  corriente promediada del inductor y decide EN LINEA su fuente:
%
%    - Si hay un sensor de corriente cableado (sensor_present) y su lectura
%      PASA la validacion de salud (sensor_health_check) -> se usa la MEDIDA
%      (canal B del EKF v3: [vC; i_in], carga plenamente observable).
%    - Si no hay sensor, no esta presente, o la validacion FALLA -> se cae de
%      forma SEGURA a la PREDICCION sensorless (canal A del EKF v3: solo vC).
%
%  Asi el mismo codigo opera en AMBOS estados (con y sin sensor) sin cambios de
%  configuracion ni intervencion.
%
%  COMPATIBILIDAD: las entradas 3 y 4 son OPCIONALES. Llamado con 2 argumentos
%  (como el .slx sensorless historico) el comportamiento es BIT-A-BIT identico
%  al anterior (sensor_present=false -> i_use=NaN -> EKF en modo solo-vC).
%
%  Entradas:
%    vC_meas         tension de salida medida [V]
%    d_prev          duty del periodo anterior [-]
%    i_meas          (opcional) lectura del sensor de corriente [A] (NaN si no hay)
%    sensor_present  (opcional) flag de hardware: sensor cableado (default false)
%  Salida:
%    iL_hat   estimacion de la corriente del inductor [A]
%
%  Reinicio:  clear iL_predictor_step iL_ekf sensor_health_check
%  Autor: EsquemaCircuitalPredictivo — Universidad Distrital FJC, 2026

    if nargin < 3, i_meas = NaN; end
    if nargin < 4, sensor_present = false; end

    p = boost_rt_constants();

    persistent sh iL_last
    if isempty(sh)
        sh = sensor_health_init(p.sens.win_n);
        iL_last = p.iL0_pred;   % referencia inicial de plausibilidad
    end

    % Referencia de plausibilidad del sensor = ultima estimacion de iL (un paso
    % de retraso). Evita re-invocar el EKF (que avanzaria su estado dos veces por
    % periodo -> bug de doble-avance) y mantiene v3 con su firma codegen-limpia.
    [~, i_use, ~, sh] = sensor_health_check(i_meas, sensor_present, iL_last, d_prev, p, sh);

    iL_hat  = iL_ekf(vC_meas, d_prev, i_use);
    iL_last = iL_hat;
end

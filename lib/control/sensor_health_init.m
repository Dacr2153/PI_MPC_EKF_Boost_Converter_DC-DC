function st = sensor_health_init(N) %#codegen
%SENSOR_HEALTH_INIT  Estado inicial (tamano fijo) para sensor_health_check.
%
%  N debe ser una CONSTANTE en tiempo de compilacion (p.sens.win_n) para que
%  el generador de codigo fije el tamano de los buffers. Modo inicial = false
%  (prediccion): el sistema arranca SIEMPRE en sensorless y solo adopta el
%  sensor tras n_confirm muestras sanas consecutivas -> arranque seguro.
%
%  Autor: EsquemaCircuitalPredictivo — Universidad Distrital FJC, 2026
    st = struct( ...
        'buf',      zeros(1, N), ...   % ventana de lecturas del sensor [A]
        'pbuf',     zeros(1, N), ...   % ventana de la prediccion iL del EKF [A]
        'idx',      0, ...             % indice del ring buffer
        'count',    0, ...             % muestras acumuladas (hasta N)
        'good_cnt', 0, ...             % muestras sanas consecutivas
        'bad_cnt',  0, ...             % muestras malas consecutivas
        'mode',     false);            % latch: true=usando sensor, false=prediccion
end

function [use_meas, i_use, health, st] = sensor_health_check(i_meas, sensor_present, iL_pred, d_prev, p, st) %#codegen
%SENSOR_HEALTH_CHECK  Validacion explicita de un sensor de corriente y seleccion
%                     segura de la fuente de iL (medida vs. prediccion EKF).
%
%  Decide, en tiempo real y de forma NO ambigua, si la lectura de un sensor de
%  corriente (shunt de entrada: en un boost i_in == iL) es CONFIABLE. Si lo es
%  -> se usa la MEDIDA (canal B del EKF v3, carga plenamente observable). Si el
%  sensor no existe, no esta presente, o FALLA cualquier chequeo de salud -> se
%  cae de forma SEGURA a la PREDICCION sensorless (canal A, solo vC).
%
%  DISENO (por que asi):
%    - Estado ENTRA y SALE por `st` (sin persistent interno): cada punto de
%      llamada (lazo de regulacion y lazo de proteccion) mantiene su PROPIO `st`,
%      evitando el bug de "doble-avance" del buffer que tendria un persistent
%      compartido llamado dos veces por periodo (misma leccion que las dos
%      instancias separadas del EKF v3).
%    - FALLBACK SEGURO: ante cualquier duda -> prediccion. Adopcion LENTA del
%      sensor (n_confirm), abandono RAPIDO (n_drop) -> nunca se queda "colgado"
%      de un sensor que empieza a mentir.
%    - Compatibilidad exacta: con sensor_present=false el resultado es
%      use_meas=false, i_use=NaN desde la PRIMERA muestra -> comportamiento
%      identico al sensorless actual (el EKF recibe NaN como hoy).
%    - Codegen-safe: sin try/catch, sin evalin, arrays de tamano FIJO.
%
%  ENTRADAS:
%    i_meas          lectura del sensor de corriente [A] (NaN si no hay sensor)
%    sensor_present  flag de hardware: hay un sensor cableado (logical)
%    iL_pred         prediccion actual de iL del EKF [A] (plausibilidad + deteccion
%                    de "pegado": si la prediccion se mueve, el sensor esta plano
%                    y ademas discrepan > stuck_resid_min (0.5 A) -> stuck)
%    d_prev          duty previo [-] (retenido por compatibilidad de firma)
%    p               parametros (usa el sub-struct p.sens.*)
%    st              estado (usar sensor_health_init() en la primera llamada)
%
%  SALIDAS:
%    use_meas   logical: true -> usar i_meas; false -> usar prediccion
%    i_use      i_meas si use_meas; NaN si no (lo que se pasa al 3er arg de v3)
%    health     struct de diagnostico (flags de cada chequeo + contadores)
%    st         estado actualizado (realimentar en la proxima llamada)
%
%  Autor: EsquemaCircuitalPredictivo — Universidad Distrital FJC, 2026

    s = p.sens;

    % --- Master switch: si la deteccion esta deshabilitada -> sensorless puro ---
    if ~s.enable
        st.mode = false; st.good_cnt = 0; st.bad_cnt = 0;
        use_meas = false; i_use = NaN;
        health = pack_health(false, false, false, true, false, st);
        return;
    end

    % --- Chequeo 1: presencia y finitud ---
    present = sensor_present && isfinite(i_meas);

    % --- Chequeo 2: rango fisico ---
    in_range = present && (i_meas >= s.i_min) && (i_meas <= s.i_max);

    % --- Chequeo 3: plausibilidad contra el modelo (EKF) ---
    plausible = present && isfinite(iL_pred) && (abs(i_meas - iL_pred) <= s.max_resid);

    % --- Actualizar ventanas deslizantes (tamano fijo, ring buffer) ---
    %  buf  = lecturas del sensor;  pbuf = prediccion del EKF (referencia de "la
    %  corriente REAL se esta moviendo"). d_prev queda para compatibilidad de firma.
    N = size(st.buf, 2);
    st.idx = st.idx + 1; if st.idx > N, st.idx = 1; end
    prev = st.buf(mod(st.idx-2, N) + 1);
    if present
        st.buf(st.idx) = i_meas;
    else
        st.buf(st.idx) = prev;                 % repetir ultimo valido
    end
    if isfinite(iL_pred)
        st.pbuf(st.idx) = iL_pred;
    else
        st.pbuf(st.idx) = st.pbuf(mod(st.idx-2, N) + 1);
    end
    if st.count < N, st.count = st.count + 1; end

    % --- Chequeo 4: sensor "pegado"/muerto ---
    % Un sensor muerto entrega una lectura ~PLANA aunque la corriente REAL cambie.
    % Discriminador correcto: la PREDICCION del EKF se mueve (la corriente real
    % cambia) PERO el sensor no. Si ambos estan planos (carga en regimen), es
    % legitimo -> NO se marca stuck (evita el falso positivo de usar solo el duty,
    % que en regimen tiene dither > umbral con corriente constante).
    stuck = false;
    if st.count >= N
        imax = st.buf(1); imin = st.buf(1);
        pmax = st.pbuf(1); pmin = st.pbuf(1);
        for k = 2:N
            if st.buf(k)  > imax, imax = st.buf(k);  end
            if st.buf(k)  < imin, imin = st.buf(k);  end
            if st.pbuf(k) > pmax, pmax = st.pbuf(k); end
            if st.pbuf(k) < pmin, pmin = st.pbuf(k); end
        end
        pred_moved = (pmax - pmin) >= s.stuck_range_min;   % la corriente real cambia
        i_flat     = (imax - imin) <  s.stuck_range_min;   % el sensor no
        % BUGFIX (falso positivo MEDIDO, Escenario B 5 Hz): ademas de que la
        % prediccion se mueva y el sensor este plano, exige que ambos DISCREPEN
        % de verdad. En el 2do flanco ON (250 ms) el sensor quedo plano 5
        % muestras con residuo real de solo 0.095-0.140 A (sensor y EKF cayendo
        % juntos desde el techo iL_max): pred_moved && i_flat se cumplia ->
        % sensor rechazado 1 ms (n_confirm=50) -> el lazo cayo al EKF (9.27 A
        % vs 10.88 A reales) y el duty subio 0.473 -> 0.608 => pico de 12.44 A
        % (el 1er flanco, con 4 muestras stuck < n_drop=5, quedo limpio en
        % 9.90 A). Ruido residuo sano observado: <= 0.21 A; umbral 0.5 A = 2.3x
        % ese pico. Un sensor VERDADERAMENTE pegado diverge > 0.5 A en < 50 us
        % ante los pasos de 4.95 A de este escenario, sin retrasar deteccion.
        if isfield(s, 'stuck_resid_min')
            stuck_resid_min = s.stuck_resid_min;   % [A] override via config
        else
            stuck_resid_min = 0.5;                 % [A] divergencia minima para "pegado"
        end
        if pred_moved && i_flat && abs(i_meas - iL_pred) > stuck_resid_min
            stuck = true;
        end
    end

    % --- Veredicto instantaneo: TODOS deben pasar ---
    inst_ok = present && in_range && plausible && ~stuck;

    % --- Histeresis: adopcion lenta, abandono rapido ---
    if inst_ok
        st.good_cnt = st.good_cnt + 1;
        st.bad_cnt  = 0;
    else
        st.bad_cnt  = st.bad_cnt + 1;
        st.good_cnt = 0;
    end
    if ~st.mode
        if st.good_cnt >= s.n_confirm, st.mode = true; end
    else
        if st.bad_cnt  >= s.n_drop,   st.mode = false; end
    end

    use_meas = st.mode;
    if use_meas
        i_use = i_meas;
    else
        i_use = NaN;
    end

    health = pack_health(present, in_range, plausible, ~stuck, use_meas, st);
end

% ------------------------------------------------------------------------
function h = pack_health(present, in_range, plausible, not_stuck, use_meas, st)
    h = struct('present', present, 'in_range', in_range, ...
               'plausible', plausible, 'not_stuck', not_stuck, ...
               'use_meas', use_meas, 'good_cnt', st.good_cnt, ...
               'bad_cnt', st.bad_cnt, 'mode', st.mode);
end

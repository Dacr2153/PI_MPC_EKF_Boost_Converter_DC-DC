function [use_meas, i_use, health, st] = sensor_health_check(i_meas, sensor_present, iL_pred, d_prev, p, st) %#codegen
%SENSOR_HEALTH_CHECK  Validación explícita de un sensor de corriente y
%                     selección segura de la fuente de iL (medida vs. predicción EKF).
%
%  Decide en tiempo real si la lectura de un sensor de corriente (shunt de
%  entrada: en un boost i_in == iL) es confiable. Si lo es, se usa la medida
%  (canal B del EKF v3, carga plenamente observable); si el sensor no existe,
%  no está presente o falla cualquier chequeo, se cae a la predicción
%  sensorless (canal A, solo vC).
%
%  Diseño:
%    - El estado entra y sale por `st` (sin persistent interno): cada punto
%      de llamada (lazo de regulación y lazo de protección) mantiene su
%      propio `st`.
%    - Fallback seguro: ante cualquier duda -> predicción. Adopción lenta
%      del sensor (n_confirm), abandono rápido (n_drop).
%    - Con sensor_present=false el resultado es use_meas=false, i_use=NaN
%      desde la primera muestra (comportamiento sensorless).
%    - Codegen-safe: sin try/catch, sin evalin, arrays de tamaño fijo.
%
%  ENTRADAS:
%    i_meas          lectura del sensor de corriente [A] (NaN si no hay sensor)
%    sensor_present  flag de hardware: hay un sensor cableado (logical)
%    iL_pred         predicción actual de iL del EKF [A] (plausibilidad +
%                    detección de "pegado")
%    d_prev          duty previo [-] (retenido por compatibilidad de firma)
%    p               parámetros (usa el sub-struct p.sens.*)
%    st              estado (usar sensor_health_init() en la primera llamada)
%
%  SALIDAS:
%    use_meas   logical: true -> usar i_meas; false -> usar predicción
%    i_use      i_meas si use_meas; NaN si no
%    health     struct de diagnóstico (flags de cada chequeo + contadores)
%    st         estado actualizado (realimentar en la próxima llamada)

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
    % Un sensor muerto entrega una lectura plana aunque la corriente real
    % cambie. Discriminador: la predicción del EKF se mueve pero el sensor
    % no, y además ambos discrepan. Si ambos están planos (carga en régimen)
    % es legítimo y no se marca stuck.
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
        % Exigir además que sensor y predicción discrepen de verdad
        % (evita rechazar un sensor sano por ruido residual).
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

function [d_safe, status] = overcurrent_supervisor(iL_hat, d_cmd) %#codegen
%OVERCURRENT_SUPERVISOR  Limitador de corriente (modo CC) con el iL PRECISO.
%
%  Protege contra sobreamperaje usando el iL_hat PRECISO (de v3, que SI ve los
%  picos reales ~12 A). Estructura CV/CC estandar de fuentes conmutadas:
%
%    - Por DEBAJO del umbral CC (iL_hat <= iL_cc): NO toca el duty. La
%      regulacion de tension queda EXACTAMENTE como el baseline estable.
%    - Por ENCIMA (iL_hat > iL_cc): foldback PROPORCIONAL de una sola via,
%      reduce el duty ~Kp_cc*(iL_hat - iL_cc) -> mantiene iL cerca del limite
%      (constant-current). En un boost, MENOS duty -> MENOS iL.
%    - Trip DURO con histeresis (iL_hat > iL_hard): recorte fuerte d_drop,
%      latcheado hasta que iL_hat baja de iL_cc.
%
%  Es una NO-LINEALIDAD DE UNA VIA (solo recorta), no realimentacion continua:
%  por eso NO genera el ciclo limite que producia meter el iL preciso en el
%  lazo interior de regulacion. Estable por construccion.
%
%  ENTRADAS:  iL_hat  estimacion PRECISA de iL [A] (salida de v3)
%             d_cmd   duty del controlador de tension [-]
%  SALIDAS:   d_safe  duty protegido [-]
%             status  0=inactivo, 1=CC foldback, 2=trip duro
%
%  ADVERTENCIA: respaldo de SOFTWARE. En HW real la OCP primaria DEBE ser un
%  comparador por HARDWARE sobre la corriente del switch (no negociable).
%
%  Reinicio:  clear overcurrent_supervisor
%  Autor: EsquemaCircuitalPredictivo — Universidad Distrital FJC, 2026

    pr   = boost_rt_constants();
    prot = pr.prot;

    persistent hard_latched
    if isempty(hard_latched)
        hard_latched = false;
    end

    d_safe = d_cmd;
    status = 0;

    if ~prot.enable
        return;
    end

    % --- Foldback proporcional (constant-current), una sola via ---
    if iL_hat > prot.iL_cc
        d_safe = d_cmd - prot.Kp_cc * (iL_hat - prot.iL_cc);
        status = 1;
    end

    % --- Trip duro con histeresis ---
    if iL_hat > prot.iL_hard
        hard_latched = true;
    elseif iL_hat < prot.iL_cc
        hard_latched = false;
    end
    if hard_latched
        d_hard = d_cmd - prot.d_drop;
        if d_hard < d_safe, d_safe = d_hard; end
        status = 2;
    end

    % --- Saturacion fisica del duty ---
    if d_safe < pr.u_min, d_safe = pr.u_min; end
    if d_safe > pr.u_max, d_safe = pr.u_max; end
end

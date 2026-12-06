function [x_star, u_star] = compute_equilibrium(Vref, p) %#codegen
%COMPUTE_EQUILIBRIUM  Punto de equilibrio (x*, u*) dado Vref y parámetros p.
%
%  Ecuaciones (2.5)-(2.6) — 05_Metodologia.tex, Sec. Punto de Equilibrio:
%     u*  = 1 - Vin / Vref
%     iL* = Vin / ( (1-u*)^2 * R )
%     vC* = Vref
%
%  ENTRADAS:
%    Vref — tensión de salida deseada [V] (> Vin para condición boost)
%    p    — struct de boost_config_sim (usa Vin, R, u_min, u_max)
%
%  SALIDAS:
%    x_star = [iL*; vC*]   estado de equilibrio (2x1)
%    u_star = D*           ciclo de trabajo de equilibrio (escalar)
%
%  Autor: Proyecto Tesis MPC-Boost — 2026

    if ~(Vref > p.Vin)
        error('compute_equilibrium: Vref (%.2f V) debe ser > Vin (%.2f V)', Vref, p.Vin);
    end

    u_star  = 1 - p.Vin / Vref;                 % D* — Ec. (2.5)
    Dp      = 1 - u_star;                       % D'*
    iL_star = p.Vin / (Dp^2 * p.R);             % Ec. (2.6)
    x_star  = [iL_star; Vref];

    if ~(u_star > p.u_min && u_star < p.u_max)
        error('compute_equilibrium: u*=%.3f fuera de [%.2f, %.2f]', ...
              u_star, p.u_min, p.u_max);
    end
end

function [Ac, Bc, Cc, Ad, Bd, Cd] = linearize_boost(p, Vref_override, iL_actual, vC_actual) %#codegen
%LINEARIZE_BOOST  Jacobianos (Ac,Bc,Cc) en (x*,u*) y versión discreta ZOH.
%  Versión DCM-aware: detecta modo de operación y ajusta Bd para DCM.
%
%  Ecuación (2.7)-(2.8) — 05_Metodologia.tex, Sección Linealización.
%  Para el punto canónico (Vref=24, D*=0.5, Vin=12, L=88u, C=3300u, R=10):
%      Ac = [ 0      -D'*/L ;      = [ 0        -5681.8 ;
%             D'*/C  -1/(RC)]         2500     -500    ]  [rad/s]
%      Bc = [ vC*/L ; -iL*/C ]  = [ 272727.3 ; -24000 ]
%      Cc = [ 1, 0 ;   (mide iL)
%             0, 1 ]   (mide vC)
%      Autovalores:  -250 +/- j 3760.6 rad/s   (estable)
%      Cero RHP:     s = (D'*)^2 * R / L = 28,409 rad/s
%
%  ENTRADAS:
%    p              — struct de boost_config_sim
%    Vref_override  — (opcional) referencia distinta para re-linealización
%                     tras perturbaciones. Si se omite, usa p.Vref (24 V).
%    iL_actual      — (opcional) corriente inductora actual [A]. Si se
%                     suministra, se activa la corrección DCM.
%    vC_actual      — (opcional) voltaje capacitor actual [V]. Se usa
%                     junto con iL_actual para la corrección DCM.
%
%  SALIDAS:
%    Ac,Bc,Cc  — modelo continuo linealizado (2x2, 2x1, 2x2)
%    Ad,Bd,Cd  — discretización ZOH con período p.Ts (Cd = Cc)
%
%  Autor: Proyecto Tesis MPC-Boost — 2026

    if nargin < 2 || isempty(Vref_override)
        Vref_use = p.Vref;
    else
        Vref_use = Vref_override;
    end
    if nargin < 3, iL_actual = []; end
    if nargin < 4, vC_actual = []; end

    % Recalcular (x*, u*) para el Vref solicitado (sin asumir D*=0.5)
    [x_star, u_star] = compute_equilibrium(Vref_use, p);
    iL_s = x_star(1);
    vC_s = x_star(2);
    Dp   = 1 - u_star;

    % ---- Jacobianos continuos CCM (Ec. 2.7) --------------------------
    Ac = [ 0,       -Dp/p.L;
           Dp/p.C,  -1/(p.R*p.C) ];
    Bc = [ vC_s/p.L;
          -iL_s/p.C ];
    Cc = [ 1, 0;     % mide iL (corriente del inductor)
           0, 1 ];   % mide vC (voltaje del capacitor)

    % ---- Discretización exacta ZOH (Ec. 3.3) ------------------------
    Ad = expm(Ac * p.Ts);
    if rcond(Ac) > 1e-12
        Bd = Ac \ (Ad - eye(size(Ac))) * Bc;
    else
        % Fallback numérico por matriz exponencial aumentada (van Loan)
        M  = expm([Ac, Bc; zeros(1, size(Ac,2)+1)] * p.Ts);
        Bd = M(1:size(Ac,1), end);
    end
    Cd = Cc;

    % ---- Corrección DCM: detectar modo y ajustar Bd -------------------
    % En DCM, la relación duty→corriente es fundamentalmente diferente:
    %   CCM: ∂iL/∂D ≈ vC/L (continuo) → Bd(1) ≈ vC*Ts/L
    %   DCM: ∂iL/∂D ≈ Vin/(2L) (continuo) → Bd(1) ≈ Vin*Ts/(2L)
    % La ganancia CCM SOBREESTIMA la respuesta → MPC calcula delta_u
    % insuficiente → corriente no se recupera en DCM.
    %
    % Corrección: cuando iL < iL_boundary (DCM), escalar Bd para reflejar
    % la ganancia real. Transición suave con gamma = iL/iL_boundary.
    use_dcm = ~isempty(iL_actual) && ~isempty(vC_actual);
    if use_dcm
        D_actual = max(0.01, min(0.99, u_star));
        iL_boundary = p.Vin * D_actual * p.Ts / (2 * p.L);
        vC_use = max(vC_actual, 1.0);

        if iL_boundary > 0.01 && iL_actual < iL_boundary
            % En DCM: Bd corregido
            % Bd(1): ganancia duty→corriente (reducida ~4x)
            Bd_dcm_1 = p.Vin * p.Ts / (2 * p.L);
            % Bd(2): ganancia duty→voltaje (positiva en DCM vs negativa en CCM)
            Bd_dcm_2 = p.Vin^2 * p.Ts / (2 * p.L * vC_use);
            Bd_dcm = [Bd_dcm_1; Bd_dcm_2];

            % Transición suave: gamma = iL/iL_boundary (0 a 1)
            gamma = max(0, min(1, iL_actual / iL_boundary));
            Bd = gamma * Bd + (1 - gamma) * Bd_dcm;
        end
    end
end

function mpc_data = build_mpc_matrices(Ad, Bd, Cd, p, Bd_dist) %#codegen
%BUILD_MPC_MATRICES  Construye matrices predictivas para el MPC
%  Modelo SIN integradores aumentados: el tracking error se minimiza
%  directamente via el vector xi_k = x - x_ref que alimenta el QP.
%  La acción integral la provee el PI externo (pi_mpc_controller),
%  evitando doble integración que causa oscilaciones.
%
%  Firma: mpc_data = build_mpc_matrices(Ad, Bd, Cd, p, Bd_dist)
%  Si Bd_dist no se suministra, se asume cero.

    if nargin < 5 || isempty(Bd_dist)
        Bd_dist = zeros(size(Ad,1), 1);
    end

    n = size(Ad,1);
    p_out = size(Cd,1); % 1=single output, 2=dual (iL+vC)

    % ---- Modelo directo (sin integradores aumentados) ----------
    % El MPC predice y = Cd * x (salida ponderada) y minimiza
    % ||y - yref||² + rw*||du||². El error de tracking se calcula
    % EN EL CONTROLADOR como xi_k = x - x_ref, no en el modelo.
    Ae = Ad;
    Be_u = Bd;
    Be_d = Bd_dist;

    % Pesos de salida para penalización independiente
    Q_out = eye(p_out);
    if p_out >= 2 && isfield(p,'Q_iL') && isfield(p,'Q_vC')
        Q_out(1,1) = p.Q_iL;   % peso sobre iL
        Q_out(2,2) = p.Q_vC;   % peso sobre vC
    end
    Ce = Q_out * Cd;

    % ---- Calcular matrices predictivas Phi y F para el input de control
    Np = p.Np; Nc = p.Nc;
    Phi = zeros(Np * p_out, n);
    F   = zeros(Np * p_out, Nc * 1);

    % Precalcular potencias de Ae
    Ae_power = eye(n);
    for i = 1:Np
        Ae_power = Ae_power * Ae;  % Ae^i (incremental multiplication preserves order)
        row_start = (i-1)*p_out + 1;
        row_end   = i*p_out;
        Phi(row_start:row_end, :) = Ce * Ae_power;
    end

    for j = 1:Nc
        Ae_power_col = eye(n);
        for i = j:Np
            row_start = (i-1)*p_out + 1;
            row_end   = i*p_out;
            col_start = (j-1)*1 + 1;
            col_end   = j*1;
            F(row_start:row_end, col_start:col_end) = Ce * Ae_power_col * Be_u;
            Ae_power_col = Ae_power_col * Ae;
        end
    end

    % Matrices para QP (las únicas consumidas por pi_mpc_controller)
    phi_phi = F' * F;
    phi_F   = F' * Phi;

    % Asegurar simetría numérica
    phi_phi = (phi_phi + phi_phi') / 2;

    % Empaquetar — solo campos consumidos por pi_mpc_controller
    mpc_data.phi_phi = phi_phi;
    mpc_data.phi_F   = phi_F;
    mpc_data.Nc      = Nc;
    mpc_data.Ae      = Ae;
    mpc_data.Ce      = Ce;
end

function [iL_hat, varargout] = iL_ekf(vC_meas, d_prev, i_in_meas) %#codegen
%IL_EKF  EKF aumentado [iL; vC; G] con medición de corriente opcional.
%
%  (A) Solo vC (sensorless puro, i_in_meas ausente o NaN):
%      La carga solo es observable en el transitorio del escalón (en régimen
%      vC=Vin/(1-d) es independiente de R), así que iL hereda el error de G
%      hasta que el siguiente escalón la re-engancha.
%
%  (B) Con corriente de entrada (i_in_meas = lectura del shunt de entrada):
%      En un boost i_in == iL; esa segunda medida vuelve la carga
%      plenamente observable, sin lag de transitorio.
%
%  z = vC                 -> H = [0 1 0]        (modo A)
%  z = [vC; i_in]         -> H = [0 1 0; 1 0 0] (modo B, i_in_meas válido)
%
%  Reinicio:  clear iL_ekf

    if nargin < 3, i_in_meas = NaN; end
    use_imeas = isfinite(i_in_meas);

    persistent ekf
    if isempty(ekf)
        % RT-safe: parámetros constantes (boost_config_sim no es codegen-safe).
        p = boost_rt_constants();
        ekf.Ts=p.Ts; ekf.L=p.L; ekf.C=p.C;
        ekf.rL=p.rL;
        ekf.Vin=p.Vin;
        ekf.Ron_m=p.Ron_mosfet;
        ekf.Ron_d=p.Ron_diode;
        ekf.Vf = p.ekf.Vf_model;

        ekf.Q = diag([p.ekf.sigma_iL_proc^2, p.ekf.sigma_vC_proc^2, p.ekf.sigma_G_proc^2]);
        ekf.sig_iL = p.ekf.sigma_iL_proc;
        ekf.sig_vC = p.ekf.sigma_vC_proc;
        ekf.sig_G  = p.ekf.sigma_G_proc;

        ekf.R_vc  = p.ekf.sigma_vC_meas^2;       % ruido medida vC
        ekf.R_iin = p.ekf.sigma_iin_meas^2;      % ruido medida shunt (B)

        % --- Ancla de balance de potencia (modo A, sensorless) ---
        % Sin shunt, iL no es observable desde vC en régimen (Vin=Dp*vC para
        % cualquier carga): G deriva y iL_hat rielea al piso en lazo cerrado.
        % La física que liga iL a la carga es Pin=Pout -> iL = G*vC^2/Vin.
        % Se inyecta como pseudo-medida suave en el canal 2: ancla la media
        % de iL_hat al valor coherente con la potencia sin seguir el rizado.
        % anchor_w=0 desactiva el canal 2 (comportamiento previo).
        ekf.anchor_w  = p.ekf.anchor_w;
        ekf.R_anchor  = p.ekf.R_anchor^2;
        ekf.vc_pre_n = p.ekf.vc_prefilter_n;
        ekf.vc_filt=p.vC0_pred;

        iL0=p.iL0_pred;
        vC0=p.vC0_pred;
        ekf.x = [iL0; vC0; 1/p.R];
        ekf.P = diag([1.0, 0.01, 0.05^2]);

        Rmax=p.ekf.R_load_max; Rmin=p.ekf.R_load_min;
        ekf.Gmin=1/Rmax; ekf.Gmax=1/Rmin;
        ekf.R_load = p.R;  % resistencia de carga nominal (para ancla sensorless)

        % Adaptación de Q_G
        ekf.adapt.enabled = p.ekf.adapt_enabled>0;
        ekf.adapt.thresh  = p.ekf.adapt_vC_thresh;
        ekf.adapt.alphaG  = p.ekf.adapt_alphaG;
        ekf.adapt.maxG    = p.ekf.adapt_maxG;
        ekf.adapt.f_innov = 0.0;

        ekf.update_enable=logical(p.ekf_update_enable);

        % Acotado de la ganancia de Kalman en G: la carga G es casi no
        % observable desde solo vC en régimen; si S se mal-condiciona, K(3)
        % puede dispararse e inyectar un salto en G. Inf = desactivado.
        ekf.K_G_max = p.ekf.K_G_max;

        % Compensación de retardo de cómputo: propaga el estado
        % delay_steps adicionales con el mismo d_prev para alinear iL_hat con
        % el instante en que el MPC lo consume. 0 = sin retardo extra.
        ekf.delay_steps = p.ekf.delay_steps;
    end

    Ts=ekf.Ts; L=ekf.L; C=ekf.C; rL=ekf.rL; Vin=ekf.Vin;
    Ron_m=ekf.Ron_m; Ron_d=ekf.Ron_d; Vf=ekf.Vf;

    d=d_prev; if d<0,d=0; end; if d>1,d=1; end
    Dp=1-d; if Dp<0.05,Dp=0.05; end
    r_eff = rL + d*Ron_m + Dp*Ron_d;

    iL=ekf.x(1); vC=ekf.x(2); G=ekf.x(3);

    % ===================== PREDICCION =====================
    iL_p = iL + (Ts/L)*(Vin - r_eff*iL - Dp*vC - Dp*Vf);
    vC_p = vC + (Ts/C)*(Dp*iL - G*vC);
    G_p  = G;
    if iL_p<0,iL_p=0; end; if iL_p>50,iL_p=50; end
    if vC_p<0,vC_p=0; end
    if G_p<ekf.Gmin,G_p=ekf.Gmin; end; if G_p>ekf.Gmax,G_p=ekf.Gmax; end

    F = [ 1-Ts*r_eff/L,  -Ts*Dp/L,     0;
          Ts*Dp/C,       1-Ts*G/C,    -Ts*vC/C;
          0,             0,            1 ];

    if ekf.adapt.enabled
        exc=abs(ekf.adapt.f_innov)-ekf.adapt.thresh; if exc<0,exc=0; end
        sclG=1+ekf.adapt.alphaG*exc; if sclG>ekf.adapt.maxG,sclG=ekf.adapt.maxG; end
    else, sclG=1; end
    Qk=ekf.Q; Qk(3,3)=Qk(3,3)*sclG;
    % Sensorless: subir el ruido de proceso de G para que converja más
    % rápido durante transitorios de carga (con shunt, G se corrige vía i_in).
    if ~use_imeas
        Qk(3,3) = Qk(3,3) * 3.0;  % 3x más ruido -> G rastrea más rápido
    end
    P=F*ekf.P*F.'+Qk; P=0.5*(P+P.');

    % ===================== CORRECCION =====================
    if ekf.vc_pre_n>1
        ekf.vc_filt=ekf.vc_filt+(vC_meas-ekf.vc_filt)/ekf.vc_pre_n; vC_use=ekf.vc_filt;
    else, vC_use=vC_meas; end

    % Medicion de TAMANO FIJO (codegen-safe): SIEMPRE 2 canales [vC; i_in].
    % Sin shunt (use_imeas=false) el canal i_in se desactiva con ruido ~inf
    % -> ganancia de Kalman nula en ese canal -> EXACTAMENTE equivalente a
    % medir solo vC. Asi H, z, S, K nunca cambian de dimension (requisito de
    % generacion de codigo para tiempo real).
    H = [0 1 0; 1 0 0];
    if use_imeas
        z2   = i_in_meas;               % shunt real: carga plenamente observable
        Riin = ekf.R_iin;
    elseif ekf.anchor_w > 0
        % Sensorless: ancla de balance de potencia con R conocida (p.R).
        % Usar G estimado sería circular (G -> iL_hat -> MPC -> D -> vC ->
        % anchor(G) -> G); con R fija, z2 = Dp*vC^2/(R*Vin) = Pout/Vin.
        eff_w = min(ekf.anchor_w, 0.25);
        R_known = ekf.R_load;  % resistencia de carga nominal [ohm]
        z2   = vC_use*vC_use/(R_known*Vin);
        Riin = ekf.R_anchor/eff_w;   % eff_w bajo -> R alto -> ancla más suave
    else
        z2   = iL_p;        % canal i_in = prediccion -> innovacion 0 (modo previo)
        Riin = 1e12;        % desactiva el canal (ganancia ~0)
    end
    z  = [vC_use; z2];
    zp = [vC_p; iL_p];
    Rm = [ekf.R_vc, 0; 0, Riin];

    S=H*P*H.'+Rm;
    K=(P*H.')/S;
    % Acotar la ganancia del canal de carga (col vC -> estado G = K(3,1))
    if isfinite(ekf.K_G_max)
        if K(3,1) >  ekf.K_G_max, K(3,1)= ekf.K_G_max; end
        if K(3,1) < -ekf.K_G_max, K(3,1)=-ekf.K_G_max; end
    end
    innov_vec = z - zp;
    if ekf.update_enable
        x_new=[iL_p;vC_p;G_p]+K*innov_vec;
        P=(eye(3)-K*H)*P; P=0.5*(P+P.');
        innov_vC = innov_vec(1);
    else
        x_new=[iL_p;vC_p;G_p]; innov_vC=0;
    end

    if x_new(1)<0,x_new(1)=0; end; if x_new(1)>50,x_new(1)=50; end
    if x_new(2)<0,x_new(2)=0; end
    if x_new(3)<ekf.Gmin,x_new(3)=ekf.Gmin; end
    if x_new(3)>ekf.Gmax,x_new(3)=ekf.Gmax; end
    if P(1,1)<1e-9,P(1,1)=1e-9; end
    if P(2,2)<1e-9,P(2,2)=1e-9; end
    if P(3,3)<1e-12,P(3,3)=1e-12; end

    ekf.x=x_new; ekf.P=P;
    beta=0.2; ekf.adapt.f_innov=beta*ekf.adapt.f_innov+(1-beta)*innov_vC;

    % Compensación de retardo: propaga iL_hat delay_steps adelante (solo la
    % salida, no se persiste). delay_steps=0 -> sin cambio.
    iL_hat = x_new(1); vC_h = x_new(2); G_h = x_new(3);
    for s = 1:ekf.delay_steps
        iL_n = iL_hat + (Ts/L)*(Vin - r_eff*iL_hat - Dp*vC_h - Dp*Vf);
        vC_n = vC_h  + (Ts/C)*(Dp*iL_hat - G_h*vC_h);
        iL_hat = iL_n; vC_h = vC_n;
        if iL_hat<0, iL_hat=0; end; if iL_hat>50, iL_hat=50; end
        if vC_h<0, vC_h=0; end
    end

    if nargout >= 2
        varargout{1} = ekf.x(3);  % G = conductancia de carga estimada
    end
end

function p = boost_config_rt() %#codegen
%BOOST_CONFIG_RT  Configuracion COMPLETA codegen-safe (planta+MPC+control).
%
%  Version de boost_config_sim.m apta para generacion de codigo (OPAL/C2000):
%  SIN asserts, SIN try/catch, SIN compute_equilibrium, SIN evalin. Devuelve
%  los MISMOS valores numericos que boost_config_sim.m pero como literales para
%  que Simulink Coder / RT-LAB la inlinee como constantes.
%
%  La usan en codegen el wrapper MPC y el controlador hibrido. En SIMULACION
%  de escritorio se sigue usando boost_config_sim.m (con overrides del usuario).
%
%  SINCRONIZAR con boost_config_sim.m y boost_rt_constants.m si cambias
%  parametros. Si codegen reporta un campo faltante, agregalo aqui con el
%  valor de boost_config_sim.m.
%
%  Autor: EsquemaCircuitalPredictivo — Universidad Distrital FJC, 2026

    % --- Fisica (= boost_config_sim.m) ---
    p.L=88e-6; p.C=3300e-6; p.R=10.0; p.rL=0.0; p.Vin=12.0;
    p.fsw=50e3; p.Ts=1.0/50e3; p.Vf_diode=0.3;

    % --- Punto de operacion (= boost_config_sim.m) ---
    p.Vref=24.0; p.D_star=0.5; p.Dp_star=0.5; p.u_star=0.5;
    p.iL_star=4.8;

    % --- MPC (= boost_config_sim.m) ---
    p.Np=75; p.Nc=3; p.rw=0.05;

    % --- Control dual: MPC multi-salida (voltaje + corriente) ---
    %  NOTA codegen: literal (= p.iL_star). Leer p aqui marcaria la estructura
    %  como usada y los campos siguientes (sched, sens, ekf, ...) no se podrian
    %  agregar -> error "new fields cannot be added when structure has been
    %  read or used" durante la generacion de C (RT-LAB).
    p.Q_iL=2.0; p.Q_vC=1.0; p.iL_ref=4.8;

    % --- Gain scheduling (= boost_rt_constants / boost_config_sim) ---
    p.sched.enable=false;
    p.sched.G_bp=[0.0599 0.100 0.167 0.250 0.3333];
    p.sched.rw_val=[0.080 0.060 0.050 0.040 0.030];
    p.sched.rw_min=0.02; p.sched.rw_max=0.20;
    p.sched.rw_rate=0.01; p.sched.G_lp_n=200;

    % --- Restricciones (= boost_config_sim.m) ---
    p.u_min=0.1; p.u_max=0.9;
    % iL_max: 9.6 era el requisito SIN perdidas.  Con Vf*d(1-d)=1.46 W en
    % el diodo, sostener vC=24.0 en ON exige iL=(115.2+1.46)/12=9.72 A.
    % 9.80 deja margen sobre 9.72 y recorta 0.05 A el pico de llegada.
    p.iL_min=0.0; p.iL_max=9.80;

    % --- Observador GPIO (= boost_config_sim.m) ---
    p.lambda_obs=1000.0; p.gamma_obs=1000.0;
    p.Vin_min=5.0; p.Vin_max=20.0;

    % --- Condiciones iniciales (= boost_config_sim.m) ---
    p.iL0=0.0; p.vC0=12.0;
    p.iL0_pred=4.8; p.vC0_pred=24.0;
    p.Tstop=0.10;

    % --- Equilibrio (precomputado; equivale a compute_equilibrium) ---
    p.x0=[4.8; 24.0]; p.u0=0.5; p.x_star=[4.8; 24.0];

    % --- Controlador hibrido PI+MPC (= boost_config_sim.m) ---
    p.hybrid.use_inner_loop=false;
    p.hybrid.inner.Kp=0.30; p.hybrid.inner.Ki=0.22; p.hybrid.inner.I_limit=20.0;
    p.hybrid.voltage_to_current_gain=1.2;
    p.hybrid.I_limit=0.5;
    p.hybrid.final_delta_max=0.08; p.hybrid.delta_max=0.08;
    p.hybrid.ff_gain=0.12; p.hybrid.Kp=0.75; p.hybrid.Ki=3.00; p.hybrid.Kd=0.00;
    p.hybrid.enable_predictive_emergency=true;
    p.hybrid.debug_mpc=false; p.hybrid.debug_disturbance=false;
    p.hybrid.obs_dv_threshold=600.0; p.hybrid.obs_dv_trigger_enable=true;
    p.hybrid.obs_speedup=5; p.hybrid.obs_tau=20e-6;
    p.hybrid.disturbance_boost_min_severity=0.005;
    p.hybrid.det_umbral_near=0.01; p.hybrid.det_dvv_near=0.012;
    p.hybrid.Kvi=350.0;
    p.hybrid.sat_int_keep=0.7; p.hybrid.emerg_int_keep=0.98;
    p.hybrid.no_inner_descale=true;
    p.hybrid.inner.ramp_sev_boost=30.0;
    p.hybrid.inner.iL_ref_rate_max=300.0;
    p.hybrid.inner.iL_filter_alpha=0.0;
    p.hybrid.inner.iL_safety_limit=0.95*9.6;
    p.hybrid.inner.iL_drop=0.10;
    p.hybrid.current.enable=false;
    p.hybrid.current.Kp=0.05; p.hybrid.current.Ki=0.0;
    p.hybrid.current.I_limit=0.0; p.hybrid.current.delta_max=0.05;
    p.hybrid.current.voltage_deadband=1.0;
    p.hybrid.disable_disturbance_detector=true;

    % --- EKF v3 (= boost_rt_constants / boost_config_sim) ---
    p.ekf_update_enable=true;
    p.ekf.Vf_model=0.0;
    p.ekf.sigma_iL_proc=0.08; p.ekf.sigma_vC_proc=0.01;
    p.ekf.sigma_G_proc=0.001;
    p.ekf.sigma_vC_meas=0.05; p.ekf.sigma_iin_meas=0.20;
    p.ekf.vc_prefilter_n=15;
    p.ekf.adapt_enabled=false; p.ekf.adapt_vC_thresh=0.01;
    p.ekf.adapt_alphaG=0.0; p.ekf.adapt_maxG=1.0;
    p.ekf.R_load_max=16.7; p.ekf.R_load_min=3.0;
    p.ekf.use_shunt=false;
    p.ekf.anchor_w=0.6; p.ekf.R_anchor=4.0;
    % K_G_max = 1e6 y NO inf: TLC rechaza campos no finitos cuando la estructura p
    % viaja como parametro estructural de bloques (RT-LAB/OPAL-RT).
    p.ekf.K_G_max=1e6; p.ekf.delay_steps=0;
    p.Ron_mosfet=1e-3; p.Ron_diode=1e-3;

    % --- Seleccion automatica de fuente de corriente (= boost_rt_constants/boost_config_sim) ---
    p.sens.enable=true;   p.sens.win_n=8;
    p.sens.i_min=-1.0;    p.sens.i_max=15.0;
    p.sens.max_resid=8.0; p.sens.stuck_range_min=0.02;
    p.sens.n_confirm=50;  p.sens.n_drop=5;

    % --- LAZO DE CORRIENTE (cascada V -> I) ---
    %  AGREGAR SIEMPRE AL FINAL: leer 'p' antes de este punto marcaria la
    %  estructura como usada y el generador de codigo (RT-LAB) rechazaria los
    %  campos siguientes con "new fields cannot be added when structure has
    %  been read or used".  Ver nota en cabecera.
    %
    %  Estructura:  vC ->[PI voltaje]-> iL_ref ->[PI corriente]-> duty -> PWM
    %     - iL_ref  = FF de balance de potencia + PI de tension (suave)
    %     - duty    = u_star + Kp*(iL_ref - iL) + Ki*int   (ejecutor)
    %     - alpha_mpc: autoridad residual del MPC sobre el duty (0 = cascada pura)
    %     - Los relés D-ceiling/D-floor quedan DESACTIVADOS por defecto: con un
    %       lazo de corriente real actuan como perturbación (chatering en
    %       0.48/0.52) y no son necesarios (el OCP a iL_cc=10 A es el respaldo).
    p.current.enable=true;          % false -> comportamiento original (MPC directo)
    p.current.Kp=0.20;              % [duty/A]  proporcional del lazo de corriente
                                    %  (0.30 ditheraba duty +-0.13 sobre el
                                    %   ripple residual del MA y flapeaba el
                                    %   health-check; 0.20 es el punto justo:
                                    %   pico promedio de llegada ~9.9 A)
    p.current.Ki=300.0;             % [duty/(A*s)] integral del lazo de corriente
    p.current.I_lim=0.00002;        % [A*s] anti-windup (Ki*I_lim = 0.006 duty).
                                    %  Con 1e-4 el integrador cargaba durante
                                    %  el rampa ON y el pico de llegada era
                                    %  10.0-10.2 A (borde OCP).  El trim real
                                    %  de duty es +-0.005 -> sobra autoridad.
    p.current.tau_leak=0.01;        % [s] fuga del integrador.  Con 0.1 el
                                    %  unwind tomaba ~30 ms y sostenia el
                                    %  anillo LC de load-off (iL -> DCM).
    p.current.e_dead=0.02;          % [A] banda muerta: integra solo si |e|>0.02
    p.current.quant_aware=false;    % false = base fija u_star (=0.5, centro del
                                    %  escalon).  true = base=duty aplicado: PROBADO
                                    %  y DESCARTADO (el cuantizador realimenta la
                                    %  base y el duty colapsa al escalon 0.25).
    % PI de VOLTAJE (2026-10-19, v2): Kpv=3, Kvi=400.  v1 (4/800, Iv=0.012)
    % dio dip 0.26 V pero el integrador cargaba ~5 A de momento y en los
    % flancos OFF la descargaba tarde -> oscilacion sostenida (over 1.6 V).
    % v2: Iv_lim acota el momento a ~1.5 A (unwind ~4 ms); wc~245 rad/s
    % (39 Hz), PM~67 grados.  rl_inc 0.15 A/paso (7500 A/s): menos
    % inercia de llegada, iL no roza el OCP de 10 A.
    p.current.Kpv=3.00;             % [A/V]  PI de voltaje -> iL_ref
    p.current.Kvi=400.0;            % [A/(V*s)] integral del PI de voltaje
    p.current.Iv_lim=0.005;         % [V*s] anti-windup (+-1.5 A de momento)
    p.current.alpha_mpc=0.0;        % [-] peso del MPC en el duty (0 = solo cascada)
    p.current.rl_inc=0.15;          % [A/paso] subida maxima de iL_ref (7500 A/s)
    p.current.rl_dec=0.20;          % [A/paso] bajada maxima de iL_ref (10000 A/s:
                                %  rapido para vaciar energia en OFF; el
                                %  colapso esta prevenido por G con C*dvC/dt)
    p.current.d_ceiling_enable=false;
    p.current.d_ceiling=0.85;       % techo de duty
    p.current.ceiling_margin=2.0;   % [A] solo si iL > iL_ref + margen
    p.current.d_floor_enable=false;
    p.current.d_floor=0.20;         % suelo de duty
    p.current.floor_margin=1.0;     % [V] solo si vC > Vref + margen
end

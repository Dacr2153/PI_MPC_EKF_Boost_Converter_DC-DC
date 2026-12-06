function build_circuit_model(opts)
%BUILD_CIRCUIT_MODEL  Genera Boost_Circuit_MPC.slx (esquema circuital real).
%
%  Construye un modelo Simulink que valida el L-MPC del proyecto
%  ProgramTesis sobre el convertidor Boost modelado como ESQUEMA CIRCUITAL
%  con Simscape Electrical (componentes físicos: inductor, capacitor,
%  resistor, MOSFET y diodo conectados eléctricamente). El controlador
%  L-MPC se REUTILIZA desde ProgramTesis vía coder.extrinsic; no se
%  duplican parámetros ni se reimplementa el algoritmo.
%
%  USO:
%      build_circuit_model();                          % por defecto
%      build_circuit_model(struct('open',true));       % abre tras generar
%
%  Opciones (struct opts, todos opcionales):
%      open     logical (default true)  — open_system tras guardar
%      Tstop    [s]     (default p.Tstop)
%
%  REQUISITOS:
%      - Simscape (base)
%      - Simscape Electrical (toolbox)
%      - Carpeta hermana ProgramTesis/matlab/ (parámetros y MPC reales)
%
%  Salida: EsquemaCircuital/models/Boost_Circuit_MPC.slx
%
%  Autor: Plan de corrección — Universidad Distrital FJC, 2026

    if nargin < 1, opts = struct(); end
    if ~isfield(opts,'open'),  opts.open  = true; end
    if ~isfield(opts,'predictor_in_loop'), opts.predictor_in_loop = true; end
    % use_iL_sensor=false ELIMINA físicamente el bloque Current Sensor
    % del esquema. El registro de i_L para comparación se obtiene
    % directamente de Simscape Logging (variable interna L.i del
    % bloque Inductor — no requiere sensor extra). Esto representa la
    % topología REAL del prototipo en el DSP TI C2000: no hay shunt ni
    % LEM en el inductor; la única instrumentación física es el sensor
    % de tensión v_C que sí existe en el hardware.
    if ~isfield(opts,'use_iL_sensor')
        opts.use_iL_sensor = ~opts.predictor_in_loop;   % en modo deployment, fuera
    end
    % Perturbacion de carga (+100%): rama R en paralelo conmutada por un
    % Pulse Generator periodico. Desactivada por defecto.
    if ~isfield(opts,'load_step'),   opts.load_step   = false;      end
    % Los parametros de pulso se definen despues de cargar p.
    % SELECCION AUTOMATICA DE FUENTE DE CORRIENTE: cuando true, el modelo lleva
    % el sensor de corriente FISICO (use_iL_sensor) Y el predictor en lazo
    % (predictor_in_loop): iL_predictor_step / mpc_step_sim reciben el sensor
    % (i_meas, sensor_present) y sensor_health_check decide en linea sensor vs
    % prediccion. Genera un modelo APARTE (opts.mdl_name) para no tocar el
    % sensorless. Default false -> comportamiento historico intacto.
    if ~isfield(opts,'auto_select_sensor'), opts.auto_select_sensor = false; end
    if opts.auto_select_sensor
        opts.use_iL_sensor    = true;
        opts.predictor_in_loop = true;
    end
    if ~isfield(opts,'mdl_name'), opts.mdl_name = 'Boost_Circuit_MPC'; end
    % Driver de perturbacion OPCIONAL (verificado): ruido gaussiano en la medida
    % vC (meas_noise_sigma>0 [V]). NOTA: el escalon de Vin (fuente controlada) NO
    % esta soportado aun — el mapeo de puertos electricos/senal de la Controlled
    % Voltage Source choca con el ruteo Simscape por coordenadas del generador y
    % debe completarse/verificarse en Simulink interactivo (esta maquina ademas no
    % puede guardar .slx por falta de JRE en MATLAB).
    if ~isfield(opts,'meas_noise_sigma'),opts.meas_noise_sigma= 0.0;   end

    % ------------------------------------------------------------------
    % 0) Verificación de toolboxes (NO falsificar: si faltan, abortar)
    % ------------------------------------------------------------------
    have_simscape    = check_toolbox_installed('simscape');
    have_electrical  = check_toolbox_installed('sps') || ...
                       check_toolbox_installed('simscape_electrical') || ...
                       check_toolbox_installed('ee');

    if ~have_simscape
        error('build_circuit_model:NoSimscape', ...
            ['No se detectó la toolbox SIMSCAPE instalada en esta MATLAB.\n' ...
             '   Para construir un esquema circuital físico es OBLIGATORIO instalar:\n' ...
             '     1) Simscape\n' ...
             '     2) Simscape Electrical (incluye MOSFET, diodo, etc.)\n' ...
             '   Instálelas desde: Home > Add-Ons > Get Add-Ons.\n' ...
             '   Sin estas toolboxes no es posible cumplir la corrección del profesor.']);
    end
    if ~have_electrical
        error('build_circuit_model:NoElectrical', ...
            ['Simscape está instalada, pero NO se detectó SIMSCAPE ELECTRICAL.\n' ...
             '   Esta toolbox es indispensable para los bloques MOSFET y Diodo.\n' ...
             '   Instálela desde: Home > Add-Ons > Get Add-Ons > "Simscape Electrical".']);
    end

    % ------------------------------------------------------------------
    % 1) Localizar carpeta `lib/` LOCAL (encapsulada — no depende de
    %    ProgramTesis). Contiene la copia autocontenida de boost_config_sim,
    %    mpc_step_sim y todas las dependencias del controlador L-MPC.
    % ------------------------------------------------------------------
    here    = fileparts(mfilename('fullpath'));
    lib_dir = fullfile(here, 'lib');
    if ~isfolder(lib_dir)
        error('build_circuit_model:LibNotFound', ...
              ['No se encontró la carpeta lib/ local en: %s\n' ...
               '   Esta carpeta contiene la copia autocontenida del MPC.'], lib_dir);
    end
    addpath(genpath(lib_dir));   % boost_config_sim, mpc_step_sim, etc.

    p = boost_config_sim();            % ÚNICA fuente de parámetros
    % La planta y el EKF deben compartir el punto inicial cuando el predictor
    % está en el lazo, también en el modelo con sensor.
    if opts.predictor_in_loop && isfield(p,'iL0_pred') && ...
            isfield(p,'vC0_pred') && isfield(p,'ekf_update_enable') && ...
            p.ekf_update_enable
        p.iL0 = p.iL0_pred;
        p.vC0 = p.vC0_pred;
        p.x0 = [p.iL0; p.vC0];
    end
    if ~isfield(opts,'Tstop'), opts.Tstop = p.Tstop; end
    if ~isfield(opts,'load_step_t'), opts.load_step_t = p.Tstop/2; end
    if ~isfield(opts,'load_pulse_period'), opts.load_pulse_period = 0.03; end
    if ~isfield(opts,'load_pulse_width'), opts.load_pulse_width = 50; end
    if ~isfield(opts,'load_pulse_phase'), opts.load_pulse_phase = opts.load_step_t; end

    Ts_sim  = 4e-7;                % paso fijo del solver (400 ns)
    Ts_ctrl = p.Ts;                % periodo MPC (20 µs)
    N_pwm   = round(1/(p.fsw*Ts_sim));   % 50 niveles a 50 kHz (resolución 2 %,
                                         % representativa del módulo EPWM del DSP
                                         % TI C2000). Combinado con Local Solver
                                         % Backward-Euler de Simscape (A-estable),
                                         % Ts_sim=400 ns mantiene precisión < 1%
                                         % en los promedios DC y reduce ~2× el
                                         % número de muestras del solver.

    mdl_name = opts.mdl_name;   % 'Boost_Circuit_MPC' (default) o variante (p.ej. _sensor)
    out_dir  = fullfile(here, 'models');
    out_slx  = fullfile(out_dir, [mdl_name '.slx']);
    if ~exist(out_dir,'dir'), mkdir(out_dir); end

    % ------------------------------------------------------------------
    % 2) Modelo limpio
    % ------------------------------------------------------------------
    if bdIsLoaded(mdl_name), close_system(mdl_name, 0); end
    if exist(out_slx,'file'), delete(out_slx); end
    new_system(mdl_name);
    load_system('simulink');

    % ------------------------------------------------------------------
    % 3) Layout (coordenadas en píxeles del modelo)
    % ------------------------------------------------------------------
    % Bloques físicos a la izquierda; control a la derecha.
    yMid = 300;
    xVin = 60;  xL = 220;  xCS = 320;
    xMOS = 420; xD  = 520; xC  = 620;  xR    = 720;
    xVS  = 760;
    xPS_iL = 980; xPS_vC = 980;        % PS->Simulink converters
    xZOH   = 1120; xMPC = 1280; xZOHd = 1460;
    xCarr  = 1280; xCmp = 1460; xPSin = 1620;
    xLog   = 1820;

    % ------------------------------------------------------------------
    % 4) PARTE FÍSICA — bloques Simscape
    % ------------------------------------------------------------------
    % Solver Configuration (obligatorio en cualquier red Simscape).
    %  Habilitamos Local Solver con Backward-Euler a paso fijo Ts_sim:
    %  esto convierte la red Simscape (DAE continuo) a un sistema
    %  DISCRETO equivalente, eliminando la necesidad de ode23t y
    %  acelerando la simulación entre 10× y 30× sin pérdida apreciable
    %  de exactitud para los promedios DC (que son los relevantes tras
    %  el MA/ZOH del lado de control). Backward-Euler es A-estable y
    %  reproduce correctamente conmutaciones MOSFET/diodo a 50 kHz
    %  cuando Ts_sim ≤ Tsw/50 (cumplido: 200 ns << 400 ns).
    add_block('nesl_utility/Solver Configuration', [mdl_name '/Solver_Config'], ...
        'Position', [xVin, yMid+220, xVin+90, yMid+260]);
    set_param([mdl_name '/Solver_Config'], ...
        'UseLocalSolver',         'on', ...
        'LocalSolverChoice',      'NE_BACKWARD_EULER_ADVANCER', ...
        'LocalSolverSampleTime',  num2str(Ts_sim), ...
        'DoFixedCost',            'on', ...
        'MaxNonlinIter',          '3');

    % Fuente DC: Vin  (parámetro 'v0' en Simscape moderno)
    add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', ...
        [mdl_name '/Vin_src'], ...
        'Position', [xVin, yMid-30, xVin+50, yMid+60]);
    set_param([mdl_name '/Vin_src'], 'v0', 'p.Vin');

    % Inductor (IC: i_L_specify='on' + i_L)
    %  Cuando el predictor está en el lazo (modo deployment SIN sensor),
    %  arrancamos el inductor en su corriente de equilibrio i_L*=4.8 A.
    %  Justificación: el modelo bilineal del EKF asume CCM (i_L>0). Si
    %  iL0=0, el sistema entra en DCM durante el soft-start (el diodo
    %  se abre, v_C cuelga, i_L permanece en 0 hasta que d>D_min), y el
    %  EKF entrega valores erróneos que el L-MPC amplifica a través de
    %  Δ(iL_hat) en su estado aumentado, generando bang-bang. Arrancar
    %  en CCM evita esa zona donde el modelo del EKF no es válido.
    %  En modo open-loop o con sensor real (CCM forzado por la planta),
    %  conservamos iL0=0 para representar el arranque físico realista.
    if opts.predictor_in_loop && ~opts.use_iL_sensor
        iL0_circuit_str = 'p.iL_star';
        vC0_circuit_str = 'p.Vref';
    else
        iL0_circuit_str = 'p.iL0';
        vC0_circuit_str = 'p.vC0';
    end
    add_block('fl_lib/Electrical/Electrical Elements/Inductor', ...
        [mdl_name '/L'], ...
        'Position', [xL, yMid-25, xL+60, yMid+5]);
    set_param([mdl_name '/L'], 'l', 'p.L', ...
                                'i_L_specify', 'on', ...
                                'i_L', iL0_circuit_str);

    % Sensor de corriente (en serie con L) — SÓLO si opts.use_iL_sensor.
    % En el esquema "deployment" (predictor_in_loop=true) este bloque
    % NO se incluye: el inductor se conecta directamente al nodo de
    % switching, igual que en el prototipo físico. La medición de
    % i_L para validación se obtiene en post-proceso desde
    % Simscape Logging (simlog.L.i).
    if opts.use_iL_sensor
        add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', ...
            [mdl_name '/iL_sensor'], ...
            'Position', [xCS, yMid-25, xCS+60, yMid+5]);
    end

    % MOSFET (Ideal Semiconductor Switch). Parámetros: Ron, Goff, Vth.
    add_block('ee_lib/Semiconductors & Converters/Ideal Semiconductor Switch', ...
        [mdl_name '/MOSFET'], ...
        'Position', [xMOS, yMid+60, xMOS+60, yMOS_h(yMid)]);
    set_param([mdl_name '/MOSFET'], ...
        'Ron',  '1e-3', ...
        'Goff', '1e-9', ...
        'Vth',  '0.5');

    % Diodo (cátodo a salida, ánodo al nodo del switch). Defaults son
    % adecuados (modelo piecewise lineal). Sólo ajustamos Vf y Ron.
    add_block('ee_lib/Semiconductors & Converters/Diode', ...
        [mdl_name '/D1'], ...
        'Position', [xD, yMid-25, xD+60, yMid+5]);
    try
        set_param([mdl_name '/D1'], 'Vf', '0.3', 'Ron', '1e-3');
    catch
        % En algunas versiones los nombres pueden variar; se deja default.
    end

    % Capacitor (IC: vc_specify='on' + vc)
    add_block('fl_lib/Electrical/Electrical Elements/Capacitor', ...
        [mdl_name '/C'], ...
        'Position', [xC, yMid+60, xC+30, yMid+150]);
    set_param([mdl_name '/C'], 'c', 'p.C', ...
                                'vc_specify', 'on', ...
                                'vc', vC0_circuit_str);

    % Resistor de carga (parámetro 'R' en Simscape)
    add_block('fl_lib/Electrical/Electrical Elements/Resistor', ...
        [mdl_name '/R_load'], ...
        'Position', [xR, yMid+60, xR+30, yMid+150]);
    set_param([mdl_name '/R_load'], 'R', 'p.R');

    % --- PERTURBACION DE CARGA PERIODICA — gated por opts.load_step ---
    % Rama R_dist (= p.R) en serie con un interruptor ideal en paralelo con
    % R_load. El pulso lleva la carga efectiva de R a R/2 y permite observar
    % varios ciclos de rechazo de perturbaciones.
    if opts.load_step
        add_block('fl_lib/Electrical/Electrical Elements/Resistor', ...
            [mdl_name '/R_dist'], 'Position', [xR, yMid+200, xR+30, yMid+290]);
        set_param([mdl_name '/R_dist'], 'R', 'p.R');
        add_block('ee_lib/Semiconductors & Converters/Ideal Semiconductor Switch', ...
            [mdl_name '/SW_dist'], 'Position', [xR, yMid+310, xR+60, yMid+360]);
        set_param([mdl_name '/SW_dist'], 'Ron','1e-3', 'Goff','1e-9', 'Vth','0.5');
        add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
            [mdl_name '/GND_dist'], 'Position', [xR+0, yMid+380, xR+40, yMid+415]);
        add_block('simulink/Sources/Pulse Generator', [mdl_name '/Load_Pulse'], ...
            'Position', [xR-180, yMid+320, xR-120, yMid+350]);
        set_param([mdl_name '/Load_Pulse'], ...
            'Amplitude','1', ...
            'Period',num2str(opts.load_pulse_period), ...
            'PulseWidth',num2str(opts.load_pulse_width), ...
            'PhaseDelay',num2str(opts.load_pulse_phase), ...
            'SampleTime', num2str(Ts_sim));
        add_block('nesl_utility/Simulink-PS Converter', [mdl_name '/S2PS_dist'], ...
            'Position', [xR-90, yMid+320, xR-30, yMid+350]);
    end

    % Sensor de tensión (a través de R_load / C)
    add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', ...
        [mdl_name '/vC_sensor'], ...
        'Position', [xVS, yMid+60, xVS+50, yMid+150]);

    % Referencia eléctrica (tierra) — varias instancias para evitar
    % cruces excesivos
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
        [mdl_name '/GND_src'],   'Position', [xVin+10, yMid+150, xVin+50, yMid+185]);
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
        [mdl_name '/GND_mos'],   'Position', [xMOS+10, yMid+200, xMOS+50, yMid+235]);
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
        [mdl_name '/GND_C'],     'Position', [xC+0,   yMid+170, xC+40,  yMid+205]);
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
        [mdl_name '/GND_R'],     'Position', [xR+0,   yMid+170, xR+40,  yMid+205]);
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
        [mdl_name '/GND_VS'],    'Position', [xVS+0,  yMid+170, xVS+40, yMid+205]);

    % ------------------------------------------------------------------
    % 5) CONVERTIDORES PS <-> Simulink
    % ------------------------------------------------------------------
    % iL (PS -> Simulink) — SÓLO si el sensor está presente.
    if opts.use_iL_sensor
        add_block('nesl_utility/PS-Simulink Converter', [mdl_name '/PS2S_iL'], ...
            'Position', [xPS_iL, yMid-15, xPS_iL+60, yMid+15]);
        set_param([mdl_name '/PS2S_iL'], 'Unit', 'A');
        % Filtro de media móvil sobre i_L (ventana = un periodo PWM = N_pwm
        % muestras a Ts_sim). Extrae la componente DC de la corriente del
        % inductor, eliminando el rizado de conmutación. Esto NO afecta el
        % control (el sensor ya no entra al MPC), sólo permite una
        % comparación JUSTA frente al EKF, que también predice el DC.
        add_block('simulink/Discrete/Discrete FIR Filter', [mdl_name '/iL_MA'], ...
            'Position', [xPS_iL+70, yMid-15, xPS_iL+130, yMid+15]);
        set_param([mdl_name '/iL_MA'], ...
            'Coefficients', sprintf('ones(1,%d)/%d', N_pwm, N_pwm), ...
            'InitialStates', 'p.iL0', ...
            'SampleTime',   num2str(Ts_sim));
    end
    % vC (PS -> Simulink)
    add_block('nesl_utility/PS-Simulink Converter', [mdl_name '/PS2S_vC'], ...
        'Position', [xPS_vC, yMid+95, xPS_vC+60, yMid+125]);
    set_param([mdl_name '/PS2S_vC'], 'Unit', 'V');
    % Filtro de media móvil sobre v_C (misma ventana = N_pwm muestras).
    %  Crítico para la estabilidad del lazo cerrado: sin él, el ZOH a
    %  Ts_ctrl=Tsw muestrea v_C en un punto arbitrario del rizado de
    %  conmutación, inyectando un "ruido" de medición de ~0.2 Vpp en la
    %  entrada del EKF. Ese ruido se traduce vía el modelo bilineal en
    %  variaciones de iL_hat de ~0.4 A (std), que perturban al MPC.
    %  El MA extrae la componente DC verdadera de v_C, dándole al EKF
    %  una medida coherente con su modelo PROMEDIADO.
    add_block('simulink/Discrete/Discrete FIR Filter', [mdl_name '/vC_MA'], ...
        'Position', [xPS_vC+70, yMid+95, xPS_vC+130, yMid+125]);
    % InitialStates: arrancamos el FIR cargado con vC0 del condensador.
    % Sin esto, el FIR arranca en 0 y durante los primeros N_pwm pasos
    % entrega un promedio creciente desde 0 hasta v_C real; en lazo
    % cerrado eso confunde al MPC que ve vC≈0 durante el primer Ts_ctrl
    % y comanda duty máximo, disparando el bang-bang (verificado con
    % traza temporal: en t=0 vC_MA=0.48 V mientras la planta tiene 24 V).
    if opts.predictor_in_loop && ~opts.use_iL_sensor
        vC_MA_IC = 'p.Vref';
    else
        vC_MA_IC = 'p.vC0';
    end
    set_param([mdl_name '/vC_MA'], ...
        'Coefficients',  sprintf('ones(1,%d)/%d', N_pwm, N_pwm), ...
        'InitialStates', vC_MA_IC, ...
        'SampleTime',    num2str(Ts_sim));
    % gate (Simulink -> PS) hacia el MOSFET (señal binaria adimensional)
    add_block('nesl_utility/Simulink-PS Converter', [mdl_name '/S2PS_gate'], ...
        'Position', [xPSin, yMid+200, xPSin+60, yMid+230]);

    % ------------------------------------------------------------------
    % 6) LADO DE CONTROL — ZOH, MPC, PWM
    % ------------------------------------------------------------------
    % ZOH para muestreo del controlador (20 µs)
    if opts.use_iL_sensor
        add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_iL'], ...
            'Position', [xZOH, yMid-15, xZOH+50, yMid+15]);
        set_param([mdl_name '/ZOH_iL'], 'SampleTime', num2str(Ts_ctrl));
    end
    add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_vC'], ...
        'Position', [xZOH, yMid+95, xZOH+50, yMid+125]);
    set_param([mdl_name '/ZOH_vC'], 'SampleTime', num2str(Ts_ctrl));

    % Ruido de medida OPCIONAL en vC: se suma entre vC_MA y ZOH_vC (dominio de
    % senal, sin tocar la red Simscape). sigma en Voltios.
    if opts.meas_noise_sigma > 0
        add_block('simulink/Sources/Random Number', [mdl_name '/vC_noise'], ...
            'Position', [xZOH-60, yMid+150, xZOH-20, yMid+180]);
        set_param([mdl_name '/vC_noise'], 'Mean','0', ...
            'Variance', num2str(opts.meas_noise_sigma^2), 'SampleTime', num2str(Ts_ctrl));
        add_block('simulink/Math Operations/Add', [mdl_name '/vC_noise_sum'], ...
            'Position', [xZOH-10, yMid+100, xZOH+10, yMid+130], 'Inputs','++');
    end

    % MATLAB Function — wrapper al controlador real
    add_block('simulink/User-Defined Functions/MATLAB Function', ...
        [mdl_name '/MPC_Controller'], ...
        'Position', [xMPC, yMid+10, xMPC+150, yMid+110]);
    set_chart_code([mdl_name '/MPC_Controller'], build_mpc_wrapper_code(opts.auto_select_sensor));
    % Forzar sample time DISCRETO = Ts_ctrl en el chart MPC. Sin esto,
    % el chart hereda del solver continuo (al haber Memory en el lazo)
    % y mpc_step_sim se invoca a Ts_sim, lo que rompe la coherencia
    % temporal del L-MPC (cuyas matrices están construidas con Ts).
    set_chart_sample_time([mdl_name '/MPC_Controller'], Ts_ctrl);

    % Memory (1/z) para romper lazo algebraico introducido por la mezcla
    % de red Simscape (DAE continuo) con MATLAB Function que tiene
    % `coder.extrinsic` y `persistent` (Simulink no puede demostrar la
    % ausencia de feedthrough). El bloque Memory añade un delay de paso
    % menor sin alterar la dinámica significativamente.
    add_block('simulink/Discrete/Memory', [mdl_name '/MPC_Mem'], ...
        'Position', [xMPC+170, yMid+45, xMPC+210, yMid+75]);
    % IC = u_star (=0.5) cuando arrancamos en CCM. Sin esto, el predictor
    % EKF y el lazo PWM ven d_prev=0 en t=0 (inductor descargándose) y
    % el MPC reacciona con duty máximo, generando bang-bang. Con IC en
    % equilibrio el sistema se mantiene cerca del setpoint desde t=0.
    if opts.predictor_in_loop
        mpc_mem_X0 = 'p.u_star';
    else
        mpc_mem_X0 = '0';
    end
    set_param([mdl_name '/MPC_Mem'], 'X0', mpc_mem_X0);

    % ZOH a Ts_sim para cerrar contra la portadora (1 µs)
    add_block('simulink/Discrete/Zero-Order Hold', [mdl_name '/ZOH_d'], ...
        'Position', [xZOHd, yMid+45, xZOHd+50, yMid+75]);
    set_param([mdl_name '/ZOH_d'], 'SampleTime', num2str(Ts_sim));

    % Portadora sierra 0..1 a 50 kHz (Repeating Sequence Stair)
    add_block('simulink/Sources/Repeating Sequence Stair', ...
        [mdl_name '/Carrier'], ...
        'Position', [xCarr, yMid+150, xCarr+90, yMid+180]);
    set_param([mdl_name '/Carrier'], ...
        'OutValues', sprintf('(0:%d)''/%d', N_pwm-1, N_pwm), ...
        'tsamp',     num2str(Ts_sim));

    % Comparador d > carrier -> s
    add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        [mdl_name '/Comp'], ...
        'Position', [xCmp, yMid+95, xCmp+40, yMid+135]);
    set_param([mdl_name '/Comp'], 'Operator', '>');

    add_block('simulink/Signal Attributes/Data Type Conversion', ...
        [mdl_name '/Cast_s'], ...
        'Position', [xCmp+70, yMid+100, xCmp+120, yMid+130]);
    set_param([mdl_name '/Cast_s'], 'OutDataTypeStr', 'double');

    % ------------------------------------------------------------------
    % 6.b) PREDICTOR EKF DE i_L  (sustituye la medida iL hacia el MPC)
    % ------------------------------------------------------------------
    %  Inputs : (1) vC_meas  -> desde ZOH_vC
    %           (2) d_prev   -> desde MPC_Mem  (d aplicado en k-1)
    %  Output : iL_hat       -> hacia MPC_Controller/1  y  Log_iL_hat
    %
    %  El bloque ejecuta el EKF sobre el modelo promediado bilineal del
    %  Boost (lib/control/iL_predictor_ekf.m) y se valida en hardware
    %  TI C2000 vía codegen del subsistema.  El sensor iL_sensor del
    %  esquema Simscape PERMANECE en el modelo SOLO para registro y
    %  comparación con la predicción (no entra al lazo de control).
    add_block('simulink/User-Defined Functions/MATLAB Function', ...
        [mdl_name '/iL_Predictor'], ...
        'Position', [xMPC, yMid+260, xMPC+150, yMid+340]);
    set_chart_code([mdl_name '/iL_Predictor'], build_predictor_wrapper_code(opts.auto_select_sensor));

    % Constante sensor_present (=1): este modelo LLEVA sensor de corriente. La
    % validacion en linea (sensor_health_check) decide usarlo o caer a prediccion.
    if opts.auto_select_sensor
        add_block('simulink/Sources/Constant', [mdl_name '/sensor_present'], ...
            'Position', [xMPC-60, yMid+360, xMPC-20, yMid+390]);
        set_param([mdl_name '/sensor_present'], 'Value', '1', ...
            'SampleTime', num2str(Ts_ctrl));
    end
    % Mismo razonamiento que el MPC: forzar Ts_ctrl como sample time
    % discreto del chart predictor para que iL_predictor_step se invoque
    % EXACTAMENTE una vez por periodo de control. Si se hereda
    % implícitamente del solver continuo (Memory en el lazo), el EKF se
    % evalúa a Ts_sim y propaga su modelo Euler con paso Ts equivocado.
    set_chart_sample_time([mdl_name '/iL_Predictor'], Ts_ctrl);

    % ------------------------------------------------------------------
    % 7) LOGGING (mismo formato/nombres que ProgramTesis para reuso)
    % ------------------------------------------------------------------
    %  iL: si el sensor está presente, se registra desde ZOH_iL.
    %       si NO está presente (modo deployment), se registra
    %       directamente de Simscape Logging (variable simlog.L.i)
    %       — ver run_circuit_sim.m, que extrae iL desde simlog.
    if opts.use_iL_sensor
        sigs = {'iL','vC','Duty'};
    else
        sigs = {'vC','Duty'};
    end
    for i = 1:numel(sigs)
        add_block('simulink/Sinks/To Workspace', ...
            [mdl_name '/Log_' sigs{i}], ...
            'Position', [xLog, yMid-30+50*(i-1), xLog+80, yMid+50*(i-1)]);
        set_param([mdl_name '/Log_' sigs{i}], ...
            'VariableName', sigs{i}, ...
            'SaveFormat',   'Timeseries', ...
            'SampleTime',   num2str(Ts_ctrl));
    end

    % Log de la prediccion EKF (variable iL_hat). Se usa el MISMO
    % SampleTime que el sensor real para que las series sean
    % directamente comparables muestra a muestra.
    add_block('simulink/Sinks/To Workspace', ...
        [mdl_name '/Log_iL_hat'], ...
        'Position', [xLog, yMid+220, xLog+80, yMid+250]);
    set_param([mdl_name '/Log_iL_hat'], ...
        'VariableName', 'iL_hat', ...
        'SaveFormat',   'Timeseries', ...
        'SampleTime',   num2str(Ts_ctrl));

    add_block('simulink/Sources/Constant', [mdl_name '/Vref_const'], ...
        'Position', [xLog-160, yMid+170, xLog-100, yMid+200]);
    set_param([mdl_name '/Vref_const'], 'Value', 'p.Vref', ...
        'SampleTime', num2str(Ts_ctrl));
    add_block('simulink/Sinks/To Workspace', [mdl_name '/Log_Vref'], ...
        'Position', [xLog, yMid+170, xLog+80, yMid+200]);
    set_param([mdl_name '/Log_Vref'], ...
        'VariableName','Vref','SaveFormat','Timeseries', ...
        'SampleTime', num2str(Ts_ctrl));

    % Scope de diagnóstico. Con sensor se muxean 4 trazas [vC; iL_real; iL_hat; d]
    % para poder COMPARAR el estimado del EKF contra la corriente real EN EL MISMO
    % scope (antes solo se veia iL_real -> era imposible juzgar el EKF con sensor).
    % Sin sensor: 3 trazas [vC; iL_hat; d] (no hay iL_real medida).
    n_scope = 3; if opts.use_iL_sensor, n_scope = 4; end
    add_block('simulink/Signal Routing/Mux', [mdl_name '/MuxScope'], ...
        'Position', [xLog+120, yMid-20, xLog+130, yMid+90], 'Inputs', num2str(n_scope));
    add_block('simulink/Sinks/Scope', [mdl_name '/Scope'], ...
        'Position', [xLog+170, yMid-20, xLog+220, yMid+90]);
    set_param([mdl_name '/Scope'], 'NumInputPorts','1');

    % ------------------------------------------------------------------
    % 8) CONEXIONES (usando nombres reales de puertos verificados)
    % ------------------------------------------------------------------
    % Topología Boost:
    %   Vin(+) ─ L ─ iL_sensor ─┬─ Diodo ánodo  Diodo cátodo ─┬─ C ─┬─ R ─┬─ vCs(+) ── GND
    %                            │                            │     │     │
    %                          MOSFET drain                    │     │     │
    %                            │                                              │
    %                       MOSFET source ──── GND                              GND
    %   Vin(-) ──── GND                                                          │
    %
    % Puertos verificados (Simscape R2025b):
    %   DC Voltage Source : LConn1 (+) / RConn1 (-)
    %   L, R, C, Diodo    : LConn1 / RConn1 (Diodo: LConn1=ánodo, RConn1=cátodo)
    %   Current Sensor    : LConn1 (+ elec), RConn2 (- elec), RConn1 (señal PS)
    %   Voltage Sensor    : LConn1 (+ elec), RConn2 (- elec), RConn1 (señal PS)
    %   Ideal Switch      : LConn1 (gate PS), RConn1 (drain), RConn2 (source)
    %   Electrical Ref    : LConn1 (único)
    %   Solver Config     : RConn1
    %
    % NOTA CRÍTICA: en Simscape, `add_line` con handles/strings sólo
    % permite UNA conexión por puerto conservativo. Para BIFURCAR
    % (varios componentes en un mismo nodo) hay que usar la forma
    % por COORDENADAS: add_line(mdl, [x1 y1; x2 y2; ...]).
    % El último punto debe coincidir con el puerto destino; el primer
    % punto debe caer sobre la línea ya existente del nodo.

    % --- Conexiones simples por handle (1 destino por puerto fuente) ---
    % IMPORTANTE: para los puertos que luego se BIFURCARÁN (iLs.RConn2 y
    % D1.RConn1) NO usamos autorouting='on'. Si lo usáramos, Simulink
    % crearía un cable con waypoints en zig-zag que rompe la posterior
    % creación de ramas con add_line por coordenadas. Las conexiones
    % rectas (handle-based, sin autorouting) sí permiten bifurcar.
    pH = @(b) get_param([mdl_name '/' b],'PortHandles');
    add_line(mdl_name, 'Vin_src/LConn1', 'L/LConn1',          'autorouting','on'); % Vin+ -> L
    if opts.use_iL_sensor
        add_line(mdl_name, 'L/RConn1',   'iL_sensor/LConn1',  'autorouting','on'); % L -> iL+
        % iLs.RConn2 -> D1.LConn1  (primer conn del NODO 1; sin autorouting)
        ph_iLs = pH('iL_sensor'); ph_D = pH('D1');
        add_line(mdl_name, ph_iLs.RConn(2), ph_D.LConn(1));
    else
        % Sin sensor: L.RConn1 va DIRECTO al nodo de switching (D1.LConn1).
        % Esto se BIFURCARÁ a MOSFET.RConn1; por eso no usamos autorouting.
        ph_L = pH('L'); ph_D = pH('D1');
        add_line(mdl_name, ph_L.RConn(1), ph_D.LConn(1));
    end
    % D1.RConn1 -> C.LConn1  (primer conn del NODO 2; sin autorouting)
    ph_C = pH('C');
    add_line(mdl_name, ph_D.RConn(1), ph_C.LConn(1));
    % Vin- -> GND_src  (handle-based: este nodo se BIFURCARÁ a Solver_Config)
    pH = @(b) get_param([mdl_name '/' b],'PortHandles');
    ph_Vin_local = pH('Vin_src'); ph_GNDs = pH('GND_src');
    add_line(mdl_name, ph_Vin_local.RConn(1), ph_GNDs.LConn(1));
    add_line(mdl_name, 'MOSFET/RConn2',  'GND_mos/LConn1',    'autorouting','on'); % source(RConn2) -> GND
    add_line(mdl_name, 'C/RConn1',       'GND_C/LConn1',      'autorouting','on'); % C- -> GND
    add_line(mdl_name, 'R_load/RConn1',  'GND_R/LConn1',      'autorouting','on'); % R- -> GND
    add_line(mdl_name, 'vC_sensor/RConn2','GND_VS/LConn1',    'autorouting','on'); % vC- -> GND

    % --- Solver Configuration: debe estar conectado a la MISMA red física
    % que el resto del circuito. Lo hacemos bifurcando desde el cable
    % Vin_src.RConn1 → GND_src.LConn1.
    set_param([mdl_name '/Solver_Config'], 'Position', [xVin+90, yMid+260, xVin+180, yMid+300]);
    branch_to_port(mdl_name, 'Vin_src', 'RConn1', 'Solver_Config', 'RConn1');

    % --- Bifurcaciones (point-based add_line) ---
    % NODO 1 (entrada del switching): L.RConn1 (o iLs.RConn2 si hay sensor)
    %                                 + D.LConn1 + MOSFET.RConn1(drain)
    %   La conexión L->D (o iLs->D) ya existe. Añadimos branch a MOSFET drain (RConn1).
    if opts.use_iL_sensor
        branch_to_port(mdl_name, 'iL_sensor', 'RConn2', 'MOSFET', 'RConn1');
    else
        branch_to_port(mdl_name, 'L', 'RConn1', 'MOSFET', 'RConn1');
    end

    % NODO 2 (Vout, post-diodo): D.RConn1 + C.LConn1 + R.LConn1 + vCs.LConn1
    %   La conexión D->C ya existe. Añadimos branches a R y vCs.
    branch_to_port(mdl_name, 'D1', 'RConn1', 'R_load',     'LConn1');
    branch_to_port(mdl_name, 'D1', 'RConn1', 'vC_sensor',  'LConn1');

    % Rama de perturbacion de carga (R_dist + interruptor) en paralelo a R_load.
    %   Vout -> R_dist.LConn1 ; R_dist.RConn1 -> SW_dist.RConn1(drain) ;
    %   SW_dist.RConn2(source) -> GND_dist ; SW_dist.LConn1(gate) <- Step via PS.
    if opts.load_step
        branch_to_port(mdl_name, 'D1', 'RConn1', 'R_dist', 'LConn1');
        add_line(mdl_name, 'R_dist/RConn1',  'SW_dist/RConn1', 'autorouting','on');
        add_line(mdl_name, 'SW_dist/RConn2', 'GND_dist/LConn1','autorouting','on');
        add_line(mdl_name, 'S2PS_dist/RConn1','SW_dist/LConn1', 'autorouting','on');
        add_line(mdl_name, 'Load_Pulse/1',  'S2PS_dist/1',    'autorouting','on');
    end

    % --- Sensores físicos -> PS-Simulink converters (RConn1 = señal PS) ---
    if opts.use_iL_sensor
        add_line(mdl_name, 'iL_sensor/RConn1', 'PS2S_iL/LConn1');
    end
    add_line(mdl_name, 'vC_sensor/RConn1', 'PS2S_vC/LConn1');

    % --- Gate del MOSFET = LConn1 (entrada PS de control) ---
    add_line(mdl_name, 'S2PS_gate/RConn1', 'MOSFET/LConn1', 'autorouting','on');

    % --- Lado Simulink (señales) ----------------------------------------
    if opts.use_iL_sensor
        add_line(mdl_name, 'PS2S_iL/1',  'iL_MA/1',  'autorouting','on');
        add_line(mdl_name, 'iL_MA/1',    'ZOH_iL/1', 'autorouting','on');
    end
    add_line(mdl_name, 'PS2S_vC/1',  'vC_MA/1',  'autorouting','on');
    if opts.meas_noise_sigma > 0
        add_line(mdl_name, 'vC_MA/1',      'vC_noise_sum/1', 'autorouting','on');
        add_line(mdl_name, 'vC_noise/1',   'vC_noise_sum/2', 'autorouting','on');
        add_line(mdl_name, 'vC_noise_sum/1','ZOH_vC/1',      'autorouting','on');
    else
        add_line(mdl_name, 'vC_MA/1',    'ZOH_vC/1', 'autorouting','on');
    end
    % --- EKF PREDICTOR -------------------------------------------------
    %   El predictor SIEMPRE corre y siempre se registra en Log_iL_hat
    %   para poder compararse contra el sensor real (Log_iL).
    %
    %   Con opts.predictor_in_loop = true (default), la entrada de
    %   corriente del MPC viene del EKF (configuración DSP-real: el
    %   sensor de corriente NO se usa para el control, sólo para
    %   logging y validación).
    %
    %   Con opts.predictor_in_loop = false, el MPC usa el sensor real
    %   (modo de validación del predictor en LAZO ABIERTO). Esta opción
    %   es útil para verificar la precisión del EKF antes de cerrar
    %   el lazo, sin que la inestabilidad eventual del lazo cerrado
    %   contamine la métrica.
    add_line(mdl_name, 'ZOH_vC/1',         'iL_Predictor/1', 'autorouting','on');
    add_line(mdl_name, 'MPC_Mem/1',        'iL_Predictor/2', 'autorouting','on');
    if opts.predictor_in_loop
        add_line(mdl_name, 'iL_Predictor/1',   'MPC_Controller/1', 'autorouting','on');
    else
        add_line(mdl_name, 'ZOH_iL/1',         'MPC_Controller/1', 'autorouting','on');
    end
    add_line(mdl_name, 'ZOH_vC/1',         'MPC_Controller/2', 'autorouting','on');
    % --- Seleccion automatica de fuente: sensor de corriente a puertos 3/4 ---
    %   i_meas (ZOH_iL) y sensor_present alimentan tanto al predictor (para la
    %   validacion/canal B del EKF) como al MPC (para la proteccion precisa).
    if opts.auto_select_sensor
        add_line(mdl_name, 'ZOH_iL/1',         'iL_Predictor/3',   'autorouting','on');
        add_line(mdl_name, 'sensor_present/1', 'iL_Predictor/4',   'autorouting','on');
        add_line(mdl_name, 'ZOH_iL/1',         'MPC_Controller/3', 'autorouting','on');
        add_line(mdl_name, 'sensor_present/1', 'MPC_Controller/4', 'autorouting','on');
    end
    add_line(mdl_name, 'MPC_Controller/1', 'MPC_Mem/1', 'autorouting','on');
    add_line(mdl_name, 'MPC_Mem/1',        'ZOH_d/1', 'autorouting','on');
    add_line(mdl_name, 'ZOH_d/1',    'Comp/1',   'autorouting','on');
    add_line(mdl_name, 'Carrier/1',  'Comp/2',   'autorouting','on');
    add_line(mdl_name, 'Comp/1',     'Cast_s/1', 'autorouting','on');
    add_line(mdl_name, 'Cast_s/1',   'S2PS_gate/1', 'autorouting','on');
    % Logging
    if opts.use_iL_sensor
        add_line(mdl_name, 'ZOH_iL/1',       'Log_iL/1',     'autorouting','on');
    end
    add_line(mdl_name, 'ZOH_vC/1',       'Log_vC/1',     'autorouting','on');
    add_line(mdl_name, 'ZOH_d/1',        'Log_Duty/1',   'autorouting','on');
    add_line(mdl_name, 'Vref_const/1',   'Log_Vref/1',   'autorouting','on');
    add_line(mdl_name, 'iL_Predictor/1', 'Log_iL_hat/1', 'autorouting','on');
    % Scope
    add_line(mdl_name, 'ZOH_vC/1',   'MuxScope/1', 'autorouting','on');
    if opts.use_iL_sensor
        % [vC; iL_real; iL_hat; d]: se ve el EKF (traza 3) contra la corriente
        % real medida (traza 2) en el mismo scope -> se puede juzgar el estimador.
        add_line(mdl_name, 'ZOH_iL/1',       'MuxScope/2', 'autorouting','on');
        add_line(mdl_name, 'iL_Predictor/1', 'MuxScope/3', 'autorouting','on');
        add_line(mdl_name, 'ZOH_d/1',        'MuxScope/4', 'autorouting','on');
    else
        % Sin sensor: [vC; iL_hat; d] (no hay iL_real medida que mostrar).
        add_line(mdl_name, 'iL_Predictor/1', 'MuxScope/2', 'autorouting','on');
        add_line(mdl_name, 'ZOH_d/1',        'MuxScope/3', 'autorouting','on');
    end
    add_line(mdl_name, 'MuxScope/1', 'Scope/1',    'autorouting','on');

    % ------------------------------------------------------------------
    % 9) Solver del modelo
    %
    %    Estrategia de RENDIMIENTO MÁXIMO:
    %      - El bloque Solver Configuration usa Local Solver (Backward-
    %        Euler) a Ts_sim, lo que discretiza la red Simscape.
    %      - Con la red ya discreta, el solver del modelo puede ser
    %        FIXED-STEP DISCRETE (sin integración numérica): Simulink
    %        sólo propaga muestras a Ts_sim.
    %      - El conjunto Local Solver + FixedStepDiscrete es el flujo
    %        recomendado por MathWorks para electronics de potencia y
    %        es típicamente 10–30× más rápido que ode23t variable-step
    %        manteniendo precisión equivalente para promedios DC.
    % ------------------------------------------------------------------
    set_param(mdl_name, ...
        'SolverType',      'Fixed-step', ...
        'Solver',          'FixedStepDiscrete', ...
        'FixedStep',       num2str(Ts_sim), ...
        'StartTime',       '0', ...
        'StopTime',        num2str(opts.Tstop), ...
        'SaveFormat',      'Dataset', ...
        'SaveOutput',      'on', ...
        'ReturnWorkspaceOutputs','off');

    % Simscape Logging: lo necesitamos SÓLO para extraer simlog.L.i para
    % validación de la predicción. Decimando por N_pwm guardamos 1 muestra
    % por periodo PWM (=Ts_ctrl), suficiente para reconstruir el promedio.
    set_param(mdl_name, ...
        'SimscapeLogType',          'all', ...
        'SimscapeLogName',          'simlog', ...
        'SimscapeLogDecimation',    N_pwm);

    % Preparacion comun: iguala Run directo de Simulink con run_circuit_sim.
    % El callback usa el model workspace guardado como fuente por defecto,
    % sincroniza la planta con el predictor y limpia todos los persistentes.
    set_param(mdl_name, 'InitFcn', ...
        'prepare_circuit_simulation(bdroot);');

    % PreLoadFcn: añadir lib/ local al path automáticamente cuando se
    % abra el .slx desde el GUI de Simulink. Esto evita el error
    % "Undefined function 'mpc_step_sim'" cuando el usuario ejecuta el
    % modelo sin haber llamado antes a run_circuit_sim.m. Usa una ruta
    % RELATIVA al .slx, manteniendo la portabilidad de la carpeta
    % EsquemaCircuital/ completa.
    preload = [ ...
        'try, ' ...
        'this_dir = fileparts(which(bdroot)); ' ...
            'project_dir = fileparts(this_dir); ' ...
            'if isfolder(project_dir), addpath(project_dir); end; ' ...
        'lib_dir = fullfile(this_dir, ''..'', ''lib''); ' ...
        'if isfolder(lib_dir), addpath(genpath(lib_dir)); end; ' ...
        'catch, end;'];
    set_param(mdl_name, 'PreLoadFcn', preload);

    % Workspace del modelo
    hws = get_param(mdl_name, 'modelworkspace');
    assignin(hws, 'p',       p);
    assignin(hws, 'Ts_ctrl', Ts_ctrl);
    assignin(hws, 'Ts_sim',  Ts_sim);

    % ------------------------------------------------------------------
    % 10) Guardar
    % ------------------------------------------------------------------
    % opts.save=false permite CONSTRUIR el modelo EN MEMORIA sin persistirlo:
    % add_block/add_line/sim NO necesitan Java, pero save_system SI. En una
    % MATLAB sin JRE (libjvm.so ausente) esto permite construir+simular el
    % modelo con sensor (que de otro modo aborta en save_system). El modelo
    % queda cargado en memoria para sim() directo (no via run_circuit_sim).
    if ~isfield(opts,'save'), opts.save = true; end
    if opts.save
        save_system(mdl_name, out_slx);
        if opts.open
            open_system(mdl_name);
        else
            close_system(mdl_name, 0);
        end
    end

    fprintf('\n[OK] Esquema circuital generado:\n     %s\n', out_slx);
    fprintf('     Vin=%.1fV  L=%.0fuH  C=%.0fuF  R=%.0f ohm  fsw=%.0fkHz\n', ...
            p.Vin, p.L*1e6, p.C*1e6, p.R, p.fsw/1e3);
    fprintf('     Ts_sim<=%.0e s  |  Ts_ctrl=%.0e s  |  Tstop=%.3f s\n', ...
            Ts_sim, Ts_ctrl, opts.Tstop);
    fprintf('     Ejecutar:  run_circuit_sim();\n\n');
end

% =========================================================================
% Helpers
% =========================================================================
function y = yMOS_h(yMid)
% Altura inferior del bloque MOSFET (drain arriba, source abajo).
    y = yMid + 200;
end

function tf = check_toolbox_installed(name)
%CHECK_TOOLBOX_INSTALLED  True solo si la toolbox está realmente instalada.
%  No basta con license('test',...): puede devolver true aunque la toolbox
%  no esté presente. Verificamos en `ver` (lista de productos instalados).
    tf = false;
    try
        v = ver(name);
        tf = ~isempty(v);
    catch
        tf = false;
    end
end

function code = build_mpc_wrapper_code(auto_sel)
%  Reusa mpc_step_sim de ProgramTesis vía coder.extrinsic. Idéntico al
%  patrón de build_switching_model.m para garantizar coherencia.
%  auto_sel=true -> 4 entradas (iL, vC, i_meas, sensor_present) para la
%  seleccion automatica de fuente; false -> firma historica (iL, vC).
    if nargin < 1, auto_sel = false; end
    if auto_sel
        code = sprintf([ ...
            'function d = mpc_step(iL, vC, i_meas, sensor_present)\n' ...
            '%%#codegen\n' ...
            'coder.extrinsic(''mpc_step_sim'');\n' ...
            'persistent t_k\n' ...
            'if isempty(t_k), t_k = 0; end\n' ...
            'd = 0;\n' ...
            'd = mpc_step_sim(iL, vC, t_k, i_meas, sensor_present>0.5);\n' ...
            't_k = t_k + 20e-6;\n' ...
            'end\n']);
    else
        code = sprintf([ ...
            'function d = mpc_step(iL, vC)\n' ...
            '%%#codegen\n' ...
            'coder.extrinsic(''mpc_step_sim'');\n' ...
            'persistent t_k\n' ...
            'if isempty(t_k), t_k = 0; end\n' ...
            'd = 0;\n' ...
            'd = mpc_step_sim(iL, vC, t_k);\n' ...
            't_k = t_k + 20e-6;\n' ...
            'end\n']);
    end
end

function code = build_predictor_wrapper_code(auto_sel)
%  Wrapper Simulink del EKF que estima i_L. Reusa iL_predictor_step de
%  lib/control/ vía coder.extrinsic. Misma estrategia que el wrapper
%  MPC para mantener un único punto de entrada al algoritmo.
%  auto_sel=true -> 4 entradas (vC, d_prev, i_meas, sensor_present).
    if nargin < 1, auto_sel = false; end
    if auto_sel
        code = sprintf([ ...
            'function iL_hat = iL_predictor(vC, d_prev, i_meas, sensor_present)\n' ...
            '%%#codegen\n' ...
            'coder.extrinsic(''iL_predictor_step'');\n' ...
            'iL_hat = 0;\n' ...
            'iL_hat = iL_predictor_step(vC, d_prev, i_meas, sensor_present>0.5);\n' ...
            'end\n']);
    else
        code = sprintf([ ...
            'function iL_hat = iL_predictor(vC, d_prev)\n' ...
            '%%#codegen\n' ...
            'coder.extrinsic(''iL_predictor_step'');\n' ...
            'iL_hat = 0;\n' ...
            'iL_hat = iL_predictor_step(vC, d_prev);\n' ...
            'end\n']);
    end
end

function set_chart_code(blk, code)
    S  = sfroot();
    mf = S.find('-isa','Stateflow.EMChart','Path', blk);
    if isempty(mf)
        error('build_circuit_model:ChartNotFound', ...
              'No se encontró el chart MATLAB Function en %s', blk);
    end
    mf.Script = code;
end

function set_chart_sample_time(blk, Ts)
%SET_CHART_SAMPLE_TIME  Fija sample time DISCRETO en un MATLAB Function.
%  Aplica el ajuste tanto al EMChart (Stateflow) como al subsistema
%  Simulink subyacente. Necesario para que el chart NO herede tiempo
%  continuo del solver (cuando hay Memory u otros bloques continuos
%  en el lazo de feedback).
%
%  IMPORTANTE: ChartUpdate y SampleTime son propiedades del PROPIO
%  EMChart, no del subsistema padre (mf.up). Acceder a mf.up devuelve
%  un Simulink.SubSystem que no expone esas propiedades, dejando el
%  chart en INHERITED/-1, lo que provoca que se ejecute a la frecuencia
%  del solver (Ts_sim) en lugar de Ts_ctrl. El efecto es DEVASTADOR en
%  lazo cerrado: el predictor avanza el modelo Ts=20 µs en cada
%  llamada de 400 ns, simulando 50× la dinámica real y explotando.
    S  = sfroot();
    mf = S.find('-isa','Stateflow.EMChart','Path', blk);
    if isempty(mf)
        error('build_circuit_model:ChartNotFound', ...
              'No se encontró el chart MATLAB Function en %s', blk);
    end
    % Propiedades a nivel del EMChart (NO del subsystem padre).
    try, mf.ChartUpdate = 'DISCRETE'; catch, end
    try, mf.SampleTime  = num2str(Ts); catch, end
    % Por seguridad también lo intentamos a nivel del bloque Simulink.
    try, set_param(blk, 'SampleTime', num2str(Ts)); catch, end
end

function branch_to_port(mdl, srcBlk, srcPortType, dstBlk, dstPortType)
%BRANCH_TO_PORT  Crea una bifurcación física en Simscape.
%  Encuentra la línea ya conectada al puerto srcBlk/srcPortType, toma su
%  punto medio (que está GARANTIZADAMENTE sobre el cable existente) y
%  desde ahí lanza una rama ortogonal hasta dstBlk/dstPortType.
%  Esta es la única forma admitida por Simscape de crear nodos con más
%  de 2 ramas.
    line_h = get_line_at_port(mdl, srcBlk, srcPortType);
    pts_existing = get_param(line_h, 'Points');  % Nx2 [x y; ...]
    dst_pos = get_port_position(mdl, dstBlk, dstPortType);
    % Estrategia robusta: encontrar un punto sobre la línea existente que
    % comparta la coordenada del destino (evitando atravesar bloques).
    % Probamos varios candidatos, en orden de preferencia:
    %   1) Intersección horizontal: y_segmento = dst.y? raro pero posible.
    %   2) Intersección vertical: el segmento horizontal cuya x cubre dst.x
    %   3) Puntos medios e intermedios.
    candidates = generate_branch_candidates(pts_existing, dst_pos);
    success = false; lastErr = [];
    for cIdx = 1:numel(candidates)
        p0 = candidates{cIdx};
        % Construir el camino de p0 al puerto destino (ortogonal en L)
        if p0(1) == dst_pos(1) || p0(2) == dst_pos(2)
            pts = [p0; dst_pos];
        else
            pts = [ p0;
                    p0(1),       dst_pos(2);
                    dst_pos(1),  dst_pos(2) ];
        end
        try
            add_line(mdl, pts);
            success = true;
            break;
        catch ME
            lastErr = ME;
        end
    end
    if ~success
        rethrow(lastErr);
    end
end

function cands = generate_branch_candidates(pts_existing, dst)
% Devuelve una lista de coordenadas {[x y], ...} sobre la línea existente,
% priorizando puntos cuya x o y coincidan con el destino (para crear caminos
% rectos sin atravesar bloques).
    cands = {};
    n = size(pts_existing,1);
    % 1) Para cada segmento, busca punto con misma x o misma y que dst
    for i = 1:n-1
        a = pts_existing(i,:); b = pts_existing(i+1,:);
        if a(2) == b(2)  % segmento horizontal
            xmin = min(a(1),b(1)); xmax = max(a(1),b(1));
            if dst(1) >= xmin && dst(1) <= xmax
                cands{end+1} = [dst(1), a(2)]; %#ok<AGROW>
            end
        elseif a(1) == b(1)  % segmento vertical
            ymin = min(a(2),b(2)); ymax = max(a(2),b(2));
            if dst(2) >= ymin && dst(2) <= ymax
                cands{end+1} = [a(1), dst(2)]; %#ok<AGROW>
            end
        end
    end
    % 2) Puntos medios de cada segmento
    for i = 1:n-1
        cands{end+1} = round((pts_existing(i,:) + pts_existing(i+1,:))/2); %#ok<AGROW>
    end
    % 3) Waypoints intermedios (esquinas)
    for k = 2:n-1
        cands{end+1} = pts_existing(k,:); %#ok<AGROW>
    end
end

function lh = get_line_at_port(mdl, blk, portType)
%  Devuelve el handle de la línea conectada al puerto indicado.
    LH = get_param([mdl '/' blk], 'LineHandles');
    % portType ej: 'RConn2' -> field 'RConn', index 2
    [tok, ~] = regexp(portType, '^([LR]Conn)(\d+)$', 'tokens', 'match');
    if isempty(tok)
        error('build_circuit_model:BadPortType', ...
              'Tipo de puerto inválido: %s', portType);
    end
    fld = tok{1}{1};
    idx = str2double(tok{1}{2});
    arr = LH.(fld);
    if idx > numel(arr) || arr(idx) < 0
        error('build_circuit_model:NoLine', ...
              'No hay línea conectada a %s/%s', blk, portType);
    end
    lh = arr(idx);
end

function pos = get_port_position(mdl, blk, portType)
    pc = get_param([mdl '/' blk], 'PortConnectivity');
    pos = [];
    for k = 1:numel(pc)
        if strcmp(pc(k).Type, portType)
            pos = pc(k).Position;
            return;
        end
    end
    error('build_circuit_model:PortNotFound', ...
          'Puerto %s no encontrado en %s', portType, blk);
end

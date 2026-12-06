function p = prepare_circuit_simulation(mdl, p_override)
%PREPARE_CIRCUIT_SIMULATION  Inicializa una corrida de forma determinista.
%
% Comparte la preparacion entre run_circuit_sim y el boton Run de Simulink:
% mismos parametros, condiciones iniciales y estados persistentes limpios.

    if nargin < 1 || isempty(mdl)
        mdl = bdroot;
    end

    if nargin >= 2 && ~isempty(p_override)
        p = p_override;
    else
        p = [];
        try
            hws = get_param(mdl, 'modelworkspace');
            p = evalin(hws, 'p');
        catch
        end
        if isempty(p)
            try
                p = evalin('base', 'p');
            catch
                p = boost_config_sim();
            end
        end
    end

    % El predictor arranca en CCM; la planta debe arrancar en el mismo estado.
    if isfield(p, 'iL0_pred') && isfield(p, 'vC0_pred') && ...
            isfield(p, 'ekf_update_enable') && p.ekf_update_enable
        p.iL0 = p.iL0_pred;
        p.vC0 = p.vC0_pred;
        p.x0 = [p.iL0; p.vC0];
    end

    assignin('base', 'p', p);

    try
        hws = get_param(mdl, 'modelworkspace');
        assignin(hws, 'p', p);
    catch ME
        warning('prepare_circuit_simulation:ModelWorkspace', ...
                'No se pudo sincronizar el model workspace: %s', ME.message);
    end

    % Reset del estado de cada bloque con persistentes antes de simular.
    clear mpc_step_sim iL_predictor_step iL_ekf ...
          pi_mpc_controller disturbance_detector gain_scheduler ...
          overcurrent_supervisor sensor_health_check
end

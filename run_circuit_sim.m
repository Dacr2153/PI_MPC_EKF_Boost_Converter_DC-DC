function simOut = run_circuit_sim(opts)
%RUN_CIRCUIT_SIM  Ejecuta Boost_Circuit_MPC.slx (esquema circuital Simscape).
%
%  Requiere que el modelo .slx exista en models/. Si no existe, lanza error;
%  para generarlo, invocar build_circuit_model() primero.
%  Usa la copia LOCAL de los archivos de control en EsquemaCircuital/lib/
%  (autocontenida — la carpeta se puede transportar sin ProgramTesis).
%
%  USO:
%      simOut = run_circuit_sim();
%      simOut = run_circuit_sim(struct('Tstop',0.05,'force_rebuild',true));
%
%  Opciones (struct opts, todos opcionales):
%      Tstop          [s]      duración (default p.Tstop)
%      force_rebuild  logical  (reservado, no implementado aún)
%      plot_results   logical  figura iL/vC/Duty (default true)
%
%  Salida: objeto Simulink.SimulationOutput con logsout (iL, vC, Duty, Vref).
%
%  Autor: Plan de corrección — Universidad Distrital FJC, 2026

    if nargin < 1, opts = struct(); end
    if ~isfield(opts,'force_rebuild'), opts.force_rebuild = false; end
    if ~isfield(opts,'plot_results'),  opts.plot_results  = true;  end
    % El replay/observador usa el shunt (i_in==iL) por defecto -> el estimado
    % SIGUE las perturbaciones. false = replay sensorless (limite fisico).
    if ~isfield(opts,'replay_use_shunt'), opts.replay_use_shunt = true; end

    here = fileparts(mfilename('fullpath'));
    addpath(here);

    % Carpeta lib/ local (autocontenida — copia de los códigos del MPC)
    lib_dir = fullfile(here, 'lib');
    if ~isfolder(lib_dir)
        error('run_circuit_sim:LibNotFound', ...
              'No se encontró la carpeta lib/ local en: %s', lib_dir);
    end
    addpath(genpath(lib_dir));

    % Allow caller to override the default parameters by passing opts.p
    if isfield(opts, 'p') && ~isempty(opts.p)
        p = opts.p;
    else
        p = boost_config_sim();
    end
    if ~isfield(opts,'Tstop'), opts.Tstop = p.Tstop; end

    % Localizar / generar modelo (opts.model permite variantes, p.ej. la copia
    % con drivers de perturbacion Boost_Circuit_MPC_dist para la disturbance_suite)
    if isfield(opts,'model') && ~isempty(opts.model), mdl = opts.model; else, mdl = 'Boost_Circuit_MPC_sensor'; end
    slx     = fullfile(here, 'models', [mdl '.slx']);
    if ~exist(slx, 'file')
        error('run_circuit_sim:NoModel', ...
              'No se encontró el modelo: %s', slx);
    end

    if ~bdIsLoaded(mdl), load_system(slx); end

    p = prepare_circuit_simulation(mdl, p);
    fprintf('[run_circuit_sim] Condiciones iniciales: iL0=%.3f A, vC0=%.3f V\n', ...
            p.iL0, p.vC0);

    % Ejecutar
    fprintf('[run_circuit_sim] sim(%s) Tstop=%.3f s ...\n', mdl, opts.Tstop);
    t0 = tic;
    simOut = sim(mdl, 'StopTime', num2str(opts.Tstop), ...
                      'ReturnWorkspaceOutputs','on');
    fprintf('[run_circuit_sim] Completado en %.2f s reales.\n', toc(t0));

    if opts.plot_results
        p.replay_use_shunt = opts.replay_use_shunt;   % pasar el flag a la subfuncion
        plot_results(simOut, p);
    end
end

% -------------------------------------------------------------------------
function plot_results(simOut, p)
    iL = []; vC = []; Duty = []; iL_hat = [];
    % 1) Intentar logsout
    try
        logs = simOut.get('logsout');
        if ~isempty(logs)
            try, iL   = logs.get('iL').Values;   catch, end
            vC   = logs.get('vC').Values;
            Duty = logs.get('Duty').Values;
            try, iL_hat = logs.get('iL_hat').Values; catch, end
        end
    catch
    end
    % 2) Salidas To Workspace en simOut (por ReturnWorkspaceOutputs)
    if isempty(vC)
        try
            try, iL   = simOut.iL; catch, end
            vC   = simOut.vC;
            Duty = simOut.Duty;
            try, iL_hat = simOut.iL_hat; catch, end
        catch
        end
    end
    % 3) Base workspace (último recurso)
    if isempty(vC)
        try, iL   = evalin('base','iL');   catch, end
        vC   = evalin('base','vC');
        Duty = evalin('base','Duty');
        try, iL_hat = evalin('base','iL_hat'); catch, end
    end

    % 4) FALLBACK: si NO hubo Log_iL (modo deployment sin sensor),
    %    extraer i_L directamente del Inductor vía Simscape Logging.
    %    Aplicamos en post-proceso la misma media móvil (ventana =
    %    1 periodo PWM) usada en el flujo con sensor, para que la
    %    comparación con el EKF sea sobre la misma señal DC promediada.
    if isempty(iL)
        try
            simlog   = simOut.get('simlog');
            iL_raw_t = simlog.L.i.series.time;
            iL_raw_v = simlog.L.i.series.values('A');
            Ts_ctrl  = p.Ts;
            % Con SimscapeLogDecimation = N_pwm, la malla de simlog ya
            % está a Ts_ctrl. Aplicamos un MA causal sobre la traza
            % decimada (3 muestras) sólo para suavizar pequeñas
            % oscilaciones residuales por el aliasing del decimado.
            % Si la traza viniera más fina, la decimamos a Ts_ctrl.
            if numel(iL_raw_t) > 1
                dt_avg = median(diff(iL_raw_t));
                if dt_avg < 0.5*Ts_ctrl
                    % traza fina: decimar interpolando
                    t_zoh = (iL_raw_t(1):Ts_ctrl:iL_raw_t(end))';
                    y_zoh = interp1(iL_raw_t, iL_raw_v, t_zoh, 'linear','extrap');
                else
                    t_zoh = iL_raw_t;
                    y_zoh = iL_raw_v;
                end
                % MA corto (3 muestras) para suavizar
                if numel(y_zoh) >= 3
                    y_zoh = filter(ones(3,1)/3, 1, y_zoh);
                end
            else
                t_zoh = iL_raw_t; y_zoh = iL_raw_v;
            end
            iL = timeseries(y_zoh, t_zoh, 'Name','iL_from_simlog');
            fprintf(['[run_circuit_sim] i_L extraído desde simlog.L.i ' ...
                     '(no hay sensor en el circuito, modo deployment).\n']);
        catch ME
            warning('run_circuit_sim:NoSimlog', ...
                    'No se pudo recuperar i_L de simlog: %s', ME.message);
        end
    end

    % ----- Métricas de error de predicción (sobre muestras comunes) -----
    have_pred = ~isempty(iL_hat) && ~isempty(iL);
    if have_pred
        % Garantizar misma malla temporal: ambos están en SampleTime=Ts_ctrl
        t_iL  = iL.Time;     y_iL  = iL.Data(:);
        t_hat = iL_hat.Time; y_hat = iL_hat.Data(:);
        % Interpolar la predicción a la malla del sensor (deberían coincidir)
        y_hat_i = interp1(t_hat, y_hat, t_iL, 'previous', 'extrap');
        err     = y_iL - y_hat_i;

        rmse = sqrt(mean(err.^2));
        mae  = mean(abs(err));
        emax = max(abs(err));

        % Métricas en régimen estacionario (último 50 % de la simulación)
        idx_ss   = t_iL >= 0.5 * t_iL(end);
        rmse_ss  = sqrt(mean(err(idx_ss).^2));
        mae_ss   = mean(abs(err(idx_ss)));
        emax_ss  = max(abs(err(idx_ss)));
    end

    % --- v3 (estimador PRECISO) para superponer en la Figura 1 ---------
    % Corre v3 desacoplado sobre (vC,d) logueados (igual que el replay
    % offline de mas abajo) para mostrar EN LA MISMA grafica del sistema la
    % corriente real (azul), el estimado del lazo/control (rojo, plano v1) y
    % el observador preciso v3 (verde). Asi la figura principal es
    % autoexplicativa: la precision vive en la curva verde.
    % El observador usa el SHUNT (canal B): en un boost i_in == iL, asi que la
    % corriente logueada del sensor se re-alimenta como 3er argumento del EKF ->
    % la carga es PLENAMENTE observable y el estimado SIGUE las perturbaciones
    % (RMSE ~0.02 A vs ~2.4 A del replay sensorless con NaN). Poner
    % opts.replay_use_shunt=false vuelve al replay sensorless (prueba del limite
    % fisico: solo vC,d -> el estimado NO puede seguir los escalones).
    replay_use_shunt = ~isfield(p,'replay_use_shunt') || p.replay_use_shunt;
    iL_hat_v3_fig = [];
    if ~isempty(iL) && exist('iL_ekf','file') == 2
        try
            tg  = iL.Time(:);
            vCg = interp1(vC.Time(:),   vC.Data(:),   tg, 'previous','extrap');
            dg  = interp1(Duty.Time(:), Duty.Data(:), tg, 'previous','extrap');
            if replay_use_shunt, iinG = iL.Data(:); else, iinG = nan(size(tg)); end
            clear iL_ekf
            Nq = numel(tg); iL_hat_v3_fig = zeros(Nq,1); dpv = p.u_star;
            for kk = 1:Nq
                iL_hat_v3_fig(kk) = iL_ekf(vCg(kk), dpv, iinG(kk));
                dpv = dg(kk);
            end
            clear iL_ekf
        catch
            iL_hat_v3_fig = [];
        end
    end

    % ----- Figura ----------------------------------------------------
    figure('Name','Boost — Predictor EKF de i_L (Simscape)','Color','w', ...
           'Position',[120 80 1100 820]);
    nrows = 4;
    subplot(nrows,1,1);
        plot(vC.Time*1e3, vC.Data, 'b'); hold on; yline(p.Vref,'r--');
        grid on; ylabel('v_C [V]');
        title('Boost\_Circuit\_MPC — Predicción EKF de i_L (esquema circuital Simscape)');
    subplot(nrows,1,2);
        if ~isempty(iL)
            plot(iL.Time*1e3, iL.Data, 'b', 'DisplayName','i_L real'); hold on;
        end
        if ~isempty(iL_hat)
            plot(iL_hat.Time*1e3, iL_hat.Data, 'r--', 'LineWidth', 1.2, ...
                 'DisplayName','i_L en lazo (control, v1 plano)');
            hold on;
        end
        if ~isempty(iL_hat_v3_fig)
            if replay_use_shunt, nm='i_L EKF v3 (observador, shunt i_{in})';
            else,                nm='i_L EKF v3 (observador sensorless)'; end
            plot(iL.Time*1e3, iL_hat_v3_fig, 'Color',[0 0.6 0], ...
                 'LineStyle','--', 'LineWidth', 1.4, 'DisplayName', nm);
            hold on;
        end
        grid on; ylabel('i_L [A]'); legend('Location','best');
    subplot(nrows,1,3);
        % Error del OBSERVADOR (verde) si está disponible: e = iL_real - iL_hat_v3.
        % Con shunt sigue la carga -> error ~±0.05 A (vs la onda cuadrada ±6 A del
        % estimado del control en lazo, que se muestra en gris fino de referencia).
        if ~isempty(iL_hat_v3_fig)
            err_obs = iL.Data(:) - iL_hat_v3_fig(:);
            if have_pred
                plot(t_iL*1e3, err, 'Color',[0.6 0.6 0.6], 'LineWidth',0.5, ...
                     'DisplayName','e control (en lazo)'); hold on;
            end
            plot(iL.Time*1e3, err_obs, 'm', 'LineWidth',1.1, ...
                 'DisplayName','e observador (EKF v3)'); grid on;
            if replay_use_shunt, obl='shunt'; else, obl='sensorless'; end
            ylabel(sprintf('e_{i_L} obs (%s) [A]', obl));
            yline(0,'k:','HandleVisibility','off'); legend('Location','best');
        elseif have_pred
            plot(t_iL*1e3, err, 'm'); grid on;
            ylabel('e_{i_L} = i_L - i_L^{hat} [A]');
            yline(0,'k:');
        else
            plot(iL.Time*1e3, iL.Data*0, 'k'); grid on;
            ylabel('e_{i_L} (sin predicción)');
        end
    subplot(nrows,1,4);
        plot(Duty.Time*1e3, Duty.Data, 'b'); grid on;
        ylabel('d'); xlabel('t [ms]');
        ylim([p.u_min-0.05, p.u_max+0.05]);

    % Guardar figura PNG (útil en modo -batch)
    here = fileparts(mfilename('fullpath'));
    out_dir = fullfile(here,'results');
    if ~isfolder(out_dir), mkdir(out_dir); end
    out_png = fullfile(out_dir,'Boost_Circuit_MPC_Predictor.png');
    try, exportgraphics(gcf, out_png, 'Resolution',150); end %#ok<TRYNC>

    % ----- Figura resumen 3 paneles (vC, iL, d) ----------------------
    %  Compatible con el flujo legacy: archivo Boost_Circuit_MPC.png
    %  reproduce la presentación clásica sin la traza de error.
    figure('Name','Boost — esquema circuital Simscape (resumen)', ...
           'Color','w','Position',[150 100 1000 720]);
    subplot(3,1,1);
        plot(vC.Time*1e3, vC.Data, 'b'); hold on; yline(p.Vref,'r--');
        grid on; ylabel('v_C [V]');
        title('Boost\_Circuit\_MPC — esquema circuital Simscape Electrical');
    subplot(3,1,2);
        if ~isempty(iL)
            plot(iL.Time*1e3, iL.Data, 'b');
        end
        grid on; ylabel('i_L [A]');
    subplot(3,1,3);
        plot(Duty.Time*1e3, Duty.Data, 'b'); grid on;
        ylabel('d'); xlabel('t [ms]');
        ylim([p.u_min-0.05, p.u_max+0.05]);
    out_png_sum = fullfile(out_dir,'Boost_Circuit_MPC.png');
    try, exportgraphics(gcf, out_png_sum, 'Resolution',150); end %#ok<TRYNC>

    % ===== FIGURA DE CONTROL DE CORRIENTE =====
    % Extraer señales del diag_list del MPC
    try
        diag_data = mpc_step_sim('get_diag');
        if ~isempty(diag_data)
            Ndiag = numel(diag_data);
            dt_vec = zeros(Ndiag,1);
            iL_ref_vec = zeros(Ndiag,1);
            iL_meas_vec = zeros(Ndiag,1);
            error_iL_vec = zeros(Ndiag,1);
            d_voltage_vec = zeros(Ndiag,1);
            d_current_vec = zeros(Ndiag,1);
            vC_diag_vec = zeros(Ndiag,1);
            for kk = 1:Ndiag
                dt_vec(kk) = diag_data{kk}.t;
                iL_ref_vec(kk) = diag_data{kk}.iL_ref;
                iL_meas_vec(kk) = diag_data{kk}.iL_feedback;
                error_iL_vec(kk) = diag_data{kk}.error_iL;
                d_voltage_vec(kk) = diag_data{kk}.d_voltage;
                d_current_vec(kk) = diag_data{kk}.d_current;
                vC_diag_vec(kk) = diag_data{kk}.vC;
            end

            figure('Name','Boost — Control de Corriente','Color','w', ...
                   'Position',[200 150 1000 700]);
            subplot(4,1,1);
                plot(dt_vec*1e3, vC_diag_vec, 'b'); hold on;
                yline(p.Vref, 'r--', 'Vref');
                grid on; ylabel('v_C [V]');
                title('Control de Corriente — Señales del lazo interno');
            subplot(4,1,2);
                plot(dt_vec*1e3, iL_ref_vec, 'r-', 'LineWidth',1.5, 'DisplayName','iL\_ref'); hold on;
                plot(dt_vec*1e3, iL_meas_vec, 'b-', 'LineWidth',0.8, 'DisplayName','iL\_meas');
                grid on; ylabel('i_L [A]'); legend('Location','best');
            subplot(4,1,3);
                plot(dt_vec*1e3, error_iL_vec, 'm'); grid on;
                ylabel('e_{iL} [A]'); yline(0, 'k:');
            subplot(4,1,4);
                plot(dt_vec*1e3, d_voltage_vec, 'b-', 'LineWidth',0.8, 'DisplayName','d\_voltage'); hold on;
                plot(dt_vec*1e3, d_current_vec, 'r-', 'LineWidth',0.8, 'DisplayName','d\_final');
                grid on; ylabel('d'); xlabel('t [ms]');
                legend('Location','best');
                ylim([p.u_min-0.05, p.u_max+0.05]);
            out_png_curr = fullfile(out_dir, 'Boost_Circuit_MPC_current.png');
            try, exportgraphics(gcf, out_png_curr, 'Resolution',150); end %#ok<TRYNC>
            fprintf('[plot_results] Figura de control de corriente guardada: %s\n', out_png_curr);
        end
    catch
        % diag_list no disponible (modo codegen o sin datos)
    end
    
    % ===== GUARDAR DATOS A ARCHIVO .MAT (para análisis posterior) =====
    out_mat = fullfile(out_dir,'Boost_Circuit_MPC_latest.mat');
    save(out_mat, 'vC', 'iL', 'iL_hat', 'Duty', '-v6');
    fprintf('[plot_results] Datos guardados en: %s\n', out_mat);

    % ----- Resumen numérico ------------------------------------------
    fprintf('\n[run_circuit_sim] Resumen final:\n');
    fprintf('     vC_final    = %.3f V (Vref = %.1f V)\n', vC.Data(end), p.Vref);
    if ~isempty(iL)
        fprintf('     iL_final    = %.3f A (medida real)\n', iL.Data(end));
    end
    if have_pred
        fprintf('     iL_hat_final= %.3f A (EKF predictor)\n', iL_hat.Data(end));
        fprintf('     -- Error de predicción (toda la simulación) --\n');
        fprintf('       RMSE = %.4f A   MAE = %.4f A   |e|_max = %.4f A\n', rmse, mae, emax);
        fprintf('     -- Error de predicción (50%% último, régimen) --\n');
        fprintf('       RMSE = %.4f A   MAE = %.4f A   |e|_max = %.4f A\n', rmse_ss, mae_ss, emax_ss);

        % Exportar las métricas a un .mat junto a la figura, para reuso
        % en la tesis (tablas comparativas) sin tener que re-simular.
        metrics = struct( ...
            'rmse', rmse, 'mae', mae, 'emax', emax, ...
            'rmse_ss', rmse_ss, 'mae_ss', mae_ss, 'emax_ss', emax_ss, ...
            'Tstop', t_iL(end), 'Ts', median(diff(t_iL))); %#ok<NASGU>
        save(fullfile(out_dir, 'iL_prediction_metrics.mat'), 'metrics');
    end
    fprintf('     Duty_final  = %.3f\n', Duty.Data(end));

    % ============================================================
    % DIAGNOSTICO: REPLAY OFFLINE del EKF v3 (2026-06-14)
    % ============================================================
    % REPLAY OFFLINE del EKF v3 sobre (vC, d) logueados: corre el
    %     estimador FUERA del lazo para medir su exactitud real sin que
    %     realimente al control. Si iL_hat_off sigue a iL_real, el EKF es
    %     correcto y el problema en lazo cerrado es solo el acoplamiento.
    if ~isempty(iL) && exist('iL_ekf','file') == 2
        try
            t_grid = iL.Time(:);
            vC_g = interp1(vC.Time(:),   vC.Data(:),   t_grid, 'previous', 'extrap');
            d_g  = interp1(Duty.Time(:), Duty.Data(:), t_grid, 'previous', 'extrap');
            % Shunt (canal B): i_in == iL en un boost -> observador plenamente
            % observable. replay_use_shunt=false vuelve a NaN (sensorless).
            if replay_use_shunt, iin_off = iL.Data(:); else, iin_off = nan(size(t_grid)); end
            clear iL_ekf
            Ng = numel(t_grid); iL_hat_off = zeros(Ng,1); dprev = p.u_star;
            for kk = 1:Ng
                iL_hat_off(kk) = iL_ekf(vC_g(kk), dprev, iin_off(kk));
                dprev = d_g(kk);
            end
            err_off  = iL.Data(:) - iL_hat_off;
            idx_ss   = t_grid >= 0.5*t_grid(end);
            if replay_use_shunt, src='vC,d,i_in(shunt)'; else, src='vC,d (sensorless)'; end
            fprintf('     -- EKF v3 OFFLINE (replay sobre %s; NO realimentado) --\n', src);
            fprintf('       RMSE=%.3f A   regimen=%.3f A   iL_hat_off_final=%.3f A\n', ...
                    sqrt(mean(err_off.^2)), sqrt(mean(err_off(idx_ss).^2)), iL_hat_off(end));
            % Guardar para graficar la exactitud del estimador
            out_dir2 = fullfile(fileparts(mfilename('fullpath')),'results');
            save(fullfile(out_dir2,'ekf_offline_replay.mat'), 't_grid','iL_hat_off','err_off','-v6');
            % Exportar señales CRUDAS a CSV (legibles fuera de MATLAB) para
            % diseñar/validar el estimador contra la corriente real.
            % Columnas: t[s], iL_real[A], vC[V], d[-], iL_hat_inloop[A]
            try
                iLh_g = interp1(iL_hat.Time(:), iL_hat.Data(:), t_grid, 'previous','extrap');
            catch
                iLh_g = nan(size(t_grid));
            end
            M = [t_grid(:), iL.Data(:), vC_g(:), d_g(:), iLh_g(:)];
            writematrix(M, fullfile(out_dir2,'real_signals.csv'));
            fprintf('       CSV de señales reales: %s\n', fullfile(out_dir2,'real_signals.csv'));
            % Figura: exactitud REAL del estimador (offline, sin realimentar)
            figure('Name','EKF v3 OFFLINE — exactitud del estimador','Color','w', ...
                   'Position',[180 120 1000 520]);
            subplot(2,1,1);
                plot(t_grid*1e3, iL.Data(:), 'b', 'DisplayName','i_L real'); hold on;
                if replay_use_shunt, lbl='i_L EKF v3 (offline, shunt i_{in})'; ttl='EKF v3 OFFLINE con shunt i_{in}=i_L';
                else,                lbl='i_L EKF v3 (offline, sensorless)';  ttl='EKF v3 OFFLINE sensorless (v_C,d)'; end
                plot(t_grid*1e3, iL_hat_off, 'r--', 'LineWidth',1.3, 'DisplayName',lbl);
                grid on; ylabel('i_L [A]'); legend('Location','best');
                title(sprintf('%s — RMSE=%.2f A, regimen=%.2f A (estimador desacoplado del control)', ...
                       ttl, sqrt(mean(err_off.^2)), sqrt(mean(err_off(idx_ss).^2))));
            subplot(2,1,2);
                plot(t_grid*1e3, err_off, 'm'); grid on; yline(0,'k:');
                ylabel('e_{i_L} offline [A]'); xlabel('t [ms]');
            try, exportgraphics(gcf, fullfile(out_dir2,'ekf_offline_replay.png'), 'Resolution',150); end %#ok<TRYNC>
        catch ME
            fprintf('     [diag] replay offline EKF fallo: %s\n', ME.message);
        end
    end

    fprintf('     Figura guardada: %s\n', out_png);
end

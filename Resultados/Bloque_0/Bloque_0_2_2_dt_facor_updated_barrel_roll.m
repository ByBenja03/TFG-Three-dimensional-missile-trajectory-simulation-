close all; clear;

%BLOQUE 0.2 — Subestudio VERTICAL_S (solo extraccion de datos)

%Se demuestra que la eleccion de predictive_dt_factor es robusta tambien
%para una maniobra mas exigente del catalogo (VERTICAL_S, con
%discontinuidades de signo en la aceleracion lateral).
 
%El barrido se limita a [500 350 200 150 100 75 50 25 10] porque factores
%menores tienen un coste computacional prohibitivo (~horas) para esta
%maniobra. La referencia para este subestudio es factor=10 (el mas
%preciso computacionalmente viable), declarado explicitamente al guardar.
 
%el orden del vector de factores es CRECIENTE (de pequeño a
%grande) para mantener coherencia con el bloque 0.2 ya guardado.
%La inversion para representacion se hace en el script de visualizacion.


% CONFIGURACION BASE (se ahce giual que en B0.2 STEP)


s=struct();
guidance_parameters=struct();
tgo_estimacion=struct();

guidance_parameters.law_type='PREDICTIVE_GUIDANCE';
guidance_parameters.predictive_variant='VENTANA_CONOCIDA';
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
tgo_estimacion.type='BASE';

V_T=270;
V_M=300;
s.m_pos0=[0; 0; 0];
s.t_pos0=[3500; 0; 3500];
u_target_0=[0.5; 2; 1];
u_target_0=u_target_0/vecnorm(u_target_0);

s.t_vel0=V_T*u_target_0;
s.m_vel0=triangulo_colision_v_m0(s.t_pos0, s.m_pos0, s.t_vel0, V_M);

s.m_elevacion_err_deg=0;
s.m_azimut_err_deg=0;
s.t_elevacion_err_deg=0;
s.t_azimut_err_deg=0;
s.r_impact_threshold=5;
s.min_Vc_for_tgo=5;
s.Tmax=240;

s.a_max_g=8;

s.use_actuator=1;
s.dt=0.01;     % fijado en B0.1
s.rk4_type='UPDATED'; % justificado en B0.1
s.print_summary=false;
s.guidance_parameters=guidance_parameters;
s.tgo_estimacion=tgo_estimacion;



target_parameters_vs.target_type='PERIODIC';
target_parameters_vs.periodic_type='BARREL_ROLL';
target_parameters_vs.a_tlatmax_g=16;
target_parameters_vs.t_on=5;
target_parameters_vs.t_off=40;
target_parameters_vs.e_ref=[0; 1; 1];
target_parameters_vs.omegaHz=1; % frecuencia exigente y todavia representativo fisicamente
target_parameters_vs.phideg=0;

s.target_parameters = target_parameters_vs;


% BARRIDO DE FACTOR
% Orden CRECIENTE para coherencia entre .mat.

% la referencia es el PRIMERO (factor=50, el mas preciso viable).
% El indice 1 es factor=50 (referencia), el ultimo es factor=500 (el mas burdo).
% Inversion para representacion: se hace en el script de visualizacion.


% Orden creciente: el primero (50) es el mas preciso viable = referencia
%factor_vec_vs = [10 25 50 75 100 150 200 350 500];

factor_vec_vs = [1 2.5 5 7.5 10 15 20 35 50 100 200 500];

n = numel(factor_vec_vs);

res_vs                                     = struct();
res_vs.factor                              = factor_vec_vs;
res_vs.miss_distance                       = nan(1, n);
res_vs.impact                              = false(1, n);
res_vs.impact_time                         = nan(1, n);
res_vs.a_max_g                             = nan(1, n);
res_vs.J                                   = nan(1, n);
res_vs.cpu_time                            = nan(1, n);
res_vs.has_nan_inf_a_cmd                   = false(1, n);
res_vs.has_nan_inf_miss                    = false(1, n);
res_vs.max_jump_acmd_g                     = nan(1, n);
res_vs.max_jump_a_act_g                    = nan(1, n);
res_vs.rel_jump_J_vs_prev_porcent          = nan(1, n);
res_vs.rel_jump_a_act_max_vs_prev_porcent  = nan(1, n);
res_vs.rel_jump_a_cmd_max_vs_prev_porcent  = nan(1, n);
res_vs.unstable_flag                       = false(1, n);

sim_store_vs = cell(1, n);


% BUCLE PRINCIPAL


fprintf('--- B0.2 Subestudio BARREL_ROLL ---\n');
fprintf('    Referencia: factor=%g (indice 1, mas preciso viable)\n', factor_vec_vs(1));
fprintf('    Barrido (creciente): ');
fprintf('%g ', factor_vec_vs);
fprintf('\n\n');

for i = 1:n
    s_case = s;
    s_case.guidance_parameters.predictive_dt_factor = factor_vec_vs(i);

    fprintf('  factor = %g ... ', factor_vec_vs(i));
    tic;
    sim     = sim_3d(s_case);
    cpu_now = toc;
    fprintf('cpu = %.2f s,  miss = %.4f m\n', cpu_now, sim.miss_distance);

    sim_store_vs{i} = sim;

    a_cmd_norm = vecnorm(sim.a_cmd);
    a_act_norm = vecnorm(sim.a_act);

    res_vs.miss_distance(i)    = sim.miss_distance;
    res_vs.impact(i)           = sim.impact;
    res_vs.impact_time(i)      = sim.impact_time;
    res_vs.cpu_time(i)         = cpu_now;
    res_vs.a_max_g(i)          = max(a_act_norm, [], 'omitnan') / 9.81;
    res_vs.J(i)                = sum(a_act_norm.^2, [], 'omitnan') * s_case.dt;
    res_vs.has_nan_inf_a_cmd(i)= any(~isfinite(sim.a_cmd(:)));
    res_vs.has_nan_inf_miss(i) = ~isfinite(sim.miss_distance);

    if numel(a_cmd_norm) >= 2
        res_vs.max_jump_acmd_g(i) = max(abs(diff(a_cmd_norm)), [], 'omitnan') / 9.81;
    end
    if numel(a_act_norm) >= 2
        res_vs.max_jump_a_act_g(i) = max(abs(diff(a_act_norm)), [], 'omitnan') / 9.81;
    end

    % Saltos entre consecutivos en el orden del barrido (creciente).
    % i-1 tiene factor mas pequeño (mas preciso) que i.
    % Un salto grande al aumentar el factor indica degradacion.
    if i >= 2
        res_vs.rel_jump_J_vs_prev_porcent(i) = ...
            abs(res_vs.J(i) - res_vs.J(i-1)) / max(abs(res_vs.J(i-1)), eps) * 100;
        res_vs.rel_jump_a_act_max_vs_prev_porcent(i) = ...
            abs(res_vs.a_max_g(i) - res_vs.a_max_g(i-1)) / ...
            max(abs(res_vs.a_max_g(i-1)), eps) * 100;
        res_vs.rel_jump_a_cmd_max_vs_prev_porcent(i) = ...
            abs(res_vs.a_max_g(i) - res_vs.a_max_g(i-1)) / ...
            max(abs(res_vs.a_max_g(i-1)), eps) * 100;
    end
end


% UNSTABLE FLAG (mismo criterio que el STEP original)


for i = 1:n
    flag_nan  = res_vs.has_nan_inf_a_cmd(i) || res_vs.has_nan_inf_miss(i);
    flag_jump = false;
    if i >= 2
        flag_jump = (res_vs.rel_jump_J_vs_prev_porcent(i)          > 20) || ...
                    (res_vs.rel_jump_a_act_max_vs_prev_porcent(i)   > 20) || ...
                    (res_vs.rel_jump_a_cmd_max_vs_prev_porcent(i)   > 20);
    end
    flag_acmd = false;
    if isfinite(res_vs.max_jump_acmd_g(i)) && isfinite(res_vs.a_max_g(i))
        flag_acmd = res_vs.max_jump_acmd_g(i) > 0.5 * max(res_vs.a_max_g(i), eps);
    end
    res_vs.unstable_flag(i) = flag_nan || flag_jump || flag_acmd;
end


% TABLA RESUMEN (en el orden del barrido, sin invertir)

T_vs = table( ...
    factor_vec_vs(:), ...
    res_vs.miss_distance(:), ...
    res_vs.cpu_time(:), ...
    res_vs.a_max_g(:), ...
    res_vs.J(:), ...
    res_vs.max_jump_acmd_g(:), ...
    res_vs.max_jump_a_act_g(:), ...
    res_vs.rel_jump_J_vs_prev_porcent(:), ...
    res_vs.rel_jump_a_act_max_vs_prev_porcent(:), ...
    res_vs.rel_jump_a_cmd_max_vs_prev_porcent(:), ...
    res_vs.has_nan_inf_a_cmd(:), ...
    res_vs.has_nan_inf_miss(:), ...
    res_vs.unstable_flag(:), ...
    'VariableNames', { ...
    'predictive_dt_factor', ...
    'miss_distance_m', ...
    'cpu_time_s', ...
    'a_max_g', ...
    'J', ...
    'max_jump_acmd_g', ...
    'max_jump_aact_g', ...
    'rel_jump_J_vs_prev_pct', ...
    'rel_jump_a_act_max_vs_prev_pct', ...
    'rel_jump_a_cmd_max_vs_prev_pct', ...
    'has_nan_inf_acmd', ...
    'has_nan_inf_miss', ...
    'unstable_flag'});

fprintf('\nReferencia: factor=%g  (miss_ref = %.4f m)\n', ...
    factor_vec_vs(1), res_vs.miss_distance(1));
disp(T_vs)


%GUARDADO

miss_ref_vs=res_vs.miss_distance(1); % factor=50, indice 1
ref_factor_vs=factor_vec_vs(1);        % 50

save(fullfile('C:\Users\pappb\Desktop\BeniMatLab\RESULTADOS','Bloque0_2_2_resultados_BARRELROLL_updated.mat'), ...
    'res_vs', 'sim_store_vs', 'factor_vec_vs', 's', ...
    'target_parameters_vs', 'guidance_parameters', 'tgo_estimacion', ...
    'T_vs', 'miss_ref_vs', 'ref_factor_vs');

fprintf('\nGuardado: Bloque0_2_resultados_BARRELROLL_updated.mat\n');
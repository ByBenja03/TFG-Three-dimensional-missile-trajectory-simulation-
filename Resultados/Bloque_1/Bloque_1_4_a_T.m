%En este bloque se varia unicamente la aceleracion lateral maxima del
%target, manteniendo fija la aceleracion lateral maxima del misil en 10 g.
%Sigue la misma estructura de extracción y representación que los bloques
%anteriores, cambiando unicamente la variable que se barre, manteniendo la
%estructura y lógica global.
%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para estudiar cualitativamente el efecto del cociente a_Tmax/a_Mmax
%variando a_Tmax y manteniendo a_Mmax fijo.

close all; clear;

% BLOQUE 1.4 - EFECTO DE a_Tmax/a_Mmax, con a_Mmax = 10 g fijo.
% Se fija N_PROGRAMADO=3 en todas las leyes, con dos escenarios:
% 1) ALEJANDOSE
% 2) ACERCANDOSE

leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'}; %Se usa ventana
% conocida por defecto al ser un caso base y weave no se usa en STEP

% Vector de aceleracion lateral maxima del target que se barre [g]
a_tlatmax_vec=[2 3 4 5 6 7 8 9 10 11 12 13 14 15 16]; %en g's desde ratio 0.2 hasta ratio 1.6 atlatmax/a_max_misil

guardar_resultados=true;
nombre_mat_alejandose='B14_efecto_aTmax_sobre_aMmax_fijo_alejandose.mat';
nombre_mat_acercandose='B14_efecto_aTmax_sobre_aMmax_fijo_acercandose.mat';

% ESCENARIO 1: ALEJANDOSE
s_alejandose=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

% Integración
s_alejandose.dt=0.01;
s_alejandose.Tmax=240;
s_alejandose.a_max_g=10; % a_Mmax fijo
s_alejandose.use_actuator=true;
s_alejandose.rk4_type='UPDATED';

% Geometría inicial
s_alejandose.m_pos0=[0;0;0];
s_alejandose.t_pos0=[4000;0;2000];

% Condiciones de impacto / tgo
s_alejandose.r_impact_threshold=5;
s_alejandose.min_Vc_for_tgo=5;

% Errores angulares misil / target
s_alejandose.m_elevacion_err_deg=0;
s_alejandose.m_azimut_err_deg=0;
s_alejandose.t_elevacion_err_deg=0;
s_alejandose.t_azimut_err_deg=0;
s_alejandose.print_summary=false;

% Target base
target_parameters.target_type='STEP';
target_parameters.a_tlatmax_g=5; % valor base, luego se sobrescribe en el barrido
target_parameters.t_on=0;
target_parameters.t_off=30;
target_parameters.e_ref=[0;1;-1];

% Guidance base
guidance_parameters.law_type='TPN';
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
guidance_parameters.predictive_variant='VENTANA_CONOCIDA';
guidance_parameters.predictive_dt_factor=10;

% Tgo estimation
tgo_estimacion.type='MEJORADO';

% Velocidades iniciales
V_M=300;
V_T=250;

[u_target_AWAY, u_target_TOWARD] = calcular_u_target(s_alejandose.t_pos0, 30);
s_alejandose.t_vel0 = V_T * u_target_AWAY;



s_alejandose.m_vel0=triangulo_colision_v_m0( ...
    s_alejandose.t_pos0,s_alejandose.m_pos0,s_alejandose.t_vel0,V_M);

s_alejandose.guidance_parameters=guidance_parameters;
s_alejandose.target_parameters=target_parameters;
s_alejandose.tgo_estimacion=tgo_estimacion;

resultados_alejandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_alejandose.(ley_i)=struct();

    for i_aT=1:numel(a_tlatmax_vec)
        aT_i=a_tlatmax_vec(i_aT);

        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.target_parameters.a_tlatmax_g=aT_i;

        sim=sim_3d(s_run);

        resultados_alejandose.(ley_i)(i_aT).a_tlatmax_g=aT_i;
        resultados_alejandose.(ley_i)(i_aT).a_Mmax_g=s_run.a_max_g;
        resultados_alejandose.(ley_i)(i_aT).ratio_aTmax_aMmax=aT_i/s_run.a_max_g;
        resultados_alejandose.(ley_i)(i_aT).sim=sim;
        resultados_alejandose.(ley_i)(i_aT).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_aT).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_aT).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose), ...
        's_alejandose','resultados_alejandose','leyes_guiado','a_tlatmax_vec');
end

% ESCENARIO 2: ACERCANDOSE
s_acercandose=struct();

% Integración
s_acercandose.dt=0.01;
s_acercandose.Tmax=240;
s_acercandose.a_max_g=10; % a_Mmax fijo
s_acercandose.use_actuator=true;
s_acercandose.rk4_type='UPDATED';

% Geometría inicial
s_acercandose.m_pos0=[0;0;0];
s_acercandose.t_pos0=[4000;0;2000];

% Condiciones de impacto / tgo
s_acercandose.r_impact_threshold=5;
s_acercandose.min_Vc_for_tgo=5;

% Errores angulares misil / target
s_acercandose.m_elevacion_err_deg=0;
s_acercandose.m_azimut_err_deg=0;
s_acercandose.t_elevacion_err_deg=0;
s_acercandose.t_azimut_err_deg=0;
s_acercandose.print_summary=false;

% Velocidades iniciales
s_acercandose.t_vel0 = V_T * u_target_TOWARD;


s_acercandose.m_vel0=triangulo_colision_v_m0( ...
    s_acercandose.t_pos0,s_acercandose.m_pos0,s_acercandose.t_vel0,V_M);

s_acercandose.guidance_parameters=guidance_parameters;
s_acercandose.target_parameters=target_parameters;
s_acercandose.tgo_estimacion=tgo_estimacion;

resultados_acercandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_acercandose.(ley_i)=struct();

    for i_aT=1:numel(a_tlatmax_vec)
        aT_i=a_tlatmax_vec(i_aT);

        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.target_parameters.a_tlatmax_g=aT_i;

        sim=sim_3d(s_run);

        resultados_acercandose.(ley_i)(i_aT).a_tlatmax_g=aT_i;
        resultados_acercandose.(ley_i)(i_aT).a_Mmax_g=s_run.a_max_g;
        resultados_acercandose.(ley_i)(i_aT).ratio_aTmax_aMmax=aT_i/s_run.a_max_g;
        resultados_acercandose.(ley_i)(i_aT).sim=sim;
        resultados_acercandose.(ley_i)(i_aT).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_aT).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_aT).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose), ...
        's_acercandose','resultados_acercandose','leyes_guiado','a_tlatmax_vec');
end
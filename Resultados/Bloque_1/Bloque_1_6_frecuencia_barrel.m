%En este bloque se varia unicamente la frecuencia de la maniobra periodica
%del blanco, concretamente una maniobra tipo BARREL_ROLL. Sigue la misma
%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para estudiar cualitativamente el efecto de la frecuencia de la
%maniobra periodica del blanco. Se consideran dos escenarios: alejandose y
%acercandose. Se incluye weave como guiado en este caso
close all;clear;



leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE','WEAVE'};

% Vector de frecuencias de la maniobra periodica que se barre [Hz]
frecuencia_vec=[0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1 1.1 1.2 1.3 1.4 1.5 1.6 1.7 1.8 1.9 2]; 
%Las frecuencias altas a partir de 1 Hz se emplean para ver casos extremos
%no representativos de una maniobra real

guardar_resultados=true;
nombre_mat_alejandose='B16_efecto_frecuencia_barrel_roll_alejandose.mat';
nombre_mat_acercandose='B16_efecto_frecuencia_barrel_roll_acercandose.mat';

% ESCENARIO 1: ALEJANDOSE

s_alejandose=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

% Integración
s_alejandose.dt=0.01;
s_alejandose.Tmax=240;
s_alejandose.a_max_g=10;
s_alejandose.use_actuator=true;
s_alejandose.rk4_type='UPDATED';

% Geometría inicial
s_alejandose.m_pos0=[0;0;0];
s_alejandose.t_pos0=[4000;0;2000];

% Condiciones de impacto / tgo
s_alejandose.r_impact_threshold=5;
s_alejandose.min_Vc_for_tgo=5;

% Errores angulares misil / target fijados a 0 en todo el bloque
s_alejandose.m_elevacion_err_deg=0;
s_alejandose.m_azimut_err_deg=0;
s_alejandose.t_elevacion_err_deg=0;
s_alejandose.t_azimut_err_deg=0;
s_alejandose.print_summary=false;

% Target periodico base: BARREL_ROLL
target_parameters.target_type='PERIODIC';
target_parameters.periodic_type='BARREL_ROLL';
target_parameters.a_tlatmax_g=5;
target_parameters.t_on=0;
target_parameters.t_off=30;
target_parameters.e_ref=[0;1;-1];
target_parameters.omegaHz=frecuencia_vec(1);
target_parameters.phideg=0;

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

    for i_frecuencia=1:numel(frecuencia_vec)

        frecuencia_i=frecuencia_vec(i_frecuencia);

        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.target_parameters.omegaHz=frecuencia_i;

        sim=sim_3d(s_run);

        resultados_alejandose.(ley_i)(i_frecuencia).omegaHz=frecuencia_i;
        resultados_alejandose.(ley_i)(i_frecuencia).sim=sim;
        resultados_alejandose.(ley_i)(i_frecuencia).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_frecuencia).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_frecuencia).impact_time=sim.impact_time;

    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose), ...
        's_alejandose','resultados_alejandose','leyes_guiado','frecuencia_vec');
end

% ESCENARIO 2: ACERCANDOSE

s_acercandose=struct();

% Integración
s_acercandose.dt=0.01;
s_acercandose.Tmax=240;
s_acercandose.a_max_g=10;
s_acercandose.use_actuator=true;
s_acercandose.rk4_type='UPDATED';

% Geometría inicial
s_acercandose.m_pos0=[0;0;0];
s_acercandose.t_pos0=[4000;0;2000];

% Condiciones de impacto / tgo
s_acercandose.r_impact_threshold=5;
s_acercandose.min_Vc_for_tgo=5;

% Errores angulares misil / target fijados a 0 en todo el bloque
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

    for i_frecuencia=1:numel(frecuencia_vec)

        frecuencia_i=frecuencia_vec(i_frecuencia);

        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.target_parameters.omegaHz=frecuencia_i;

        sim=sim_3d(s_run);

        resultados_acercandose.(ley_i)(i_frecuencia).omegaHz=frecuencia_i;
        resultados_acercandose.(ley_i)(i_frecuencia).sim=sim;
        resultados_acercandose.(ley_i)(i_frecuencia).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_frecuencia).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_frecuencia).impact_time=sim.impact_time;

    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose), ...
        's_acercandose','resultados_acercandose','leyes_guiado','frecuencia_vec');
end
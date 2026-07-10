%En este bloque se varia unicamente el error en el lanzamiento en el plano
%vertical, es decir, el error de elevacion. Sigue la misma estructura de
%extraccion y representacion que el bloque 1.1, cambiando los valores que
%se barren simlemente, manteniendo ale structura y lógica global. El bloque
%1.3 hara lo mismo pero con el error en el plano horizontal, es decir, el
%angulo de azimut.

%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para

%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para estudiar cualitativamente el efecto del error inicial de
%elevacion del misil. Se consideran dos escenarios: alejandose y
%acercandose.
close all;clear;

% BLOQUE 1.2 - EFECTO DE m_elevacion_err_deg, sobre maniobra base STEP.
% Se fija N_PROGRAMADO=3 en todas las leyes: de nuevo con dos escenarios 
% 1) ALEJANDOSE2) ACERCANDOSE


leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'}; %Se usa ventana
% conocida por defecto al ser un caso base y weave no se usa en STEP

% Vector de error inicial de elevacion del misil que se barre [deg]

%IMPORTANTE: CONVENCION
% elevacion_err > 0 inclina el vector hacia -z, ME BAJA EL VECTOR
% elevacion_err < 0 inclina el vector hacia +z, SUBE EL VECTOR

%Esto debido a la convenciond e la mano derecha estandar
elevacion_vec=[-25 -20 -15 -10 -7.5 -5 -3 -1 0 1 3 5 7.5 10 15 20 25]; %En grados 

guardar_resultados=true;
nombre_mat_alejandose='B12_efecto_m_elevacion_err_alejandose.mat';
nombre_mat_acercandose='B12_efecto_m_elevacion_err_acercandose.mat';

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

% Errores angulares misil / target
s_alejandose.m_elevacion_err_deg=0;
s_alejandose.m_azimut_err_deg=0;
s_alejandose.t_elevacion_err_deg=0;
s_alejandose.t_azimut_err_deg=0;


s_alejandose.print_summary=false;

% Target base
target_parameters.target_type='STEP';
target_parameters.a_tlatmax_g=5;
target_parameters.t_on=0;
target_parameters.t_off=30;
target_parameters.e_ref=[0;1;-1];

% Guidance base
guidance_parameters.law_type='TPN';
guidance_parameters.N_PROGRAMADO=3; %Fijo en todo el bloque 1.2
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

    for i_elevacion=1:numel(elevacion_vec)
        elevacion_i=elevacion_vec(i_elevacion);

        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.m_elevacion_err_deg=elevacion_i;

        sim=sim_3d(s_run);

        resultados_alejandose.(ley_i)(i_elevacion).m_elevacion_err_deg=elevacion_i;
        resultados_alejandose.(ley_i)(i_elevacion).sim=sim;
        resultados_alejandose.(ley_i)(i_elevacion).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_elevacion).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_elevacion).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose), ...
        's_alejandose','resultados_alejandose','leyes_guiado','elevacion_vec');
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

% Errores angulares misil / target
s_acercandose.m_elevacion_err_deg=0;
s_acercandose.m_azimut_err_deg=0;
s_acercandose.t_elevacion_err_deg=0;
s_acercandose.t_azimut_err_deg=0;



s_acercandose.print_summary=false;


% Velocidades iniciales
s_acercandose.t_vel0 = V_T * u_target_TOWARD;
s_acercandose.m_vel0=triangulo_colision_v_m0(s_acercandose.t_pos0,s_acercandose.m_pos0,s_acercandose.t_vel0,V_M);

s_acercandose.guidance_parameters=guidance_parameters;
s_acercandose.target_parameters=target_parameters;
s_acercandose.tgo_estimacion=tgo_estimacion;

resultados_acercandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_acercandose.(ley_i)=struct();

    for i_elevacion=1:numel(elevacion_vec)
        elevacion_i=elevacion_vec(i_elevacion);

        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.m_elevacion_err_deg=elevacion_i;

        sim=sim_3d(s_run);

        resultados_acercandose.(ley_i)(i_elevacion).m_elevacion_err_deg=elevacion_i;
        resultados_acercandose.(ley_i)(i_elevacion).sim=sim;
        resultados_acercandose.(ley_i)(i_elevacion).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_elevacion).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_elevacion).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose),'s_acercandose','resultados_acercandose','leyes_guiado','elevacion_vec');
end
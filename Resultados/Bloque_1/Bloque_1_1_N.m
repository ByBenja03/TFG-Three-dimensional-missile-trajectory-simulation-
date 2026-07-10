%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para
close all;clear;
% BLOQUE 1.1 - EFECTO DE N, sobre maniobra base step, para estudiar
% cualitativamente. Dos escenarios dentro de los cuales se barre N:
% alejandose y acercandose.
% Leyes: TPN,PPN,APN,PREDICTIVE_GUIDANCE
leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'}; %Se usa ventana
% conocida por defecto al ser un caso base y weave no se usa en step
%Las N que se barren , que son N_PROGRAMADO, que son N_eff en todos los
%casos excepto en PPN, ver razonamiento de N_programado en capituo 5 de
%modelado. En todos los bloque 1 se usa ventana conocida pues no se quiere
%evalura el impacto del conocimiento de la maniobra y por defecto se emplea
%el caso mas favorable n predictive gudiance

%N=2, que en PN teórica es el límite inferior de estabilidad. Para algunas
%geometrías con target acercándose puede dar comportamientos degenerados.
N_vec=[2 3 4 5 6 7 8];
guardar_resultados=true;
nombre_mat_alejandose='B11_efecto_N_alejandose.mat';
nombre_mat_acercandose='B11_efecto_N_acercandose.mat';

% ESCENARIO A: ALEJANDOSE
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
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
guidance_parameters.predictive_variant='VENTANA_CONOCIDA';
guidance_parameters.predictive_dt_factor=10;

% Tgo estimation
tgo_estimacion.type='MEJORADO';
%Estos aprametros hasta ahora se heredan para el caso alejandose y
%acercandose
% Velocidades iniciales
V_M=300;
V_T=250;
%Ya no es velocidad a lo largo del eje X, pero si con vx>0 a alejarse por defecto


[u_target_AWAY, u_target_TOWARD] = calcular_u_target(s_alejandose.t_pos0, 30);
s_alejandose.t_vel0 = V_T * u_target_AWAY;

s_alejandose.m_vel0=triangulo_colision_v_m0(s_alejandose.t_pos0,s_alejandose.m_pos0,s_alejandose.t_vel0,V_M);


s_alejandose.guidance_parameters=guidance_parameters;
s_alejandose.target_parameters=target_parameters;
s_alejandose.tgo_estimacion=tgo_estimacion;
resultados_alejandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_alejandose.(ley_i)=struct();
    for i_N=1:numel(N_vec)
        N_i=N_vec(i_N);
        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=N_i;
        sim=sim_3d(s_run);
        resultados_alejandose.(ley_i)(i_N).N=N_i;
        resultados_alejandose.(ley_i)(i_N).sim=sim;
        resultados_alejandose.(ley_i)(i_N).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_N).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_N).impact_time=sim.impact_time;
    end
end
if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose),'s_alejandose','resultados_alejandose','leyes_guiado','N_vec');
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
    for i_N=1:numel(N_vec)
        N_i=N_vec(i_N);
        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=N_i;
        sim=sim_3d(s_run);
        resultados_acercandose.(ley_i)(i_N).N=N_i;
        resultados_acercandose.(ley_i)(i_N).sim=sim;
        resultados_acercandose.(ley_i)(i_N).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_N).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_N).impact_time=sim.impact_time;
    end
end
if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose),'s_acercandose','resultados_acercandose','leyes_guiado','N_vec');
end
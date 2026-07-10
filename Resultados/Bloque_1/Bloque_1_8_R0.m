%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para estudiar el efecto de la distancia inicial R0 sobre la
%intercepcion. La maniobra empieza desde t_on=0 para que este activa
%durante todo el engagement y el unico factor que varia sea R0.
close all;clear;

% BLOQUE 1.8 - EFECTO DE R0 (distancia inicial misil-target)
% Maniobra STEP activa desde el inicio (t_on=0) en todos los casos.
% Dos escenarios: alejandose y acercandose.
% Leyes: TPN,PPN,APN,PREDICTIVE_GUIDANCE (ventana conocida por defecto)

leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'};

% Vector de distancias iniciales que se barre [m]
% Rango tactico representativo: desde distancias muy cortas hasta el
% limite operativo de un misil tactico de corto alcance
R0_vec=[500 1000 1500 2000 2500 3000 3500 4000 4500 5000 5500 6000 6500 7000 7500 8000 8500 9000 9500 10000];

guardar_resultados=true;
nombre_mat_alejandose='B18_efecto_R0_alejandose.mat';
nombre_mat_acercandose='B18_efecto_R0_acercandose.mat';

% ESCENARIO 1: ALEJANDOSE
s_alejandose=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

% Integracion
s_alejandose.dt=0.01;
s_alejandose.Tmax=240;
s_alejandose.a_max_g=10;
s_alejandose.use_actuator=true;
s_alejandose.rk4_type='UPDATED';

% Geometria inicial: direccion base fija, R0 se barre
% t_pos0 se recalcula en cada iteracion escalando u_pos_base por R0
u_pos_base=[4000;0;2000]/norm([4000;0;2000]);
s_alejandose.m_pos0=[0;0;0];

% Condiciones de impacto y tgo
s_alejandose.r_impact_threshold=5;
s_alejandose.min_Vc_for_tgo=5;

% Errores angulares nulos en todo el bloque
s_alejandose.m_elevacion_err_deg=0;
s_alejandose.m_azimut_err_deg=0;
s_alejandose.t_elevacion_err_deg=0;
s_alejandose.t_azimut_err_deg=0;
s_alejandose.print_summary=false;

% Target base: maniobra STEP activa desde el inicio
% t_on=0 garantiza que la maniobra esta activa en todo el engagement
% para que R0 sea el unico factor que varia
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

% Velocidades iniciales (u_target calculado con crossing angle de 30 deg)
V_M=300;
V_T=250;

% Se usa t_pos0 de referencia para calcular u_target (la direccion no
% cambia con R0, solo el modulo)
t_pos0_ref=u_pos_base*4000;
[u_target_AWAY,u_target_TOWARD]=calcular_u_target(t_pos0_ref,30);

s_alejandose.guidance_parameters=guidance_parameters;
s_alejandose.target_parameters=target_parameters;
s_alejandose.tgo_estimacion=tgo_estimacion;

resultados_alejandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_alejandose.(ley_i)=struct();
    for i_R0=1:numel(R0_vec)
        R0_i=R0_vec(i_R0);
        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        % Recalcular t_pos0 y m_vel0 para cada R0
        s_run.t_pos0=u_pos_base*R0_i;
        s_run.t_vel0=V_T*u_target_AWAY;
        [s_run.m_vel0,lead_valido,tlead,modo_inicial]=...
            triangulo_colision_v_m0_etiquetado_validez_lead(...
            s_run.t_pos0,s_run.m_pos0,s_run.t_vel0,V_M,false);
        sim=sim_3d(s_run);
        resultados_alejandose.(ley_i)(i_R0).R0=R0_i;
        resultados_alejandose.(ley_i)(i_R0).lead_valido=lead_valido;
        resultados_alejandose.(ley_i)(i_R0).tlead=tlead;
        resultados_alejandose.(ley_i)(i_R0).modo_inicial=modo_inicial;
        resultados_alejandose.(ley_i)(i_R0).sim=sim;
        resultados_alejandose.(ley_i)(i_R0).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_R0).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_R0).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose),...
        's_alejandose','resultados_alejandose','leyes_guiado','R0_vec','u_pos_base','V_M','V_T');
end

% ESCENARIO 2: ACERCANDOSE
s_acercandose=struct();

% Integracion
s_acercandose.dt=0.01;
s_acercandose.Tmax=240;
s_acercandose.a_max_g=10;
s_acercandose.use_actuator=true;
s_acercandose.rk4_type='UPDATED';

% Geometria inicial
s_acercandose.m_pos0=[0;0;0];

% Condiciones de impacto y tgo
s_acercandose.r_impact_threshold=5;
s_acercandose.min_Vc_for_tgo=5;

% Errores angulares nulos
s_acercandose.m_elevacion_err_deg=0;
s_acercandose.m_azimut_err_deg=0;
s_acercandose.t_elevacion_err_deg=0;
s_acercandose.t_azimut_err_deg=0;
s_acercandose.print_summary=false;

s_acercandose.guidance_parameters=guidance_parameters;
s_acercandose.target_parameters=target_parameters;
s_acercandose.tgo_estimacion=tgo_estimacion;

resultados_acercandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_acercandose.(ley_i)=struct();
    for i_R0=1:numel(R0_vec)
        R0_i=R0_vec(i_R0);
        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.t_pos0=u_pos_base*R0_i;
        s_run.t_vel0=V_T*u_target_TOWARD;
        [s_run.m_vel0,lead_valido,tlead,modo_inicial]=...
            triangulo_colision_v_m0_etiquetado_validez_lead(...
            s_run.t_pos0,s_run.m_pos0,s_run.t_vel0,V_M,false);
        sim=sim_3d(s_run);
        resultados_acercandose.(ley_i)(i_R0).R0=R0_i;
        resultados_acercandose.(ley_i)(i_R0).lead_valido=lead_valido;
        resultados_acercandose.(ley_i)(i_R0).tlead=tlead;
        resultados_acercandose.(ley_i)(i_R0).modo_inicial=modo_inicial;
        resultados_acercandose.(ley_i)(i_R0).sim=sim;
        resultados_acercandose.(ley_i)(i_R0).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_R0).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_R0).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose),...
        's_acercandose','resultados_acercandose','leyes_guiado','R0_vec','u_pos_base','V_M','V_T');
end
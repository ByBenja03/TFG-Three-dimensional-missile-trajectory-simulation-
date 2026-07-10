%En este script se varia la velocidad del objetivo en modulo para ver como
%varía la ntercepción. Para ello se calcula un triangulod e colision y por
%tanto direccion de lanamiento del misil para cada valor del misil
%En este bloque se varia unicamente el modulo de la velocidad inicial del
%target, manteniendo fija la velocidad inicial del misil. Se estudia el
%efecto del cociente V_T/V_M recalculando en cada caso el triangulo de
%colision inicial del misil.
%En este bloque se varia unicamente el modulo de la velocidad inicial del
%target,manteniendo fija la velocidad inicial del misil.Se estudia el
%efecto del cociente V_T/V_M recalculando en cada caso el triangulo de
%colision inicial del misil.
close all;clear;

% BLOQUE 1.5 - EFECTO DE V_T/V_M,con V_M=300 m/s fijo.
% Se fija N_PROGRAMADO=3 en todas las leyes,con dos escenarios:ALEJANDOSE y
%ACERCANDOSE
%Además se cataloga un caso nuevo, que es la no existenica de rumbo inciial
%que se adecue a un triangulo de colisión, es decir cuando las raices no
%son reales o positivas. En esos caso la direccion de la velcoidad inicial
%del misil apunta directamente hacia la posicion inicial del objetivo
%estilo pure pursuit.

leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'};

% Vector del cociente V_T/V_M que se barre
ratio_VT_VM_vec=[0.4 0.45 0.50 0.55 0.60 0.65 0.70 0.75 0.80 0.85 0.90 0.95 1.00 1.05 1.10 1.15 1.20 1.25];

guardar_resultados=true;
nombre_mat_alejandose='B15_efecto_VT_sobre_VM_fijo_alejandose.mat';
nombre_mat_acercandose='B15_efecto_VT_sobre_VM_fijo_acercandose.mat';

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
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
guidance_parameters.predictive_variant='VENTANA_CONOCIDA';
guidance_parameters.predictive_dt_factor=10;

% Tgo estimation
tgo_estimacion.type='MEJORADO';

% Velocidades iniciales base
V_M=300;

[u_target_AWAY, u_target_TOWARD] = calcular_u_target(s_alejandose.t_pos0, 30);


u_target_0_alej=u_target_AWAY;

s_alejandose.guidance_parameters=guidance_parameters;
s_alejandose.target_parameters=target_parameters;
s_alejandose.tgo_estimacion=tgo_estimacion;

resultados_alejandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_alejandose.(ley_i)=struct();

    for i_ratio=1:numel(ratio_VT_VM_vec)
        ratio_i=ratio_VT_VM_vec(i_ratio);
        V_T_i=ratio_i*V_M;

        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;

        s_run.t_vel0=V_T_i*u_target_0_alej;
        [s_run.m_vel0,lead_valido,tlead,modo_inicial]=triangulo_colision_v_m0_etiquetado_validez_lead(...
            s_run.t_pos0,s_run.m_pos0,s_run.t_vel0,V_M,false);

        sim=sim_3d(s_run);

        resultados_alejandose.(ley_i)(i_ratio).ratio_VT_VM=ratio_i;
        resultados_alejandose.(ley_i)(i_ratio).V_T=V_T_i;
        resultados_alejandose.(ley_i)(i_ratio).V_M=V_M;
        resultados_alejandose.(ley_i)(i_ratio).u_target_0=u_target_0_alej;
        resultados_alejandose.(ley_i)(i_ratio).t_vel0=s_run.t_vel0;
        resultados_alejandose.(ley_i)(i_ratio).m_vel0=s_run.m_vel0;
        resultados_alejandose.(ley_i)(i_ratio).lead_inicial_valido=lead_valido;
        resultados_alejandose.(ley_i)(i_ratio).tlead_inicial=tlead;
        resultados_alejandose.(ley_i)(i_ratio).modo_inicial=modo_inicial;
        resultados_alejandose.(ley_i)(i_ratio).sim=sim;
        resultados_alejandose.(ley_i)(i_ratio).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_ratio).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_ratio).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose),...
        's_alejandose','resultados_alejandose','leyes_guiado','ratio_VT_VM_vec','V_M');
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

u_target_0_acer=u_target_TOWARD;

s_acercandose.guidance_parameters=guidance_parameters;
s_acercandose.target_parameters=target_parameters;
s_acercandose.tgo_estimacion=tgo_estimacion;

resultados_acercandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_acercandose.(ley_i)=struct();

    for i_ratio=1:numel(ratio_VT_VM_vec)
        ratio_i=ratio_VT_VM_vec(i_ratio);
        V_T_i=ratio_i*V_M;

        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;

        s_run.t_vel0=V_T_i*u_target_0_acer;
        [s_run.m_vel0,lead_valido,tlead,modo_inicial]=triangulo_colision_v_m0_etiquetado_validez_lead(...
            s_run.t_pos0,s_run.m_pos0,s_run.t_vel0,V_M,false);

        sim=sim_3d(s_run);

        resultados_acercandose.(ley_i)(i_ratio).ratio_VT_VM=ratio_i;
        resultados_acercandose.(ley_i)(i_ratio).V_T=V_T_i;
        resultados_acercandose.(ley_i)(i_ratio).V_M=V_M;
        resultados_acercandose.(ley_i)(i_ratio).u_target_0=u_target_0_acer;
        resultados_acercandose.(ley_i)(i_ratio).t_vel0=s_run.t_vel0;
        resultados_acercandose.(ley_i)(i_ratio).m_vel0=s_run.m_vel0;
        resultados_acercandose.(ley_i)(i_ratio).lead_inicial_valido=lead_valido;
        resultados_acercandose.(ley_i)(i_ratio).tlead_inicial=tlead;
        resultados_acercandose.(ley_i)(i_ratio).modo_inicial=modo_inicial;
        resultados_acercandose.(ley_i)(i_ratio).sim=sim;
        resultados_acercandose.(ley_i)(i_ratio).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_ratio).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_ratio).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose),...
        's_acercandose','resultados_acercandose','leyes_guiado','ratio_VT_VM_vec','V_M');
end
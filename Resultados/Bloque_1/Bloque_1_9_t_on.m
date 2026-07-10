%Se trata de un barrido determinista, con un lanzamiento por variacion, sin
%ruido, para estudiar el efecto del instante de inicio de la maniobra
%evasiva del target. t_on se expresa como fraccion del tlead inicial
%(tiempo de intercepcion geometrico sin maniobra) para que el barrido sea
%comparable entre escenarios con distinta cinematica. Fracciones mayores
%que 1 se incluyen por si acaso, aunque en teoria el engagement ya ha
%terminado antes de que llegue t_on.
close all;clear;

% BLOQUE 1.9 - EFECTO DEL INSTANTE DE INICIO DE MANIOBRA (t_on)
% t_on = fraccion_tlead * tlead_inicial
% Dos escenarios: alejandose y acercandose.
% Leyes: TPN,PPN,APN,PREDICTIVE_GUIDANCE (ventana conocida por defecto)

leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'};

% Vector de fracciones de tlead en que empieza la maniobra
% fraccion=0   -> maniobra desde el inicio
% fraccion=1   -> maniobra cuando el engagement ya habria terminado sin maniobra
% fraccion>1   -> maniobra despues del cierre esperado (no maniobra efectiva)
fraccion_tlead_vec=0:0.05:1.2;
%fraccion_tlead_vec=[0 0.2 0.6 1.1];
guardar_resultados=true;
nombre_mat_alejandose='B19_efecto_ton_alejandose.mat';
nombre_mat_acercandose='B19_efecto_ton_acercandose.mat';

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

% Geometria inicial


s_alejandose.m_pos0=[0;0;0];
s_alejandose.t_pos0=[4000;0;2000];

% Condiciones de impacto y tgo
s_alejandose.r_impact_threshold=5;
s_alejandose.min_Vc_for_tgo=5;

% Errores angulares nulos en todo el bloque
s_alejandose.m_elevacion_err_deg=0;
s_alejandose.m_azimut_err_deg=0;
s_alejandose.t_elevacion_err_deg=0;
s_alejandose.t_azimut_err_deg=0;
s_alejandose.print_summary=false;

% Target base: t_on y t_off se calculan en cada iteracion
% La maniobra dura desde t_on hasta el final del engagement
target_parameters.target_type='STEP';
target_parameters.a_tlatmax_g=5;
target_parameters.e_ref=[0;1;-1];

% Guidance base
guidance_parameters.law_type='TPN';
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
guidance_parameters.predictive_variant='VENTANA_CONOCIDA';
guidance_parameters.predictive_dt_factor=10;

% Tgo estimation
tgo_estimacion.type='MEJORADO';

% Velocidades iniciales y calculo de tlead mediante triangulo de colision
% tlead es el tiempo de intercepcion geometrico sin maniobra, que es el
% tgo real inicial bajo la hipotesis de trayectorias rectas
V_M=300;
V_T=250;
[u_target_AWAY,u_target_TOWARD]=calcular_u_target(s_alejandose.t_pos0,30);
s_alejandose.t_vel0=V_T*u_target_AWAY;

[s_alejandose.m_vel0,lead_valido_alej,tlead_alej,~]=...
    triangulo_colision_v_m0_etiquetado_validez_lead(...
    s_alejandose.t_pos0,s_alejandose.m_pos0,s_alejandose.t_vel0,V_M,false);

if ~lead_valido_alej
    tlead_alej=s_alejandose.Tmax;
    warning('Sin lead valido en ALEJANDOSE, se usa Tmax como tlead');
end
fprintf('tlead ALEJANDOSE = %.2f s\n',tlead_alej);

s_alejandose.guidance_parameters=guidance_parameters;
s_alejandose.target_parameters=target_parameters;
s_alejandose.tgo_estimacion=tgo_estimacion;

resultados_alejandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_alejandose.(ley_i)=struct();
    for i_f=1:numel(fraccion_tlead_vec)
        f_i=fraccion_tlead_vec(i_f);
        t_on_i=f_i*tlead_alej;
        s_run=s_alejandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.target_parameters.t_on=t_on_i;
        s_run.target_parameters.t_off=s_run.Tmax;
        sim=sim_3d(s_run);
        resultados_alejandose.(ley_i)(i_f).fraccion_tlead=f_i;
        resultados_alejandose.(ley_i)(i_f).t_on=t_on_i;
        resultados_alejandose.(ley_i)(i_f).tlead=tlead_alej;
        resultados_alejandose.(ley_i)(i_f).sim=sim;
        resultados_alejandose.(ley_i)(i_f).miss_distance=sim.miss_distance;
        resultados_alejandose.(ley_i)(i_f).impact=sim.impact;
        resultados_alejandose.(ley_i)(i_f).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_alejandose),...
        's_alejandose','resultados_alejandose','leyes_guiado','fraccion_tlead_vec','tlead_alej','V_M','V_T');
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
s_acercandose.t_pos0=[4000;0;2000];

% Condiciones de impacto y tgo
s_acercandose.r_impact_threshold=5;
s_acercandose.min_Vc_for_tgo=5;

% Errores angulares nulos
s_acercandose.m_elevacion_err_deg=0;
s_acercandose.m_azimut_err_deg=0;
s_acercandose.t_elevacion_err_deg=0;
s_acercandose.t_azimut_err_deg=0;
s_acercandose.print_summary=false;

s_acercandose.t_vel0=V_T*u_target_TOWARD;

[s_acercandose.m_vel0,lead_valido_acer,tlead_acer,~]=...
    triangulo_colision_v_m0_etiquetado_validez_lead(...
    s_acercandose.t_pos0,s_acercandose.m_pos0,s_acercandose.t_vel0,V_M,false);

if ~lead_valido_acer
    tlead_acer=s_acercandose.Tmax;
    warning('Sin lead valido en ACERCANDOSE, se usa Tmax como tlead');
end
fprintf('tlead ACERCANDOSE = %.2f s\n',tlead_acer);

s_acercandose.guidance_parameters=guidance_parameters;
s_acercandose.target_parameters=target_parameters;
s_acercandose.tgo_estimacion=tgo_estimacion;

resultados_acercandose=struct();

for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados_acercandose.(ley_i)=struct();
    for i_f=1:numel(fraccion_tlead_vec)
        f_i=fraccion_tlead_vec(i_f);
        t_on_i=f_i*tlead_acer;
        s_run=s_acercandose;
        s_run.guidance_parameters.law_type=ley_i;
        s_run.guidance_parameters.N_PROGRAMADO=3;
        s_run.target_parameters.t_on=t_on_i;
        s_run.target_parameters.t_off=s_run.Tmax;
        sim=sim_3d(s_run);
        resultados_acercandose.(ley_i)(i_f).fraccion_tlead=f_i;
        resultados_acercandose.(ley_i)(i_f).t_on=t_on_i;
        resultados_acercandose.(ley_i)(i_f).tlead=tlead_acer;
        resultados_acercandose.(ley_i)(i_f).sim=sim;
        resultados_acercandose.(ley_i)(i_f).miss_distance=sim.miss_distance;
        resultados_acercandose.(ley_i)(i_f).impact=sim.impact;
        resultados_acercandose.(ley_i)(i_f).impact_time=sim.impact_time;
    end
end

if guardar_resultados
    save(fullfile('C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados',nombre_mat_acercandose),...
        's_acercandose','resultados_acercandose','leyes_guiado','fraccion_tlead_vec','tlead_acer','V_M','V_T');
end
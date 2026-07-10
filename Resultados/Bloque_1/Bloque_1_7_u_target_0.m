close all;clear;

% BLOQUE 1.7 - EFECTO DE LA DIRECCION DEL TARGET (theta y phi) Realmente es
% el bloque 1
% Se barre el angulo theta en el plano horizontal desde alejandose puro
% (theta=0) hasta acercandose puro (theta=180), y el angulo de elevacion
% phi desde -30 a +30 grados respecto al plano horizontal.
%
% CONVENCION DE ANGULOS:
%   theta=0   -> u_target=[1;0;0], alejandose puro en downrange
%   theta=90  -> u_target=[0;1;0], movimiento lateral puro
%   theta=180 -> u_target=[-1;0;0], acercandose puro en downrange
%   phi>0     -> componente Z positiva, target subiendo
%   phi<0     -> componente Z negativa, target bajando
%   u_target=[cos(phi)*cos(theta); cos(phi)*sin(theta); sin(phi)]
%
% Se usa triangulo_colision_v_m0_etiquetado_validez_lead para detectar
% combinaciones sin solucion lead valida (geometricamente inviables).
% Estas se marcan en resultados pero no se descartan: el misil usa
% persecucion directa inicial y la simulacion continua igualmente.
%
% Se fija N_PROGRAMADO=3 y maniobra STEP base en todo el bloque.
% No hay escenario ALEJANDOSE/ACERCANDOSE como estrato: la direccion
% del target es el factor que se barre.

leyes_guiado={'TPN','PPN','APN','PREDICTIVE_GUIDANCE'};

% Barrido de angulos
theta_vec_deg=[0 15 30 45 60 75 90 105 120 135 150 165 180]; % plano horizontal [deg]
phi_vec_deg=[-30 -22.5 -15 -7.5 0 7.5 15 22.5 30];          
% elevacion [deg] %meno barrido pues bajo la hipotesis de enfrentamiento táctico se vuelva mayoritariamente horizontal, etc

guardar_resultados=true;
nombre_mat='B17_efecto_direccion_target.mat';
ruta_guardado='C:\Users\benja\Desktop\UNI\TFG\MatlabGIT\Comparativa\Resultados';

% ESCENARIO BASE
s_base=struct();
guidance_parameters=struct();
target_parameters=struct();
tgo_estimacion=struct();

% Integracion
s_base.dt=0.01;
s_base.Tmax=240;
s_base.a_max_g=10;
s_base.use_actuator=true;
s_base.rk4_type='UPDATED';

% Geometria inicial
s_base.m_pos0=[0;0;0];
s_base.t_pos0=[4000;0;2000];

% Condiciones de impacto y tgo
s_base.r_impact_threshold=5;
s_base.min_Vc_for_tgo=5;

% Errores angulares nulos en todo el bloque
s_base.m_elevacion_err_deg=0;
s_base.m_azimut_err_deg=0;
s_base.t_elevacion_err_deg=0;
s_base.t_azimut_err_deg=0;
s_base.print_summary=false;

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

V_M=300;

V_T=250;

s_base.guidance_parameters=guidance_parameters;
s_base.target_parameters=target_parameters;
s_base.tgo_estimacion=tgo_estimacion;

% PREASIGNACION DE RESULTADOS
% resultados.(ley)(i_theta, i_phi).campo
% i_theta: indice en theta_vec_deg
% i_phi:   indice en phi_vec_deg
n_theta=numel(theta_vec_deg);
n_phi=numel(phi_vec_deg);

resultados=struct();
for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};
    resultados.(ley_i)=struct();
    for i_theta=1:n_theta
        for i_phi=1:n_phi
            resultados.(ley_i)(i_theta,i_phi).theta_deg=theta_vec_deg(i_theta);
            resultados.(ley_i)(i_theta,i_phi).phi_deg=phi_vec_deg(i_phi);
            resultados.(ley_i)(i_theta,i_phi).miss_distance=nan;
            resultados.(ley_i)(i_theta,i_phi).impact=false;
            resultados.(ley_i)(i_theta,i_phi).impact_time=nan;
            resultados.(ley_i)(i_theta,i_phi).lead_valido=false;
            resultados.(ley_i)(i_theta,i_phi).tlead=nan;
            resultados.(ley_i)(i_theta,i_phi).modo_inicial='';
        end
    end
end

% BUCLE PRINCIPAL
for i_ley=1:numel(leyes_guiado)
    ley_i=leyes_guiado{i_ley};

    for i_theta=1:n_theta
        theta_rad=deg2rad(theta_vec_deg(i_theta));

        for i_phi=1:n_phi
            phi_rad=deg2rad(phi_vec_deg(i_phi));

            % Direccion del target segun angulos theta y phi
            u_target_0=[cos(phi_rad)*cos(theta_rad);
                        cos(phi_rad)*sin(theta_rad);
                        sin(phi_rad)];

            s_run=s_base;
            s_run.guidance_parameters.law_type=ley_i;
            s_run.guidance_parameters.N_PROGRAMADO=3;
            s_run.t_vel0=V_T*u_target_0;

            % Triangulo de colision con etiqueta de validez
            [s_run.m_vel0,lead_valido,tlead,modo_inicial]=...
                triangulo_colision_v_m0_etiquetado_validez_lead(...
                s_run.t_pos0,s_run.m_pos0,s_run.t_vel0,V_M,true);

            sim=sim_3d(s_run);

            resultados.(ley_i)(i_theta,i_phi).miss_distance=sim.miss_distance;
            resultados.(ley_i)(i_theta,i_phi).impact=sim.impact;
            resultados.(ley_i)(i_theta,i_phi).impact_time=sim.impact_time;
            resultados.(ley_i)(i_theta,i_phi).lead_valido=lead_valido;
            resultados.(ley_i)(i_theta,i_phi).tlead=tlead;
            resultados.(ley_i)(i_theta,i_phi).modo_inicial=modo_inicial;
            resultados.(ley_i)(i_theta,i_phi).sim=sim;
        end
    end
end

if guardar_resultados
    save(fullfile(ruta_guardado,nombre_mat), ...
    's_base','resultados','leyes_guiado','theta_vec_deg','phi_vec_deg','V_M','V_T','-v7.3');
end
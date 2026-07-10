close all;clear ;

%Se lanzan casos con valores de dt qye van desde 0.1 hasta 1e-4.

%Para el bloque B0.1 se selecciona un escenario sin interceptación, ya que
%en escenarios con corte por rango mínimo el miss distance estimado queda
%condicionado por el paso temporal dt, en cambio, en un fallo de
%interceptación la distancia mínima obtenida es más representativa de la
%cinemática relativa del encuentro

%Modelo de objetivo que se aleja, es decir, velocidad en eje x>0
%Se emplea error de lanzamiento nulos (en triangulo de colisión
s = struct();
guidance_parameters=struct();
target_parameters_vs=struct();
tgo_estimacion=struct();

%Guiado: se emplea un caso sencillo con TPN para no mezclar este estudio de
%dt factor
guidance_parameters.law_type='TPN';
guidance_parameters.N_PROGRAMADO=3;
guidance_parameters.tgo_factor_protection=10;
tgo_estimacion.type = 'BASE';

%Objetivo
target_parameters_vs.target_type='PERIODIC';
target_parameters_vs.periodic_type='BARREL_ROLL';
target_parameters_vs.a_tlatmax_g=16; %Se emplea valor superior para forzar un fallo en intercepcion de TPN
target_parameters_vs.t_on=3;
target_parameters_vs.t_off=70;
target_parameters_vs.e_ref=[1; 1; 1];
target_parameters_vs.omegaHz=1;
target_parameters_vs.phideg=0;


%Condicion estandar, con velocidad solo en eje X inicialmente del target
V_T=250;
V_M=300; 
%se empelan estas velocidades para tener un caso cinemático representativo de 
%intercepcion táctica
s.m_pos0 = [0; 0; 0];
s.t_pos0 = [3500; 0; 3000];
u_target_0=[0.5;0.4;-0.2];
u_target_0=u_target_0/norm(u_target_0);
s.t_vel0 = V_T*u_target_0;


%Se calcula el trianguulo de colision 
s.m_vel0 = triangulo_colision_v_m0(s.t_pos0,s.m_pos0,s.t_vel0,V_M);



%Error inicial
s.m_elevacion_err_deg= 0;
s.m_azimut_err_deg=0;
s.t_elevacion_err_deg= 0;
s.t_azimut_err_deg=0;
s.r_impact_threshold = 5;
s.min_Vc_for_tgo     = 5;


s.Tmax = 240;
s.a_max_g = 8; %en g's
s.use_actuator = 1; 



s.print_summary = false;
s.guidance_parameters = guidance_parameters;
s.target_parameters = target_parameters_vs;
s.tgo_estimacion = tgo_estimacion;


%Barrido de dt prefijado

%dt_vec=[1e-1 5e-2 1e-2 5e-3 2.5e-3 1e-3 7.5e-4 5e-4 2.5e-4 1e-4];
%dt_vec=logspace(-1,-4,25);
dt_vec=logspace(-1,-4,25);
rk4_list = {'FROZEN','UPDATED'};

%Se crea estructura de resultados res_vs
res_vs=struct();
for irk=1:numel(rk4_list)
    res_vs.(rk4_list{irk})=struct();
    res_vs.(rk4_list{irk}).dt=nan(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).miss_distance=nan(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).impact=false(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).impact_time=nan(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).a_max_g=nan(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).J=nan(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).cpu_time=nan(1,numel(dt_vec));
    res_vs.(rk4_list{irk}).err_rel_vs_anterior   = nan(1, numel(dt_vec));
    res_vs.(rk4_list{irk}).err_rel_vs_referencia = nan(1, numel(dt_vec));
end

err_rel_frozen_updated_vs=nan(1,numel(dt_vec));
err_abs_frozen_updated_vs=nan(1,numel(dt_vec));

%Bucle de barrido
% Se recorren primero las dos familias de RK4 y, dentro de cada una, todos
% los dt definidos por el usuario.
for irk=1:numel(rk4_list)

    rk4_type_now=rk4_list{irk};

    for idt=1:numel(dt_vec)

        % En cada iteracion se parte del escenario base y solo se cambian
        % las dos variables que interesan en este estudio: dt y rk4_type.
        s_case=s;
        s_case.dt=dt_vec(idt);
        s_case.rk4_type=rk4_type_now;

        % Se lanza la simulacion del engagement completo para este caso.
        tic;
        sim=sim_3d(s_case);
        cpu_now=toc;

        % Se calcula el modulo de la aceleracion realmente aplicada por el
        % misil para obtener la maxima aceleracion y una medida acumulada de
        % esfuerzo de control.
        a_norm=vecnorm(sim.a_act);

        % Se guardan las salidas principales de la iteracion
        res_vs.(rk4_type_now).dt(idt)=s_case.dt;
        res_vs.(rk4_type_now).miss_distance(idt)=sim.miss_distance;
        res_vs.(rk4_type_now).impact(idt)=sim.impact;
        res_vs.(rk4_type_now).impact_time(idt)=sim.impact_time;
        res_vs.(rk4_type_now).a_max_g(idt)=max(a_norm,[],'omitnan')/9.81;
        res_vs.(rk4_type_now).J(idt)=sum(a_norm.^2,[],'omitnan')*s_case.dt;
        res_vs.(rk4_type_now).cpu_time(idt)=cpu_now;

        % A partir del segundo dt de cada tipo de rk se calcula el cambio
        % relativo respecto al refinamiento inmediatamente anterior. Es
        % decir, el error relativo en la posicion (2) es el error entre el
        % anterior y 2, por lo que si quiero ver la validez de 2 tengo que
        % mirar en 3 cuanto sería

        % err_rel_vs_anterior: cambio al pasar de idt-1 (mas burdo) a idt
        % Cuando es pequeño, el refinamiento ya no aporta (convergencia local)
        
        
        if idt>=2
            miss_prev=res_vs.(rk4_type_now).miss_distance(idt-1);
            miss_now=res_vs.(rk4_type_now).miss_distance(idt);
            res_vs.(rk4_type_now).err_rel_vs_anterior(idt)=abs(miss_now-miss_prev)/max(abs(miss_prev),eps);
        end
    end
end

%err_rel_vs_referencia: distancia al caso mas refinado (dt minimo = end)
% Se calcula aqui porque necesita que el bucle haya terminado.
% La referencia es el ULTIMO elemento (dt mas pequeño, mas preciso).
for irk = 1:numel(rk4_list)
    rk4_type_now = rk4_list{irk};
    miss_ref     = res_vs.(rk4_type_now).miss_distance(end); % dt minimo
    for idt = 1:numel(dt_vec)
        res_vs.(rk4_type_now).err_rel_vs_referencia(idt) = ...
            abs(res_vs.(rk4_type_now).miss_distance(idt) - miss_ref) / ...
            max(abs(miss_ref), eps);
    end
end
 

%Error entra ambos tipos en el mismo dt, siendo el raltivo respecto del
%updated (más exacto).
for idt=1:numel(dt_vec)
    miss_frozen=res_vs.FROZEN.miss_distance(idt);
    miss_updated=res_vs.UPDATED.miss_distance(idt);

    err_abs_frozen_updated_vs(idt)=abs(miss_frozen-miss_updated);
    err_rel_frozen_updated_vs(idt)=abs(miss_frozen-miss_updated)/max(abs(miss_updated),eps);
end




% -------------------------------------------------------------------------
% Tabla resumen
% Nota: err_rel_vs_anterior(1) = NaN porque no hay paso previo.
%       err_rel_vs_referencia(end) = 0 porque es la propia referencia.
% -------------------------------------------------------------------------
T_vs = table( ...
    dt_vec(:), ...
    res_vs.FROZEN.miss_distance(:), ...
    res_vs.FROZEN.err_rel_vs_anterior(:)    * 100, ...
    res_vs.FROZEN.err_rel_vs_referencia(:)  * 100, ...
    res_vs.UPDATED.miss_distance(:), ...
    res_vs.UPDATED.err_rel_vs_anterior(:)   * 100, ...
    res_vs.UPDATED.err_rel_vs_referencia(:) * 100, ...
    err_abs_frozen_updated_vs(:), ...
    err_rel_frozen_updated_vs(:) * 100, ...
    'VariableNames', { ...
    'dt', ...
    'miss_frozen_m', ...
    'err_rel_vs_anterior_frozen_porcent', ...
    'err_rel_vs_ref_frozen_porcent', ...
    'miss_updated_m', ...
    'err_rel_vs_anterior_updated_porcent', ...
    'err_rel_vs_ref_updated_porcent', ...
    'err_abs_frozen_vs_updated_m', ...
    'err_rel_frozen_vs_updated_porcent'});
 
disp(T_vs)
 
save(fullfile('C:\Users\pappb\Desktop\BeniMatLab\RESULTADOS','Bloque0_1_1_barrel_roll_resultados.mat'), ...
    'res_vs', 'dt_vec', 's', ...
    'guidance_parameters', 'target_parameters_vs', 'tgo_estimacion', ...
    'err_abs_frozen_updated_vs', 'err_rel_frozen_updated_vs', 'T_vs');
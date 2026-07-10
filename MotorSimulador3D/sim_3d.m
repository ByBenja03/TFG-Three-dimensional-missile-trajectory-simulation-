%{
Aclaración sobre ejes: se empleara un sistema de referencia inercial
local con origen en el punto de lanzamiento , debido a que 
el engagement en misiles tácticos es relativamente corto y
se desprecia la curvatura terrestre, la rotación de la tierra y la
variación del campo gravitatorio 

respecto de los ejes: Origen fijo en el punto de lanzamiento, se empelara
convención aeronáutica estándar 
Eje X==Downrange (dirección horizontal desde misil hasta target, hacia la derecha
Eje Y==dirección lateral: cross-range
Eje Z==Altitud, hacia arriba. 
Apunte respecto EJes empleados Por Zarchan: la notación empleada en el
libro es de la convención propia balísitca, donde los subíndices
representan lo siguiente: 1==downrange ,2===altitud ,3===cross-range
%}


%Todos los datos de aceleraciones de entrada vienen en g's, pero se
%transforman a SI, por lo que se emplean m/s^2 .

%Subindice m== misil, subíndice t==target

function sim= sim_3d(scenario)

%{
Primero se descompone la estructura de entrada scenario, sacando todos
los datos necesarios para la simulación. Este scenario es el que obtiene
la información de cada caso que se queira simular, de que ley de guiado
se usará etc, por lo que el sim_3d debe poder funcionar con cada caso
sin importar el escenario. 
%} 

dt = scenario.dt; Tmax = scenario.Tmax; 
%Tiempo máximo del engagement y tiempo entre obtencción de datos(PASO)
g0=9.81;
a_max = g0*scenario.a_max_g; 


if isfield(scenario,'use_actuator') && ~isempty(scenario.use_actuator) && (islogical(scenario.use_actuator) || isnumeric(scenario.use_actuator))
    use_act=logical(scenario.use_actuator);
else
    use_act=false;
end


%Sacamos los dos bloques de parámetros
target_parameters=scenario.target_parameters;
guidance_parameters=scenario.guidance_parameters;
%{ 
aceleración máxima del misil (a_max m/s^2) y 
use_actuator es valor booleano para decir si hay limitación o se trata de
un misil ideal que puede maniobrar a cualquier aceleración
%} 
%Posición y velocidades inciales
m_pos = scenario.m_pos0; m_vel = scenario.m_vel0; 
t_pos = scenario.t_pos0; t_vel = scenario.t_vel0;

%{
Con minVc evitamos que se divida por 0 en el cálculo de tgo y con r_thr es
el letal radius que representa que si está el msiil tanc erca del target se
cosnidera impacto. Además evita que el integrador continue con R muy
pequeño donde tgo se vuelve inestable
%}
r_thr = scenario.r_impact_threshold;
minVc = scenario.min_Vc_for_tgo;

%{
Se comprueban variables opcionales
Los errores de los ángulos vienen dados en grados, asi que se convierten a
radianes con deg2rad
%} 

if isfield(scenario,'m_elevacion_err_deg') && ~isempty(scenario.m_elevacion_err_deg) && isnumeric(scenario.m_elevacion_err_deg)
    m_elevacion_err = deg2rad(scenario.m_elevacion_err_deg);
else
    m_elevacion_err=0;
end

if isfield(scenario,'m_azimut_err_deg') && ~isempty(scenario.m_azimut_err_deg) && isnumeric(scenario.m_azimut_err_deg)
    m_azimut_err = deg2rad(scenario.m_azimut_err_deg);
else
    m_azimut_err = 0;
end

if isfield(scenario,'t_elevacion_err_deg') && ~isempty(scenario.t_elevacion_err_deg) && isnumeric(scenario.t_elevacion_err_deg)
    t_elevacion_err = deg2rad(scenario.t_elevacion_err_deg);
else
    t_elevacion_err = 0;
end

if isfield(scenario,'t_azimut_err_deg') && ~isempty(scenario.t_azimut_err_deg) && isnumeric(scenario.t_azimut_err_deg)
    t_azimut_err = deg2rad(scenario.t_azimut_err_deg);
else
    t_azimut_err = 0;
end

%Confirmamos que esté definido el modo de estimación de tgo (al ser una
%mejora no presente en modelo basico, en caso contrario se define como caso
%base: terminar
% 1) Si tgo_estimacion no existe, está vacío o no es una struct, se crea con
% type='base'. 2) Si existe pero le falta el campo 'type' o este no es
% texto válido, se fuerza type='base'. 3) Si type existe, pero no es 'base'
% ni 'mejorado', lanza warning y se sustituye por 'base'.

if ~isfield(scenario,'tgo_estimacion') || isempty(scenario.tgo_estimacion) || ~isstruct(scenario.tgo_estimacion)
    scenario.tgo_estimacion.type='BASE';

elseif ~isfield(scenario.tgo_estimacion,'type') || isempty(scenario.tgo_estimacion.type) || ~(ischar(scenario.tgo_estimacion.type) || isstring(scenario.tgo_estimacion.type)) 
    scenario.tgo_estimacion.type='BASE';

elseif ~strcmpi(scenario.tgo_estimacion.type,'BASE') && ~strcmpi(scenario.tgo_estimacion.type,'MEJORADO')
    warning('El modelo de estimación del time-to-go %s es desconocido. Se ha sustituido por el modelo base', char(scenario.tgo_estimacion.type))
    scenario.tgo_estimacion.type='BASE';
end


% Si existe, no está vacío y es lógico o numérico, se convierte a
% booleano (true/false). Si no, se fija a false por defecto.



%SE comenta print summary para monte carlo
if isfield(scenario,'print_summary') && ~isempty(scenario.print_summary) && (islogical(scenario.print_summary) || isnumeric(scenario.print_summary))
    print_summary = logical(scenario.print_summary);
else
    print_summary = false; 
end

%{
Con esto se hacen dos cosas, priemro hacer que comprobemos si existe la
variable para que no haya ningún error y en casod e noe xistir directamente
asignar False, luego enc aso de existir comprobar que es true/false y no
0/1 y en su caso corregirlo
%}
%Se aplican errores de lanzamiento a las velocidades
m_vel=v_error_inicial(m_vel,m_elevacion_err,m_azimut_err);
t_vel=v_error_inicial(t_vel,t_elevacion_err,t_azimut_err);

%Vector tiempo y numero de iteraciónes
tvec=0:dt:Tmax;
nt=numel(tvec);

%Prelocate
%{
Prelocate, para comenzar la "historia" y reservar memoria para cada
iteración y agilizar el proceso en cuanto a gasto de tiempo.
Respecto a una simulacón bidimensional, cambia el tamaño de los vectores, y
tener en cuenta que el ZEM en 3D es vectorial, no escalar
%}
%Estados
m_pos_hist = nan(3,nt); t_pos_hist = nan(3,nt);
m_vel_hist = nan(3,nt); t_vel_hist = nan(3,nt);

%Cinemática relativa
ZEM_PERP = nan(3,nt);    u_los=nan(3,nt);
range = nan(1,nt);  Vc = nan(1,nt);
tgo = nan(1,nt);    u_los_rate=nan(3,nt);
ZEM = nan(3,nt);    Vtm_hist=nan(3,nt);
u_a_t_hist=nan(3,nt); 
t_pos_final_predicted=nan(3,nt);
m_pos_final_predicted=nan(3,nt);

%Variable de guarda para reactivos
reactive_state.active = false;
reactive_state.t_activate = NaN;
reactive_state.t_deactivate = NaN;
reactive_state.has_activated_once = false;

%VAriables de guarda para drones
drone_state.was_in_stop=false;
drone_state.go_index=1;

%Aceleraciones(comandado, actuador, target)
a_cmd = nan(3,nt);  a_act = nan(3,nt);
  
a_t=nan(3,nt);

weave_jerk_t=nan(3,nt);


% Inicialización del primer estado
m_pos_hist(:, 1) = m_pos; 
m_vel_hist(:, 1) = m_vel; 
t_pos_hist(:, 1) = t_pos; 
t_vel_hist(:, 1) = t_vel;
u_a_t_prev=[0;0;0];
%Guardado de u_t_vel0:
if norm(t_vel)>1e-3
    u_t_vel0=t_vel/norm(t_vel);
else
    u_t_vel0=[1;0;0]; %Se fija por defecto
end
target_parameters.u_t_vel0=u_t_vel0;
%Declaración de variable de control de impacto
impact=false; impact_time=NaN;

for k = 1:nt-1
    tnow = tvec(k);

    %Posicion relativa y distancia Range
    Rtm = t_pos - m_pos; 
    R = norm(Rtm);

    if R < 1e-9, break; end
    range(k) = R;
    
    %Velocidad relativa
    Vtm=t_vel - m_vel; 
    Vtm_hist(:,k)=Vtm;
    
    %Closing velocity con dot, equivalente a .'* 
    % menos por que puede conjugar (solo tratamos reales)
    Vc_now=-dot(Rtm,Vtm)/R; 
    Vc(k)=Vc_now;
    %Cálculo del vector unitario del LOS
    u_los_now=Rtm/R; 
    u_los(:,k)=u_los_now;
    %Se calcula la velocidad de rotacion del LOS en forma vectorial
    u_los_rate_now=cross(Rtm,Vtm)/R^2;
    u_los_rate(:,k)=u_los_rate_now;

    %Estimacion del tgo
    %{
En tnow= 0 se calcula si o si con la formula basica, en el resto con
fórmula mejorada o basica dependiendo del parametro de entrada
    %}
    if k>1
        tgo_now=estimador_tgo(Vc_now,minVc,R,scenario.tgo_estimacion,a_act(:,k-1),u_los_now);
        
    elseif Vc_now>minVc
        tgo_now=R/Vc_now;
        
    else
        tgo_now=NaN;

        
    end

    tgo(k)=tgo_now;
    
    %Aceleración del target para trayectoria, en m/s^2.  V
    [a_t_now, u_a_t_now,reactive_state_now,drone_state_now]=target_maneuver(tnow,t_vel,target_parameters,u_a_t_prev,reactive_state,R,u_los_now,drone_state);
    a_t(:,k)=a_t_now;
    u_a_t_hist(:,k)=u_a_t_now;
    
        
    %La no superación de la saturación del actuador del target se incluye
    % directamente en la funcion que describe su maniobra, al ser externo al misil
    
  
   

    %aceleración comandada del misil (en m/s^2)
    %Se debe ajustar factor de protección tgo para instantes finales en
    %relacion a dt.
    if isfield(target_parameters, 'target_type') && ~isempty(target_parameters.target_type) && strcmpi(target_parameters.target_type,'PERIODIC') && isfield(target_parameters,'periodic_type') && (strcmpi(target_parameters.periodic_type,'WEAVE_2D') || strcmpi(target_parameters.periodic_type,'WEAVE_3D') || strcmpi(target_parameters.periodic_type,'BARREL_ROLL')) && isfield(guidance_parameters,'law_type') && strcmpi(guidance_parameters.law_type,'WEAVE')
        weave_jerk_t(:,k)=estimador_jerk_t(a_t,k,dt);
        
    end

   
    [a_c,ZEM(:,k) , ZEM_PERP(:,k),m_pos_final_predicted(:,k),t_pos_final_predicted(:,k)]=guidance_law(guidance_parameters, u_los_now,Vc_now,u_los_rate_now ,m_vel, Rtm, Vtm, tgo_now, a_t_now, dt,target_parameters,weave_jerk_t(:,k),tnow,m_pos,t_pos,t_vel,u_a_t_prev,reactive_state,drone_state);
    a_cmd(:,k)=a_c;


    %Aqui se incluye que, tras haber guardado en el hsitorial, se actualiza
    %la previa, que sera la empleada en la nueva iteracion como previo
    
    reactive_state=reactive_state_now;
    drone_state=drone_state_now;
    u_a_t_prev=u_a_t_now;
  
    if use_act %Hay saturacion de aceleracion

        nrm = norm(a_c);
        if nrm>a_max
            a_act(:,k)=a_c*(a_max/nrm);
        else
            a_act(:,k)=a_c;
        end
    else
        %Si no hay saturacion
        a_act(:,k)=a_c;
    end

 
    if isfield(scenario,'rk4_type') && ~isempty(scenario.rk4_type)
        rk4_type=upper(char(scenario.rk4_type));
    else
        rk4_type='FROZEN';
        warning('No esta definido tipo de rk4, asi que se usa FROZEN por defecto')
    end
    
    switch rk4_type
        case 'FROZEN'
            %RK4 step frozen mode (sin actualizar aceleraciones al no inducir
            %practicamente error en dt pequeño que empleamos)
            [m_pos,m_vel,t_pos,t_vel] = rk4_step(m_pos,m_vel,a_act(:,k),t_pos,t_vel,a_t_now,dt);
            

        case 'UPDATED'
            [m_pos,m_vel,t_pos,t_vel] = rk4_step_update(m_pos,m_vel,a_act(:,k),t_pos,t_vel,a_t_now,dt,target_parameters,u_a_t_prev,tnow,reactive_state,drone_state,guidance_parameters,minVc,scenario.tgo_estimacion,use_act,a_max,weave_jerk_t(:,k));

        otherwise
            warning('No esta definido tipo de rk4, asi que se usa FROZEN por defecto')
            [m_pos,m_vel,t_pos,t_vel] = rk4_step(m_pos,m_vel,a_act(:,k),t_pos,t_vel,a_t_now,dt);
            

    end


    
    %Se guardan las nuevas posiciones y velocidades para la siguiente
    %iteración.
    m_pos_hist(:,k+1)=m_pos; 
    m_vel_hist(:,k+1)=m_vel;
    t_pos_hist(:,k+1)=t_pos; 
    t_vel_hist(:,k+1)=t_vel;
    range(k+1)=norm(t_pos-m_pos);
    
    if norm(t_pos-m_pos)<=r_thr
        impact=true; impact_time=tvec(k+1);
         % Se guarda aqui al ya no iterar más
        break;
        %En caso de impactar, rompemos bucle for con rbeak para seguir con
        %el resto del script
    end

end
%Ya se acaba aquí el bucle al haber detectado impacto con Rtm menos que la
%distancia señalada en scenario
if impact
    idx=find(tvec<=impact_time+eps,1,'last');
    %Con esto sacamos el índice último donde el tiempo es menor/igual a
    %impact time mas un pequeño margen para no caer en problemas de
    %redondeo, y cogemos solo el úultimo tal como se especifica. SI no hay
    %impacto, el ultimo indice es nt
else
    idx=nt;
end

%Para el recorte de las matrices de 3 filas: se define fn3, para las de
%vector fila fn1. Todo lo que esta comentado es por que no queremos
%retrasar en monte carlo, pero se debe descomentar para construccion
%detrayectorias o analisis de parámetros 
fn3_step= @(x) x(:,1:idx-1);
fn1_step= @(x) x(1:idx-1);
fn3_state=@(x) x(:,1:idx);
fn1_state=@(x) x(1:idx);
%Se guardan las matrices recortadas en la salida sim.
sim.t_step=fn1_step(tvec);
sim.t_state=fn1_state(tvec);
sim.m_pos=fn3_state(m_pos_hist); sim.t_pos=fn3_state(t_pos_hist);
sim.m_vel=fn3_state(m_vel_hist); sim.t_vel=fn3_state(t_vel_hist);
sim.range=fn1_state(range); 
sim.Vc=fn1_step(Vc);
sim.a_cmd=fn3_step(a_cmd); sim.a_act=fn3_step(a_act);
sim.ZEM=fn3_step(ZEM); sim.ZEM_PERP=fn3_step(ZEM_PERP);
sim.tgo=fn1_step(tgo);
sim.impact=impact; sim.impact_time=impact_time;
sim.a_t=fn3_step(a_t); sim.u_los_rate=fn3_step(u_los_rate);
sim.Vtm=fn3_step(Vtm_hist);
sim.u_a_t=fn3_step(u_a_t_hist);
sim.jerk_t=fn3_step(weave_jerk_t);
sim.m_pos_final_predicted=fn3_step(m_pos_final_predicted);
sim.t_pos_final_predicted=fn3_step(t_pos_final_predicted);



%Ahora toca sacar miss distance: en caso de impacto, realmente miss
%distance 0, aunque será diferente pero dentro del radio letal, en caso de
%no imapcto, nos quedaremos con el maximum approach, es decir, el minimo de
%range
if impact
    sim.miss_distance = sim.range(end);
else
    sim.miss_distance = min(sim.range,[],'omitnan');
end


% -------------------------------------------------------------------------
% Textual summary Se deja deshabilitado para monte carlo
% -------------------------------------------------------------------------

m_speed0 = norm(scenario.m_vel0);
t_speed0 = norm(scenario.t_vel0);
closing0 = sim.Vc(1);

outcome = "MISS";
if impact, outcome = "HIT"; end

summary_txt=sprintf(['--- Encuentro de misil con guiado %s y objetivo con maniobra de evasión %s ---\n' ...
    'Navigation constant N0     : %.2f\n' ...
    'Max accel (m/s²)           : %.1f\n' ...
    'dt / Tmax (s)              : %.3f / %.1f\n' ...
    'Impact threshold [m]       : %.2f\n' ...   
    'Min closing vel for tgo    : %.2f m/s\n' ... 
    '\nInitial conditions:\n' ...
    '  Missile pos [m]          : [%.0f, %.0f,%.0f]\n' ...
    '  Target pos [m]           : [%.0f, %.0f,%.0f]\n' ...
    '  Missile speed [m/s]      : %.1f\n' ...
    '  Target speed [m/s]       : %.1f\n' ...
    '  Initial closing vel [m/s]: %.1f\n' ...
    '\nErrors:\n' ...
    '  Missile Pitch heading err [deg]: %.2f\n' ...
    '  Missile Yaw heading err [deg]: %.2f\n' ...
    '  Target Pitch heading err [deg] : %.2f\n' ...
    '  Target Yaw heading err [deg] : %.2f\n' ...
    '\nResult: %s\n' ...
    '  Miss distance [m]        : %.2f\n' ...
    '  Time to impact [s]       : %.2f\n' ...
     '-------------------------------\n'], ...
     guidance_parameters.law_type, ...
     target_parameters.target_type, ...
     guidance_parameters.N_PROGRAMADO, ...
     a_max,dt,Tmax,r_thr,minVc,scenario.m_pos0(1), ...
     scenario.m_pos0(2),scenario.m_pos0(3),scenario.t_pos0(1), ...
     scenario.t_pos0(2),scenario.t_pos0(3), ...
     m_speed0, t_speed0, closing0, ...
     rad2deg(m_elevacion_err),rad2deg(m_azimut_err),rad2deg(t_elevacion_err), ...
     rad2deg(t_azimut_err), outcome, sim.miss_distance,sim.impact_time);


if print_summary
    fprintf('%s', summary_txt);
end
sim.summary = summary_txt;
end
     

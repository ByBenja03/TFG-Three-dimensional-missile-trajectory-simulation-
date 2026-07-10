function [a_tcmd,u_a_tcmd1,reactive_state,drone_state]=target_maneuver(tnow,t_vel,target_params,u_a_tcmd1_prev,reactive_state,R,u_los,drone_state)
a_tcmd=[0;0;0];
u_a_tcmd1=[0;0;0];


if ~isfield(target_params, 'target_type') || isempty(target_params.target_type)
    return
end

if strcmpi(target_params.target_type, 'NON_MANEUVER')
    
    
    return
end

%Cosas comunes: sacar direccion perpendicular, confirmar los tiempos, que
%exista a_tlat, confirmar modulo de velocdiad que sea minima apra maniobra
%(de primeras suponemos modelo aerdoinámico, pues todas las maniobras son
%con aceleraciones perpendiculares a la velocidad, sin embargo dejo coidgo
%opcional por si quiero diferenciar entre vectorial (misil tvc, dron etc) y
%maniobra aerodinámica

%Miramos si está definido la aceleración máxima perpendicular a la
%velocidad instantánea
%La aceleración de entrada es a_tlatmax_g en g's, y aquí se convierte en m/s^2 al
%multiplicar por g0
g0=9.81;
is_drone_reactive_reversion= strcmpi(target_params.target_type,'REACTIVE') && isfield(target_params,'reactive_type') && strcmpi(target_params.reactive_type,'DRONE_REACTIVE_REVERSION');
if isfield(target_params,'a_tlatmax_g') && ~isempty(target_params.a_tlatmax_g) && isnumeric(target_params.a_tlatmax_g) && ~(any(strcmpi(target_params.target_type,{'DRONE_CIRCLE' 'DRONE_STOP_AND_GO' 'DRONE_REVERSION'  }))) && ~is_drone_reactive_reversion
    
    a_tlatmax=g0*target_params.a_tlatmax_g;

    
elseif isfield(target_params,'drone_a_t_lat_max_g') && ~isempty(target_params.drone_a_t_lat_max_g) && isnumeric(target_params.drone_a_t_lat_max_g) && ((any(strcmpi(target_params.target_type,{'DRONE_CIRCLE' 'DRONE_STOP_AND_GO' 'DRONE_REVERSION' }))) || is_drone_reactive_reversion)
    a_tlatmax=g0*target_params.drone_a_t_lat_max_g;
else
   
    warning('No está definido la aceleracion lateral maxima')
    
    return
end

%Miramos ventana temporal si existe.
% Para modelos no reactivos se exige una ventana temporal explicita
% [t_on, t_off]. En cambio, los modelos REACTIVE no se activan por una
% ventana prefijada, sino por condiciones geometricas o de encuentro,
% por lo que aqui se les asigna una ventana efectiva siempre abierta y
% la activacion real se decide mas adelante en su bloque especifico.
if strcmpi(target_params.target_type,'REACTIVE')
    t_on=0;
    t_off=Inf;
elseif isfield(target_params,'t_on') && isfield(target_params,'t_off') &&  ~isempty(target_params.t_on) && ~isempty(target_params.t_off) && isnumeric(target_params.t_on) && isnumeric(target_params.t_off)
    t_on=target_params.t_on;
    t_off=target_params.t_off;
else
    return
end





%Miramos si estamos dentro de la ventana temporal o no
if (tnow< t_on)||(tnow> t_off)
    
    return
end

%Se comprueba que v_t no sea casi nula, pues no se define bien el
%plano normal a la velocidad y además se asume que el target no
%puede maniobraar
t_vel_mod=norm(t_vel);

if t_vel_mod < 1e-3 && ~(any(strcmpi(target_params.target_type,{'DRONE_STOP_AND_GO' 'DRONE_REVERSION'  }))) && ~is_drone_reactive_reversion
    
    warning('La velocidad del target es demasiado baja y no se puede sacar correctamente el versor, a_tcmd=[0;0;0]')
    return

elseif ~(any(strcmpi(target_params.target_type,{'DRONE_STOP_AND_GO' 'DRONE_REVERSION' }))) && ~is_drone_reactive_reversion
    %Se calcula el vector unitario de la velocidad del target
    u_t_vel=t_vel/t_vel_mod;

    %Se confirma que haya dato de referencia para maniobra target_params.e_ref
    if (isfield(target_params,'e_ref')) && ~isempty(target_params.e_ref) && isnumeric(target_params.e_ref) && (norm(target_params.e_ref)>1e-6)
        e_ref= target_params.e_ref;
    else
        e_ref=[0;1;0]; %referencia por defecto si no se proporciona una válida
    end
    u_ref=e_ref/norm(e_ref);

    [e_perp, e_perp_mod,control]=get_dirr_perp(u_ref, u_t_vel,u_a_tcmd1_prev);

    %Se comprueba de nuevo por robustez si se cumplió con el control ( si
    %control es false , es que no se cumplió y por tanto la aceleración es 0;

    if ~control


        return
    end

    u_a_tcmd1=e_perp/e_perp_mod;
    if norm(u_a_tcmd1_prev)>1e-6
        if dot(u_a_tcmd1,u_a_tcmd1_prev)<0
            u_a_tcmd1=-u_a_tcmd1;
        end
    end

    %{
El vector de referencia eref
no fija directamente la dirección de la aceleración evasiva, sino el plano 
preferente de maniobra. En cada instante se proyecta eref
sobre el plano perpendicular a la velocidad del blanco, y se normaliza esta 
proyección para obtener el versor de aceleración lateral. Dado que tanto 
u como -u son perpendiculares a la velocidad, se selecciona el signo que 
garantiza continuidad temporal respecto al paso anterior."
Esto significa que se corrige el sentido segun el sentido de u_atcmd1_prev
para evitar oscilaciones tipo [1;0;0] a [-1;0;0].
    %}

end





switch upper(char(target_params.target_type))
    case 'STEP'
        %Maniobraa evasiva con aceleración perpendicular
        % a la velocidad instantánea del target entre t_on y t_off 
        
        a_tcmd=a_tlatmax*u_a_tcmd1;

%Ahora con maniobra de aceleración rampa
    case 'RAMP'
        %Para la rampa.
        sigm=(tnow-t_on)/(t_off-t_on);
        sigm=max(0,min(1,sigm));
%la aeleración finalmente
        
        a_tcmd=sigm*a_tlatmax*u_a_tcmd1;
       
        
    case 'PARABOLIC'
        %Para la parábola se emplea la fórmula clásica
        tau=(tnow-t_on)/(t_off-t_on);
        tau=max(0,min(1,tau));
        sigm=tau^2;
%El término de la aceleración
        
        a_tcmd=sigm*a_tlatmax*u_a_tcmd1;
        

%Haremos ahora la modelización de objetivo de maniobra evasiva periódica
%que incluirá los subtipos: weaving 2D, weaving 3D, Vertical-S y Barrel
%Roll.
    case 'PERIODIC'
        %Comprobamos que exista el tipo
        if ~isfield(target_params,'periodic_type') || isempty(target_params.periodic_type)
            
            return
        end
       
        %comprobamos que esté definido omega y phi ( si no 0 por general)
        if isfield(target_params,'omegaHz') && ~isempty(target_params.omegaHz) && isnumeric(target_params.omegaHz)
            omega=2*pi*target_params.omegaHz; %OmegaHz vien en hercios y se pasa a rad/s
            %w=2*pi*f
        else
            
            return
        end

        if isfield(target_params,'phideg') && ~isempty(target_params.phideg) && isnumeric(target_params.phideg) %phi viene en deg
            phi=deg2rad(target_params.phideg);
        else
            phi=0;
        end

        tau=tnow-t_on;
        weave1=sin(omega*tau+phi);
        weave2=cos(omega*tau+phi);

        %Aquí analizamos el caso de subconjunto
        switch upper(char(target_params.periodic_type))
            case 'WEAVE_2D'
                %definimos el tiempo normalizado y la parte sinusoidal (weave)                
                %la aceleración instantánea es por tanto               
                a_tcmd=weave1*a_tlatmax*u_a_tcmd1;
                

            case 'WEAVE_3D'
                %Aqui necesitamos dos parámetros más, otra dirección
                %perpendicular a la velocidad y un factor k, que cuantifica
                %cuanto de achatada es la maniobra: k=1 es helicoidal,
                %mientras que k distinto de 1 es elíptico
                %se comprueba el factor 'k'
                if isfield(target_params,'weave_3d') && isfield(target_params.weave_3d,'factor_k') && ~isempty(target_params.weave_3d.factor_k) && isnumeric(target_params.weave_3d.factor_k)
                    fact_k=target_params.weave_3d.factor_k;
                else
                    %Se pone por defecto un factor igual a 1 en lugar de no
                    %hacer la maniobra
                    fact_k= 1;
                end
 
                e_perp2=cross(u_t_vel,u_a_tcmd1); 
                %aunque ambas son normalizadas de las cuales se calcula, 
                % por robustez se normaliza 
                e_perp2_mod=norm(e_perp2);
                if e_perp2_mod<1e-6
                    
                    return
                end
                u_a_tcmd2=e_perp2/e_perp2_mod;

                %Aqui mediante garantizar la continuidad de u-a_tcmd1 , ya
                %viene garantizada la continuidad de signo.
             
                %Finalmente se calcula la aceleración como:
                %a_max*sin()*u1+k*a_max*cos()*u2
                a_tcmd=weave1*a_tlatmax*u_a_tcmd1+fact_k*weave2*a_tlatmax*u_a_tcmd2;

            case 'BARREL_ROLL'
                %Realmente desde el puntod e visto unicamente cinemático,
                %esta maniobra es como el caso de weave 3d con k=1, sin
                %embargo, debido a ser un caso especial cuando ya se mira
                %desde la dinámica y deflexión de superficies de control,
                %se hace un apartado específico (aunque no
                %esrictamentenecesario)

                e_perp2=cross(u_t_vel,u_a_tcmd1);                 
                e_perp2_mod=norm(e_perp2);
                if e_perp2_mod<1e-6
                    
                    return
                end
                u_a_tcmd2=e_perp2/e_perp2_mod;
                %Se define weave2                
                %Finalmente se calcula la aceleración como:
                %a_max*sin()*u1+k*a_max*cos()*u2
                fact_k=1;
                a_tcmd=weave1*a_tlatmax*u_a_tcmd1+fact_k*weave2*a_tlatmax*u_a_tcmd2;

            case 'VERTICAL_S'
                %En este caso, la referencia es [0;0;1] DEBIDO A QUE SE
                %Trata de una maniobra llevada a cabo en el plano vertical,
                %por lo que se ignoran referencias externas 
                [e_perp, e_perp_mod,control]=get_dirr_perp([0;0;1], u_t_vel,u_a_tcmd1_prev);

                %Se comprueba de nuevo por robustez si se cumplió con el control ( si
                %control es false , es que no se cumplió y por tanto la aceleración es 0;

                if ~control
                    
                    return
                end

                u_a_tcmd1=e_perp/e_perp_mod;
                if norm(u_a_tcmd1_prev)>1e-6
                    if dot(u_a_tcmd1,u_a_tcmd1_prev)<0
                        u_a_tcmd1=-u_a_tcmd1;
                    end
                end


                sig=sign(weave1);
                %Para evtar que justo cuando el seno se anula devuelva
                %sing()=0;
                if sig==0
                    sig=1;
                end
                
                a_tcmd=a_tlatmax*u_a_tcmd1*sig;
                
%{
Se asume que la maniobra vertical S se realiza mediante fuerzas
aerodinámicas, por lo que la aceleración lateral es siempre perpendicular a
la velocidad instantánea del blanco, siguiendo la dirección de la
sustentación en un modelo simplificado. La referencia [0,0,1]  fija el
plano preferente (vertical), pero la dirección exacta se obtiene
proyectándola sobre el plano normal a la velocidad en cada instante.
%}

            otherwise
                warning('Target periodic maneuver: %s is unknown. Se fija a_tcmd=[0;0;0]',target_params.periodic_type)
                
                return

        end


%Ahora es el turno de los modelos de maniobras evasivas que directamente 
% son estocásticas. (Pues las anteriores maniorbas mediante simulaciones en
% entorno montecarlo tendrán elementos de inicio y fin de maniobra
% aleatorias de todas formas)
    case 'REACTIVE'
        %Para reactive se introducen 3 variantes: un step reactivo
        if ~isfield(target_params,'reactive_type') || isempty(target_params.reactive_type)
            
            return
        end
        %Se comprueba que exista la strucutra de datos para reactive
        if ~isfield(target_params,'reactive') || ~isstruct(target_params.reactive)
            return
        end

        if ~isfield(target_params.reactive,'r_trigger') || isempty(target_params.reactive.r_trigger) || ~isnumeric(target_params.reactive.r_trigger) || (target_params.reactive.r_trigger <=0) || ~isfinite(target_params.reactive.r_trigger)
            
            return
        end
         
        r_trigger=target_params.reactive.r_trigger;
        

        if isempty(reactive_state) || ~isstruct(reactive_state)
            reactive_state.active = false;
            reactive_state.t_activate = NaN;
            reactive_state.t_deactivate = NaN;
            reactive_state.has_activated_once = false;
        end
        if ~isfield(reactive_state,'active'), reactive_state.active = false; end
        if ~isfield(reactive_state,'t_activate'), reactive_state.t_activate = NaN; end
        if ~isfield(reactive_state,'t_deactivate'), reactive_state.t_deactivate = NaN; end
        if ~isfield(reactive_state,'has_activated_once'), reactive_state.has_activated_once = false; end


        
        if ~isfinite(R)
            return
        end
        trigger_on= (R<r_trigger); %Vemos si R es menor que el rango de activacion
        if ~reactive_state.active %Cone sto vemos si esta desactivado en este momento

            only_once = false; %Por defecto se pone que puede ser activado 
            % varias veces la maniobra evasiva (una vez desactivado si vuelve 
            % a estar en condciion de activarse)
            if isfield(target_params.reactive,'only_once') && ~isempty(target_params.reactive.only_once)
                only_once = logical(target_params.reactive.only_once);
            end

            if trigger_on && ~(only_once && reactive_state.has_activated_once)
                reactive_state.active = true;
                reactive_state.t_activate = tnow;
                reactive_state.has_activated_once = true;
                %aqui se mira que se este en condcicion de R< r_activacion
                %y que se cumpla que si ha esatdoa ctivado se peuda volver
                %a activar y si no ha estado activado se puede activar da
                %igual el valor de only_once y finalmente siya se activo y
                %only once es true entonces no se activa. En caso de
                %activacion el tiempo de activacion se fija
            end

        end

        %Ahira se mira si en caso de estar activado, las condiciones de
        %desactivacion se alcanzaron o no:
        %Primero se pone por defecto un timepo en activo minimo a 0, y
        %luego si existiese se sustituye por el valor preconfigurado
        t_active_min = 0;
        if isfield(target_params.reactive,'t_active_min') &&  ~isempty(target_params.reactive.t_active_min) && isnumeric(target_params.reactive.t_active_min) && isfinite(target_params.reactive.t_active_min)
            t_active_min = max(0,target_params.reactive.t_active_min);
        end
        %Luego se hace algo similar con el tiempo de activacion máxima, por
        %defecto infinito.
        t_active_max = Inf;
        if isfield(target_params.reactive,'t_active_max') && ~isempty(target_params.reactive.t_active_max) && isnumeric(target_params.reactive.t_active_max) && isfinite(target_params.reactive.t_active_max)
            t_active_max = max(0,target_params.reactive.t_active_max);
        end

        %Ahora se realiza una logica parecida para desactivacion por
        %distancia relativa (R)
        use_release = false;
        r_release = Inf;

        if isfield(target_params.reactive,'r_release') && ~isempty(target_params.reactive.r_release) && isnumeric(target_params.reactive.r_release) && isfinite(target_params.reactive.r_release) && (target_params.reactive.r_release > 0)

            r_release = target_params.reactive.r_release;
            use_release = true;
        end

        %Finalmente se lanza la condicion de desactivacion 
        if reactive_state.active

            time_active = tnow - reactive_state.t_activate;

            if time_active >= t_active_max
                reactive_state.active = false;
                reactive_state.t_deactivate = tnow;

            elseif (time_active >= t_active_min) && use_release && (R > r_release)
                reactive_state.active = false;
                reactive_state.t_deactivate = tnow;
            end

        end

        if ~reactive_state.active %En caso de estar desactivado en este punto ya no maniobra, si continua entra en a maniobra reactiva evasiva
            return
        end








        reactive_type= upper(char(target_params.reactive_type));

        switch reactive_type
            case 'STEP_REACTIVE'
                
                a_tcmd=a_tlatmax*u_a_tcmd1;

            case 'DRONE_REACTIVE_REVERSION'
                if isfield(target_params,'drone_reactive_reversion_relative_time') && ~isempty(target_params.drone_reactive_reversion_relative_time) && isnumeric(target_params.drone_reactive_reversion_relative_time)
                    %Esto es que desce que se activa la maniobra cada
                    %cuanto  se revierte (puede ser generado de forma
                    %estocástica o manual)
                    reversion_relative_time=target_params.drone_reactive_reversion_relative_time;
                else
                    warning('No esta definido las pautas de reversion, no se realiza la maniobra')
                    return

                end

                if ~isfield(target_params,'sign0') || isempty(target_params.sign0) || ~isnumeric(target_params.sign0)
                    warning('sign0 no existe, está vacío o no es numérico. Se usa por defecto sign0=1.');
                    sign0=1;
                else
                    sign0=target_params.sign0;
                end
                reversion_time=reversion_relative_time+reactive_state.t_activate;



                %Ahora con t_activate se consigue el vector de cambios
                %sumandole el vector de tiempo entre reversiones
                if isfield(target_params,'u_t_vel0')
                    u_t_vel0=target_params.u_t_vel0;
                    if norm(u_t_vel0)>1e-3
                        u_t_vel0=u_t_vel0/norm(u_t_vel0);
                    else

                        u_t_vel0=[2^-0.5;2^-0.5;0];
                    end
                else
                    u_t_vel0=[2^-0.5;2^-0.5;0]; %Por defecto en el plano horizontal
                end

                if isfield(target_params,'v_drone_max') && ~isempty(target_params.v_drone_max) && isnumeric(target_params.v_drone_max)
                    v_drone_max=target_params.v_drone_max;

                else
                    v_drone_max=55; %Generico por defecto
                end

                u_a_tcmd1=u_t_vel0;

                k= sum(reversion_time<=tnow);
                if mod(k,2) == 0
                    sigm = sign0;
                else
                    sigm = -sign0;
                end

                if t_vel_mod<v_drone_max || (dot(t_vel,sigm*u_a_tcmd1)<0)

                    a_tcmd=sigm*a_tlatmax*u_a_tcmd1;


                else
                    a_tcmd=[0;0;0];
                end

                

                

            case 'BARREL_ROLL_REACTIVE'
                
                if isfield(target_params,'omegaHz') && ~isempty(target_params.omegaHz) && isnumeric(target_params.omegaHz)
                    omega=2*pi*target_params.omegaHz; %OmegaHz vien en hercios y se pasa a rad/s
                    %w=2*pi*f
                else

                    return
                end

                if isfield(target_params,'phideg') && ~isempty(target_params.phideg) && isnumeric(target_params.phideg) %phi viene en deg
                    phi=deg2rad(target_params.phideg);
                else
                    phi=0;
                end

                tau=tnow-reactive_state.t_activate;
                weave1=sin(omega*tau+phi);
                weave2=cos(omega*tau+phi);

                

                e_perp2=cross(u_t_vel,u_a_tcmd1);
                e_perp2_mod=norm(e_perp2);
                if e_perp2_mod<1e-6
                    return
                end
                u_a_tcmd2=e_perp2/e_perp2_mod;

                a_tcmd=weave1*a_tlatmax*u_a_tcmd1+weave2*a_tlatmax*u_a_tcmd2;




            case 'BREAK_TURN' %Este usa LOS como referencia
                break_turn_mode= isfield(target_params,'break_turn_mode') && ~isempty(target_params.break_turn_mode) &&  (ischar(target_params.break_turn_mode) || isstring(target_params.break_turn_mode));
                if break_turn_mode 
                    if norm(u_los)>1e-6 %Por robustez, pues deberia ser vector unitario de entrada
                        u_los=u_los/norm(u_los);

                        switch upper(char(target_params.break_turn_mode))
                            case 'IN_PLANE'
                                u_ref=u_los;
                                [e_perp, e_perp_mod,control]=get_dirr_perp(u_ref, u_t_vel,u_a_tcmd1_prev);

                                if ~control
                                    return
                                end

                                u_a_tcmd1=e_perp/e_perp_mod;
                                if norm(u_a_tcmd1_prev)>1e-6
                                    if dot(u_a_tcmd1,u_a_tcmd1_prev)<0
                                        u_a_tcmd1=-u_a_tcmd1;
                                    end
                                end
                                a_tcmd=a_tlatmax*u_a_tcmd1;

                            case 'OUT_OF_PLANE'
                                e_ref_react=cross(u_los,u_t_vel);
                                if norm(e_ref_react)>1e-6
                                    u_ref=e_ref_react/norm(e_ref_react);
                                else
                                    warning('Cross u_los, u_t_vel demasiado pequeño, se emplea u_ref preconfigurado')
                                    
                                end
                                [e_perp, e_perp_mod,control]=get_dirr_perp(u_ref, u_t_vel,u_a_tcmd1_prev);

                                if ~control
                                    return
                                end

                                u_a_tcmd1=e_perp/e_perp_mod;
                                if norm(u_a_tcmd1_prev)>1e-6
                                    if dot(u_a_tcmd1,u_a_tcmd1_prev)<0
                                        u_a_tcmd1=-u_a_tcmd1;
                                    end
                                end
                                a_tcmd=a_tlatmax*u_a_tcmd1;

                            otherwise
                                warning('No se ha definido plano del break-turn por lo que se emplea u_ref preconfigurado')
                                a_tcmd=a_tlatmax*u_a_tcmd1;
                        end

                    else
                        warning('Norma del vector unitario del LOS insuficiente, se usa direccion anterior para mantener continuidad')
                        u_a_tcmd1=u_a_tcmd1_prev;
                        a_tcmd=a_tlatmax*u_a_tcmd1;


                    end
                else
                     warning('Modo de break-turn no definido, no se realiza la maniobra')
                        return


                end
 

            otherwise
                warning('Maniobra reactiva desconocida, a_t=[0;0;0]')
                return
              





        end

    case 'BANG_BANG_STOCHASTIC'
        if ~isfield(target_params,'bb_data') || isempty(target_params.bb_data)
            warning('Datos para realizar maniobra BANG_BANG_STOCHASTIC no definidos,no se aplica la maniobra')
            return
        end

        bb_data = target_params.bb_data;

        if ~isfield(bb_data,'t_switch') || isempty(bb_data.t_switch) || ~isnumeric(bb_data.t_switch)
            warning('bb_data.t_switch no existe, está vacío o no es numérico. No se aplica maniobra bang-bang.');
            
            return
        else
            t_switch=bb_data.t_switch;

        end

        
        if ~isfield(bb_data,'sign0') || isempty(bb_data.sign0) || ~isnumeric(bb_data.sign0)
            warning('bb_data.sign0 no existe, está vacío o no es numérico. Se usa por defecto sign0=1.');
            sign0=1;
        else
            sign0=bb_data.sign0;
        end

        %La conmutacion se hace mediante la lógica
        %signo_actual=(-1)^k*sign0 donde k es las veces que conmuta desde
        %que se inicia la maniobra con sign0 (con k=0) signo_actual=sing0
        %con signo 1 conmuta y repite esto de forma que si k es par vuelve
        %a sign0. k=num_switch. Se puede hacer directamente metiendo la
        %fromula o solo confirmando si es par o impar o con resto de
        %division entre 2 para diferenciar en dos los dos casos
        num_switch= sum(t_switch<=tnow);
        if mod(num_switch,2) == 0
            sigm = sign0;
        else
            sigm = -sign0;
        end

        a_tcmd=sigm*a_tlatmax*u_a_tcmd1;

    case 'DRONE_CIRCLE'
        %maniobra con dron dando vueltas con radio fijo
        if isfield(target_params,'R_drone_circle') && ~isempty(target_params.R_drone_circle) && isnumeric(target_params.R_drone_circle)
            R_circle = target_params.R_drone_circle;
            if isfield(target_params,'R_drone_min') && ~isempty(target_params.R_drone_min) && isnumeric(target_params.R_drone_min)
                R_min=target_params.R_drone_min;
            else
                R_min=t_vel_mod^2/a_tlatmax; %Se usa por defecto el que produce la aceleracion limite
            end
            R_circle=max(R_circle,R_min); %Para que no se sobrepasen los limties impuestos
        
            a_t_dron = t_vel_mod^2 / R_circle; %Aceleracion centrípeta
            % Limitado por el maximo
            a_t_dron = min(a_t_dron, a_tlatmax);
        else
            %En caso de no especificar radio se usa la maxima que peude
            %sufrir el dron
            a_t_dron = a_tlatmax;
        end

       

        a_tcmd=a_t_dron*u_a_tcmd1;



    case 'DRONE_REVERSION'
       

        if ~isfield(target_params,'reversion_time') || isempty(target_params.reversion_time) 
            warning('Sin tiempo definidos para la maniobra de reversión, no se realiza la maniobra')
            return
        end
       
        reversion_time=target_params.reversion_time;

        if ~isfield(target_params,'sign0') || isempty(target_params.sign0) || ~isnumeric(target_params.sign0)
            warning('sign0 no existe, está vacío o no es numérico. Se usa por defecto sign0=1.');
            sign0=1;
        else
            sign0=target_params.sign0;
        end
        %Intervalos de frenada, el resto de tiempo en ventana de maniobra es go
        

        if isfield(target_params,'u_t_vel0')
            u_t_vel0=target_params.u_t_vel0;
            if norm(u_t_vel0)>1e-3
                u_t_vel0=u_t_vel0/norm(u_t_vel0);
            else
                
                u_t_vel0=[2^-0.5;2^-0.5;0];
            end
        else
            u_t_vel0=[2^-0.5;2^-0.5;0]; %Por defecto en el plano horizontal
        end

        if isfield(target_params,'v_drone_max') && ~isempty(target_params.v_drone_max) && isnumeric(target_params.v_drone_max)
            v_drone_max=target_params.v_drone_max;

        else
            v_drone_max=55; %Generico por defecto
        end

        u_a_tcmd1=u_t_vel0;

        k= sum(reversion_time<=tnow);
        if mod(k,2) == 0
            sigm = sign0;
        else
            sigm = -sign0;
        end
        
        if t_vel_mod<v_drone_max || (dot(t_vel,sigm*u_a_tcmd1)<0)

            a_tcmd=sigm*a_tlatmax*u_a_tcmd1;
        

        else
            a_tcmd=[0;0;0];
        end


    case 'DRONE_STOP_AND_GO'
        %Trabajamos con aceleraciones tangenciales a la velocidad primero,
        %teniendo en cuenta la velocidad máxima, operando bajo la maxima aceleracion 
        % que permite el dron, etc.

        if ~isfield(target_params,'drone_stop_and_go') || ~isfield(target_params.drone_stop_and_go,'mode') || ~(ischar(target_params.drone_stop_and_go.mode) || isstring(target_params.drone_stop_and_go.mode))
            warning('Modo del Stop and go indefinido, no se realiza la maniobra')
            return
        end

        if ~isfield(target_params.drone_stop_and_go,'stop_intervals') || isempty(target_params.drone_stop_and_go.stop_intervals) || ~isnumeric(target_params.drone_stop_and_go.stop_intervals) || (size(target_params.drone_stop_and_go.stop_intervals,2)~=2)
            warning('Sin intervalos de tiempo definidos para la maniobra stop and go, no se realiza la maniobra')
            return
        end
        stop_and_go_mode=target_params.drone_stop_and_go.mode;
        stop_intervals=target_params.drone_stop_and_go.stop_intervals; 
        %Intervalos de frenada, el resto de tiempo en ventana de maniobra es go
        in_stop=any((tnow>=stop_intervals(:,1)) & (tnow<=stop_intervals(:,2))); %Devuelve logical 1 si estamos en stop

        if isfield(target_params,'u_t_vel0')
            u_t_vel0=target_params.u_t_vel0;
            if norm(u_t_vel0)>1e-3
                u_t_vel0=u_t_vel0/norm(u_t_vel0);
            else
                u_t_vel0=[2^-0.5;2^-0.5;0];
            end
        else
            u_t_vel0=[2^-0.5;2^-0.5;0]; %Por defecto en el plano horizontal
        end

        if isfield(target_params,'v_drone_max') && ~isempty(target_params.v_drone_max) && isnumeric(target_params.v_drone_max)
            v_drone_max=target_params.v_drone_max;

        else
            v_drone_max=55; %Generico por defecto
        end

        switch upper(char(stop_and_go_mode))
            case 'TANGENCIAL_UNIDIRECCIONAL'
                %Basado en la direccion de la velocidad inicial se realiza
                %la maniobra, sin cambios de direccion, y de forma que si
                %la velocidad es cercana a 0, se paraliza la aceleracion en
                %stop, y si velocidad proxima a v_drone_max se paraliza
                %aceleracion en go.
                u_a_tcmd1=u_t_vel0;
                
                if in_stop
                    if t_vel_mod<1e-3 || (dot(t_vel,u_a_tcmd1)<0)
                        a_tcmd=[0;0;0];%Aunque esta inicializado ya a 0, se pone por claridad

                        
                    else
                        a_tcmd=-a_tlatmax*u_a_tcmd1; 
                    end

                else
                    if t_vel_mod<v_drone_max
                        a_tcmd=a_tlatmax*u_a_tcmd1;
                    else
                        a_tcmd=[0;0;0];
                    end

                end

            


            case 'MULTIDIRECCIONAL'
                if ~isfield(target_params.drone_stop_and_go,'e_dirs') || isempty(target_params.drone_stop_and_go.e_dirs) || ~isnumeric(target_params.drone_stop_and_go.e_dirs)
                    warning('u_dirs no definido para TANGENCIAL_MULTI_DIR. No se aplica maniobra.')
                    return
                end
                e_dirs=target_params.drone_stop_and_go.e_dirs;


                if isempty(drone_state)
                    drone_state.was_in_stop = false;
                    drone_state.go_index    = 1;
                end
                

                num_dir=size(e_dirs,2);

                %Se normalizan por si no vienen unitarias y luego se
                %denominan u_dirs
                for j = 1:num_dir
                    nj = norm(e_dirs(:,j));
                    if nj > 1e-3
                        e_dirs(:,j) = e_dirs(:,j)/nj;
                    else
                        % Si alguna dirección es casi nula, se sustituye por por defecto
                        e_dirs(:,j) = [1;0;0];
                    end
                end

                u_dirs=e_dirs;
                go_index=drone_state.go_index;
                was_in_stop=drone_state.was_in_stop;

                if in_stop
                    u_go=u_dirs(:,go_index);
                    if t_vel_mod<1e-3 || dot(t_vel,u_go)<0
                        a_tcmd=[0;0;0];
                    else
                        u_a_tcmd1=-u_go;
                        a_tcmd=a_tlatmax*u_a_tcmd1;
                    end
                    drone_state.was_in_stop=true; %Asi si en la siguiente 
                    % iteracion no estoy en stop sabe que justo antes lo estuve
                else
                    if was_in_stop
                        go_index=go_index+1; %Vengo de estar en stop, 
                        % asi que subo el indice de veces que me meto a go
                        if go_index>num_dir
                            go_index=1; %Se reinicia si ya sobrepase el 
                            % numero de direcciones de las cuales elegir
                        end
                        drone_state.go_index=go_index;
                        drone_state.was_in_stop=false; %Para ka siguiente iteracion no estuv een stop
                    end
                    u_go=u_dirs(:,go_index);
                    if t_vel_mod<v_drone_max
                        u_a_tcmd1=u_go;
                        a_tcmd=a_tlatmax*u_a_tcmd1;
                    else
                        a_tcmd=[0;0;0];
                    end

                end

                








            otherwise
                warning('Maniobra stop and go desconocido')
                return


        end
        


        
        


        
    otherwise
        warning('Target maneuver: %s is unknown. Se fija a_tcmd=[0;0;0]', target_params.target_type)
        
        return

 
end

end
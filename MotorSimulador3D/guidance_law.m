



function [a_c,ZEM,ZEM_PERP,m_pos_final_predicted,t_pos_final_predicted]=guidance_law(guidance_parameters,u_los,Vc,u_los_rate, m_vel, Rtm, Vtm, tgo, a_t, dt, target_params, jerk_t, tnow,m_pos_now,t_pos_now,t_vel_now,u_a_t_prev_now,reactive_state,drone_state)



%Se inicializan por defecto a 0 todas las salidas.
a_c=[0;0;0];
ZEM=nan(3,1);
ZEM_PERP=nan(3,1);
t_pos_final_predicted=[0;0;0];
m_pos_final_predicted=[0;0;0];


%En el caso de que Vc sea menor que el Vc minimo fijado en las condiciones
%del escenario, deja de ser cierto un cierre en tiempo 'finito'. En
%PPN se calcula la aceleracion comandada mediante el LOS rate y VC. SI Vc
%es menor que el minimo para las leyes formuladas bajo NCC y con ZEM y tgo 
% que tenemos en ceunta por tanto la aceleracion
%calculada no sería válida,  por lo que en estos casos al
%romperse la hipótesis de cierre en tiempo finito y se considera no
%resoluble y por tanto se desactivan las leyes de guiado durante la
%situacion. Es decir, solo para PPN se mantiene el guiado con tgo NaN


if ~isfield(guidance_parameters,'law_type') || isempty(guidance_parameters.law_type)
    warning('Aceleracion del misil fijado a 0 debido a la falta de law_type')
    return
end


%Para caso general
if (~isfinite(tgo) || tgo<=0 ) &&  ~strcmpi(guidance_parameters.law_type,'PPN') 
    return

end







if isfield(guidance_parameters,'N_PROGRAMADO') && ~isempty(guidance_parameters.N_PROGRAMADO) && isnumeric(guidance_parameters.N_PROGRAMADO)
    N_PROGRAMADO=guidance_parameters.N_PROGRAMADO;
else
    warning('Se fija la a_c=[0;0;0] debido a que N_PROGRAMADO no está definido')

    return
end

if isfield(guidance_parameters,'tgo_factor_protection') && ~isempty(guidance_parameters.tgo_factor_protection) && isnumeric(guidance_parameters.tgo_factor_protection)
    tgo_factor=guidance_parameters.tgo_factor_protection;
else
    tgo_factor=10;
end


%Se usa proteccion de tgo cuando es muy cercano a 0, con proteccion 
% proporcional a dt
tgo_min=tgo_factor*dt;
tgo_protect=max(tgo,tgo_min);





switch upper(char(guidance_parameters.law_type))
    %Para informe, meter como se saca los rate a partir de la definición y
    %derivadas
    
    case 'TPN'
        %True Porportional Navigation: aceleración comandada perpendicular
        %al LOS. 
        
       
        %A_mc=k*w x u_los; w=u_los_rate; k= N'*Vc; N'=NTPN

        ZEM=Rtm+Vtm*tgo_protect;
        ZEM_PAR=(ZEM.'*u_los)*u_los;
        ZEM_PERP=ZEM-ZEM_PAR; %PErpendiculas al LOS
        a_c=N_PROGRAMADO*ZEM_PERP/tgo_protect^2;
        

    case 'PPN'
        %De primeras se saca PPN para mismo los rate con mismo modulo de
        %aceleración que TPN, simplemente aplciado perp a velocidad. Esto
        %ahce referencia a que modelamos que la magnitud que sacamos la
        %queremos aplicar en esa dirección, no modelamos limitaciones de
        %actuadores de que el modulo que sacamos para TPN solo una parte se
        %consigue al dirigirse en otra dirección. Es decir,modelamos ideal,
        %y lo que nos interesa es que NPPN y NTPN sean las mismas, para
        %comparar casos con misma aceleración, aunque N effectivo real
        %Si a ambas leyes les doy la misma capacidad de maniobra total, 
        % ¿cuál aprovecha mejor esa capacidad para cerrar la LOS?"
        %La diferencia está en N effectivo, que se calcula con un factor
        %para el caso de PPN: NPPN=Neffectivo_deseado/cos(ángulo), lo que hace que
        %El N effectivo que ve el LOS sea menor cuanto mayor es el ángulo
        %entre LOS y Vm
        % , pero para el mismo NTPN=NPPN, se tiene el
        %mismo módulo, Neffectivo  
        % cambiaría, debido a que no toda la aceleración del PPN va
        % perpendicular a LOS: justificar

        %Tambien se plante acomparar casos donde se tiene misma Neff, es
        %decir, maylr NPPN, y comparar esfuerzos en aceleración

        
        
        m_vel_mod=norm(m_vel);
        
        if m_vel_mod<1e-3
            
            warning('Velocidad del misil demasiado baja para sacar correctamente el versor, a_c=[0;0;0]')
            return
        end

        u_m_vel=m_vel/m_vel_mod;
        a_c=N_PROGRAMADO*Vc*cross(u_los_rate,u_m_vel); %Esta es la forma clásica de PPN, con omega_LOS=u_los_rate
        
      

        %N_PPN= N'/cos(delta) donde N' es el efectivo.

        ZEM=Rtm+Vtm*tgo_protect;
        ZEM_PAR=(ZEM.'*u_los)*u_los;
        ZEM_PERP=ZEM-ZEM_PAR; %PErpendiculas al LOS
        
        

    
       
        
    case 'APN'
        %Se con ZEM, aplicando aceleración (tipicamente en la bibliografía
        %se emplea este modelo que se podría llamar ATPN) perpendicular al
        %LOS. Estas leyes se implementan directamente mediante ZEM.
        
        %Se define ZEM para el caso de APN como:
        %ZEM=y+d/y)/dt*tgo+0.5*a_t*tgo^2 (Meter expresion integral de donde
        %sale para cada posible caso en informe) donde y es la separación
        %relativa, es decir, en nuestro caso el vector Rtm y Vtm
             
    
        ZEM=Rtm+Vtm*tgo_protect+0.5*a_t*tgo_protect^2;
        %Nos quedamos con la componente de ZEM perpendicular al LOS
        %(informe incluir explicacion del por qué)
        ZEM_PAR=dot(ZEM,u_los)*u_los;
        ZEM_PERP=ZEM-ZEM_PAR;
        
        a_c=N_PROGRAMADO*ZEM_PERP/tgo_protect^2;
        

        




    case 'WEAVE'

%{
En el presente trabajo la ley de guiado weave se emplea exclusivamente en
aquellos escenarios en los que el blanco ejecuta una maniobra
explícitamente sinusoidal de tipo weaving, tanto en dos como en tres
dimensiones. Para el
resto de perfiles de maniobra considerados (escalón, parabólico, maniobras
acotadas pero no periódicas, etc.), se recurre a leyes de guiado más
generales, como la Proportional Navigation o la Augmented Proportional
Navigation, que, aun no siendo óptimas para el caso sinusoidal, permiten
ilustrar que es posible interceptar blancos weaving con leyes clásicas pero
a costa de mayores exigencias de aceleración o mayor distancia de fallo
residual.
%}

      %se trabaja de nuevo primero con todos los datos conocidos 
        
        
        %En este caso ZEM necesita de : Rtm Vtm a_t jerk_t omega_t tgo N.
       

        %Se comprueba primero que haya tipo de maniobra, luego que sea periodica y luego que sea sinusoidal 
        if ~isfield(target_params, 'target_type') || isempty(target_params.target_type)
            warning('Tipo de maniobra no definida, se fija aceleracion a_c a 0')
            return
        end

        if ~strcmpi(target_params.target_type,'PERIODIC')
             warning('Maniobra no periódica, se fija aceleracion a_c a 0')
            return
        end


        if ~isfield(target_params,'periodic_type') || (~strcmpi(target_params.periodic_type,'WEAVE_2D') && ~strcmpi(target_params.periodic_type,'WEAVE_3D') && ~strcmpi(target_params.periodic_type,'BARREL_ROLL'))
            warning('Maniobra periódica no sinusoidal, se fija aceleracion a_c a 0')
            return
        end


        if isfield(target_params,'omegaHz') && ~isempty(target_params.omegaHz) && isnumeric(target_params.omegaHz)
            omega_t=2*pi*target_params.omegaHz; %Rad/s
        else
            warning('Maniobra sin velocidad angular definida, por tanto no sinusoidal, se fija a_c a 0 ')
            return
        end

        norm_omega_t=norm(omega_t);
        
        %Se distingue por ventana de maniobra con omega suficientemente
        %grande, por ventana de maniobra pero con  omega muy bajo Durante
        %la ventana de maniobra se usa omega, y si omega es menor que eps,
        %directamente se pasa al caso limite que emplea Zarchan en el
        %capitulo 20, w->0 al ser frecuencia demasiado baja y casos sin
        %maniobra, donde simplemente los términos de aceleracion y jerk se
        %ponen a 0 al no existir maniobra Para ello se importan las
        %variables t_on y t_off del target, y si no existe siempre es omega
        %= 0 por tanto...
        if isfield(target_params,'t_on') && isfield(target_params,'t_off') &&  ~isempty(target_params.t_on) && ~isempty(target_params.t_off) && isnumeric(target_params.t_on) && isnumeric(target_params.t_off)
            t_on=target_params.t_on;
            t_off=target_params.t_off;
        else
            t_on=0;
            t_off=0;
        end
                % Metemos una pequeña guarda al principio de la maniobra
                % porque el jerk se calcula con diferencias hacia atras
                % (usa varios puntos anteriores). Justo despues de t_on aun
                % se mezclan muestras con a_t=0 y aparecen picos numericos
                % grandes que no tienen sentido fisico y disparan a_c en un
                % solo instante. Por eso solo activamos el modelo WEAVE
                % completo (con jerk) una vez han pasados los 2 dt  desde
                % t_on donde la diferenciacion numerica de 3 puntos ya no
                % dispara sin necesidad la aceleracion, aunque hace que la
                % ley de guiado del misil como actue 2dt más tarde que el
                % inicio de la maniobra Fuera del intervalo de maniobra no
                % usamos el jerk porque el target no esta maniobrando y, en
                % este modelo, su a_t y su jerk se consideran nulos.

        if (tnow>= t_on+2*dt) && (tnow< t_off) %Si estamos en ventana de maniobra del target
            eps_w = 1e-6;
            if norm_omega_t>= eps_w  %Caso donde en ventana de maniobra tenemos omega que sirve
                
                ZEM=Rtm+Vtm*tgo_protect+ (1-cos(norm_omega_t*tgo_protect))*a_t/norm_omega_t^2+ (norm_omega_t*tgo_protect-sin(norm_omega_t*tgo_protect))*jerk_t/norm_omega_t^3 ;
                %Nos quedamos con la componente de ZEM perpendicular al LOS
                %(informe incluir explicacion del por qué)
                ZEM_PAR=dot(ZEM,u_los)*u_los;
                ZEM_PERP=ZEM-ZEM_PAR;

                %La aceleracion se lanza perpendicular al LOS por lo que N_WEAVE es
                %Neffectivo
                a_c=N_PROGRAMADO*ZEM_PERP/tgo_protect^2;
               

            else %Si hay ventana de maniobra pero la frecuencia es demasiado baja, se usa el límite w->0
                ZEM=Rtm+Vtm*tgo_protect+(a_t*tgo_protect^2)/2+(jerk_t*tgo_protect^3)/6;
                ZEM_PAR=dot(ZEM,u_los)*u_los;
                ZEM_PERP=ZEM-ZEM_PAR;
                a_c=N_PROGRAMADO*ZEM_PERP/tgo_protect^2;
                
            end


        else %Si el target sinusoidal no esta maniobrando en este momento, 
             
            ZEM=Rtm+Vtm*tgo_protect;         
            ZEM_PAR=dot(ZEM,u_los)*u_los;
            ZEM_PERP=ZEM-ZEM_PAR;
            a_c=N_PROGRAMADO*ZEM_PERP/tgo_protect^2;

            



        end



    case 'PREDICTIVE_GUIDANCE'

        %{
VARIANTES DE PREDICTIVE_GUIDANCE

En todos los casos:
- Se propaga el estado futuro hasta t = tnow + tgo_protect.
- El misil se integra con a_m_pred = 0 (sin guiado durante la predicción).
- Al final del horizonte se calcula ZEM = t_pos - m_pos y se aplica una ley
  tipo APN: a_c ∝ ZEM_perp / tgo_protect^2.

Las variantes difieren en cómo se modela la maniobra futura del blanco:

1) VENTANA_CONOCIDA
   - Se asume que el misil conoce exactamente el tipo de maniobra del blanco
     y su ventana temporal [t_on, t_off].
   - Se usa target_params tal cual dentro del predictor.
   - El movimiento del blanco se propaga con target_maneuver y RK4
     actualizado (rk4_step_a_t_actualizado).

2) INICIO_CONOCIDO
   - Solo se conoce el instante de inicio de la maniobra, pero no su fin.
   - Se mantiene el tipo de maniobra real, pero se fuerza t_off = tfinal.
   - El misil asume que el blanco seguirá maniobrando como mínimo hasta
     el final del horizonte de predicción.

3) ACELERACION_CONGELADA
   - Se congela la aceleración actual del blanco a_t y se supone constante
     durante todo el horizonte predictivo.
   - El blanco se integra con RK4 estándar (rk4_step) y a_t_pred fija.
   - No se reevalúa target_maneuver dentro del predictor.

4) MANIOBRA_SUPUESTA
   - El misil utiliza una suposición sobre el tipo de maniobra futura
     del blanco, que puede diferir de la real.
   - Si suposicion_maniobra = 'PERIODIC', se pueden sustituir también
     parámetros periódicos (periodic_type, omegaHz, phideg, factor_k).
   - La ventana puede tratarse como CONOCIDA o DESCONOCIDA; en este último
     caso se fuerza t_off = tfinal para la suposición.
   - El blanco se propaga con target_maneuver y RK4 actualizado usando
     target_params_pred (los parámetros supuestos).

Si predictive_variant no coincide con ninguna de las anteriores,
se lanza una advertencia y se usa el comportamiento de VENTANA_CONOCIDA.
%}
        

        %Se comprueba la existencia de variante del predictive_pursuit, si
        %no, ventana conocida por defecto
        if ~isfield(guidance_parameters,'predictive_variant') || isempty(guidance_parameters.predictive_variant) || ~any(strcmpi(guidance_parameters.predictive_variant, {'VENTANA_CONOCIDA','INICIO_CONOCIDO','ACELERACION_CONGELADA','MANIOBRA_SUPUESTA'}))
            warning('Tipo PREDICITVE_VARIANT no conocido, se fija variante a VENTANA_CONOCIDA por defecto')
            predictive_variant='VENTANA_CONOCIDA';
        else
            predictive_variant=upper(char(guidance_parameters.predictive_variant));
        end


        if ~isfield(guidance_parameters,'predictive_dt_factor') || isempty(guidance_parameters.predictive_dt_factor) || ~isnumeric(guidance_parameters.predictive_dt_factor) 
            predictive_dt_factor = 1;
        else
            predictive_dt_factor = max(1, guidance_parameters.predictive_dt_factor);
        end

      

        %Inicialización con los valores del estado actual

        m_pos = m_pos_now;
        
        t_pos = t_pos_now;
        t_vel = t_vel_now;

        tpred = tnow;
        tfinal = tnow + tgo_protect;



       

        

        %Misil sin guiado adicional
        a_m_pred=[0;0;0];

        u_a_t_prev_pred=u_a_t_prev_now;
        


        %Bucle de propagación hasta tgo

        while tpred<tfinal
            
            dt_step = min(predictive_dt_factor*dt, tfinal - tpred);

            
            

            %Aceleración del blanco según subvariante

            switch predictive_variant

                case 'VENTANA_CONOCIDA'
                    %Se reutiliza target_maneuver al conocerse todos los datos
                    
                    target_params_pred=target_params;
                   
                case 'INICIO_CONOCIDO'
                    %Se sustituye en una variable local t.off por Tfinal para el caso
                    %de solo inicio conocido
                    target_params_pred=target_params;
                    target_params_pred.t_off=tfinal;
                    
                    

                case 'ACELERACION_CONGELADA'
                    % Se mantiene la actual aceleracion como constante hasta el
                    % final
                    a_t_pred=a_t;

                    % La dirección unitaria puede mantenerse solo para coherencia
                    if norm(a_t)>1e-9
                        u_a_t_pred=a_t/norm(a_t);
                    else
                        u_a_t_pred=[0;0;0];
                    end

                    [m_pos,m_vel,t_pos,t_vel]=rk4_step(m_pos,m_vel,a_m_pred,t_pos,t_vel,a_t_pred,dt_step);
                    tpred=tpred+dt_step;
                    u_a_t_prev_pred=u_a_t_pred;


                    continue



                case 'MANIOBRA_SUPUESTA'
                    target_params_pred=target_params;
                      if isfield(guidance_parameters,'suposicion_maniobra') && ~isempty(guidance_parameters.suposicion_maniobra) 
                          target_params_pred.target_type=guidance_parameters.suposicion_maniobra; %Si tengo una suposicion sobre la maniobra se cogen esos parametros
 
                          if  strcmpi( target_params_pred.target_type,'PERIODIC') %SI tengo una maniorba periodica se heredan todas las variables
                              if isfield(guidance_parameters,'suposicion_periodic_type') && ~isempty(guidance_parameters.suposicion_periodic_type) && isfield(guidance_parameters,'suposicion_maniobra_periodica_parameters')
                                  
                                      
                                  p = guidance_parameters.suposicion_maniobra_periodica_parameters; %Por mayor sencillez

                                  target_params_pred.periodic_type=upper(char(guidance_parameters.suposicion_periodic_type));

                                  if isfield(p,'e_ref') && ~isempty(p.e_ref) && isnumeric(p.e_ref)
                                      target_params_pred.e_ref = p.e_ref;
                                  end

                                  if isfield(p,'omegaHz') && ~isempty(p.omegaHz) && isnumeric(p.omegaHz)
                                      target_params_pred.omegaHz = p.omegaHz;
                                  end

                                  if isfield(p,'phideg') && ~isempty(p.phideg) && isnumeric(p.phideg)
                                      target_params_pred.phideg = p.phideg;
                                  end

                                  if isfield(p,'weave_3d') && isstruct(p.weave_3d) && isfield(p.weave_3d,'factor_k') && ~isempty(p.weave_3d.factor_k) && isnumeric(p.weave_3d.factor_k)
                                      target_params_pred.weave_3d.factor_k = p.weave_3d.factor_k;
                                  end

                                      
                                  
                                  
                              else
                                  warning('Tipo de la suposicion periodica no definida, se usa real por defecto')
                                   target_params_pred=target_params;

                              end
                          end


                      else
                          warning('Suposicion de maniobra no presente, se usa el tipo  de maniobra real') 
                          target_params_pred=target_params;

                      end

                      if isfield(guidance_parameters,'suposicion_maniobra_ventana') && ~isempty(guidance_parameters.suposicion_maniobra_ventana)
                          switch upper(char(guidance_parameters.suposicion_maniobra_ventana))
                              case 'CONOCIDA'


                              case 'DESCONOCIDA'
                                  target_params_pred.t_off=tfinal;
                                  target_params_pred.t_on=tnow;

                              otherwise
                                  warning('Sin informacion sobre conocimiento de ventana de la maniobra, por defecto se fija conocido')

                          end
                      else
                          warning('Se desconoce información acerca del conocimiento de la ventana de maniobra, por defecto se pone conocido')

                      end

                      


                otherwise
                    warning('Variante predictiva no reconocida; se usa VENTANA_CONOCIDA.')
                    target_params_pred=target_params;
                

            end



            % RK4 con a_t actualizandose 

            [m_pos,m_vel,t_pos,t_vel,u_a_t_pred,reactive_state,drone_state]=rk4_step_a_t_actualizado(m_pos,m_vel,a_m_pred,t_pos,t_vel,dt_step,target_params_pred,u_a_t_prev_pred, tpred,reactive_state,drone_state);


            % Actualización de las variables

            tpred=tpred+dt_step;
            u_a_t_prev_pred=u_a_t_pred;


        end


        %Cálculo del ZEM al final del horizonte predictivo (t llega a tgo)

        ZEM=t_pos-m_pos;
        ZEM_PAR=dot(ZEM,u_los)*u_los;
        ZEM_PERP=ZEM-ZEM_PAR;
        a_c=N_PROGRAMADO*ZEM_PERP/tgo_protect^2;

%Se sacan m_pos_predicted para analisis
        m_pos_final_predicted=m_pos;
        t_pos_final_predicted=t_pos;


    otherwise 
        warning('Todavía no se ha implementado %s',guidance_parameters.law_type)
        
        return


end

end
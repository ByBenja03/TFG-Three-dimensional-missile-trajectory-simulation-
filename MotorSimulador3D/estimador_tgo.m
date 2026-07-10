%{
La aproximación Rtm~=Vc*tgo se utiliza únicamente en la derivación 
analítica de la forma con ZEM;en la implementación
tgo se estima (en lo basico con R/Vc y luego con un estimador mejorado
por lo que la equivalencia exacta con PN clásica deja de ser estricta. 
La estructura a_c  ZEM/tgo^2 se mantiene como ley de guiado, y se estudia 
el impacto de la calidad de t^go en la miss distance.

%}

%ACeleracion de entrada en m/s^2

function tgo= estimador_tgo(Vc, minVc, R, tgo_estimacion, a_m_previo, u_los )
if Vc>minVc
    %{
    Pues si Vc es menor que Vcmin sin haberse producido el impacto, eso
    significa que el engagement falla o se deteriora y no es un dato que 
    nos sirva por eso se pone NaN
    %}
    switch upper(char(tgo_estimacion.type))
        case 'BASE'
            tgo=R/Vc; %Aproximación basica 

        case 'MEJORADO'


            a_mlos=a_m_previo.'*u_los;
            if abs(a_mlos)< 1e-6
                 tgo=R/Vc;
                 return;
            end
                 %{
                 Ecuación de partida 0=R-Vc*tgo-0.5*a_mlos*tgo^2 (Viene
                    de que a_rel=a_t-a_m y la hipótesis de cálculo es que
                    a_t=0, por lo que a_rel =-a_m, y esto viene de
                    R(tgo)=0=R+dR/dt*tgo+0.5*d^2(R)/dt^2*tgo^2 y Vc=-dR/dt
                 %}  
            a=-0.5*a_mlos;
            b=-Vc;
            c=R;

            discriminante=b^2-4*a*c;
            if discriminante<0
                tgo=NaN;
                return;
    %Esto ocurre si no hay raices reales
            end

            %Las dos raíces r1 y r2 nos quedamos con la positiva
            %menor
            r1 = (-b + sqrt(discriminante)) / (2*a);
            r2 = (-b - sqrt(discriminante)) / (2*a);
                    
            candidato=[r1 r2];
                   
            candidato=candidato(candidato>0);
            if isempty(candidato)
               
                tgo=NaN;
                        
            else
                tgo=min(candidato);         
            end        
%{
        El algoritmo de estimación de tgo de Lin (sección 8.10.2) se 
         deriva bajo la hipótesis de blanco no acelerado, lo que garantiza 
         su validez estricta para objetivos no maniobrantes.
        En este trabajo se emplea dicho estimador en escenarios con blancos 
         maniobrantes, por lo que t^go pasa a ser una aproximación. Ello 
         implica que la ley de guiado basada en ZEM/t^go^2 deja de ser 
         estrictamente equivalente a la formulación ideal, pero sigue 
         siendo representativa de una implementación práctica donde el 
         tiempo restante a la intercepción se estima y no se conoce 
         exactamente."
%}


        otherwise
            error('Método de estimación del time-to-go desconocido')
            
    end


else
    tgo=NaN;
end


end
%En casos de que la velocidad de cierre sea menor que la minima
%establecida, se rompe la hipotesis de cierre en tiempo 'finito' y se
%devuelve el valor NaN en lugra de ucalquier saturacion debido a que
%queremos hacer llegar el valor no es válido, y se emplea para anula
%guidance law
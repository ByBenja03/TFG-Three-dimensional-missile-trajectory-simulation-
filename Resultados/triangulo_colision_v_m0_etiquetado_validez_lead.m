function [v_misil_0,lead_valido,tlead,modo_inicial]=triangulo_colision_v_m0_etiquetado_validez_lead(t_pos0,m_pos0,t_vel0,VM,emitir_warning)


%y etiqueta si existe solucion lead positiva real.

%emitir_warning:opcional,true/false,por defecto false


%lead_valido:true si existe solucion lead positiva real tlead:tiempo
%lead seleccionado;NaN si no existe modo_inicial:'LEAD' o 'PURE_PURSUIT'

if nargin<5||isempty(emitir_warning)
    emitir_warning=false; %esto para modo aviso para el desarrollo del bloque 1.5
end

R0=t_pos0-m_pos0;
R0_norm=norm(R0);

a=dot(t_vel0,t_vel0)-VM^2;
b=2*dot(R0,t_vel0);
c=dot(R0,R0);

tol_imag=1e-9;
tol_a=1e-12;

lead_valido=false;
tlead=NaN;
modo_inicial='PURE_PURSUIT';

%Rapida comprobacion apra valores extremadamente pqeuqños de a
if abs(a)<tol_a
    if abs(b)>tol_a
        t_candidate=-c/b;
        if isreal(t_candidate)&&isfinite(t_candidate)&&(t_candidate>0)
            tlead=real(t_candidate);
            lead_valido=true;
        end
    end
else
    troots=roots([a b c]);
    troots=troots(abs(imag(troots))<tol_imag);
    troots=real(troots);
    troots=troots(troots>0);

    if ~isempty(troots)
        tlead=min(troots);
        lead_valido=true;
    end
end

if lead_valido
    r_intercept=t_pos0+t_vel0*tlead;
    u_m_0=r_intercept-m_pos0;
    u_m_0=u_m_0/norm(u_m_0);
    modo_inicial='LEAD'; %existe triangulo de colision a vista de futuro
else
    u_m_0=R0/R0_norm;
    if emitir_warning
        warning('triangulo_colision_v_m0_etiquetado_validez_lead:SinLeadPositivo','No hay solucion lead positiva. Se usa persecucion directa inicial.');
    end
end

v_misil_0=VM*u_m_0;
end
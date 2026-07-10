function [e_perp,e_perp_mod,valid]=get_dirr_perp(u_ref,u_vt,u_a_tcmd1_prev)
%Se saca la proyección perpendicular en dos pasos
e_perp=u_ref-dot(u_ref,u_vt)*u_vt;
e_perp_mod=norm(e_perp);
valid=true;


%Se comprueba que no sea muy pequeña su norma, en su caso se elige
%otra referencia que no sea tan paralela a v_t
if e_perp_mod< 1e-3
    if norm(u_a_tcmd1_prev)>1e-3
        e_perp=u_a_tcmd1_prev-dot(u_a_tcmd1_prev,u_vt)*u_vt;
        e_perp_mod=norm(e_perp);
        %Con esto se intenta que el cambio de direccion en la aceleracion sea
        %suave, quedandonos con la parte de uatcmd1 anterior perpendicular a la
        %velocidad
    else
        e_perp=[0;0;0];
        e_perp_mod=0;
    end
    if e_perp_mod<1e-3
        if abs(u_vt(2))<0.9
            u_ref_alt=[0;1;0];
        else
            u_ref_alt=[0;0;1];
        end
        e_perp=u_ref_alt-dot(u_ref_alt,u_vt)*u_vt;
        e_perp_mod=norm(e_perp);

        if e_perp_mod<1e-6
            valid=false;
        end
    end
    
   %Con esto decimos con la variable control que el valor no se puede usar
   %(false)
   %Se puede implementar un contador de cuantas veces se pasa al plan C y
   %D(uref_alt)
end


end
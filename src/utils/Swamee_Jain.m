function dy = Swamee_Jain(Const)
Re=Const.rho_fluid*Const.U_fluid*Const.pipe.d/Const.mju_viscosity;
if Const.rho_fluid < 1e-10 || Const.U_fluid < 1e-10
    dy=0;
else
if Re > 2100
    bottom=(log10(Const.epsilon/(3.7*Const.pipe.d)+5.74/(Re^0.9)))^2;
    f_turbulent=0.25/bottom;
    dy=f_turbulent;
else
    f_laminar=64/Re;
    dy=f_laminar;
end
end
end
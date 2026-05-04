function [Const, Kee, Dee] = compute_elastic_gains(Const, Config, dampingScale)
%COMPUTE_ELASTIC_GAINS Compute reduced elastic and damping matrices.
%   [Const,Kee,Dee] = compute_elastic_gains(Const,Config,dampingScale)
%   integrates the distributed stiffness/damping contributions along the body.

if nargin < 3
    dampingScale = 0;
end
Kee_0 = zeros(Const.dim_base*Const.dim_base,1);
Dee_0 = zeros(Const.dim_base*Const.dim_base,1);
CI = [Kee_0; Dee_0];
[~, Y] = ode45(@(x,y) elastic_gain(x,y,0,Const,Config), Config.X, CI, Config.option);
Kee_vec = Y(end,1:Const.dim_base*Const.dim_base);
Dee_vec = Y(end,1+Const.dim_base*Const.dim_base:2*Const.dim_base*Const.dim_base);
Kee = reshape(Kee_vec, [Const.dim_base Const.dim_base]);
Dee = dampingScale * reshape(Dee_vec, [Const.dim_base Const.dim_base]);
Const.Kee = Kee;
Const.Dee = Dee;
end

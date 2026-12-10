function validate_project
% Independent physics checks and nonlinear angle-PID parameter sweep.
root=fileparts(mfilename('fullpath'));out=fullfile(root,'outputs');
d=load(fullfile(out,'simulation.mat'));p=d.p;
opts=odeset('RelTol',1e-10,'AbsTol',1e-12);
tt=(0:.01:8)'; p0=p;p0.b=0;
[~,z]=ode45(@(~,z)rhs(z,p0,false),tt,[0;0;deg2rad(5);0;0],opts);
v=z(:,2);th=z(:,3);w=z(:,4);
E=.5*(p.M+p.m)*v.^2+p.m*p.L*cos(th).*v.*w+.5*p.m*p.L^2*w.^2+p.m*p.g*p.L*cos(th);
momentum=(p.M+p.m)*v+p.m*p.L*cos(th).*w;
energyError=max(abs(E-E(1)));momentumError=max(abs(momentum-momentum(1)));
assert(energyError<1e-6,'Energy conservation failed');
assert(momentumError<1e-6,'Horizontal momentum conservation failed');
angles=[2 5 10 15 20];rows=zeros(numel(angles),6);
for k=1:numel(angles)
 [~,z]=ode45(@(~,z)rhs(z,p,true),d.t,[0;0;deg2rad(angles(k));0;0],opts);
 u=zeros(size(d.t));for i=1:numel(u),u(i)=min(p.limit,max(-p.limit,p.Kp*z(i,3)+p.Kd*z(i,4)+p.Ki*z(i,5)));end
 outside=find(abs(rad2deg(z(:,3)))>=.5,1,'last');settle=NaN;
 if isempty(outside),settle=0;elseif outside<numel(d.t),settle=d.t(outside+1);end
 rows(k,:)=[angles(k),settle,max(abs(z(:,1))),max(abs(u)),trapz(d.t,u.^2),rad2deg(z(end,3))];
end
T=array2table(rows,'VariableNames',{'InitialAngle_deg','SettlingTime_s','MaxCartExcursion_m','PeakForce_N','ForceSquaredIntegral_N2s','FinalAngle_deg'});
writetable(T,fullfile(out,'initial_angle_sweep.csv'));
fid=fopen(fullfile(out,'VALIDATION.md'),'w');c=onCleanup(@()fclose(fid));
fprintf(fid,'# Numerical validation\n\nNonlinear frictionless open-loop conservation checks, 8 seconds:\n\n- Maximum energy drift: %.3g J\n- Maximum momentum drift: %.3g kg m/s\n\nBoth checks passed at a 1e-6 absolute threshold.\n\nThe initial-angle sweep uses the same gains and nonlinear plant. Settling time is the first saved time after the last excursion outside +/-0.5 degree, over a 10 s observation window; it does not establish infinite-time stability. See initial_angle_sweep.csv. Cart position is not regulated.\n',energyError,momentumError);
disp(T);fprintf('Physics validation passed: energy %.3g J, momentum %.3g kg m/s\n',energyError,momentumError);
end
function dz=rhs(z,p,on)
u=0;di=0;
if on
 raw=p.Kp*z(3)+p.Kd*z(4)+p.Ki*z(5);u=min(p.limit,max(-p.limit,raw));
 if abs(raw)<p.limit || raw*z(3)<0,di=z(3);end
end
s=sin(z(3));c=cos(z(3));a=[p.M+p.m,p.m*p.L*c;c,p.L]\[u-p.b*z(2)+p.m*p.L*s*z(4)^2;p.g*s];
dz=[z(2);a(1);z(4);a(2);di];
end

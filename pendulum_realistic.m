function pendulum_realistic(recordVideo)
% Fixed-camera 2D demonstration of the worked PD example.
if nargin<1,recordVideo=false;end
root=fileparts(mfilename('fullpath'));out=fullfile(root,'outputs_realistic');
if ~exist(out,'dir'),mkdir(out);end
% Illustrative hardware parameters, not measured from a real apparatus.
M=1;m=.2;mr=.08;L=.5;g=9.81;
mass=M+m+mr; h=m*L+mr*L/2; J=m*L^2+mr*L^2/3;
effective=mass*J/h-h; Kp=mass*g+effective*4^2; Kd=2*4*effective;
motorLag=.025; forceLimit=8; viscous=.12; coulomb=.06; pivotDamping=.003;
leftStop=-.31;rightStop=1.61;fallAngle=deg2rad(60);
t=(0:1/15:6)';initial=[0;0;deg2rad(5);0;0];
opt=odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.01,'Events',@events);
z=cell(1,2);u=cell(1,2);cmd=cell(1,2);ended=cell(1,2);endTime=inf(1,2);
for j=1:2
 [tt,zz,te,ze,ie]=ode45(@(~,state)rhs(state,j),[0 6],initial,opt);
 if isempty(te)
  ended{j}='RUNNING';
 else
  endTime(j)=te(end);
  labels={'LEFT END STOP: run ended','RIGHT END STOP: run ended','FALL > 60 deg: run ended'};
  ended{j}=labels{ie(end)};
  fprintf('%s at %.3f s\n',ended{j},endTime(j));
 end
 z{j}=interp1(tt,zz,min(t,tt(end)),'pchip');
 u{j}=z{j}(:,5);cmd{j}=zeros(size(t));
 if j==2,cmd{j}=max(-forceLimit,min(forceLimit,Kp*z{j}(:,3)+Kd*z{j}(:,4)));end
 assert(all(isfinite(z{j}(:))));
 assert(max(abs(u{j}))<=forceLimit+1e-6,'Motor force exceeded limit');
 % Verify the two coupled force balances against the computed derivatives.
 residual=0;
 for k=1:size(zz,1)
  q=zz(k,:)';dq=rhs(q,j);co=cos(q(3));si=sin(q(3));
  drag=viscous*q(2)+coulomb*tanh(q(2)/.02);
  r1=mass*dq(2)+h*co*dq(4)-h*si*q(4)^2-(q(5)-drag);
  r2=h*co*dq(2)+J*dq(4)-(h*g*si-pivotDamping*q(4));
  residual=max(residual,max(abs([r1 r2])));
 end
 assert(residual<1e-9,'Force-balance residual failed');
 fprintf('Case %d force-balance residual %.3g; final x %.3f m\n',j,residual,z{j}(end,1));
end
save(fullfile(out,'realistic_data.mat'),'t','z','u','cmd','ended','endTime','M','m','mr','L','Kp','Kd','forceLimit','motorLag');

f=figure('Name','Pendulum Lab | Refined 2D view','NumberTitle','off', ...
 'Color','k','Position',[60 60 1240 780],'Resize','off');
colors=[.88 .48 .32;.25 .76 .70];
names={'01   Free motion','02   PD stabilization'};
annotation(f,'textbox',[.045 .945 .7 .045],'String','Cart-pendulum lab','Color',[.95 .95 .95],'EdgeColor','none','FontName','Segoe UI','FontSize',22);
annotation(f,'textbox',[.045 .905 .9 .03],'String','Nonlinear motion   /   5 deg release   /   Motor delay + friction   /   Fixed ground reference','Color',[.6 .65 .68],'EdgeColor','none','FontSize',10);
for j=1:2
 px=.055+(j-1)*.495;
 annotation(f,'textbox',[px .854 .42 .04],'String',names{j},'Color',colors(j,:),'EdgeColor','none','FontSize',15,'FontName','Segoe UI');
 a(j)=axes(f,'Position',[px .435 .405 .325]);hold(a(j),'on');sty(a(j));
 axis(a(j),'equal');xlim(a(j),[-.6 1.95]);ylim(a(j),[-.65 .92]);
 xlabel(a(j),'Ground position (m)');ylabel(a(j),'Height (m)');
 rectangle(a(j),'Position',[-.45 -.18 2.2 .03],'FaceColor',[.23 .26 .29],'EdgeColor','none');
 plot(a(j),[-.45 1.75],[-.15 -.15],'Color',[.7 .7 .7],'LineWidth',2);
 for stop=[-.45 1.75]
  rectangle(a(j),'Position',[stop-.025 -.15 .05 .3],'FaceColor',[.9 .2 .15],'EdgeColor','w');
 end
 for xx=-.25:.25:1.5
  plot(a(j),[xx xx],[-.15 -.21],'Color',[.8 .8 .8]);
  text(a(j),xx,-.27,sprintf('%.2g',xx),'Color',[.75 .75 .75],'HorizontalAlignment','center','FontSize',9);
 end
 plot(a(j),[0 0],[-.15 .82],'--','Color',[.8 .7 .25]);
 text(a(j),.02,.78,'Origin','Color',[.8 .7 .25],'FontSize',9);
 rectangle(a(j),'Position',[-.14 -.07 .28 .17],'EdgeColor',[.45 .45 .45],'LineStyle',':');
 body(j)=rectangle(a(j),'Position',[-.14 -.07 .28 .17],'FaceColor',colors(j,:)*.75,'EdgeColor',colors(j,:),'LineWidth',2,'Curvature',.12);
 for w=1:2
  wheel(j,w)=rectangle(a(j),'Position',[-.14+(w-1)*.2 -.15 .08 .08],'Curvature',[1 1],'FaceColor',[.22 .22 .22],'EdgeColor','w');
  spoke(j,w)=plot(a(j),[0 0],[0 0],'w-','LineWidth',1.5);
 end
 rod(j)=plot(a(j),[0 0],[.1 .6],'-','Color',[.72 .76 .80],'LineWidth',5);
 bob(j)=plot(a(j),0,.6,'o','MarkerSize',13,'MarkerFaceColor',[.92 .73 .37],'MarkerEdgeColor',[1 .91 .68]);
 upright(j)=plot(a(j),[0 0],[.1 .65],':','Color',[.5 .5 .5]);
 arrow(j)=quiver(a(j),0,-.4,0,0,0,'Color',colors(j,:),'LineWidth',2,'MaxHeadSize',.5);
 readout(j)=annotation(f,'textbox',[px .775 .42 .072],'String','','Color',[.78 .82 .85],'FontSize',10,'EdgeColor',[.15 .17 .19],'BackgroundColor',[.035 .04 .045],'Margin',8,'FontName','Consolas');
 travel(j)=plot(a(j),[0 0],[-.36 -.36],'Color',colors(j,:),'LineWidth',3);
end
b(1)=axes(f,'Position',[.055 .15 .265 .20]);hold(b(1),'on');sty(b(1));
for j=1:2,valid=t<=endTime(j);plot(b(1),t(valid),rad2deg(z{j}(valid,3)),'Color',colors(j,:),'LineWidth',1.8);end
title(b(1),'Pendulum angle','Color','w');ylabel(b(1),'Angle (deg)');
legend(b(1),{'No control','PD'},'TextColor','w','Color','k','AutoUpdate','off');
b(2)=axes(f,'Position',[.385 .15 .265 .20]);hold(b(2),'on');sty(b(2));
b(3)=axes(f,'Position',[.715 .15 .265 .20]);hold(b(3),'on');sty(b(3));
for j=1:2
 valid=t<=endTime(j);
 plot(b(2),t(valid),z{j}(valid,1),'Color',colors(j,:),'LineWidth',1.7);
 plot(b(3),t(valid),u{j}(valid),'Color',colors(j,:),'LineWidth',1.7);
end
title(b(2),'Cart displacement from start','Color','w');ylabel(b(2),'x (m)');
legend(b(2),{'No control','PD'},'TextColor','w','Color','k','AutoUpdate','off');
title(b(3),'Actual motor force (8 N limit)','Color','w');ylabel(b(3),'u (N)');
for j=1:3,xlabel(b(j),'Time (s)');cursor(j)=xline(b(j),0,'w:','HandleVisibility','off');end
uicontrol(f,'Style','text','String','Red blocks = end stops. Playback freezes at a safety event; impact is NOT simulated. PD has no position feedback.', ...
 'Units','normalized','Position',[.04 .065 .92 .035],'BackgroundColor','k','ForegroundColor',[.60 .64 .67],'FontSize',9);
slider=uicontrol(f,'Style','slider','Min',1,'Max',numel(t),'Value',1,'Units','normalized', ...
 'Position',[.24 .025 .67 .025],'Callback',@(s,~)show(round(s.Value)));
button=uicontrol(f,'Style','pushbutton','String','Play / Replay','Units','normalized','Position',[.04 .02 .16 .04],'BackgroundColor',[.85 .88 .9],'ForegroundColor',[.05 .06 .07],'FontSize',11,'Callback',@(~,~)play(false));
show(1);drawnow;
exportgraphics(f,fullfile(out,'start.png'),'Resolution',130,'BackgroundColor','k');
show(numel(t));drawnow;
exportgraphics(f,fullfile(out,'finish.png'),'Resolution',130,'BackgroundColor','k');
show(1);
if recordVideo,play(true);show(1);end
fprintf('Realistic demo checks passed. Kp=%.4f, Kd=%.4f.\n',Kp,Kd);
 function ds=rhs(q,mode)
  request=0;if mode==2,request=max(-forceLimit,min(forceLimit,Kp*q(3)+Kd*q(4)));end
  c=cos(q(3));sn=sin(q(3));
  friction=viscous*q(2)+coulomb*tanh(q(2)/.02);
  acc=[mass,h*c;h*c,J]\[q(5)-friction+h*sn*q(4)^2;h*g*sn-pivotDamping*q(4)];
  ds=[q(2);acc(1);q(4);acc(2);(request-q(5))/motorLag];
 end
 function [value,terminal,direction]=events(~,q)
  value=[q(1)-leftStop;rightStop-q(1);fallAngle-abs(q(3))];
  terminal=[1;1;1];direction=[-1;-1;-1];
 end
 function show(k)
  if ~isgraphics(f),return;end
  slider.Value=k;
  for jj=1:2
   x=z{jj}(k,1);th=z{jj}(k,3);xp=x+L*sin(th);yp=.1+L*cos(th);
   body(jj).Position=[x-.14 -.07 .28 .17];
   for ww=1:2
    center=x-.1+(ww-1)*.2;wheel(jj,ww).Position=[center-.04 -.15 .08 .08];
    phase=-x/.04;set(spoke(jj,ww),'XData',center+[0 .035*cos(phase)],'YData',[-.11 -.11+.035*sin(phase)]);
   end
   set(rod(jj),'XData',[x xp],'YData',[.1 yp]);set(bob(jj),'XData',xp,'YData',yp);
   set(upright(jj),'XData',[x x]);
   set(travel(jj),'XData',[0 x]);
   set(arrow(jj),'XData',x,'YData',-.46,'UData',.22*u{jj}(k),'VData',0);
   status='RUNNING';if t(k)>=endTime(jj),status=ended{jj};end
   set(readout(jj),'String',sprintf('%.2f s   |   x %+.3f m   |   %+.1f deg\n%s',min(t(k),endTime(jj)),x,rad2deg(th),status));
  end
  for jj=1:3,cursor(jj).Value=t(k);end
 end
 function play(record)
  button.Enable='off';slider.Enable='off';
  if record,v=VideoWriter(fullfile(out,'realistic_sideview.mp4'),'MPEG-4');v.FrameRate=15;open(v);end
  clock=tic;
  for kk=1:numel(t)
   if ~isgraphics(f),break;end
   show(kk);drawnow;
   if record
    fr=getframe(f);im=fr.cdata;im=im(round(linspace(1,size(im,1),780)),round(linspace(1,size(im,2),1240)),:);writeVideo(v,im);
   else,pause(max(0,t(kk)-toc(clock)));end
  end
  if record,close(v);end
  if isgraphics(button),button.Enable='on';slider.Enable='on';end
 end
end
function sty(a)
set(a,'Color','k','XColor',[.6 .65 .68],'YColor',[.6 .65 .68],'GridColor',[.3 .34 .37],'GridAlpha',.25,'FontSize',9,'FontName','Segoe UI','Box','off');grid(a,'on');
end

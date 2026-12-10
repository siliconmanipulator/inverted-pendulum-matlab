function pendulum_motion_lab(recordVideo)
% Fixed-camera 2D demonstration of the worked PD example.
if nargin<1,recordVideo=false;end
root=fileparts(mfilename('fullpath'));out=fullfile(root,'outputs_motion');
if ~exist(out,'dir'),mkdir(out);end
M=1;m=.2;L=.5;g=9.81;
% Match the full-state closed-loop quartic to two stable pole pairs.
desired=conv([1 2*.45*1.2 1.2^2],[1 2*.9*4 4^2]);
Kx=M*L*desired(5)/g;Kv=M*L*desired(4)/g;
Kd=M*L*desired(2)+L*Kv;
Kp=M*L*desired(3)+(M+m)*g+L*Kx;
Ki=.05; % integral of CART POSITION for the third case
actual=[M*L,Kd-Kv*L,Kp-(M+m)*g-Kx*L,Kv*g,Kx*g];
assert(all(real(roots(actual))<0),'Position-PD poles unstable');
pidpoly=[actual(1:3),actual(4)-Ki*L,actual(5),Ki*g];
assert(all(real(roots(pidpoly))<0),'Position-PID poles unstable');
t=(0:1/15:16)';initial=[0;0;.05;0;0];
opt=odeset('RelTol',1e-10,'AbsTol',1e-12);
z=cell(1,3);u=cell(1,3);
for j=1:3
 [~,z{j}]=ode45(@(~,s)rhs(s,j),t,initial,opt);
 u{j}=zeros(size(t));if j>=2,u{j}=Kp*z{j}(:,3)+Kd*z{j}(:,4)+Kx*z{j}(:,1)+Kv*z{j}(:,2);end
 if j==3,u{j}=u{j}+Ki*z{j}(:,5);end
end
analytic=.05*(1+4*t).*exp(-4*t);
[~,lin]=ode45(@(~,s)[s(2);-8*s(2)-16*s(1)],t,[.05;0],opt);
assert(max(abs(lin(:,1)-analytic))<1e-8,'Analytic-response check failed');
assert(abs(z{2}(end,3))<deg2rad(.1),'PD angle did not settle');
assert(abs(z{2}(end,1))<.01 && abs(z{2}(end,2))<.01,'PD cart did not return');
assert(any(z{2}(:,2)>.01) && any(z{2}(:,2)<-.01),'PD cart did not reverse');
save(fullfile(out,'pd_example.mat'),'t','z','u','analytic','M','m','L','g','Kp','Kd','Ki','Kx','Kv');

assert(abs(z{3}(end,3))<deg2rad(.2),'PID final angle check failed');

endTime=inf(1,3);
f=figure('Name','Pendulum Lab | Position feedback | Back-and-forth balancing','NumberTitle','off', ...
 'Color','k','Position',[60 60 1240 780],'Resize','off');
colors=[.88 .48 .32;.25 .76 .70;.48 .66 .93];
names={'01   No control','02   Angle + position PD','03   PD + position integral'};
annotation(f,'textbox',[.045 .945 .7 .045],'String','Catch, correct, return','Color',[.95 .95 .95],'EdgeColor','none','FontName','Segoe UI','FontSize',22);
annotation(f,'textbox',[.045 .905 .9 .03],'String','Angle + cart-position feedback   /   Same 0.05 rad release   /   Nonlinear plant   /   Fixed camera','Color',[.6 .65 .68],'EdgeColor','none','FontSize',10);
for j=1:3
 px=.045+(j-1)*.33;
 annotation(f,'textbox',[px .854 .29 .04],'String',names{j},'Color',colors(j,:),'EdgeColor','none','FontSize',15,'FontName','Segoe UI');
 a(j)=axes(f,'Position',[px .435 .285 .325]);hold(a(j),'on');sty(a(j));
 axis(a(j),'equal');xlim(a(j),[-.7 .9]);ylim(a(j),[-.65 .92]);
 xlabel(a(j),'Ground position (m)');ylabel(a(j),'Height (m)');
 rectangle(a(j),'Position',[-.7 -.18 1.6 .03],'FaceColor',[.23 .26 .29],'EdgeColor','none');
 plot(a(j),[-.7 .9],[-.15 -.15],'Color',[.7 .7 .7],'LineWidth',2);
  for xx=-.5:.25:.75
  plot(a(j),[xx xx],[-.15 -.21],'Color',[.8 .8 .8]);
  text(a(j),xx,-.27,sprintf('%.2g',xx),'Color',[.75 .75 .75],'HorizontalAlignment','center','FontSize',9);
 end
 plot(a(j),[0 0],[-.15 .82],'--','Color',[.8 .7 .25]);
 text(a(j),.02,.78,'Target x = 0','Color',[.8 .7 .25],'FontSize',9);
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
 readout(j)=annotation(f,'textbox',[px .775 .29 .072],'String','','Color',[.78 .82 .85],'FontSize',10,'EdgeColor',[.15 .17 .19],'BackgroundColor',[.035 .04 .045],'Margin',8,'FontName','Consolas');
 travel(j)=plot(a(j),[0 0],[-.36 -.36],'Color',colors(j,:),'LineWidth',3);
end
b(1)=axes(f,'Position',[.055 .15 .265 .20]);hold(b(1),'on');sty(b(1));
for j=2:3,plot(b(1),t,rad2deg(z{j}(:,3)),'Color',colors(j,:),'LineWidth',1.8);end

title(b(1),'Pendulum balance','Color','w');ylabel(b(1),'Angle (deg)');
legend(b(1),{'Position PD','Position integral'},'TextColor','w','Color','k','AutoUpdate','off','FontSize',8);
b(2)=axes(f,'Position',[.385 .15 .265 .20]);hold(b(2),'on');sty(b(2));
b(3)=axes(f,'Position',[.715 .15 .265 .20]);hold(b(3),'on');sty(b(3));
for j=1:3
 valid=t<=endTime(j);
 plot(b(2),t(valid),z{j}(valid,1),'Color',colors(j,:),'LineWidth',1.7);
 plot(b(3),t(valid),u{j}(valid),'Color',colors(j,:),'LineWidth',1.7);
end
title(b(2),'Cart displacement from start','Color','w');ylabel(b(2),'x (m)');
legend(b(2),{'No control','PD','PID'},'TextColor','w','Color','k','AutoUpdate','off');
title(b(3),'Applied force','Color','w');ylabel(b(3),'u (N)');
for j=1:3,xlabel(b(j),'Time (s)');cursor(j)=xline(b(j),0,'w:','HandleVisibility','off');end
uicontrol(f,'Style','text','String','Both controlled cases include position feedback. Watch the cart reverse and return to the yellow target. Ideal model: no collisions.', ...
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
for j=1:3,fprintf('Case %d: final angle %.6f deg; cart %.4f m\n',j,rad2deg(z{j}(end,3)),z{j}(end,1));end
fprintf('Three-case checks passed.\n');
 function ds=rhs(s,mode)
  force=0;if mode>=2,force=Kp*s(3)+Kd*s(4)+Kx*s(1)+Kv*s(2);end
  integ=0;if mode==3,force=force+Ki*s(5);integ=s(1);end
  acc=[M+m,m*L*cos(s(3));cos(s(3)),L]\[force+m*L*sin(s(3))*s(4)^2;g*sin(s(3))];
  ds=[s(2);acc(1);s(4);acc(2);integ];
 end
 function show(k)
  if ~isgraphics(f),return;end
  slider.Value=k;
  for jj=1:3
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
   set(readout(jj),'String',sprintf('%.2f s  |  x %+.3f m\n%+.2f deg  |  u %+.3f N',t(k),x,rad2deg(th),u{jj}(k)));
  end
  for jj=1:3,cursor(jj).Value=t(k);end
 end
 function play(record)
  button.Enable='off';slider.Enable='off';
  if record,v=VideoWriter(fullfile(out,'back_and_forth.mp4'),'MPEG-4');v.FrameRate=15;open(v);end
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

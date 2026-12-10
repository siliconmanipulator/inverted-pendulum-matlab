function pendulum_pd_sideview(recordVideo)
% Fixed-camera 2D demonstration of the worked PD example.
if nargin<1,recordVideo=false;end
root=fileparts(mfilename('fullpath'));out=fullfile(root,'outputs_2d');
if ~exist(out,'dir'),mkdir(out);end
M=1;m=.2;L=.5;g=9.81;Kp=19.772;Kd=4;
t=(0:1/15:6)';initial=[0;0;.05;0];
opt=odeset('RelTol',1e-10,'AbsTol',1e-12);
z=cell(1,2);u=cell(1,2);
for j=1:2
 [~,z{j}]=ode45(@(~,s)rhs(s,j),t,initial,opt);
 u{j}=zeros(size(t));if j==2,u{j}=Kp*z{j}(:,3)+Kd*z{j}(:,4);end
end
analytic=.05*(1+4*t).*exp(-4*t);
[~,lin]=ode45(@(~,s)[s(2);-8*s(2)-16*s(1)],t,[.05;0],opt);
assert(max(abs(lin(:,1)-analytic))<1e-8,'Analytic-response check failed');
assert(abs(z{2}(end,3))<1e-5,'Nonlinear PD did not settle');
assert(z{2}(end,1)>.5,'Expected cart motion missing');
save(fullfile(out,'pd_example.mat'),'t','z','u','analytic','M','m','L','g','Kp','Kd');

f=figure('Name','PD worked example | Fixed 2D side view','NumberTitle','off', ...
 'Color','k','Position',[60 60 1240 780],'Resize','off');
tl=tiledlayout(f,3,6,'Padding','compact','TileSpacing','compact');
tl.OuterPosition=[0 .13 1 .85];
colors=[1 .38 .25;.15 .85 .65];
names={'NO CONTROLLER: u = 0','PD CONTROLLER: u = 19.772 theta + 4 theta-dot'};
for j=1:2
 a(j)=nexttile(tl,1+(j-1)*3,[2 3]);hold(a(j),'on');sty(a(j));
 axis(a(j),'equal');xlim(a(j),[-.6 1.95]);ylim(a(j),[-.65 .92]);
 title(a(j),names{j},'Color',colors(j,:),'FontSize',13,'Interpreter','none');
 xlabel(a(j),'Fixed ground position x (m)');ylabel(a(j),'Height (m)');
 plot(a(j),[-.6 1.95],[-.15 -.15],'Color',[.7 .7 .7],'LineWidth',2);
 for xx=-.5:.25:1.75
  plot(a(j),[xx xx],[-.15 -.21],'Color',[.8 .8 .8]);
  text(a(j),xx,-.27,sprintf('%.2g',xx),'Color',[.75 .75 .75],'HorizontalAlignment','center','FontSize',9);
 end
 plot(a(j),[0 0],[-.15 .82],'--','Color',[.8 .7 .25]);
 text(a(j),.02,.78,'START: x = 0','Color',[.8 .7 .25],'FontSize',10);
 rectangle(a(j),'Position',[-.14 -.07 .28 .17],'EdgeColor',[.45 .45 .45],'LineStyle',':');
 body(j)=rectangle(a(j),'Position',[-.14 -.07 .28 .17],'FaceColor',colors(j,:),'EdgeColor','w','LineWidth',1.5);
 for w=1:2
  wheel(j,w)=rectangle(a(j),'Position',[-.14+(w-1)*.2 -.15 .08 .08],'Curvature',[1 1],'FaceColor',[.22 .22 .22],'EdgeColor','w');
  spoke(j,w)=plot(a(j),[0 0],[0 0],'w-','LineWidth',1.5);
 end
 rod(j)=plot(a(j),[0 0],[.1 .6],'w-','LineWidth',4);
 bob(j)=plot(a(j),0,.6,'o','MarkerSize',14,'MarkerFaceColor',[1 .65 .15],'MarkerEdgeColor','w');
 upright(j)=plot(a(j),[0 0],[.1 .65],':','Color',[.5 .5 .5]);
 arrow(j)=quiver(a(j),0,-.4,0,0,0,'Color',colors(j,:),'LineWidth',2,'MaxHeadSize',.5);
 readout(j)=text(a(j),-.53,.66,'','Color','w','FontSize',11,'VerticalAlignment','top','FontName','Consolas');
 travel(j)=plot(a(j),[0 0],[-.36 -.36],'Color',colors(j,:),'LineWidth',3);
end
b(1)=nexttile(tl,13,[1 2]);hold(b(1),'on');sty(b(1));
plot(b(1),t,rad2deg(z{2}(:,3)),'Color',colors(2,:),'LineWidth',2);
plot(b(1),t,rad2deg(analytic),'w--','LineWidth',1);
title(b(1),'PD angle: nonlinear vs worked formula','Color','w');ylabel(b(1),'Angle (deg)');
legend(b(1),{'Nonlinear simulation','0.05(1+4t)exp(-4t)'},'TextColor','w','Color','k','AutoUpdate','off','FontSize',8);
b(2)=nexttile(tl,15,[1 2]);hold(b(2),'on');sty(b(2));
b(3)=nexttile(tl,17,[1 2]);hold(b(3),'on');sty(b(3));
for j=1:2
 plot(b(2),t,z{j}(:,1),'Color',colors(j,:),'LineWidth',1.7);
 plot(b(3),t,u{j},'Color',colors(j,:),'LineWidth',1.7);
end
title(b(2),'Cart displacement from start','Color','w');ylabel(b(2),'x (m)');
legend(b(2),{'No control','PD'},'TextColor','w','Color','k','AutoUpdate','off');
title(b(3),'Applied control force','Color','w');ylabel(b(3),'u (N)');
for j=1:3,xlabel(b(j),'Time (s)');cursor(j)=xline(b(j),0,'w:','HandleVisibility','off');end
sgtitle(tl,'PD example | M = 1 kg, m = 0.2 kg, L = 0.5 m | Initial tilt = 0.05 rad | FIXED CAMERA','Color','w','FontSize',12);
uicontrol(f,'Style','text','String','Angle-only PD balances the rod. The cart can keep moving: there is no position feedback.', ...
 'Units','normalized','Position',[.04 .075 .92 .035],'BackgroundColor','k','ForegroundColor',[1 .8 .3],'FontSize',11);
slider=uicontrol(f,'Style','slider','Min',1,'Max',numel(t),'Value',1,'Units','normalized', ...
 'Position',[.24 .025 .67 .025],'Callback',@(s,~)show(round(s.Value)));
button=uicontrol(f,'Style','pushbutton','String','Play / Replay','Units','normalized','Position',[.04 .02 .16 .04],'Callback',@(~,~)play(false));
show(1);drawnow;
exportgraphics(f,fullfile(out,'start.png'),'Resolution',130,'BackgroundColor','k');
show(numel(t));drawnow;
exportgraphics(f,fullfile(out,'finish.png'),'Resolution',130,'BackgroundColor','k');
show(1);
if recordVideo,play(true);show(1);end
fprintf('PD side-view verified. At 6 s: angle %.8f deg, cart %.4f m, speed %.4f m/s.\n',rad2deg(z{2}(end,3)),z{2}(end,1),z{2}(end,2));
 function ds=rhs(s,mode)
  force=0;if mode==2,force=Kp*s(3)+Kd*s(4);end
  acc=[M+m,m*L*cos(s(3));cos(s(3)),L]\[force+m*L*sin(s(3))*s(4)^2;g*sin(s(3))];
  ds=[s(2);acc(1);s(4);acc(2)];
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
   set(readout(jj),'String',sprintf('t = %.2f s\nx = %+.3f m\nv = %+.3f m/s\nangle = %+.2f deg\nu = %+.3f N',t(k),x,z{jj}(k,2),rad2deg(th),u{jj}(k)));
  end
  for jj=1:3,cursor(jj).Value=t(k);end
 end
 function play(record)
  button.Enable='off';slider.Enable='off';
  if record,v=VideoWriter(fullfile(out,'pd_sideview.mp4'),'MPEG-4');v.FrameRate=15;open(v);end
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
set(a,'Color','k','XColor','w','YColor','w','GridColor',[.3 .3 .3]);grid(a,'on');
end

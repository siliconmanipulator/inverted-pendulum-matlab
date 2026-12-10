function pendulum_project(recordVideo)
if nargin<1,recordVideo=true;end
% Nonlinear cart-pendulum academic demonstration, SI units.
root=fileparts(mfilename('fullpath')); out=fullfile(root,'outputs');
if ~exist(out,'dir'),mkdir(out);end
p.M=1;p.m=.2;p.L=.5;p.g=9.81;p.b=.05;p.limit=20;
p.Kp=30;p.Kd=7;p.Ki=4;
t=(0:.01:10)'; z0=[0;0;deg2rad(5);0;0];
opts=odeset('RelTol',1e-8,'AbsTol',1e-10);
for j=1:2
 [~,z{j}]=ode45(@(t,z)dynamics(t,z,p,j),t,z0,opts);
 force{j}=zeros(size(t));
 for k=1:numel(t),force{j}(k)=command(z{j}(k,:)',p,j);end
end
save(fullfile(out,'simulation.mat'),'t','z','force','p');
f=figure('Name','Cart-Pendulum | Nonlinear 3D Comparison','Color','k','Position',[40 50 1400 850],'Resize','off');
tl=tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
names={'No controller','Angle PID (cart position is not regulated)'};
for j=1:2
 ax(j)=nexttile(tl,j);hold(ax(j),'on');style(ax(j));view(ax(j),[35 22]);axis(ax(j),'equal');
 xlim(ax(j),[-3 3]);ylim(ax(j),[-.7 .7]);zlim(ax(j),[-.65 1.15]);
 xlabel(ax(j),'Position x (m)');ylabel(ax(j),'Width (m)');zlabel(ax(j),'Height (m)');
 title(ax(j),names{j},'Color','w');
 plot3(ax(j),[-30 30],[-.19 -.19],[-.12 -.12],'Color',[.4 .5 .6]);
 plot3(ax(j),[-30 30],[.19 .19],[-.12 -.12],'Color',[.4 .5 .6]);
 cart(j)=patch(ax(j),'Vertices',zeros(8,3),'Faces',[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8],'FaceColor',[.1 .55 .9],'EdgeColor',[.6 .8 1]);
 rod(j)=plot3(ax(j),[0 0],[0 0],[.15 .65],'LineWidth',5,'Color',[.9 .9 .9]);
 [sx,sy,sz]=sphere(16);bob(j)=surf(ax(j),sx*.065,sy*.065,sz*.065,'FaceColor',[1 .45 .12],'EdgeColor','none');
 wheels{j}=gobjects(4,1); [cx,cy,cz]=cylinder(.075,20);
 for w=1:4,wheels{j}(w)=surf(ax(j),cx,cz*.045,cy,'FaceColor',[.3 .35 .4],'EdgeColor','none');end
 light(ax(j),'Position',[2 -3 4]);lighting(ax(j),'gouraud');
end
aa=nexttile(tl,3);hold(aa,'on');style(aa);title(aa,'Pendulum angle','Color','w');ylabel(aa,'Angle (deg)');xlabel(aa,'Time (s)');
bb=nexttile(tl,4);hold(bb,'on');style(bb);title(bb,'Cart position','Color','w');ylabel(bb,'Position (m)');xlabel(bb,'Time (s)');
colors=[.95 .35 .25;.2 .85 .65];
for j=1:2
 plot(aa,t,rad2deg(z{j}(:,3)),'Color',colors(j,:),'LineWidth',1.5);
 plot(bb,t,z{j}(:,1),'Color',colors(j,:),'LineWidth',1.5);
end
legend(aa,{'No controller','PID'},'TextColor','w','Color','k','AutoUpdate','off');
cursorA=xline(aa,0,'w:');cursorB=xline(bb,0,'w:');
sgtitle(tl,'Same initial tilt: 5 degrees | Nonlinear dynamics | Planar motion rendered in 3D','Color','w');
uicontrol(f,'Style','pushbutton','String','Replay','Units','normalized','Position',[.45 .005 .1 .035],'Callback',@(~,~)play(false));
play(recordVideo);
exportgraphics(f,fullfile(out,'comparison.png'),'Resolution',150,'BackgroundColor','k');
g=figure('Color','k','Name','Control force');a=axes(g);hold(a,'on');style(a);
plot(a,t,force{2},'Color',colors(2,:),'LineWidth',1.5);xlabel(a,'Time (s)');ylabel(a,'Force (N)');title(a,'PID force, saturated at +/-20 N','Color','w');
exportgraphics(g,fullfile(out,'force.png'),'Resolution',150,'BackgroundColor','k');
fprintf('PID final angle: %.6f deg; final cart position: %.4f m\n',rad2deg(z{2}(end,3)),z{2}(end,1));
assert(all(isfinite(z{1}(:))) && all(isfinite(z{2}(:))));
assert(abs(z{2}(end,3))<deg2rad(.5),'PID failed final angle check');
fprintf('Simulation and final-angle checks passed.\n');
 function play(record)
  if record,v=VideoWriter(fullfile(out,'comparison.mp4'),'MPEG-4');v.FrameRate=25;open(v);end
  for k=1:4:numel(t)
   if ~isgraphics(f),break;end
   for jj=1:2
    x=z{jj}(k,1);th=z{jj}(k,3);xp=x+p.L*sin(th);zp=.15+p.L*cos(th);
    verts=[-.25 -.15 -.05;.25 -.15 -.05;.25 .15 -.05;-.25 .15 -.05;-.25 -.15 .15;.25 -.15 .15;.25 .15 .15;-.25 .15 .15];verts(:,1)=verts(:,1)+x;set(cart(jj),'Vertices',verts);
    set(rod(jj),'XData',[x xp],'YData',[0 0],'ZData',[.15 zp]);set(bob(jj),'XData',sx*.065+xp,'YData',sy*.065,'ZData',sz*.065+zp);
    for w=1:4,wx=x+(.18*(2*(w>2)-1));wy=.17*(2*mod(w,2)-1);set(wheels{jj}(w),'XData',cx+wx,'YData',cz*.045+wy,'ZData',cy-.05);end
    xlim(ax(jj),x+[-1.6 1.6]);
   end
   cursorA.Value=t(k);cursorB.Value=t(k);drawnow;
   if record
    frame=getframe(f); im=frame.cdata;
    im=im(round(linspace(1,size(im,1),850)),round(linspace(1,size(im,2),1400)),:);
    writeVideo(v,im);
   else,pause(.025);end
  end
  if record,close(v);end
 end
end
function u=command(z,p,mode)
if mode==1,u=0;else,u=max(-p.limit,min(p.limit,p.Kp*z(3)+p.Kd*z(4)+p.Ki*z(5)));end
end
function dz=dynamics(~,z,p,mode)
u=command(z,p,mode);s=sin(z(3));c=cos(z(3));
acc=[p.M+p.m,p.m*p.L*c;c,p.L]\[u-p.b*z(2)+p.m*p.L*s*z(4)^2;p.g*s];
integ=0;if mode==2,raw=p.Kp*z(3)+p.Kd*z(4)+p.Ki*z(5);if abs(raw)<p.limit || raw*z(3)<0,integ=z(3);end,end
dz=[z(2);acc(1);z(4);acc(2);integ];
end
function style(a)
set(a,'Color','k','XColor','w','YColor','w','ZColor','w','GridColor',[.35 .35 .35]);grid(a,'on');
end

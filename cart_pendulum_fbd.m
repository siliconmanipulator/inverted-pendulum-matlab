% Exact geometric FBD for the ideal point-mass, massless-rod model.
% Ground-fixed frame. Arrows define signed force components, not magnitudes.
clearvars;
bg=[.035 .045 .065]; fg=[.91 .94 .98]; muted=[.54 .61 .70];
blue=[.30 .69 1]; red=[1 .43 .35]; green=[.22 .86 .67]; gold=[1 .74 .29];
f=figure('Color',bg,'Position',[40 70 1560 850],'Visible','off');
annotation(f,'textbox',[.04 .90 .92 .07],'String','Cart-pendulum | corrected free-body diagrams','Color',fg,'FontSize',25,'FontWeight','bold','EdgeColor','none');
annotation(f,'textbox',[.04 .855 .92 .045],'String','Point mass + massless rigid rod | frictionless pin and track | ground-fixed frame','Color',muted,'FontSize',14,'EdgeColor','none');
for k=1:3
 ax(k)=axes(f,'Position',[.035+(k-1)*.325 .22 .30 .60]); %#ok<SAGROW>
 hold on; axis equal; axis([-2.3 2.3 -1.8 3.9]); axis off;
end
th=25*pi/180; p=[0 .7]; b=p+2.4*[sin(th) cos(th)];
axes(ax(1));
text(-2.15,3.65,'01  System geometry','Color',fg,'FontSize',18,'FontWeight','bold');
rectangle('Position',[-1.15 -.05 2.3 .75],'FaceColor',[.12 .18 .25],'EdgeColor',fg,'LineWidth',1.8);
for xx=[-.78 .78], rectangle('Position',[xx-.19 -.43 .38 .38],'Curvature',[1 1],'EdgeColor',fg,'LineWidth',1.8); end
plot([-2 2],[-.43 -.43],'Color',muted,'LineWidth',1.5);
plot([p(1) b(1)],[p(2) b(2)],'Color',fg,'LineWidth',3);
plot([0 0],[.7 3.2],'--','Color',muted);
plot(b(1),b(2),'o','MarkerSize',17,'MarkerFaceColor',gold,'MarkerEdgeColor',gold);
plot(0,.7,'o','MarkerFaceColor',fg,'MarkerEdgeColor',fg);
a=linspace(pi/2,pi/2-th,35); plot(.7*cos(a),.7+.7*sin(a),'Color',gold,'LineWidth',1.6);
text(.14,1.65,'\theta','Color',gold,'FontSize',19);
text(.65,1.85,'L','Color',fg,'FontSize',18);
text(1.25,2.9,'m','Color',gold,'FontSize',18);
text(-.5,.25,'M','Color',fg,'FontSize',19);
text(-.37,.82,'P','Color',fg,'FontSize',15);
arr(1.15,.3,.85,0,green); text(1.7,.55,'u','Color',green,'FontSize',19);
arr(-1.65,-1.1,1,0,muted); arr(-1.65,-1.1,0,.5,muted);
text(-.55,-1.1,'+x','Color',muted,'FontSize',14); text(-1.9,-.55,'+y','Color',muted,'FontSize',14);
text(0,-1.55,'Positive angle: clockwise from vertical','Color',muted,'FontSize',12,'HorizontalAlignment','center');
axes(ax(2));
text(-2.15,3.65,'02  Pendulum isolated','Color',fg,'FontSize',18,'FontWeight','bold');
plot([p(1) b(1)],[p(2) b(2)],'Color',fg,'LineWidth',3);
plot(b(1),b(2),'o','MarkerSize',17,'MarkerFaceColor',gold,'MarkerEdgeColor',gold);
% Force components at the physical pivot. H/V = tan(theta).
arr(0,.7,.66,0,blue); arr(0,.7,0,.66/tan(th),blue);
plot(0,.7,'o','MarkerFaceColor',fg,'MarkerEdgeColor',fg);
text(.74,.67,'H','Color',blue,'FontSize',18); text(-.37,2.15,'V','Color',blue,'FontSize',18);
text(-.38,.5,'P','Color',fg,'FontSize',15);
arr(b(1),b(2),0,-1.15,red); text(b(1)+.15,b(2)-.95,'mg','Color',red,'FontSize',18);
text(-1.9,3.12,'Cart removed','Color',muted,'FontSize',12);
text(0,-.15,'H and V: cart force at the pin','Color',blue,'FontSize',12,'HorizontalAlignment','center');
text(0,-.65,'H = m d^2x_b/dt^2','Color',fg,'FontSize',15,'HorizontalAlignment','center');
text(0,-1.07,'V - mg = m d^2y_b/dt^2','Color',fg,'FontSize',15,'HorizontalAlignment','center');
text(0,-1.53,'Massless rod: H cos\theta = V sin\theta','Color',muted,'FontSize',12,'HorizontalAlignment','center');
axes(ax(3));
text(-2.15,3.65,'03  Cart isolated','Color',fg,'FontSize',18,'FontWeight','bold');
text(-1.9,3.12,'Pendulum removed','Color',muted,'FontSize',12);
rectangle('Position',[-1.15 .4 2.3 1.15],'FaceColor',[.12 .18 .25],'EdgeColor',fg,'LineWidth',1.8);
% Pin P at top of cart; both reactions originate at P.
arr(0,1.55,-.85,0,blue); arr(0,1.55,0,-.85/tan(th),blue);
plot(0,1.55,'o','MarkerFaceColor',fg,'MarkerEdgeColor',fg);
text(.15,1.73,'P','Color',fg,'FontSize',15);
text(-1.02,1.77,'-H','Color',blue,'FontSize',18);
text(.13,-.35,'-V','Color',blue,'FontSize',18);
% Cart centre of mass C deliberately separate from pin vertical line for clarity.
plot(.50,.95,'.','Color',fg,'MarkerSize',14);
text(.65,1.06,'C','Color',fg,'FontSize',13);
arr(.50,.95,0,-1.25,red); text(.67,-.12,'Mg','Color',red,'FontSize',18);
arr(1.15,1,.85,0,green); text(1.70,1.25,'u','Color',green,'FontSize',18);
for xx=[-.85 .85]
 rectangle('Position',[xx-.17 .06 .34 .34],'Curvature',[1 1],'EdgeColor',fg,'LineWidth',1.6);
 arr(xx,-.75,0,.81,muted);
end
text(-1.48,-.55,'N_1','Color',muted,'FontSize',16); text(1.03,-.55,'N_2','Color',muted,'FontSize',16);
text(0,-1.10,'u - H = M d^2x/dt^2','Color',fg,'FontSize',15,'HorizontalAlignment','center');
text(0,-1.55,'N_1 + N_2 - Mg - V = 0','Color',fg,'FontSize',14,'HorizontalAlignment','center');
annotation(f,'textbox',[.055 .095 .90 .09],'String',{'Blue: pin interaction   |   Red: weight   |   Green: input   |   Gray: track support / reference', 'Arrows define positive force directions; negative values reverse them. Force lengths are schematic.'},'Color',muted,'FontSize',13,'EdgeColor','none','HorizontalAlignment','center');
exportgraphics(f,fullfile(fileparts(mfilename('fullpath')),'cart_pendulum_fbd.png'),'Resolution',170,'BackgroundColor',bg);
exportgraphics(f,fullfile(fileparts(mfilename('fullpath')),'cart_pendulum_fbd.pdf'),'ContentType','vector','BackgroundColor',bg);
close(f);
function arr(x,y,dx,dy,c)
quiver(x,y,dx,dy,0,'Color',c,'LineWidth',2.5,'MaxHeadSize',.26);
end

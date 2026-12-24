from xml.etree import ElementTree as E
from math import sin, cos, pi
def add(p,t,v=None,**a):
 n=E.SubElement(p,t,a)
 if v is not None:n.text=str(v)
 return n
def fmt(x):return ' '.join(map(str,x))
def pose(n,p):add(n,'pose',fmt(p))
def geom(n,typ,spec):
 g=add(add(n,'geometry'),typ)
 for k,v in spec.items():add(g,k,fmt(v) if isinstance(v,(tuple,list)) else v)
def mat(n,c):
 m=add(n,'material');add(m,'ambient',fmt(c));add(m,'diffuse',fmt(c));add(m,'specular','0.12 0.12 0.12 1')
def part(l,name,typ,spec,p,c,coll=True,friction=None):
 v=add(l,'visual',name=name+'_visual');pose(v,p);geom(v,typ,spec);mat(v,c)
 if coll:
  n=add(l,'collision',name=name+'_collision');pose(n,p);geom(n,typ,spec)
  if friction is not None:
   o=add(add(add(n,'surface'),'friction'),'ode');add(o,'mu',friction);add(o,'mu2',friction)
def box(l,n,size,p,c,coll=True):part(l,n,'box',{'size':size},p,c,coll)
def cylinder(l,n,r,h,p,c,coll=True,friction=None):part(l,n,'cylinder',{'radius':r,'length':h},p,c,coll,friction)
def sphere(l,n,r,p,c,coll=True,friction=None):part(l,n,'sphere',{'radius':r},p,c,coll,friction)
def ellipsoid(l,n,r,p,c,coll=True):part(l,n,'ellipsoid',{'radii':r},p,c,coll)
def inert(l,m,x,y,z):
 i=add(l,'inertial');add(i,'mass',m);t=add(i,'inertia');add(t,'ixx',x);add(t,'iyy',y);add(t,'izz',z);add(t,'ixy',0);add(t,'ixz',0);add(t,'iyz',0)
def model(w,n,p,static=True):
 m=add(w,'model',name=n);pose(m,p);add(m,'static',str(static).lower());return m
def plugin(p,n,f):return add(p,'plugin',name='gz::sim::systems::'+n,filename='gz-sim-'+f+'-system')
def joint(m,n,a,b,typ,ax=None):
 j=add(m,'joint',name=n,type=typ);add(j,'parent',a);add(j,'child',b)
 if ax:
  x=add(j,'axis');add(x,'xyz',fmt(ax));lim=add(x,'limit');add(lim,'lower',-1e16);add(lim,'upper',1e16);add(lim,'effort',15);add(lim,'velocity',30)
 return j
r=E.Element('sdf',version='1.9');w=add(r,'world',name='guide_world')
ph=add(w,'physics',name='step',type='ignored');add(ph,'max_step_size',0.001);add(ph,'real_time_factor',1)
for n,f in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster')]:plugin(w,n,f)
p=plugin(w,'Sensors','sensors');add(p,'render_engine','ogre2')
sc=add(w,'scene');add(sc,'ambient','0.55 0.55 0.55 1');add(sc,'background','0.72 0.84 0.92 1');add(sc,'shadows','true')
light=add(w,'light',name='sun',type='directional');pose(light,(0,0,10,0,0,0));add(light,'cast_shadows','true');add(light,'diffuse','0.85 0.82 0.76 1');add(light,'specular','0.2 0.2 0.2 1');add(light,'direction','-0.4 0.2 -1')
g=model(w,'ground',(0,0,0,0,0,0));l=add(g,'link',name='floor');part(l,'ground','plane',{'normal':(0,0,1),'size':(40,40)},(0,0,0,0,0,0),(.66,.68,.65,1))
# Two-wheel differential platform. All link positions in model frame.
m=model(w,'guide_robot',(0,0,0,0,0,0),False);l=add(m,'link',name='base_link');pose(l,(0,0,.24,0,0,0));inert(l,9,.27,.39,.39)
blue=(.10,.40,.66,1); dark=(.07,.08,.09,1); white=(.90,.92,.95,1); red=(.75,.15,.13,1)
box(l,'chassis',(.56,.40,.22),(0,0,0,0,0,0),blue)
box(l,'bumper',(.045,.44,.10),(.29,0,-.045,0,0,0),dark,False)
box(l,'battery_cover',(.35,.34,.055),(-.055,0,.14,0,0,0),white,False)
cylinder(l,'camera_mast',.025,.47,(.15,0,.31,0,0,0),dark,False)
box(l,'camera_mount',(.10,.18,.09),(.22,0,.56,0,0,0),dark,False)
cylinder(l,'camera_lens',.035,.035,(.28,0,.56,0,pi/2,0),(.10,.15,.22,1),False)
cylinder(l,'scanner_housing',.075,.055,(.23,0,.205,0,0,0),dark,False)
# front lens position z=.80 and x=.305, +X
s=add(l,'sensor',name='front_rgb',type='camera');pose(s,(.305,0,.56,0,0,0));add(s,'topic','/camera/image_raw');add(s,'always_on','true');add(s,'update_rate',20);add(s,'visualize','false');c=add(s,'camera');add(c,'horizontal_fov',pi/2)
i=add(c,'image');add(i,'width',640);add(i,'height',480);add(i,'format','R8G8B8');cl=add(c,'clip');add(cl,'near',.05);add(cl,'far',20)
# lidar at z=.49, over chassis.
s=add(l,'sensor',name='planar_lidar',type='gpu_lidar');pose(s,(.23,0,.25,0,0,0));add(s,'topic','/scan');add(s,'always_on','true');add(s,'update_rate',10);add(s,'visualize','false')
a=add(s,'lidar');sc=add(a,'scan');h=add(sc,'horizontal');add(h,'samples',720);add(h,'resolution',1);add(h,'min_angle',-pi);add(h,'max_angle',pi);v=add(sc,'vertical');add(v,'samples',1);add(v,'resolution',1);add(v,'min_angle',0);add(v,'max_angle',0)
rr=add(a,'range');add(rr,'min',.08);add(rr,'max',12);add(rr,'resolution',.01)
for side,yy in [('left',.255),('right',-.255)]:
 wl=add(m,'link',name=side+'_wheel');pose(wl,(.05,yy,.12,0,0,0));inert(wl,.6,.003,.0043,.003)
 cylinder(wl,'tire',.12,.075,(0,0,0,pi/2,0,0),dark,True,1.0)
 cylinder(wl,'hub',.065,.077,(0,0,0,pi/2,0,0),white,False)
 joint(m,side+'_wheel_joint','base_link',side+'_wheel','revolute',(0,1,0))
ca=add(m,'link',name='rear_caster');pose(ca,(-.23,0,.055,0,0,0));inert(ca,.15,.00018,.00018,.00018);sphere(ca,'ball',.055,(0,0,0,0,0,0),dark,True,.02);joint(m,'caster_joint','base_link','rear_caster','ball')
p=plugin(m,'DiffDrive','diff-drive')
for k,v in {'left_joint':'left_wheel_joint','right_joint':'right_wheel_joint','wheel_separation':.51,'wheel_radius':.12,'topic':'/cmd_vel','odom_topic':'/odom','tf_topic':'/tf','frame_id':'odom','child_frame_id':'base_link','odom_publish_frequency':30,'max_linear_acceleration':.65,'max_angular_acceleration':2.0}.items():add(p,k,v)
# Car obstacle: wheels, doors, windows, lamps.
m=model(w,'parked_car',(6.7,-.85,0,0,0,pi/2));l=add(m,'link',name='car');car=(.66,.08,.09,1); glass=(.13,.26,.36,1)
box(l,'body',(3.5,1.53,.57),(0,0,.55,0,0,0),car)
box(l,'cabin',(1.65,1.36,.55),(-.1,0,1.11,0,0,0),car)
box(l,'front_glass',(.7,1.25,.04),(.78,0,1.18,0,.83,0),glass,False)
box(l,'rear_glass',(.58,1.24,.04),(-1.0,0,1.17,0,-.87,0),glass,False)
for y in [-.69,.69]:
 for x in [-.5,.30]:box(l,'window_'+str(x)+'_'+str(y),(.67,.03,.35),(x,y,1.14,0,0,0),glass,False)
 for x in [-1.12,1.12]:cylinder(l,'wheel_'+str(x)+'_'+str(y),.33,.24,(x,y,.33,pi/2,0,0),dark)
for y in [-.57,.57]:
 box(l,'lamp_front_'+str(y),(.04,.31,.16),(1.76,y,.65,0,0,0),white,False)
 box(l,'lamp_rear_'+str(y),(.04,.30,.15),(-1.76,y,.63,0,0,0),red,False)
# Backpack on ground, tall enough for planar lidar z=.49.
m=model(w,'backpack',(3.25,-1.6,0,0,0,-.35));l=add(m,'link',name='bag');green=(.20,.42,.24,1); strap=(.09,.13,.11,1)
ellipsoid(l,'main_bag',(.20,.25,.30),(0,0,.30,0,0,0),green)
ellipsoid(l,'front_pocket',(.095,.19,.15),(.17,0,.21,0,0,0),strap)
for y in [-.16,.16]:box(l,'shoulder_strap_'+str(y),(.07,.045,.36),(-.18,y,.30,0,.06,0),strap,False)
box(l,'handle',(.065,.14,.04),(0,0,.61,0,0,0),strap,False)
# Tree with real trunk collision and foliage geometry.
m=model(w,'tree',(-1.5,1.75,0,0,0,0));l=add(m,'link',name='tree');brown=(.35,.20,.09,1);leaf=(.17,.43,.13,1)
cylinder(l,'trunk',.22,2.2,(0,0,1.1,0,0,0),brown)
for j,(x,y,z,rad) in enumerate([(0,0,2.65,.85),(.53,.06,2.40,.64),(-.45,.16,2.43,.67),(0,-.45,2.50,.65),(.05,.4,2.6,.63)]):sphere(l,'foliage_'+str(j),rad,(x,y,z,0,0,0),leaf,False)
# CC BY actor; 16 smooth circle waypoints. Grounded height 1.0 per official tutorial.
# Start (2.1,0); run along +X tangent at ~0.32 m/s. Loop after 49 s.
a=add(w,'actor',name='walking_person');pose(a,(0,0,.5,0,0,0));uri='model://guide_actor/meshes/walk.dae';sk=add(a,'skin');add(sk,'filename',uri);add(sk,'scale',1);an=add(a,'animation',name='walk');add(an,'filename',uri);add(an,'scale',1);add(an,'interpolate_x','true')
scr=add(a,'script');add(scr,'loop','true');add(scr,'delay_start',0);add(scr,'auto_start','true');tr=add(scr,'trajectory',id='0',type='walk',tension='0')
for i in range(25):
 t=2*pi*i/24;x=2.1+2.5*sin(t);y=2.5-2.5*cos(t);yaw=(t+pi)%(2*pi)-pi
 wp=add(tr,'waypoint');add(wp,'time',round(i*(2*pi*2.5/.32)/24,4));pose(wp,(round(x,5),round(y,5),.5,0,0,round(yaw,6)))
for vis in r.findall(".//model[@name='guide_robot']//visual"):
 add(vis,'visibility_flags',1)
lidar=r.find(".//sensor[@name='planar_lidar']/lidar")
if lidar is not None:add(lidar,'visibility_mask',2)
E.indent(r);E.ElementTree(r).write('guide_world.sdf',encoding='utf-8',xml_declaration=True)

"""Build the archived photo-based 8817 AdvantageScope visual assets with Blender 4.3 in background mode.
Run from repository root: blender -b -t 6 -P tools/build_8817.py
Coordinates in meters, WPILib +X forward, +Z up. Approximate geometry from team photos.
"""
import bpy, math, json
from pathlib import Path
from mathutils import Vector, Matrix
from math import pi, sin, cos

out = Path("build/legacy/Robot_8817")
out.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
front = .365125
parts = []
def material(name, rgb, metal=0, alpha=1):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    m.diffuse_color = (*rgb, alpha)
    p = m.node_tree.nodes.get("Principled BSDF")
    for key, v in {"Base Color":m.diffuse_color,"Metallic":metal,"Roughness":.38,"Alpha":alpha}.items():
        p.inputs[key].default_value = v
    if alpha < 1:
        m.surface_render_method = 'BLENDED'
    return m

black = material("Powder coat", (.013,.018,.027), .32)
rubber = material("Grip", (.009,.011,.014))
silver = material("Aluminum", (.46,.54,.64), .7)
blue = material("Blue fabric", (.009,.055,.55))
white = material("Markings", (.94,.97,1))
orange = material("Orange tread", (.94,.145,.018))
clear = material("Polycarbonate", (.42,.65,.86), .06, .17)
gold = material("Fuel", (1,.66,.005))
def finish(m, bevel=0):
    obj = bpy.context.object
    obj.data.materials.append(m)
    if bevel:
        b = obj.modifiers.new("Edge", "BEVEL")
        b.width = bevel
        b.segments = 3
    parts[-1].append(obj)
    return obj

def box(x,y,z,l,w,h,m=black,b=0):
    bpy.ops.mesh.primitive_cube_add(size=1, location=(x,y,z))
    obj = bpy.context.object
    obj.data.transform(Matrix.Diagonal((l,w,h,1)))
    return finish(m,b)

def shaft(x,y,z,r,w,m,axis='y'):
    rot = (pi/2,0,0) if axis=='y' else (0,pi/2,0) if axis=='x' else (0,0,0)
    bpy.ops.mesh.primitive_cylinder_add(vertices=24, radius=r, depth=w, location=(x,y,z), rotation=rot)
    return finish(m)

def bar(a,b,size,m):
    d = Vector(b)-Vector(a)
    o = box(*((Vector(a)+Vector(b))/2),size,size,d.length,m)
    o.rotation_euler = d.to_track_quat('Z','Y').to_euler()

def number(x,y,theta):
    bpy.ops.object.text_add(location=(x,y,.102),rotation=(pi/2,0,theta))
    t = bpy.context.object.data
    t.body = "8817"
    t.align_x = 'CENTER'
    t.align_y = 'CENTER'
    t.extrude = .0007
    t.offset = .004
    t.size = .154
    t.resolution_u = 4
    finish(white)

def begin():
    parts.append([])

def roller(x,z,w,r,n,color):
    shaft(x,0,z,r*.72,w+.045,black)
    if color == orange:
        shaft(x,0,z,r*.985,w,blue)
    for j in range(n):
        y = w*((j+.5)/n-.5)
        shaft(x,y,z,r,w/n*.87,color)
        box(x+r,y,z,.002,w/n*.77,.008,blue if color == orange else orange)
    for sign in (-1,1):
        shaft(x,sign*(w/2+.015),z,r*.62,.019,silver)
        shaft(x,sign*(w/2+.026),z,r*.42,.007,blue)
        box(x,sign*(w/2+.030),z,r*.86,.003,.005,white)

begin()
box(0,0,.138,.602,.726,.038)
for sign in (-1,1):
    box(0,sign*.39,.103,.73,.07725,.145,blue,.018)
    box(sign*.327,0,.103,.07625,.712,.145,blue,.015)
    number(0,sign*.429,pi if sign>0 else 0)
    number(sign*.366,0,sign*pi/2)
    box(0,sign*.337,.18,.58,.026,.04,silver)
    for x in (-.25,.25):
        y = sign*.314
        shaft(x,y,.051,.051,.047,rubber)
        shaft(x,y,.176,.047,.045,black,'z')
        shaft(x,y,.201,.037,.006,silver,'z')
        shaft(x,y,.21,.021,.014,black,'z')
    # Fixed rear and side panels around the storage area.
    y = sign*.318
    box(-.045,y,.381,.49,.005,.33,clear)
    for z in (.222,.548):
        box(-.045,y,z,.513,.016,.014)
    for x in (-.29,.195):
        box(x,y,.364,.018,.022,.385,silver)
        for z in (.222,.38,.54):
            shaft(x,y+sign*.013,z,.006,.008,black)
    bar((-.28,y,.236),(.025,y,.54),.005,silver)
    bar((.03,y,.24),(.19,y,.536),.005,silver)
    box(-.244,sign*.242,.354,.105,.022,.37)
    bar((-.285,sign*.245,.197),(-.175,sign*.245,.523),.016,silver)
    box(.276,sign*.301,.199,.16,.028,.032)
    bar((.20,sign*.30,.23),(front,sign*.30,.09),.023,black)
    shaft(front,sign*.309,.09,.034,.035,silver)
box(-.29,0,.289,.006,.63,.158,clear)
box(-.29,0,.37,.019,.634,.02,silver)
box(.01,0,.331,.37,.612,.012,black)
for j in range(9):
    shaft(-.149+j*.041,0,.337,.016,.58,rubber)
for y in (-.274,.274):
    box(.01,y,.351,.39,.012,.012,silver)
# Intake fork and two independent transverse rollers.
begin()
for sign in (-1,1):
    y=sign*.308
    box(front,y,.25,.027,.018,.337,silver)
    bar((front+.037,y,.117),(front,y,.402),.012,black)
    bar((front,y,.098),(front+.037,y,.117),.013,black)
    for z in (.09,.29,.41):
        shaft(front,y,z,.021,.031,black)
        shaft(front,y+sign*.019,z,.011,.012,silver)
    bar((front-.016,y+sign*.02,.09),(front-.016,y+sign*.02,.41),.005,rubber)
    bar((front+.016,y+sign*.02,.09),(front+.016,y+sign*.02,.41),.005,rubber)
shaft(front,0,.146,.012,.604,black)
begin()
roller(front,.41,.561,.044,9,rubber)
begin()
roller(front,.29,.556,.037,8,orange)
# Telescoping U-shaped hopper extension and live cross roller.
begin()
for side in (-1,1):
    y=side*.287
    box(.134,y,.401,.29,.005,.282,clear)
    for z in (.265,.541):
        box(.134,y,z,.296,.014,.013,silver)
    box(.278,y,.403,.014,.018,.293)
    bar((.02,y,.27),(.27,y,.531),.006,silver)
box(.278,0,.287,.006,.57,.087,clear)
box(.278,0,.25,.018,.58,.016,black)
box(.147,0,.311,.235,.555,.008,clear)
begin()
roller(.258,.344,.502,.024,7,rubber)
# Rear orange drum, black upper roller and adjustable hood.
begin()
roller(-.245,.445,.424,.055,6,orange)
begin()
for y in (-.213,.213):
    bar((-.245,y,.445),(-.142,y,.562),.014,silver)
    shaft(-.245,y,.445,.024,.022,black)
    shaft(-.245,y,.445,.013,.028,silver)
shaft(-.142,0,.562,.023,.434,rubber)
for j in range(6):
    angle = .18 + j*.17
    o=box(-.245+.112*cos(angle),0,.445+.112*sin(angle),.007,.406,.020,black)
    o.rotation_euler[1]=-angle

centers = [(front,0,.09),(front,0,.41),(front,0,.29),(0,0,0),(.258,0,.344),(-.245,0,.445),(-.245,0,.445)]
cfg = dict(name="8817 Buccaneers", isFTC=False, disableSimplification=True, rotations=[],
           position=[0,0,0], cameras=[], components=[
               dict(zeroedRotations=[], zeroedPosition=[-x for x in c]) for c in centers])
(out/'config.json').write_text(json.dumps(cfg,indent=2)+'\n')
for j, group in enumerate(parts):
    bpy.ops.object.select_all(action='DESELECT')
    for o in group:
        o.select_set(True)
    name = 'model' if j == 0 else f'model_{j-1}'
    bpy.ops.export_scene.gltf(filepath=str((out/(name+'.glb')).resolve()), export_format='GLB',
        use_selection=True, export_yup=False, export_apply=True, export_cameras=False, export_extras=False)

"""Diagrama cinemático del Pincher con las mallas del curso, marcos DH y cotas.

Uso: ./render.sh  (modelo del repo KIT_Phantom_X_Pincher_ROS2; compone diagrama.png)
Genera capa_modelo.png (mallas) y capa_notas.png (marcos y cotas, fondo transparente).
"""
import math
import sys

import bpy
from mathutils import Euler, Matrix, Vector

argv = sys.argv[sys.argv.index('--') + 1:]
URDF, PAQUETES, OUT = argv[0], argv[1], argv[2]

import xml.etree.ElementTree as ET

# Eslabones del URDF que se dibujan (el brazo y la base que lo eleva).
INCLUIR = ('phantomx_pincher', 'caseBaseRobot_link')
# Juntas del brazo en orden y el marco del TCP.
J_BASE = 'phantomx_pincher_arm_shoulder_pan_joint'
J_HOMBRO = 'phantomx_pincher_arm_shoulder_lift_joint'
J_CODO = 'phantomx_pincher_arm_elbow_flex_joint'
J_MUNECA = 'phantomx_pincher_arm_wrist_flex_joint'
L_TCP = 'phantomx_pincher_end_effector'
# Posición articular (rad); 0 = brazo recto vertical.
Q = {'phantomx_pincher_gripper_finger1_joint': 0.01955,   # dedos abiertos (límite superior)
     'phantomx_pincher_gripper_finger2_joint': 0.01955}


def T(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    return Matrix.Translation(Vector(xyz)) @ Euler(rpy, 'XYZ').to_matrix().to_4x4()


def vec(s, n=3):
    return tuple(float(v) for v in s.split()) if s else (0.0,) * n


raiz = ET.parse(URDF).getroot()
JUNTAS = {}
for j in raiz.findall('joint'):
    o = j.find('origin')
    a = j.find('axis')
    JUNTAS[j.find('child').get('link')] = dict(
        nombre=j.get('name'), tipo=j.get('type'), padre=j.find('parent').get('link'),
        T=T(vec(o.get('xyz')) if o is not None else (0, 0, 0), vec(o.get('rpy')) if o is not None else (0, 0, 0)),
        eje=Vector(vec(a.get('xyz')) if a is not None else (0, 0, 1)))

W = {}          # pose de cada eslabón en el mundo
WJ = {}         # pose de cada junta (antes de girar) en el mundo


def pose(link):
    if link in W:
        return W[link]
    j = JUNTAS.get(link)
    if j is None:
        W[link] = Matrix.Identity(4)
        return W[link]
    m = pose(j['padre']) @ j['T']
    WJ[j['nombre']] = (m.copy(), j['eje'])
    q = Q.get(j['nombre'], 0.0)
    if j['tipo'] == 'revolute':
        m = m @ Matrix.Rotation(q, 4, j['eje'])
    elif j['tipo'] == 'prismatic':
        m = m @ Matrix.Translation(j['eje'] * q)
    W[link] = m
    return m


for l in raiz.findall('link'):
    pose(l.get('name'))

# ---------------------------------------------------------------- escena
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
FONT = bpy.data.fonts.load('/usr/share/fonts/TTF/DejaVuSans.ttf')
FONT_B = bpy.data.fonts.load('/usr/share/fonts/TTF/DejaVuSans-Bold.ttf')

modelo = bpy.data.collections.new('modelo')
notas = bpy.data.collections.new('notas')
scene.collection.children.link(modelo)
scene.collection.children.link(notas)


def mat(nombre, rgba):
    m = bpy.data.materials.get(nombre) or bpy.data.materials.new(nombre)
    m.diffuse_color = rgba
    return m


GRIS = mat('gris', (0.62, 0.63, 0.66, 1))
ROJO = mat('rojo', (0.75, 0.02, 0.02, 1))
VERDE = mat('verde', (0.0, 0.45, 0.05, 1))
AZUL = mat('azul', (0.0, 0.15, 0.80, 1))
NEGRO = mat('negro', (0.05, 0.05, 0.05, 1))


def mover_a(obj, col):
    for c in obj.users_collection:
        c.objects.unlink(obj)
    col.objects.link(obj)


for l in raiz.findall('link'):
    nombre = l.get('name')
    if not nombre.startswith(INCLUIR):
        continue
    for v in l.findall('visual'):
        m = v.find('geometry/mesh')
        if m is None:
            continue
        ruta = m.get('filename').replace('package://', PAQUETES + '/')
        o = v.find('origin')
        tv = T(vec(o.get('xyz')) if o is not None else (0, 0, 0), vec(o.get('rpy')) if o is not None else (0, 0, 0))
        esc = vec(m.get('scale')) if m.get('scale') else (1, 1, 1)
        antes = set(bpy.data.objects)
        if ruta.lower().endswith('.dae'):
            # Blender 5 no importa Collada: render.sh convierte las .dae a STL con assimp.
            ruta = f'{OUT}/dae/' + ruta.rsplit('/', 1)[1][:-4] + '.stl'
            # assimp pasa las DAE Z_UP a Y arriba (Rx -90°); se deshace ese giro.
            corr = Matrix.Rotation(math.pi / 2, 4, 'X')
        else:
            corr = Matrix.Identity(4)
        bpy.ops.wm.stl_import(filepath=ruta)
        nuevos = [x for x in bpy.data.objects if x not in antes and x.type == 'MESH']
        for x in [x for x in bpy.data.objects if x not in antes and x.type != 'MESH']:
            bpy.data.objects.remove(x)
        for x in nuevos:
            local = x.matrix_world.copy()
            x.parent = None
            x.matrix_world = W[nombre] @ tv @ Matrix.Diagonal((*esc, 1)) @ corr @ local
            x.data.materials.clear()
            x.data.materials.append(GRIS)
            mover_a(x, modelo)

# ---------------------------------------------------------------- marcos DH


def junta(nombre):
    m, eje = WJ[nombre]
    return m.translation.copy(), (m.to_3x3() @ eje).normalized()


O0, Z0 = junta(J_BASE)          # eje de la base
O1, ZJ = junta(J_HOMBRO)        # eje del hombro
# {0} se puede ubicar en cualquier punto de z0: se pone en el plato de la base (l2 = 47 mm medido).
O0 = O1 - Z0 * 0.047
O2, Z2 = junta(J_CODO)          # eje del codo
O3, Z3 = junta(J_MUNECA)        # eje de la muñeca
O4 = W[L_TCP].translation.copy()  # TCP
X1 = Z0.cross(ZJ).normalized()
if X1.x < 0:          # el signo es libre (z0 y z1 se cortan); hacia la derecha se lee mejor
    X1 = -X1
X0 = X1.copy()
X2 = (O2 - O1).normalized()
X3 = (O3 - O2).normalized()
X4 = (O4 - O3).normalized()
# Herramienta en convención NOA: a (z) = aproximación, o (y) = deslizamiento de los dedos, n (x) = o × a.
A4 = X4.copy()
_, O4d = junta('phantomx_pincher_gripper_finger1_joint')
O4d = (O4d - O4d.dot(A4) * A4).normalized()
N4 = O4d.cross(A4).normalized()
print('EJES z:', [tuple(round(c, 2) for c in v) for v in (Z0, ZJ, Z2, Z3, A4)], 'o:', tuple(round(c, 2) for c in O4d))
MARCOS = [('0', O0, X0, Z0), ('1', O1, X1, ZJ), ('2', O2, X2, Z2), ('3', O3, X3, Z3), ('4', O4, N4, A4)]
ETIQUETAS = {'4': ('n', 'o', 'a')}
SUB = '₀₁₂₃₄'


def cilindro(p1, p2, r, material, col=notas):
    d = p2 - p1
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=d.length, vertices=24,
                                        location=(p1 + p2) / 2)
    o = bpy.context.object
    o.rotation_mode = 'QUATERNION'
    o.rotation_quaternion = d.to_track_quat('Z', 'Y')
    o.data.materials.append(material)
    mover_a(o, col)
    return o


def cono(base, punta, r, material):
    d = punta - base
    bpy.ops.mesh.primitive_cone_add(radius1=r, radius2=0, depth=d.length, vertices=24,
                                    location=(base + punta) / 2)
    o = bpy.context.object
    o.rotation_mode = 'QUATERNION'
    o.rotation_quaternion = d.to_track_quat('Z', 'Y')
    o.data.materials.append(material)
    mover_a(o, notas)


def flecha(p, v, largo, material, r=0.0016):
    v = v.normalized()
    fin = p + v * largo
    cilindro(p, fin - v * 0.009, r, material)
    cono(fin - v * 0.009, fin, r * 2.6, material)
    return fin


TEXTOS = []


def texto(s, p, material, tam=0.011, negrita=False, centro=True):
    bpy.ops.object.text_add(location=p)
    o = bpy.context.object
    o.data.body = s
    o.data.font = FONT_B if negrita else FONT
    o.data.size = tam
    if centro:
        o.data.align_x = 'CENTER'
        o.data.align_y = 'CENTER'
    o.data.materials.append(material)
    mover_a(o, notas)
    TEXTOS.append(o)


for n, O, X, Z in MARCOS:
    LARGO = 0.022 if n == '0' else 0.045
    Y = Z.cross(X).normalized()
    fx = flecha(O, X, LARGO, ROJO)
    fy = flecha(O, Y, 0.020 if n == '1' else LARGO * 0.8, VERDE)
    fz = flecha(O, Z, LARGO, AZUL)
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.003, location=O)
    s = bpy.context.object
    s.data.materials.append(NEGRO)
    mover_a(s, notas)
    ex, ey, ez = ETIQUETAS.get(n, ('x', 'y', 'z'))
    texto(ex + SUB[int(n)], fx + X * 0.010, ROJO, tam=0.013, negrita=True)
    # y1 y z0 quedan en la misma línea: sus etiquetas se corren a lados opuestos.
    py = O + Y * 0.010 + X * 0.014 if n == '1' else fy + Y * 0.010
    pz = O + Z * 0.011 - X * 0.014 if n == '0' else fz + Z * 0.012
    texto(ey + SUB[int(n)], py, VERDE, tam=0.013, negrita=True)
    texto(ez + SUB[int(n)], pz, AZUL, tam=0.013, negrita=True)

# ---------------------------------------------------------------- cotas
R_COTA = 0.0007


def cota(a, b, desplaz, etiqueta):
    """Cota entre a y b, corrida en la dirección desplaz."""
    a2, b2 = a + desplaz, b + desplaz
    d = desplaz.normalized()
    cilindro(a + d * 0.008, a2 + d * 0.006, R_COTA * 0.7, NEGRO)
    cilindro(b + d * 0.008, b2 + d * 0.006, R_COTA * 0.7, NEGRO)
    v = (b2 - a2).normalized()
    cilindro(a2 + v * 0.006, b2 - v * 0.006, R_COTA, NEGRO)
    cono(a2 + v * 0.006, a2, 0.0028, NEGRO)
    cono(b2 - v * 0.006, b2, 0.0028, NEGRO)
    texto(etiqueta, (a2 + b2) / 2 + d * 0.030, NEGRO, tam=0.012, negrita=True)


LADO = Vector((-1, 0, 0))
BASE = Vector((O0.x, O0.y, 0.0))  # mesa = plano z = 0 del URDF
cota(BASE, O0, LADO * 0.10, 'd₁ = 80')
cota(O0, O1, LADO * 0.10, 'l₂ = 47')
perp = Vector((-X2.z, 0, X2.x))      # perpendicular a hombro→codo en el plano del brazo
if perp.x > 0:
    perp = -perp
cota(O1, O2, perp * 0.10, 'l₃ = 105')
cota(O2, O3, LADO * 0.10, 'l₄ = 104')
cota(O3, O4, LADO * 0.10, 'l₅ = 115')

# ---------------------------------------------------------------- cámara y luz
cam_data = bpy.data.cameras.new('cam')
cam_data.type = 'ORTHO'
cam_data.ortho_scale = 0.50
cam = bpy.data.objects.new('cam', cam_data)
scene.collection.objects.link(cam)
centro = Vector((0.0, 0.0, 0.215))
direccion = Vector((-0.30, -1.0, 0.22)).normalized()
cam.location = centro + direccion * 1.5
cam.rotation_mode = 'QUATERNION'
cam.rotation_quaternion = (-direccion).to_track_quat('-Z', 'Y')
scene.camera = cam
for o in TEXTOS:
    o.rotation_mode = 'QUATERNION'
    o.rotation_quaternion = cam.rotation_quaternion

scene.render.engine = 'BLENDER_WORKBENCH'
scene.render.resolution_x = 1400
scene.render.resolution_y = 1700
sh = scene.display.shading
sh.light = 'STUDIO'
sh.studiolight_intensity = 1.0
sh.color_type = 'MATERIAL'
sh.show_cavity = True
sh.show_object_outline = True
sh.object_outline_color = (0.15, 0.15, 0.15)
scene.view_settings.view_transform = 'Standard'


def render(col_visible, archivo, transparente):
    for c in (modelo, notas):
        c.hide_render = c is not col_visible
    scene.render.film_transparent = transparente
    scene.render.filepath = f'{OUT}/{archivo}'
    bpy.ops.render.render(write_still=True)


scene.world = bpy.data.worlds.new('w')
scene.world.color = (1, 1, 1)
render(modelo, 'capa_modelo.png', False)
render(notas, 'capa_notas.png', True)

for n, O, X, Z in MARCOS:
    print(f'MARCO {n}: O={tuple(round(c * 1000, 1) for c in O)} x={tuple(round(c, 3) for c in X)} z={tuple(round(c, 3) for c in Z)}')

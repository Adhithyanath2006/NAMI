"""python export.py REFERENCE_PNG OUT_DIR  - rebuilds the models and previews"""
import sys, json, os, zipfile, tempfile
from PIL import Image, ImageDraw
from robot import build
from tools import *
ref, out = sys.argv[1], sys.argv[2]
os.makedirs(out+'/previews', exist_ok=True)
root = build(); tex = textures(ref)
limits, _ = sweep(root)
export_glb(root, out+'/robot_assembled.glb', tex, 0, limits)
export_glb(root, out+'/robot_exploded.glb', tex, 1, limits)
with zipfile.ZipFile(out+'/robot_modules.zip', 'w', zipfile.ZIP_DEFLATED) as z, tempfile.TemporaryDirectory() as tmp:
    for n in root.walk():
        if n.name.startswith('MOD_') and n.name != 'MOD_Pelvis':
            f = f'{tmp}/{n.name[4:]}.glb'; export_glb(root, f, tex, 0, limits, top=n); z.write(f, os.path.basename(f))
def sheet(files, path):
    ims = [Image.open(f) for f in files]; im = Image.new('RGB', (sum(i.width for i in ims), ims[0].height), 'white'); x = 0
    for i in ims: im.paste(i, (x, 0)); x += i.width
    im.save(path)
tmp = tempfile.mkdtemp(); files = []
for i, az in enumerate((0, 90, 180, -35)):
    f = f'{tmp}/{i}.png'; render(root, f, tex, az=az, el=6 if az == -35 else 0, size=(640, 880), scale=.89); files.append(f)
sheet(files, out+'/previews/assembled_views.png')
render(root, out+'/previews/exploded.png', tex, az=-32, el=14, size=(2000, 1700), explode=1)
pose = {'JNT_ShoulderRoll_L': 70, 'JNT_Elbow_L': 75, 'JNT_ShoulderPitch_L': 30, 'JNT_ShoulderPitch_R': 35, 'JNT_Elbow_R': 60,
        'JNT_NeckYaw': -25, 'JNT_HipPitch_R': 40, 'JNT_Knee_R': 70, 'JNT_AnklePitch_R': 25}
for j, v in pose.items(): assert limits[j][0] <= v <= limits[j][1], (j, v, limits[j])
render(root, out+'/previews/posed.png', tex, az=-28, el=8, size=(1000, 1100), pose=pose)
with open(out+'/joint_limits.csv', 'w') as f:
    f.write('joint,min_deg,max_deg,design_min,design_max\n')
    for n in root.walk():
        if n.joint: f.write('%s,%g,%g,%g,%g\n' % ((n.name,)+limits[n.name]+n.joint['design']))
print(sum(n.mesh is not None for n in root.walk()), 'parts', sum(n.joint is not None for n in root.walk()), 'joints',
      sum(len(n.mesh[1]) for n in root.walk() if n.mesh is not None), 'triangles')

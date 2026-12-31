# Blender: Scripting tab > Open this file (keep it beside robot_assembled.glb) > Run Script.
# Imports the model and turns each JNT_ object's stored limits into rotation constraints.
import bpy, os, math

text = getattr(bpy.context.space_data, "text", None)
folder = os.path.dirname(bpy.path.abspath(text.filepath) if text else os.path.abspath(__file__))
bpy.ops.import_scene.gltf(filepath=os.path.join(folder, "robot_assembled.glb"))

for obj in list(bpy.context.selected_objects):
    if "axis" not in obj:
        continue
    axis = list(obj["axis"])
    i = max(range(3), key=lambda k: abs(axis[k]))
    lo, hi = obj["limit_min_deg"], obj["limit_max_deg"]
    obj.empty_display_type = "SPHERE"
    obj.empty_display_size = 0.008
    if abs(axis[i]) < 0.999:          # tilted axis (wrist roll): pose with the Angle field
        obj.rotation_mode = "AXIS_ANGLE"
        obj.rotation_axis_angle = (0.0, *axis)
        continue
    if axis[i] < 0:
        lo, hi = -hi, -lo
    obj.rotation_mode = "XYZ"
    con = obj.constraints.new("LIMIT_ROTATION")
    con.owner_space = "LOCAL"
    for k, n in enumerate("xyz"):
        setattr(con, "use_limit_" + n, True)
        setattr(con, "min_" + n, math.radians(lo) if k == i else 0.0)
        setattr(con, "max_" + n, math.radians(hi) if k == i else 0.0)

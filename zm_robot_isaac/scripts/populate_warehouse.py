"""Populate the currently open Isaac Sim stage (zm_robot_warehouse.usd) with
storage racks, cargo, obstacles and AprilTags (tag36h11, IDs 0-9).

Run inside Isaac Sim (Script Editor or the Jupyter notebook integration):
    exec(open('<path>/populate_warehouse.py').read())

Everything is created under /World/WarehouseScene; re-running rebuilds it.
AprilTag textures are expected in ../usd/textures/apriltag/ (tag36_11_XXXXX.png,
480px = 10-cell tag at 40px/cell + 40px extra white margin).
"""
import math
import os
import random

import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdPhysics

ROOT = "/World/WarehouseScene"
ASSETS = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.2/Isaac"
WP = ASSETS + "/Environments/Simple_Warehouse/Props/"
TAG_DIR = "./textures/apriltag"     # relative to the USD root layer (zm_robot_isaac/usd/)
TAG_QUAD = 0.45                      # quad edge [m]; black tag edge = TAG_QUAD * 8/12 = 0.30 m
ROBOT_XY = (5.0, 7.0)                # keep this area clear
ROBOT_CLEAR = 2.5

random.seed(7)
stage = omni.usd.get_context().get_stage()
if stage.GetPrimAtPath(ROOT):
    stage.RemovePrim(ROOT)
UsdGeom.Xform.Define(stage, ROOT)
_count = {}


def _name(kind):
    _count[kind] = _count.get(kind, 0) + 1
    return f"{kind}_{_count[kind]:02d}"


def place(group, kind, url, x, y, z=0.0, yaw=0.0):
    path = f"{ROOT}/{group}/{_name(kind)}"
    xf = UsdGeom.Xform.Define(stage, path)          # placement frame
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    xf.AddRotateZOp().Set(float(yaw))
    UsdGeom.Xform.Define(stage, path + "/asset").GetPrim().GetReferences().AddReference(url)
    return xf.GetPrim()


# ---------------------------------------------------------------- floor footprint
# The warehouse is built from 10x10 m tiles /Warehouse/center_<i>_<j> covering
# x in [10i, 10i+10], y in [10j, 10j+10]; it is NOT a full rectangle.
TILES = set()
for c in stage.GetPrimAtPath("/Warehouse").GetChildren():
    if c.GetName().startswith("center_"):
        i, j = (int(v.replace("n", "-")) for v in c.GetName().split("_")[1:3])
        TILES.add((i, j))


def inside(x, y, margin=0.0):
    """True if the disc (x, y, margin) lies on the warehouse floor."""
    return all((math.floor((x + dx) / 10.0), math.floor((y + dy) / 10.0)) in TILES
               for dx in (-margin, margin) for dy in (-margin, margin))


column_boxes = []
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
for p in Usd.PrimRange(stage.GetPrimAtPath("/Warehouse")):
    if "column" in p.GetName() and p.IsA(UsdGeom.Xformable) and p.GetParent().GetParent().GetPath() == Sdf.Path("/Warehouse"):
        column_boxes.append(cache.ComputeWorldBound(p).ComputeAlignedRange())

# ---------------------------------------------------------------- storage racks
# Each row: bays of 4 m along X, 1 m deep, 3 shelf levels; boxes on shelves.
SHELF_Z = [0.15, 1.15, 2.15]         # shelf top surfaces [m]
BOXES = ["SM_CardBoxA_01", "SM_CardBoxB_01", "SM_CardBoxC_01", "SM_CardBoxD_01", "SM_CratePlastic_A_01"]
BOX_W = {"SM_CardBoxA_01": 0.7, "SM_CardBoxB_01": 0.5, "SM_CardBoxC_01": 0.5,
         "SM_CardBoxD_01": 0.38, "SM_CratePlastic_A_01": 0.62}
rack_rows = [(-18.0, 12.5, 3), (-18.0, 16.5, 3),      # block A, west hall   (x0, y, bays)
             (11.0, 23.0, 2), (11.0, 27.0, 2)]        # block B, north-east hall
reserved = []                        # (xmin, ymin, xmax, ymax) zones the scatter must avoid
rack_ends = {}                       # (row, "w"/"e") -> (x, y, yaw) for tags
for r_i, (x0, y, bays) in enumerate(rack_rows):
    x1 = x0 + 4.0 * bays
    assert inside(x0, y, 0.6) and inside(x1, y, 0.6), f"rack row {r_i} off the floor"
    reserved.append((x0 - 1.0, y - 1.5, x1 + 1.0, y + 1.5))
    for b in range(bays + 1):
        place("Racks", "frame", WP + "SM_RackFrame_03.usd", x0 + 4.0 * b, y)
    for b in range(bays):
        cx = x0 + 4.0 * b + 2.0
        for zt in SHELF_Z:
            place("Racks", "shelf", WP + "SM_RackShelf_01.usd", cx, y, zt - 0.03)
            xs = cx - 1.8            # fill shelf with cargo, leaving random gaps
            while True:
                m = random.choice(BOXES)
                w = BOX_W[m]
                if xs + w > cx + 1.85:
                    break
                if random.random() < 0.8:
                    place("Cargo", "shelfbox", WP + m + ".usd", xs + w / 2, y + random.uniform(-0.1, 0.1),
                          zt + 0.005, random.choice([0, 180]))
                xs += w + random.uniform(0.05, 0.25)
    rack_ends[(r_i, "w")] = (x0 - 0.12, y, 180.0)
    rack_ends[(r_i, "e")] = (x1 + 0.12, y, 0.0)


def pallet_zone(spots, faces_out):
    for px, py in spots:
        assert inside(px, py, 0.8), f"pallet ({px},{py}) off the floor"
        place("Pallets", "pallet", WP + "SM_PaletteA_01.usd", px, py, 0.0, random.choice([0, 180]))
        layers = random.randint(1, 3)
        for k in range(layers):
            for dx in (-0.3, 0.3):
                for dy in (-0.25, 0.25):
                    if k == layers - 1 and k > 0 and random.random() < 0.3:
                        continue
                    place("Cargo", "palletbox", WP + "SM_CardBoxB_01.usd", px + dx, py + dy, 0.21 + 0.5 * k)
        # tag flush on the north face (+Y) of the full bottom box layer
        faces_out.append((px, py + 0.535, 90.0, 0.21 + 0.25))


# ---------------------------------------------------------------- pallet zones
pallet_faces = []
pallet_zone([(12.5 + 2.2 * i, -7.5 + 2.4 * j) for i in range(3) for j in range(3)
             if random.random() > 0.15 or j == 2], pallet_faces)                # south-east hall
reserved.append((11.0, -10.0, 20.0, -0.8))
pallet_zone([(-18.0 + 2.2 * i, 23.5 + 3.0 * j) for i in range(3) for j in range(2)], [])   # north-west hall
reserved.append((-20.0, 22.0, -10.0, 30.0))

# empty pallets + KLT bins near the south-west wall
for i in range(4):
    place("Pallets", "pallet", ASSETS + "/Props/Pallet/pallet.usd", -18.0 + 1.0 * i, -8.3, 0.0, 90)
for i in range(6):
    place("Cargo", "klt", ASSETS + "/Props/KLT_Bin/small_KLT.usd", -13.0 + 0.25 * (i % 3), -8.5 + 0.35 * (i // 3), 0.07)
reserved.append((-20.0, -10.0, -12.0, -7.0))

# forklift parked in the east hall
place("Vehicles", "forklift", ASSETS + "/Props/Forklift/forklift.usd", 15.5, 13.0, 0.0, 30)
reserved.append((13.5, 10.5, 17.5, 15.5))

# ---------------------------------------------------------------- scattered obstacles


def free(x, y, r, taken):
    if not inside(x, y, r + 0.8):
        return False
    if math.hypot(x - ROBOT_XY[0], y - ROBOT_XY[1]) < ROBOT_CLEAR + r:
        return False
    if any(x0 - r < x < x1 + r and y0 - r < y < y1 + r for x0, y0, x1, y1 in reserved):
        return False
    for c in column_boxes:
        mn, mx = c.GetMin(), c.GetMax()
        if mn[0] - r - 0.5 < x < mx[0] + r + 0.5 and mn[1] - r - 0.5 < y < mx[1] + r + 0.5:
            return False
    return all(math.hypot(x - tx, y - ty) > r + tr + 0.6 for tx, ty, tr in taken)


obstacles = [("SM_BarelPlastic_A_01", 0.4), ("SM_BarelPlastic_B_01", 0.4), ("SM_BarelPlastic_C_01", 0.4),
             ("S_TrafficCone", 0.2), ("S_TrafficCone", 0.2), ("S_WetFloorSign", 0.2),
             ("SM_CratePlastic_A_01", 0.35), ("SM_CratePlastic_B_01", 0.35), ("SM_CardBoxA_01", 0.45),
             ("SM_CardBoxC_01", 0.35), ("SM_BucketPlastic_B", 0.25), ("SM_FireExtinguisher_02", 0.2)]
TAG_Z = 0.55
STAND_OFFSETS = [(3.0, 0.0), (-3.0, 0.0), (0.0, 3.2), (0.0, -3.2)]
taken = [(ROBOT_XY[0] + dx, ROBOT_XY[1] + dy, 0.3) for dx, dy in STAND_OFFSETS]
for m, r in obstacles * 3:
    for _ in range(300):
        x, y = random.uniform(-20.0, 20.0), random.uniform(-10.0, 30.0)
        if free(x, y, r, taken):
            taken.append((x, y, r))
            place("Obstacles", "obs", WP + m + ".usd", x, y, 0.0, random.uniform(0, 360))
            break

# ---------------------------------------------------------------- AprilTags (tag36h11)
mat_scope = f"{ROOT}/AprilTags/Looks"
UsdGeom.Scope.Define(stage, mat_scope)


def tag_material(tid):
    mat = UsdShade.Material.Define(stage, f"{mat_scope}/tag36_11_{tid:05d}")
    sh = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Shader"))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    st_reader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("st"))
    st_reader.CreateIdAttr("UsdPrimvarReader_float2")
    st_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tex = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Tex"))
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"{TAG_DIR}/tag36_11_{tid:05d}.png")
    tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_reader.ConnectableAPI(), "result")
    tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def add_tag(tid, x, y, z, yaw, stand=False):
    """Tag quad facing +X of its frame, rotated by yaw about Z; (x,y,z) = tag centre."""
    path = f"{ROOT}/AprilTags/tag36_11_{tid:05d}"
    xf = UsdGeom.Xform.Define(stage, path)
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    xf.AddRotateZOp().Set(float(yaw))
    h = TAG_QUAD / 2
    mesh = UsdGeom.Mesh.Define(stage, f"{path}/quad")
    mesh.CreatePointsAttr([(0.002, -h, -h), (0.002, h, -h), (0.002, h, h), (0.002, -h, h)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([(1, 0, 0)] * 4)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateDoubleSidedAttr(False)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                            UsdGeom.Tokens.vertex).Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(tag_material(tid))
    board = UsdGeom.Cube.Define(stage, f"{path}/board")  # backing plate behind the tag
    board.CreateSizeAttr(1.0)
    board.AddTranslateOp().Set(Gf.Vec3d(-0.015, 0, 0))
    board.AddScaleOp().Set(Gf.Vec3f(0.03, TAG_QUAD + 0.05, TAG_QUAD + 0.05))
    board.CreateDisplayColorAttr([(0.85, 0.85, 0.85)])
    UsdPhysics.CollisionAPI.Apply(board.GetPrim())
    if stand:  # free-standing board on a post + foot, visible to lidar too
        post = UsdGeom.Cube.Define(stage, f"{path}/post")
        post.CreateSizeAttr(1.0)
        post.AddTranslateOp().Set(Gf.Vec3d(-0.04, 0, -(z + h) / 2 - 0.0))
        post.AddScaleOp().Set(Gf.Vec3f(0.06, 0.06, z - h + 0.01))
        post.CreateDisplayColorAttr([(0.2, 0.2, 0.2)])
        foot = UsdGeom.Cube.Define(stage, f"{path}/foot")
        foot.CreateSizeAttr(1.0)
        foot.AddTranslateOp().Set(Gf.Vec3d(-0.04, 0, -z + 0.015))
        foot.AddScaleOp().Set(Gf.Vec3f(0.35, 0.35, 0.03))
        foot.CreateDisplayColorAttr([(0.2, 0.2, 0.2)])
        for c in (post, foot):
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())


tid = 0
# 0-3: free-standing boards around the robot start area, facing the robot
for dx, dy in STAND_OFFSETS:
    x, y = ROBOT_XY[0] + dx, ROBOT_XY[1] + dy
    yaw = math.degrees(math.atan2(-dy, -dx))
    add_tag(tid, x, y, TAG_Z, yaw, stand=True)
    tid += 1
# 4-7: on rack end frames, facing the aisle ends
for x, y, yaw in [rack_ends[(0, "e")], rack_ends[(1, "e")], rack_ends[(2, "w")], rack_ends[(3, "w")]]:
    add_tag(tid, x, y, TAG_Z, yaw)
    tid += 1
# 8-9: on the north faces of the two northern-most pallet stacks (south-east hall)
for x, y, yaw, z in sorted(pallet_faces, key=lambda f: -f[1])[:2]:
    add_tag(tid, x, y, z, yaw)
    tid += 1

n = {g.GetName(): len(g.GetChildren()) for g in stage.GetPrimAtPath(ROOT).GetChildren()}
print("WarehouseScene built:", n)

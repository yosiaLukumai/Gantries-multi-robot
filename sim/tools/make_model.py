#!/usr/bin/env python3
"""Generate models/gantry/model.sdf from sim/config.yaml: a circular rail with
N independent robots and one elevated overhead camera above the ring centre
(see the concept in the main README.md).

Every robot (carriage) is its own link on its own revolute joint about the
ring's vertical axis, with its own velocity controller:
  - speed command   /gantry/carriage_<i>/cmd_vel   (gz.msgs.Double, rad/s, + = counter-clockwise from above)
  - joint states    /world/<world>/model/gantry/joint_state
  - overhead camera /overhead/camera               (gz.msgs.Image, looks straight down, image top = +Y)

Robots are labelled A, B, C, ... = carriage_1, carriage_2, carriage_3, ...

Usage: python3 make_model.py [--config path/to/config.yaml]   (run_sim.sh calls this for you)
"""
import argparse
import colorsys
import json
import math
import struct
from pathlib import Path

import yaml

SIM = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser()
ap.add_argument("--config", type=Path, default=SIM / "config.yaml")
args = ap.parse_args()
cfg = yaml.safe_load(args.config.read_text())

N = int(cfg["robots"]["count"])
START_DEG = float(cfg["robots"].get("first_angle_deg", 180))
H = float(cfg["gantry"]["rail_height"])
UP = cfg["gantry"].get("orientation", "up") == "up"
cam = cfg["camera"]
if N < 1:
    raise SystemExit("robots.count must be at least 1")

model_dir = SIM / "models" / "gantry"
geo = json.loads((model_dir / "geometry.json").read_text())

# CAD is modelled hanging (carriage below the rail, z down). For "up" every mesh is
# rolled 180 deg about X inside its link, so link frames stay upright and joint
# speeds keep the same sign (+ = counter-clockwise seen from above).
FLIP = math.pi if UP else 0.0
S = -1.0 if UP else 1.0  # z sign for anything placed in CAD coordinates

(cx0, cy0, cz0), (cx1, cy1, cz1) = geo["carriage_bbox"]
rail_bot = geo["rail_bbox"][0][2]


# ---- ring radius -----------------------------------------------------------
# The CAD rail is two flat bands (inner + outer) and each robot spans both. The
# "ring radius" is the circle midway between the bands, which is where the robot
# centres travel. A different radius = the same CAD rail with every vertex moved
# radially by the same amount, so the band profile and the gap (and therefore
# the robot fit) stay exactly as designed.
def read_stl(path):
    data = path.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    return data, n


def stl_radius_range(path):
    data, n = read_stl(path)
    rs = [math.hypot(*struct.unpack("<2f", data[84 + i * 50 + 12 + 12 * k: 84 + i * 50 + 20 + 12 * k]))
          for i in range(n) for k in range(3)]
    return min(rs), max(rs)


def write_shifted_rail(src, dst, dr):
    data, n = read_stl(src)
    out = bytearray(data[:84])
    for i in range(n):
        o = 84 + i * 50
        tri = list(struct.unpack("<12f", data[o:o + 48]))
        for k in range(3):  # vertices; the normal (first 3 floats) barely changes, keep it
            x, y, z = tri[3 + 3 * k: 6 + 3 * k]
            r = math.hypot(x, y)
            s = (r + dr) / r
            tri[3 + 3 * k], tri[4 + 3 * k] = x * s, y * s
        out += struct.pack("<12f", *tri) + data[o + 48:o + 50]
    dst.write_bytes(bytes(out))


RAIL_CAD = model_dir / "meshes" / "rail.stl"
r_min, r_max = stl_radius_range(RAIL_CAD)
R0 = (r_min + r_max) / 2                       # CAD ring radius (~0.425 m)
R = float(cfg["gantry"].get("ring_radius") or R0)
DR = R - R0                                    # how far everything moves outward
R_MIN = R0 - (cx0 - 0.05)                      # keep 5 cm clear of the centre
if R < R_MIN:
    raise SystemExit(f"gantry.ring_radius must be at least {R_MIN:.2f} m")
if abs(DR) < 1e-4:
    rail_uri = "model://gantry/meshes/rail.stl"
else:
    write_shifted_rail(RAIL_CAD, model_dir / "meshes" / "rail_resized.stl", DR)
    rail_uri = "model://gantry/meshes/rail_resized.stl"

ring_r = geo["rail_ring_outer_radii"]  # [inner ring outer edge, outer ring outer edge]
r_outer_mid = ring_r[1] - 0.021 + DR   # middle of the outer ring band
r_inner_mid = ring_r[0] - 0.021 + DR   # middle of the inner ring band
cx0, cx1 = cx0 + DR, cx1 + DR          # robots move outward with the rail

# ---- robot colours (sketch: A green, B purple, C pink) ---------------------
# Taken from robots.colours in config.yaml (names or [r, g, b]). Robots beyond the
# list get a generated hue as far as possible from the hues already used, so every
# robot stays distinguishable for colour-based vision.
NAMED = {
    "green": (0.55, 0.92, 0.70), "purple": (0.40, 0.30, 0.85), "pink": (1.00, 0.72, 0.84),
    "orange": (1.00, 0.65, 0.15), "blue": (0.25, 0.70, 0.95), "yellow": (0.95, 0.90, 0.25),
    "red": (0.95, 0.20, 0.20), "cyan": (0.20, 0.90, 0.90), "white": (0.95, 0.95, 0.95),
}


def parse_colour(c, i):
    if isinstance(c, str):
        if c.lower() not in NAMED:
            raise SystemExit(f"robots.colours[{i}]: unknown colour '{c}'. Use one of {', '.join(NAMED)} or [r, g, b]")
        return NAMED[c.lower()]
    if isinstance(c, (list, tuple)) and len(c) == 3 and all(0 <= float(v) <= 1 for v in c):
        return tuple(float(v) for v in c)
    raise SystemExit(f"robots.colours[{i}]: {c!r} is not a colour name or [r, g, b] with values 0-1")


def hue_deg(rgb):
    return colorsys.rgb_to_hsv(*rgb)[0] * 360


def hue_dist(a, b):
    d = abs(a - b) % 360
    return min(d, 360 - d)


COLOURS = [parse_colour(c, i) for i, c in enumerate(cfg["robots"].get("colours") or list(NAMED)[:6])][:N]
while len(COLOURS) < N:  # fill the biggest gap on the hue wheel
    used = [hue_deg(c) for c in COLOURS if colorsys.rgb_to_hsv(*c)[1] > 0.15]
    best = max(range(0, 360, 5), key=lambda h: min((hue_dist(h, u) for u in used), default=360))
    COLOURS.append(colorsys.hsv_to_rgb(best / 360, 0.75, 0.95))
STEEL = "<ambient>0.15 0.18 0.22 1</ambient><diffuse>0.2 0.24 0.3 1</diffuse><specular>0.4 0.4 0.4 1</specular>"


def material(rgb):
    r, g, b = rgb
    return (f"<ambient>{r * 0.8:.3f} {g * 0.8:.3f} {b * 0.8:.3f} 1</ambient>"
            f"<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse><specular>0.3 0.3 0.3 1</specular>")


# ---- carriage inertia (box approximation) -------------------------------
MASS = 3.0
dx, dy, dz = cx1 - cx0, cy1 - cy0, cz1 - cz0
ixx = MASS * (dy**2 + dz**2) / 12
iyy = MASS * (dx**2 + dz**2) / 12
izz = MASS * (dx**2 + dy**2) / 12
com = ((cx0 + cx1) / 2, 0.0, S * (cz0 + cz1) / 2)

# ---- rail supports: legs from the floor (up) or a frame hanging it (down) ---
supports = ""
LEG_ANGLES = [math.radians(a) for a in (0, 90, 180, 270)]
if UP:
    # legs end at the rail's underside; the robots ride above, so they never cross a leg
    leg_top = -abs(rail_bot)
    leg_len = H + leg_top
    for k, r in enumerate((r_outer_mid, r_inner_mid)):
        for j, a in enumerate(LEG_ANGLES):
            x, y = r * math.cos(a + math.pi / 4), r * math.sin(a + math.pi / 4)
            supports += f"""
      <visual name="leg_{k}_{j}"><pose>{x:.4f} {y:.4f} {leg_top - leg_len / 2:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>0.015</radius><length>{leg_len:.4f}</length></cylinder></geometry><material>{STEEL}</material></visual>
      <visual name="foot_{k}_{j}"><pose>{x:.4f} {y:.4f} {-H + 0.005:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>0.04</radius><length>0.01</length></cylinder></geometry><material>{STEEL}</material></visual>"""


# ---- robots (carriages) ---------------------------------------------------
def label(i):
    return chr(ord("A") + i - 1) if i <= 26 else str(i)


def carriage(i, yaw):
    n = f"carriage_{i}"
    rgb = COLOURS[i - 1]
    return f"""
    <!-- robot {label(i)} -->
    <link name="{n}">
      <pose>0 0 {H:.4f} 0 0 {yaw:.6f}</pose>
      <inertial>
        <pose>{com[0]:.4f} {com[1]:.4f} {com[2]:.4f} 0 0 0</pose>
        <mass>{MASS}</mass>
        <inertia><ixx>{ixx:.5f}</ixx><iyy>{iyy:.5f}</iyy><izz>{izz:.5f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="body">
        <pose>{DR:.4f} 0 0 {FLIP:.6f} 0 0</pose>
        <geometry><mesh><uri>model://gantry/meshes/carriage.stl</uri></mesh></geometry>
        <material>{material(rgb)}</material>
      </visual>
      <collision name="body_col">
        <pose>{com[0]:.4f} 0 {com[2]:.4f} 0 0 0</pose>
        <geometry><box><size>{dx:.4f} {dy:.4f} {dz:.4f}</size></box></geometry>
      </collision>
    </link>
    <joint name="{n}_joint" type="revolute">
      <parent>rail</parent>
      <child>{n}</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.5</damping></dynamics>
      </axis>
    </joint>
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>{n}_joint</joint_name>
      <topic>/gantry/{n}/cmd_vel</topic>
      <initial_velocity>0</initial_velocity>
    </plugin>"""


# robots evenly spaced, A at first_angle_deg, the rest following clockwise (seen from above)
carriages = "".join(carriage(i + 1, math.radians(START_DEG - 360.0 * i / N)) for i in range(N))
names = "".join(f"\n      <joint_name>carriage_{i + 1}_joint</joint_name>" for i in range(N))

# ---- elevated overhead camera above the ring centre ---------------------
CAM_Z = H + float(cam["height_above_rail"])
overhead = f"""
    <link name="overhead_camera">
      <pose>0 0 {CAM_Z:.4f} 0 0 0</pose>
      <inertial><mass>0.5</mass><inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <visual name="housing">
        <geometry><cylinder><radius>0.09</radius><length>0.06</length></cylinder></geometry>
        <material><ambient>0 0.6 0.3 1</ambient><diffuse>0 0.75 0.37 1</diffuse><specular>0.2 0.2 0.2 1</specular></material>
      </visual>
      <visual name="lens">
        <pose>0 0 -0.035 0 0 0</pose>
        <geometry><cylinder><radius>0.03</radius><length>0.01</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="camera" type="camera">
        <!-- pitch down, yaw 90 deg so the image top points along +Y -->
        <pose>0 0 -0.045 0 1.5708 1.5708</pose>
        <always_on>true</always_on>
        <update_rate>{int(cam["fps"])}</update_rate>
        <visualize>false</visualize>
        <topic>/overhead/camera</topic>
        <camera>
          <horizontal_fov>{math.radians(float(cam["fov_deg"])):.4f}</horizontal_fov>
          <image><width>{int(cam["width"])}</width><height>{int(cam["height"])}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>{CAM_Z + 1:.1f}</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="overhead_camera_to_world" type="fixed">
      <parent>world</parent>
      <child>overhead_camera</child>
    </joint>"""

# ---- sanity checks: does everything fit? ---------------------------------
warnings = []
# robots crowding each other: arc between robot centres vs robot width
gap = 2 * math.pi * R / N - dy
if gap < 0.02:
    warnings.append(f"{N} robots on a {R:.2f} m ring are too close (gap {gap * 100:.0f} cm): "
                    f"they will overlap. Use fewer robots or ring_radius >= {N * (dy + 0.02) / (2 * math.pi):.2f}")
# camera view: the outer edge of the robots must stay inside the image
top = abs(cz0) if UP else abs(cz1)                        # robot top above the rail centre
dist = float(cam["height_above_rail"]) - top              # camera to robot tops
half_view = dist * math.tan(math.radians(float(cam["fov_deg"])) / 2) * min(1.0, int(cam["height"]) / int(cam["width"]))
if cx1 > 0.95 * half_view:
    need = cx1 / 0.95 / math.tan(math.radians(float(cam["fov_deg"])) / 2) + top
    warnings.append(f"robots leave the overhead camera view at ring_radius {R:.2f} m: "
                    f"set camera.height_above_rail >= {need:.2f} (or widen fov_deg)")

# colours the vision node could confuse (similar hue, or both near-grey)
for a in range(N):
    for b in range(a + 1, N):
        ca, cb = colorsys.rgb_to_hsv(*COLOURS[a]), colorsys.rgb_to_hsv(*COLOURS[b])
        grey_a, grey_b = ca[1] < 0.15, cb[1] < 0.15
        if (grey_a and grey_b) or (not grey_a and not grey_b and hue_dist(ca[0] * 360, cb[0] * 360) < 15):
            warnings.append(f"robots {label(a + 1)} and {label(b + 1)} have very similar colours: "
                            f"the vision node may mix them up. Change robots.colours in config.yaml")

# robot list for other tools (vision node, controller): same labels, links and colours as the model
(model_dir / "robots.json").write_text(json.dumps({
    "generated_by": "tools/make_model.py from config.yaml (do not edit)",
    "ring_radius": round(R, 4),
    "robots": [{"label": label(i + 1), "link": f"carriage_{i + 1}", "joint": f"carriage_{i + 1}_joint",
                "cmd_topic": f"/gantry/carriage_{i + 1}/cmd_vel",
                "start_angle_deg": round((START_DEG - 360 * i / N) % 360, 3),  # A, B, C, ... placed clockwise
                "rgb": [round(v, 3) for v in COLOURS[i]], "hue_deg": round(hue_deg(COLOURS[i]), 1)}
               for i in range(N)],
}, indent=2) + "\n")

summary = (f"{N} robots ({', '.join(label(i + 1) for i in range(N))}) {360 / N:g} deg apart, "
           f"orientation {'up' if UP else 'down'}, ring radius {R:.3f} m, rail at {H} m, overhead camera at {CAM_Z:.2f} m")
sdf = f"""<?xml version="1.0"?>
<!-- GENERATED by tools/make_model.py from config.yaml: {summary}.
     Edit config.yaml (or the script), not this file. -->
<sdf version="1.9">
  <model name="gantry">
    <link name="rail">
      <pose>0 0 {H:.4f} 0 0 0</pose>
      <inertial><mass>50</mass><inertia><ixx>5</ixx><iyy>5</iyy><izz>10</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <visual name="rail">
        <pose>0 0 0 {FLIP:.6f} 0 0</pose>
        <geometry><mesh><uri>{rail_uri}</uri></mesh></geometry>
        <material><ambient>0.55 0.57 0.6 1</ambient><diffuse>0.7 0.72 0.75 1</diffuse><specular>0.8 0.8 0.8 1</specular></material>
      </visual>{supports}
    </link>
    <joint name="rail_to_world" type="fixed">
      <parent>world</parent>
      <child>rail</child>
    </joint>
{carriages}
{overhead}
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">{names}
    </plugin>
  </model>
</sdf>
"""
(model_dir / "model.sdf").write_text(sdf)
print(f"model.sdf: {summary}")
for w in warnings:
    print(f"WARNING: {w}")

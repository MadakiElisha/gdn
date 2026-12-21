#!/usr/bin/env python3
"""The Arsenio's Gazebo model, from our STL (roadmap R3.7b).

    /usr/bin/python3 tools/make_arsenio.py --stl ~/Downloads/Arsenio.stl              # measure, print
    /usr/bin/python3 tools/make_arsenio.py --stl ~/Downloads/Arsenio.stl --write-mesh # and the mesh

The Arsenio is our tandem-wing quadplane: four lift motors at the ends of four pods,
a pusher at the tail, a low front wing and a high rear wing. The STL (Arsenio.stl,
1 million triangles, millimetres) is the airframe only: no motors, propellers or hinge
lines. Its axes: x along the span, y from the nose (0) to the tail (1.89 m), z up.

This tool
  - measures what the model needs from the STL: each wing's area, span, mean chord
    and quarter-chord line; the fins' side area; the belly under the centre of gravity;
    the landing gear's three feet;
  - adds up a mass model (the parts below, 38 kg) for the centre of gravity's height
    check and the inertia;
  - with --write-mesh, writes sim/models/arsenio_gdn/meshes/arsenio.stl: reduced to
    about 50 000 triangles (VTK's quadric decimation), in metres, in the model's
    base_link frame (x forward, y left, z up, origin at the centre of gravity).

sim/models/arsenio_gdn/model.sdf takes its numbers from this output (they're copied
there, with the reasons; tools/check_vehicles.py checks the model against PX4's airframe,
sim/airframes/4901_gz_arsenio). Rerun it if the STL or the design numbers below change.

Assumed, not measured (agreed in R3.7b; replace when the real aircraft is weighed):
  - mass 38 kg (the maximum take-off weight), centre of gravity CG_Y_M behind the
    nose, just ahead of the two wings' neutral point, and CG_Z_M up;
  - lift motors at the outer ends of the pods (the front pods' noses, the rear pods'
    tails), propellers above the pods; the pusher behind the tail;
  - the parts' masses in PARTS.
Needs numpy and, for --write-mesh, VTK (python3-vtk9; /usr/bin/python3 has it).
"""
import argparse
import hashlib
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MESH = ROOT / "sim/models/arsenio_gdn/meshes/arsenio.stl"
SDF = ROOT / "sim/models/arsenio_gdn/model.sdf"

MASS_KG = 38.0
CG_Y_M = 0.88            # behind the nose (STL y)
CG_Z_M = 0.02            # STL z
TARGET_TRIANGLES = 50000

# Where things are, in the STL's frame (m): x span, y from the nose, z up.
ROTORS = {               # lift motors: outer ends of the pods, props above them
    "front_left": (0.63, 0.06, 0.03), "front_right": (-0.63, 0.06, 0.03),
    "rear_left": (0.63, 1.79, 0.14), "rear_right": (-0.63, 1.79, 0.14),
}
PUSHER = (0.0, 1.92, 0.03)
WINGS = {"front": (0.20, 0.47), "rear": (1.27, 1.60)}      # STL y window of each wing
PODS_X = (0.54, 0.72)                                      # |x| band the pods cover
FUSELAGE_HALF_W = 0.25

# The mass model: (name, kg, shape, centre (STL x, y, z), size). Shapes: point; bar
# (uniform along x, size = span); box (size = dx, dy, dz in the STL's axes). The
# fuselage's mass (structure, fuel, battery, avionics, payload) is what's left, placed
# to put the centre of gravity at (0, CG_Y_M, CG_Z_M).
PARTS = [
    ("lift motors, props, ESCs", 4 * 1.2, "rotors", None, None),
    ("pusher engine and prop", 3.0, "point", PUSHER, None),
    ("front wing", 2.2, "bar", (0.0, 0.33, -0.06), 2.84),
    ("rear wing", 3.2, "bar", (0.0, 1.43, 0.07), 3.76),
    ("pods", 4 * 0.4, "pods", None, None),
    ("fins and tail", 0.6, "point", (0.0, 1.73, 0.12), None),
    ("front landing legs", 0.6, "point", (0.0, 0.29, -0.22), None),
    ("rear foot (ventral fin)", 0.4, "point", (0.0, 1.62, -0.22), None),
]
FUSELAGE_BOX = (0.30, 1.20, 0.25)      # dx, dy, dz of the remaining mass

# Aerodynamics, one Gazebo LiftDrag per wing half and per fin. LiftDrag's lift is
# cla * (a0 + angle of attack) up to the stall, its drag cda * |alpha|: no drag at zero
# lift and none from the fuselage, so cda carries the whole aircraft's drag at a
# lift-to-drag ratio of LIFT_TO_DRAG. Lift slopes from the aspect ratio, 2 pi AR / (AR + 2).
LIFT_TO_DRAG = 12.0
CL_MAX = {"front": 1.40, "rear": 1.45}     # the front wing stalls first, so the nose drops
TRIM_MS = 30.0                             # a0: both wings trimmed with the fuselage level here
SURFACE_DEG = 25.0                         # control surface travel either way (PX4 SIM_GZ_SV_MINA/MAXA)
SURFACE_CL_PER_RAD = {"front": 1.6, "rear": 1.8}   # lift coefficient per radian of flap
FIN_CLA = 2.0                              # low aspect ratio fins
PITOT_XYZ = (0.84, 0.0, 0.025)             # the pitot at the fuselage's nose (body FLU, m)
AIR_DENSITY = 1.2041                       # LiftDrag's, fixed (sea level, 20 C)
# Motors (Gazebo's MulticopterMotorModel: thrust = motorConstant * omega^2).
LIFT_MAX_N, LIFT_MAX_RADS = 176.5, 600.0   # 18 kgf each (thrust to weight 1.9), 5730 rpm: a 22 inch prop
PUSHER_MAX_N, PUSHER_MAX_RADS = 160.0, 750.0   # the engine's static thrust with its wooden prop
LIFT_KM, PUSHER_KM = 0.05, 0.02            # yaw (roll for the pusher) torque per newton of thrust


def read_stl(path):
    raw = Path(path).read_bytes()
    n = int(np.frombuffer(raw[80:84], "<u4")[0])
    if 84 + 50 * n != len(raw):
        sys.exit(f"make_arsenio: {path} isn't a binary STL ({n} triangles, {len(raw)} bytes)")
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    v = np.frombuffer(raw[84:], dt)["v"].astype(np.float64) / 1000.0     # mm -> m
    return v, hashlib.sha256(raw).hexdigest()


def to_model(p):
    """STL (x span, y aft, z up) -> base_link (x forward, y left, z up), origin at the CG.
    A rotation (no mirror): x_model = CG_Y - y, y_model = x, z_model = z - CG_Z."""
    p = np.asarray(p, float)
    return np.stack([CG_Y_M - p[..., 1], p[..., 0], p[..., 2] - CG_Z_M], -1)


def planform(c, a, y0, y1, dx=0.02):
    """A wing from the triangles' centroids c (N, 3) in the STL y window [y0, y1]:
    chord per |x| strip (leading edge min y, trailing edge max y), outside the fuselage;
    the pods' strips take their neighbours' chord. Returns a dict for the whole wing."""
    x, y, z = c.T
    w = (y >= y0) & (y <= y1)
    edges = np.arange(FUSELAGE_HALF_W, np.abs(x[w]).max() + dx, dx)
    xs, le, te, zz = [], [], [], []
    for e0 in edges[:-1]:
        m = w & (np.abs(x) >= e0) & (np.abs(x) < e0 + dx)
        if m.sum() < 10:
            continue
        xs.append(e0 + dx / 2)
        pod = PODS_X[0] <= e0 + dx / 2 <= PODS_X[1]
        le.append(np.nan if pod else y[m].min())
        te.append(np.nan if pod else y[m].max())
        zz.append(np.median(z[m]))
    xs, le, te = np.array(xs), np.array(le), np.array(te)
    ok = np.isfinite(le)
    le = np.interp(xs, xs[ok], le[ok])
    te = np.interp(xs, xs[ok], te[ok])
    chord = te - le
    half_span = float(xs[-1] + dx / 2)
    # the root under the fuselage: the first strip's chord and position
    xs = np.concatenate([[FUSELAGE_HALF_W / 2], xs])
    width = np.concatenate([[FUSELAGE_HALF_W], np.full(len(chord), dx)])
    chord = np.concatenate([[chord[0]], chord])
    le = np.concatenate([[le[0]], le])
    half_area = float((chord * width).sum())
    mac = float((chord ** 2 * width).sum() / half_area)
    y_qc = float(((le + chord / 4) * chord * width).sum() / half_area)    # area-weighted quarter chord
    x_bar = float((xs * chord * width).sum() / half_area)                 # spanwise centroid of a half
    return {"span": 2 * half_span, "area": 2 * half_area, "mac": mac, "aspect": (2 * half_span) ** 2 / (2 * half_area),
            "y_qc": y_qc, "x_bar": x_bar, "z": float(np.median(zz)), "root_chord": float(chord[1]),
            "tip_chord": float(chord[-1])}


def fins(c, a):
    """The fins above and below the tail: thin (|x| < 3 cm), behind y 1.4 m, above the
    fuselage (z > 0.15) or below it (z < -0.12). Side area = half their surface."""
    x, y, z = c.T
    out = {}
    for name, m in (("dorsal", (np.abs(x) < 0.03) & (y > 1.4) & (z > 0.15)),
                    ("ventral", (np.abs(x) < 0.03) & (y > 1.4) & (z < -0.12))):
        area = float(a[m].sum() / 2)
        out[name] = {"area": area, "y": float((y[m] * a[m]).sum() / a[m].sum()),
                     "z": float((z[m] * a[m]).sum() / a[m].sum())}
    return out


def mass_model():
    """Centre of gravity and inertia about it (base_link axes), from PARTS plus the
    fuselage box placed to put the CG where it's assumed."""
    pts = []          # (kg, centre STL, own inertia in STL axes (diag xx, yy, zz))
    for name, kg, shape, ctr, size in PARTS:
        if shape == "rotors":
            pts += [(kg / 4, np.array(p), np.zeros(3)) for p in ROTORS.values()]
        elif shape == "pods":
            pts += [(kg / 4, np.array(p), np.zeros(3)) for p in
                    ((0.63, 0.20, -0.09), (-0.63, 0.20, -0.09), (0.63, 1.58, 0.06), (-0.63, 1.58, 0.06))]
        elif shape == "bar":
            pts.append((kg, np.array(ctr), np.array([0.0, kg * size ** 2 / 12, kg * size ** 2 / 12])))
        else:
            pts.append((kg, np.array(ctr), np.zeros(3)))
    m_rest = MASS_KG - sum(p[0] for p in pts)
    if m_rest <= 0:
        sys.exit("make_arsenio: the parts weigh more than the aircraft")
    target = np.array([0.0, CG_Y_M, CG_Z_M])
    s = sum(p[0] * p[1] for p in pts)
    box_c = (MASS_KG * target - s) / m_rest
    dx, dy, dz = FUSELAGE_BOX
    pts.append((m_rest, box_c, m_rest / 12 * np.array([dy ** 2 + dz ** 2, dx ** 2 + dz ** 2, dx ** 2 + dy ** 2])))
    inertia = np.zeros((3, 3))
    for kg, ctr, own in pts:
        r = ctr - target
        inertia += np.diag(own) + kg * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    # STL axes (x span, y aft, z up) -> base_link (x fwd = -y, y left = x, z up)
    P = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)
    return m_rest, box_c, P @ inertia @ P.T


def write_mesh(stl, out):
    import vtk
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(stl))
    reader.MergingOn()
    tri = vtk.vtkTriangleFilter()
    tri.SetInputConnection(reader.GetOutputPort())
    tri.Update()
    n0 = tri.GetOutput().GetNumberOfCells()
    dec = vtk.vtkQuadricDecimation()
    dec.SetInputConnection(tri.GetOutputPort())
    dec.SetTargetReduction(max(0.0, 1.0 - TARGET_TRIANGLES / n0))
    dec.VolumePreservationOn()
    m = vtk.vtkMatrix4x4()
    rows = [[0, -0.001, 0, CG_Y_M], [0.001, 0, 0, 0], [0, 0, 0.001, -CG_Z_M], [0, 0, 0, 1]]
    for i in range(4):
        for j in range(4):
            m.SetElement(i, j, rows[i][j])
    t = vtk.vtkTransform()
    t.SetMatrix(m)
    tf = vtk.vtkTransformPolyDataFilter()
    tf.SetInputConnection(dec.GetOutputPort())
    tf.SetTransform(t)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".tmp.stl")
    w = vtk.vtkSTLWriter()
    w.SetInputConnection(tf.GetOutputPort())
    w.SetFileName(str(tmp))
    w.SetFileTypeToBinary()
    w.Write()
    n1 = tf.GetOutput().GetNumberOfCells()
    tmp.replace(out)
    return n0, n1


# The magnetometer is gdn_magnetometer, for GDN only (sim_run.sh bridges it; Vehicle.mag_sensor).
# PX4's bridge reads one named magnetometer_sensor as (-y, -x, z), right level but wrong banked:
# in the Arsenio's long circles its heading estimate drifted up to 27 degrees (TEST-055). So PX4
# uses its own simulated one instead (SENS_EN_MAGSIM, from the true attitude and the WMM).
PX4_SENSORS = """      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on>
        <update_rate>250</update_rate>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.0003394</stddev><dynamic_bias_stddev>3.8785e-05</dynamic_bias_stddev><dynamic_bias_correlation_time>1000</dynamic_bias_correlation_time></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.0003394</stddev><dynamic_bias_stddev>3.8785e-05</dynamic_bias_stddev><dynamic_bias_correlation_time>1000</dynamic_bias_correlation_time></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.0003394</stddev><dynamic_bias_stddev>3.8785e-05</dynamic_bias_stddev><dynamic_bias_correlation_time>1000</dynamic_bias_correlation_time></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.004</stddev><dynamic_bias_stddev>0.006</dynamic_bias_stddev><dynamic_bias_correlation_time>300</dynamic_bias_correlation_time></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.004</stddev><dynamic_bias_stddev>0.006</dynamic_bias_stddev><dynamic_bias_correlation_time>300</dynamic_bias_correlation_time></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.004</stddev><dynamic_bias_stddev>0.006</dynamic_bias_stddev><dynamic_bias_correlation_time>300</dynamic_bias_correlation_time></noise></z>
          </linear_acceleration>
        </imu>
      </sensor>
      <sensor name="air_pressure_sensor" type="air_pressure">
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <air_pressure><pressure><noise type="gaussian"><mean>0</mean><stddev>0.01</stddev></noise></pressure></air_pressure>
      </sensor>
      <sensor name="gdn_magnetometer" type="magnetometer">
        <always_on>1</always_on>
        <update_rate>100</update_rate>
        <magnetometer>
          <x><noise type="gaussian"><stddev>0.0001</stddev></noise></x>
          <y><noise type="gaussian"><stddev>0.0001</stddev></noise></y>
          <z><noise type="gaussian"><stddev>0.0001</stddev></noise></z>
        </magnetometer>
      </sensor>
      <sensor name="navsat_sensor" type="navsat">
        <always_on>1</always_on>
        <update_rate>30</update_rate>
      </sensor>"""

CONTACT = ("<surface><contact><ode><kp>100000</kp><kd>1.0</kd><max_vel>0.1</max_vel><min_depth>0.001</min_depth></ode>"
           "</contact><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>")

# PX4's motor numbering (its airframe's CA_ROTORn): the standard VTOL's quad X order, then the pusher.
MOTOR_ORDER = (("front_right", "ccw"), ("rear_left", "ccw"), ("front_left", "cw"), ("rear_right", "cw"))
# PX4's servos (CA_SV_CSn, Gazebo topic servo_n): front ailerons, rear elevons (agreed default).
SERVO_ORDER = (("front", "left"), ("front", "right"), ("rear", "left"), ("rear", "right"))


def _f(x):
    return f"{x:.4f}".rstrip("0").rstrip(".") if abs(x) >= 1e-4 or x == 0 else f"{x:.3e}"


def _xyz(p):
    return " ".join(_f(float(v)) for v in p)


def model_sdf(G):
    """The model, from the measurements and the design numbers above."""
    W, I = G["wings"], G["inertia"]
    m_rotor = 0.05
    m_base = MASS_KG - 5 * m_rotor
    out = []
    o = out.append
    o('<?xml version="1.0" encoding="UTF-8"?>')
    o("<!--")
    o("  DO NOT EDIT: written by tools/make_arsenio.py --write-model (roadmap R3.7b), from the")
    o(f"  Arsenio's STL (sha256 {G['sha256'][:16]}...) and the design numbers in the tool.")
    o("")
    o("  The Arsenio: our tandem-wing quadplane, 38 kg. An approximate flight model, not a")
    o("  validated one: masses, centre of gravity, motors and aerodynamics are assumed (see the")
    o("  tool). base_link is at the centre of gravity, x forward, y left, z up.")
    o("  - Visual: the airframe's STL reduced to about 50 000 triangles (meshes/arsenio.stl).")
    o("  - Contacts: the two front feet and the ventral fin's bottom (the rear foot), plus a")
    o("    box around the fuselage.")
    o("  - Lift motors 0 to 3 at the outer ends of the four pods, quad X order (PX4's airframe")
    o("    sim/airframes/4901_gz_arsenio has the same positions); the pusher, motor 4, behind the tail.")
    o(f"    {LIFT_MAX_N:g} N each at {LIFT_MAX_RADS:g} rad/s; the pusher {PUSHER_MAX_N:g} N at {PUSHER_MAX_RADS:g} rad/s.")
    o("  - Lift and drag: Gazebo's LiftDrag on each wing half and on each fin. The front wing")
    o("    carries ailerons (servo_0, servo_1), the rear one elevons (servo_2, servo_3); no")
    o(f"    rudder. Surfaces move {SURFACE_DEG:g} degrees either way.")
    o("  - GDN's payload (model://gdn_payload) on the belly under the centre of gravity, fixed")
    o("    to base_link; it publishes the truth (gdn/truth_odom).")
    o("  - PX4's sensors (IMU, barometer, GNSS) at base_link, as on PX4's models, and a pitot")
    o("    (Gazebo's airspeed sensor) on airspeed_link at the nose. The magnetometer there is")
    o("    gdn_magnetometer, for GDN; PX4 simulates its own (SENS_EN_MAGSIM).")
    o("-->")
    o('<sdf version="1.9">')
    o('  <model name="arsenio_gdn">')
    o(f"    <pose>0 0 {_f(-G['feet']['rear']['p'][2] + 0.02)} 0 0 0</pose>")
    o('    <link name="base_link">')
    o("      <inertial>")
    o(f"        <mass>{_f(m_base)}</mass>")
    o(f"        <inertia><ixx>{_f(I[0, 0])}</ixx><ixy>0</ixy><ixz>{_f(I[0, 2])}</ixz>"
      f"<iyy>{_f(I[1, 1])}</iyy><iyz>0</iyz><izz>{_f(I[2, 2])}</izz></inertia>")
    o("      </inertial>")
    o('      <visual name="airframe">')
    o("        <geometry><mesh><uri>model://arsenio_gdn/meshes/arsenio.stl</uri></mesh></geometry>")
    o("        <material><ambient>0.80 0.80 0.78 1</ambient><diffuse>0.85 0.85 0.83 1</diffuse>"
      "<specular>0.3 0.3 0.3 1</specular></material>")
    o("      </visual>")
    for k in ("front_left", "front_right"):
        f = G["feet"][k]["p"]
        o(f'      <collision name="foot_{k}"><pose>{_xyz((f[0], f[1], f[2] + 0.02))} 0 0 0</pose>'
          f"<geometry><sphere><radius>0.02</radius></sphere></geometry>{CONTACT}</collision>")
    f, ln = G["feet"]["rear"]["p"], G["feet"]["rear"]["len"]
    o(f'      <collision name="foot_rear"><pose>{_xyz((f[0], 0.0, f[2] + 0.01))} 0 0 0</pose>'
      f"<geometry><box><size>{_f(ln)} 0.02 0.02</size></box></geometry>{CONTACT}</collision>")
    o('      <collision name="fuselage"><pose>-0.06 0 0.025 0 0 0</pose>'
      f"<geometry><box><size>1.8 0.3 0.28</size></box></geometry>{CONTACT}</collision>")
    for k, _ in MOTOR_ORDER:
        p = G["rotors"][k]
        o(f'      <visual name="motor_{k}"><pose>{_xyz((p[0], p[1], p[2] - 0.035))} 0 0 0</pose>'
          "<geometry><cylinder><radius>0.045</radius><length>0.06</length></cylinder></geometry>"
          "<material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material></visual>")
    o(PX4_SENSORS)
    o("    </link>")

    def rotor(name, p, rpy, radius, colour):
        r2 = radius * radius
        o(f'    <link name="{name}">')
        o(f"      <pose>{_xyz(p)} {rpy}</pose>")
        o(f"      <inertial><mass>{m_rotor}</mass><inertia><ixx>{_f(m_rotor * r2 / 4)}</ixx><ixy>0</ixy><ixz>0</ixz>"
          f"<iyy>{_f(m_rotor * r2 / 4)}</iyy><iyz>0</iyz><izz>{_f(m_rotor * r2 / 2)}</izz></inertia></inertial>")
        o(f'      <visual name="{name}_disc"><geometry><cylinder><radius>{radius}</radius><length>0.004</length></cylinder>'
          f"</geometry><material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>"
          "<transparency>0.6</transparency></visual>")
        o('      <visual name="blade"><geometry><box><size>{0} 0.035 0.006</size></box></geometry>'
          "<material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>".format(_f(2 * radius)))
        o("    </link>")
        o(f'    <joint name="{name}_joint" type="revolute"><child>{name}</child><parent>base_link</parent>'
          "<axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis></joint>")

    for n, (k, _) in enumerate(MOTOR_ORDER):
        rotor(f"rotor_{n}", G["rotors"][k], "0 0 0", 0.28, "0.2 0.2 0.25 1")
    rotor("rotor_pusher", G["pusher"], "0 1.5707963 0", 0.30, "0.45 0.30 0.15 1")

    lim = math.radians(SURFACE_DEG + 2)
    for n, (wing, side) in enumerate(SERVO_ORDER):
        cp = W[wing]["cp"] * np.array([1, 1 if side == "left" else -1, 1])
        o(f'    <link name="surface_{wing}_{side}"><pose>{_xyz(cp)} 0 0 0</pose>'
          "<inertial><mass>1e-6</mass><inertia><ixx>1e-6</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-6</iyy><iyz>0</iyz>"
          "<izz>1e-6</izz></inertia></inertial></link>")
        o(f'    <joint name="servo_{n}" type="revolute"><parent>base_link</parent><child>surface_{wing}_{side}</child>'
          f"<axis><xyz>0 1 0</xyz><limit><lower>{-lim:.4f}</lower><upper>{lim:.4f}</upper></limit>"
          "<dynamics><damping>1.0</damping></dynamics></axis>"
          "<physics><ode><implicit_spring_damper>1</implicit_spring_damper></ode></physics></joint>")

    def liftdrag(cp, area, cla, a0, alpha_stall, upward, joint=None, rad_to_cl=0.0, cda=None):
        cda = cla / LIFT_TO_DRAG if cda is None else cda
        o('    <plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">')
        o(f"      <a0>{a0:.5f}</a0><cla>{cla:.4f}</cla><cda>{cda:.4f}</cda><cma>0.0</cma>")
        o(f"      <alpha_stall>{alpha_stall:.4f}</alpha_stall><cla_stall>-2.0</cla_stall>"
          "<cda_stall>1.5</cda_stall><cma_stall>0</cma_stall>")
        o(f"      <cp>{_xyz(cp)}</cp><area>{area:.4f}</area><air_density>{AIR_DENSITY}</air_density>")
        o(f"      <forward>1 0 0</forward><upward>{upward}</upward><link_name>base_link</link_name>")
        if joint:
            o(f"      <control_joint_name>{joint}</control_joint_name>"
              f"<control_joint_rad_to_cl>{rad_to_cl:.3f}</control_joint_rad_to_cl>")
        o("    </plugin>")

    o("    <!-- wing halves: cp at the quarter chord of each half's centroid; ailerons front, elevons rear -->")
    for n, (wing, side) in enumerate(SERVO_ORDER):
        w = W[wing]
        cp = w["cp"] * np.array([1, 1 if side == "left" else -1, 1])
        liftdrag(cp, w["area"] / 2, w["cla"], w["a0"], w["alpha_stall"], "0 0 1", f"servo_{n}", -SURFACE_CL_PER_RAD[wing])
        o('    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">'
          f"<joint_name>servo_{n}</joint_name><sub_topic>servo_{n}</sub_topic></plugin>")
    o("    <!-- fins above and below the tail (no rudder): side force, for yaw stability -->")
    for name, f in G["fins"].items():
        liftdrag(f["cp"], f["area"], FIN_CLA, 0.0, 0.35, "0 1 0", cda=0.2)

    def motor(link, n, direction, max_rads, max_n, km, up, down):
        o('    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">')
        o(f"      <jointName>{link}_joint</jointName><linkName>{link}</linkName><turningDirection>{direction}</turningDirection>")
        o(f"      <timeConstantUp>{up}</timeConstantUp><timeConstantDown>{down}</timeConstantDown>"
          f"<maxRotVelocity>{max_rads:g}</maxRotVelocity>")
        o(f"      <motorConstant>{max_n / max_rads ** 2:.4e}</motorConstant><momentConstant>{km}</momentConstant>")
        o(f"      <commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>{n}</motorNumber>")
        o("      <rotorDragCoefficient>0.000106428</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>")
        o("      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType>")
        o("    </plugin>")

    for n, (_, direction) in enumerate(MOTOR_ORDER):
        motor(f"rotor_{n}", n, direction, LIFT_MAX_RADS, LIFT_MAX_N, LIFT_KM, 0.03, 0.05)
    motor("rotor_pusher", 4, "cw", PUSHER_MAX_RADS, PUSHER_MAX_N, PUSHER_KM, 0.05, 0.08)

    # The pitot: Gazebo's own airspeed sensor, on its own link at the nose (PX4's bridge
    # listens on .../link/airspeed_link/sensor/air_speed/air_speed). Not PX4's simulated one
    # (SENS_EN_ARSPDSIM), which builds the reading from PX4's attitude estimate: in long
    # circles that loop turned the estimate's heading 11 to 32 degrees off (TEST-055).
    o('    <link name="airspeed_link">')
    o(f"      <pose>{_xyz(PITOT_XYZ)} 0 0 0</pose>")
    o("      <inertial><mass>0.001</mass><inertia><ixx>1e-7</ixx><ixy>0</ixy><ixz>0</ixz>"
      "<iyy>1e-7</iyy><iyz>0</iyz><izz>1e-7</izz></inertia></inertial>")
    o('      <sensor name="air_speed" type="air_speed">')
    o("        <always_on>1</always_on>")
    o("        <update_rate>50</update_rate>")
    o('        <air_speed><pressure><noise type="gaussian"><mean>0</mean><stddev>0.01</stddev></noise></pressure></air_speed>')
    o("      </sensor>")
    o("    </link>")
    o('    <joint name="airspeed_joint" type="fixed"><parent>base_link</parent><child>airspeed_link</child></joint>')
    o("    <include>")
    o("      <uri>model://gdn_payload</uri>")
    o(f'      <pose relative_to="base_link">0 0 {_f(G["belly_z"])} 0 0 0</pose>')
    o("    </include>")
    o('    <joint name="gdn_payload_joint" type="fixed">')
    o("      <parent>base_link</parent>")
    o("      <child>gdn_payload::gdn_payload_link</child>")
    o("    </joint>")
    o("    <static>0</static>")
    o("  </model>")
    o("</sdf>")
    return "\n".join(out) + "\n"


def measure(stl):
    """Everything the model takes from the STL, in base_link (model) coordinates."""
    v, sha = read_stl(stl)
    c = v.mean(1)
    area = 0.5 * np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)
    pts = v.reshape(-1, 3)
    G = {"stl": str(stl), "sha256": sha, "triangles": len(v), "extent": pts.max(0) - pts.min(0)}
    G["wings"] = {name: planform(c, area, y0, y1) for name, (y0, y1) in WINGS.items()}
    for name, w in G["wings"].items():
        w["cp"] = to_model((w["x_bar"], w["y_qc"], w["z"]))
        w["cla"] = 2 * math.pi * w["aspect"] / (w["aspect"] + 2)
    G["fins"] = fins(c, area)
    for f in G["fins"].values():
        f["cp"] = to_model((0.0, f["y"], f["z"]))
    x, y, z = c.T
    belly = (np.abs(x) < 0.05) & (np.abs(y - CG_Y_M) < 0.03) & (z < CG_Z_M)
    G["belly_z"] = round(float(z[belly].min() - CG_Z_M), 3)     # mm, as the profile has it
    feet = {"front_left": (x > 0.2) & (y < 0.5) & (z < -0.32), "front_right": (x < -0.2) & (y < 0.5) & (z < -0.32),
            "rear": (np.abs(x) < 0.05) & (y > 1.3) & (z < -0.32)}
    G["feet"] = {k: {"p": to_model(np.array([x[m].mean(), y[m].mean(), z[m].min()])),
                     "len": float(y[m].max() - y[m].min())} for k, m in feet.items()}
    G["rotors"] = {k: to_model(p) for k, p in ROTORS.items()}
    G["pusher"] = to_model(PUSHER)
    G["m_rest"], G["box_c"], G["inertia"] = mass_model()
    # trim: lift shared so the pitching moment about the CG is zero, fuselage level at TRIM_MS
    xf, xr = G["wings"]["front"]["cp"][0], G["wings"]["rear"]["cp"][0]
    weight = MASS_KG * 9.80665
    G["share"] = {"front": -xr / (xf - xr), "rear": xf / (xf - xr)}
    for k, w in G["wings"].items():
        w["a0"] = G["share"][k] * weight / (0.5 * AIR_DENSITY * TRIM_MS ** 2 * w["area"]) / w["cla"]
        w["alpha_stall"] = CL_MAX[k] / w["cla"]
    num = sum(w["cla"] * w["area"] * w["cp"][0] for w in G["wings"].values())
    G["neutral_x"] = num / sum(w["cla"] * w["area"] for w in G["wings"].values())
    return G


def report(G):
    W = G["wings"]
    print(f"source {G['stl']}: {G['triangles']} triangles, sha256 {G['sha256']}")
    e = G["extent"]
    print(f"extent (STL x span, y length, z height): {e[0]:.3f} x {e[1]:.3f} x {e[2]:.3f} m")
    print(f"assumed: {MASS_KG:g} kg, centre of gravity {CG_Y_M:g} m behind the nose, {CG_Z_M:g} m up (STL z)")
    print("\nwings (area includes the part under the fuselage; cp = quarter chord at the half-wing's centroid):")
    for name, w in W.items():
        cp = w["cp"]
        print(f"  {name:5s} span {w['span']:.2f} m, area {w['area']:.3f} m2, aspect ratio {w['aspect']:.1f}, "
              f"chord root {w['root_chord']:.3f} tip {w['tip_chord']:.3f}, MAC {w['mac']:.3f} m; "
              f"half-wing cp x {cp[0]:+.3f} y +-{cp[1]:.3f} z {cp[2]:+.3f}; lift slope {w['cla']:.2f}/rad, "
              f"a0 {w['a0']:.4f} rad, stall at {w['alpha_stall']:.3f} rad")
    for name, f in G["fins"].items():
        print(f"  {name} fin: side area {f['area']:.3f} m2, centroid x {f['cp'][0]:+.3f} z {f['cp'][2]:+.3f}")
    mac = (W["front"]["mac"] + W["rear"]["mac"]) / 2
    nx = G["neutral_x"]
    print(f"\nneutral point {nx:+.3f} m from the CG along x ({'behind it: stable' if nx < 0 else 'AHEAD of it: unstable'}, "
          f"margin {-nx / mac:.0%} of the mean chord); lift shared front {G['share']['front']:.0%}, rear {G['share']['rear']:.0%}")
    weight = MASS_KG * 9.80665
    for v_ms in (22.0, 30.0, 40.0):
        q = 0.5 * AIR_DENSITY * v_ms ** 2
        cl = {k: G["share"][k] * weight / (q * W[k]["area"]) for k in W}
        print(f"  trimmed at {v_ms:g} m/s (sea level): front CL {cl['front']:.2f}, rear CL {cl['rear']:.2f}")
    print(f"  stall (front wing first): {math.sqrt(G['share']['front'] * weight / (0.5 * AIR_DENSITY * W['front']['area'] * CL_MAX['front'])):.1f} m/s")
    print(f"\nbelly under the CG: z {G['belly_z']:+.3f}")
    for k, f in G["feet"].items():
        p = f["p"]
        print(f"  foot {k:11s} x {p[0]:+.3f} y {p[1]:+.3f} lowest z {p[2]:+.3f} (length {f['len']:.2f} m)")
    for k, p in list(G["rotors"].items()) + [("pusher", G["pusher"])]:
        print(f"  {k:12s} x {p[0]:+.3f} y {p[1]:+.3f} z {p[2]:+.3f}")
    I = G["inertia"]
    print(f"\nmass model: fuselage and contents {G['m_rest']:.1f} kg, centred at STL y {G['box_c'][1]:.3f} z {G['box_c'][2]:+.3f}")
    print(f"inertia about the CG (base_link): ixx {I[0, 0]:.2f} iyy {I[1, 1]:.2f} izz {I[2, 2]:.2f} ixz {I[0, 2]:+.2f} kg m2")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stl", required=True, help="the Arsenio's STL (binary, millimetres)")
    ap.add_argument("--write-mesh", action="store_true", help=f"write {MESH.relative_to(ROOT)}")
    ap.add_argument("--write-model", action="store_true", help=f"write {SDF.relative_to(ROOT)}")
    a = ap.parse_args()
    G = measure(a.stl)
    report(G)
    if a.write_mesh:
        n0, n1 = write_mesh(a.stl, MESH)
        print(f"\nwrote {MESH.relative_to(ROOT)}: {n1} triangles (from {n0}), {MESH.stat().st_size / 1e6:.1f} MB")
    if a.write_model:
        SDF.write_text(model_sdf(G))
        print(f"wrote {SDF.relative_to(ROOT)}")


if __name__ == "__main__":
    main()

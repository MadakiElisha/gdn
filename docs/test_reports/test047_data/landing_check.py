# TEST-047: PX4 attitude, position and land detector at the end of a flight, from GDN's run log
# (rosbag2 MCAP). In the dev image: python3 docs/test_reports/test047_data/landing_check.py RUNLOG...
import sys, math, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
for d in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=d, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=["/fmu/out/vehicle_attitude", "/fmu/out/vehicle_local_position", "/fmu/out/vehicle_land_detected"]))
    t0 = None; att = []; lp = []; ld = []
    while r.has_next():
        tp, data, t = r.read_next(); t0 = t0 or t; s = (t - t0) / 1e9
        m = deserialize_message(data, get_message(types[tp]))
        if tp.endswith("attitude"):
            w, x, y, z = m.q
            roll = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))); pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x)))))
            att.append((s, roll, pitch))
        elif tp.endswith("local_position"): lp.append((s, m.z, math.hypot(m.vx, m.vy)))
        else: ld.append((s, m.landed, m.maybe_landed, m.ground_contact))
    print("==", d)
    stop = next((a for a in lp if a[0] > 200 and a[2] < 0.5), None)
    print("stopped at", stop and round(stop[0]), "end", round(lp[-1][0]))
    for a in att:
        if stop and a[0] >= stop[0] - 20 and int(a[0]) % 10 == 0 and abs(a[0]-round(a[0])) < 0.01:
            print("t %5.0f roll %7.1f pitch %6.1f" % a)
    ch = [ld[0]] + [b for a, b in zip(ld, ld[1:]) if a[1:] != b[1:]]
    print("land_detected changes:", [(round(a[0]),) + tuple(a[1:]) for a in ch][-6:])

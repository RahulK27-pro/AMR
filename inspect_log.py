import csv

with open("/home/rahul/AMR/AMR-main/logs/navigation_run_20261209_135703.csv", mode="r") as f:
    reader = csv.DictReader(f)
    rows = list(reader)

print("=== 1. SUMMARY ===")
print(f"Total rows: {len(rows)}")
print(f"Start timestamp: {rows[0]['ros_time_sec']}")
print(f"End timestamp: {rows[-1]['ros_time_sec']}")
print(f"Columns: {reader.fieldnames}")

print("\n=== 2. STATE TRANSITIONS & EVENTS ===")
last_st = None
for r in rows:
    st = r['state']
    if st != last_st:
        print(f"Time {r['ros_time_sec']}: State -> {st} (dist_to_goal={r['dist_to_goal']}, min_scan_dist={r['min_scan_dist_m']})")
        last_st = st

print("\n=== 3. GOAL TRAJECTORY SEGMENTS ===")

# Goal 1: IDLE / NAVIGATING / ARRIVED (approx 1796824623.950 to 1796824647.150)
print("\n--- Goal 1 Segment ---")
g1 = [r for r in rows if 1796824623.0 <= float(r['ros_time_sec']) <= 1796824655.0]
print(f"Goal 1 duration / rows: {len(g1)} rows, t={g1[0]['ros_time_sec']} to {g1[-1]['ros_time_sec']}")
# Check initial deviation / min scan / ekf vs amcl
for r in g1[::15]:
    print(f"  t={r['ros_time_sec']} st={r['state']} target_idx={r['current_target_idx']} dist={r['dist_to_goal']} amcl=({r['amcl_x']},{r['amcl_y']}) ekf=({r['ekf_x']},{r['ekf_y']}) cmd_v={r['cmd_v']} v_meas=({r['v_meas_l']},{r['v_meas_r']})")

# Goal 2: NAVIGATING / YIELDING / ARRIVED (approx 1796824655.349 to 1796824722.449)
print("\n--- Goal 2 Segment ---")
g2 = [r for r in rows if 1796824655.0 <= float(r['ros_time_sec']) <= 1796824728.0]
print(f"Goal 2 rows: {len(g2)}, t={g2[0]['ros_time_sec']} to {g2[-1]['ros_time_sec']}")
# Highlight yielding / circling / detours
for r in g2:
    if r['state'] != 'NAVIGATING':
        print(f"  EVENT t={r['ros_time_sec']} st={r['state']} dist={r['dist_to_goal']} amcl=({r['amcl_x']},{r['amcl_y']}) ml_person={r['ml_person_count']} ml_clutter={r['ml_clutter_count']}")

# Goal 3: PLANNING / NAVIGATING / RECOVERY / YIELDING (approx 1796824728.949 to end)
print("\n--- Goal 3 Segment (Pi Disconnect midway) ---")
g3 = [r for r in rows if float(r['ros_time_sec']) >= 1796824728.0]
print(f"Goal 3 rows: {len(g3)}, t={g3[0]['ros_time_sec']} to {g3[-1]['ros_time_sec']}")
for r in g3[::10]:
    print(f"  t={r['ros_time_sec']} st={r['state']} dist={r['dist_to_goal']} amcl=({r['amcl_x']},{r['amcl_y']}) ekf=({r['ekf_x']},{r['ekf_y']}) cmd_v={r['cmd_v']} v_meas=({r['v_meas_l']},{r['v_meas_r']}) duty=({r['duty_l']},{r['duty_r']})")


import csv

with open("/home/rahul/AMR/AMR-main/logs/navigation_run_20261209_135703.csv", mode="r") as f:
    reader = csv.DictReader(f)
    rows = list(reader)

print("Checking Goal 3 rows (t >= 1796824728.949):")
for r in rows:
    t = float(r['ros_time_sec'])
    if t >= 1796824728.949:
        print(f"t={r['ros_time_sec']} st={r['state']:<10} ekf=({r['ekf_x']},{r['ekf_y']}) amcl=({r['amcl_x']},{r['amcl_y']}) v_meas=({r['v_meas_l']},{r['v_meas_r']}) duty=({r['duty_l']},{r['duty_r']}) cmd_v={r['cmd_v']}")

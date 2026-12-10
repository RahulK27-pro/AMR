import csv

with open("/home/rahul/AMR/AMR-main/logs/navigation_run_20261209_135703.csv", mode="r") as f:
    rows = list(csv.DictReader(f))

print("Tail of Goal 3 (t >= 1796824765):")
for r in [x for x in rows if float(x['ros_time_sec']) >= 1796824765.0]:
    print(f"t={r['ros_time_sec']} st={r['state']} amcl=({r['amcl_x']},{r['amcl_y']}) ekf=({r['ekf_x']},{r['ekf_y']}) cmd_v={r['cmd_v']} v_meas=({r['v_meas_l']},{r['v_meas_r']}) duty=({r['duty_l']},{r['duty_r']})")

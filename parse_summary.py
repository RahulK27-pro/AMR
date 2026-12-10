import csv

with open("/home/rahul/AMR/AMR-main/logs/navigation_run_20261209_135703.csv", mode="r") as f:
    reader = csv.DictReader(f)
    rows = list(reader)

print("=== NAVIGATION RUN ANALYSIS ===")
print(f"Total Rows: {len(rows)}")
print(f"Start Timestamp: {rows[0]['ros_time_sec']}")
print(f"End Timestamp: {rows[-1]['ros_time_sec']}")

# Let us check EKF vs AMCL divergence in Goal 3
print("\n--- Goal 3 EKF vs AMCL divergence & Pi Disconnect Check ---")
g3_rows = [r for r in rows if float(r['ros_time_sec']) >= 1796824728.0]
# Notice when ekf_x stops updating:
ekf_x_vals = set(r['ekf_x'] for r in g3_rows)
print(f"Unique ekf_x values in Goal 3: {ekf_x_vals} (Notice EKF froze completely at -0.944!)")
# Notice when v_meas / duty / cmd_v behave
for r in g3_rows[::30]:
    print(f"t={r['ros_time_sec']} st={r['state']} ekf=({r['ekf_x']},{r['ekf_y']}) amcl=({r['amcl_x']},{r['amcl_y']}) cmd_v={r['cmd_v']} v_meas=({r['v_meas_l']},{r['v_meas_r']}) duty=({r['duty_l']},{r['duty_r']})")


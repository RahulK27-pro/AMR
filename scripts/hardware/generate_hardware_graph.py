#!/usr/bin/env python3
"""
generate_hardware_graph.py
==========================
Converts any physical occupancy grid map into a topological navigation roadmap (nodes & edges)
using the project's Distance-Transform Adaptive Multi-Resolution Roadmap algorithm.

Usage:
  python3 scripts/hardware/generate_hardware_graph.py [MAP_NAME_OR_PATH]

Examples:
  python3 scripts/hardware/generate_hardware_graph.py prakash_room
  python3 scripts/hardware/generate_hardware_graph.py final_map
  python3 scripts/hardware/generate_hardware_graph.py maps/yaml/my_clean_warehouse11_map.yaml
"""

import argparse
import os
import sys
from pathlib import Path

ws_dir = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, os.path.join(ws_dir, "src", "agv_description", "maps"))
from graph_extractor import extract_graph


def main():
    parser = argparse.ArgumentParser(
        description="Extract a 2.5x-density hw_room topological roadmap for physical hardware maps."
    )
    parser.add_argument(
        "map_input",
        nargs="?",
        default="prakash_room",
        help="Map name (e.g. prakash_room, hardware_map) or path to map .yaml file",
    )
    parser.add_argument("--robot-radius", type=float, default=0.11, help="Robot footprint radius in meters")
    parser.add_argument("--safety-margin", type=float, default=0.13, help="Safety margin in meters")
    parser.add_argument("--search-radius", type=float, default=2.0, help="Line-of-sight edge radius in meters")
    parser.add_argument("--step-corridor", type=float, default=0.15, help="Corridor Poisson spacing in meters")
    parser.add_argument("--step-medium", type=float, default=0.18, help="Transition zone Poisson spacing in meters")
    parser.add_argument("--step-open", type=float, default=0.30, help="Open space Poisson spacing in meters")
    parser.add_argument(
        "--max-neighbors",
        type=int,
        default=16,
        help="LoS neighbors cap per node (0=uncapped; 16=8 nearest + 8 45-deg chords)",
    )
    parser.add_argument("--min-density-multiplier", type=float, default=2.0, help="Minimum node multiplier over baseline")
    args = parser.parse_args()
    map_input = args.map_input

    ws_maps = os.path.join(ws_dir, "maps")
    pkg_maps = os.path.join(ws_dir, "src", "agv_description", "maps")

    # 1. Resolve map YAML file (supports structured maps/yaml/ and flat fallback)
    if os.path.isabs(map_input) and os.path.exists(map_input):
        yaml_path = map_input
    elif os.path.exists(os.path.join(ws_dir, map_input)):
        yaml_path = os.path.join(ws_dir, map_input)
    else:
        clean = map_input[:-5] if map_input.endswith('.yaml') else map_input
        clean = os.path.basename(clean)
        candidates = [
            os.path.join(ws_maps, "yaml", f"{clean}.yaml"),
            os.path.join(ws_maps, f"{clean}.yaml"),
            os.path.join(pkg_maps, "yaml", f"{clean}.yaml"),
            os.path.join(pkg_maps, f"{clean}.yaml"),
            os.path.join(ws_dir, f"{clean}.yaml"),
        ]
        yaml_path = None
        for c in candidates:
            if os.path.exists(c):
                yaml_path = c
                break

    if not yaml_path or not os.path.exists(yaml_path):
        print(f"[ERROR] Could not find map YAML matching '{map_input}'.")
        print(f"Checked:\n  - {os.path.join(ws_maps, 'yaml', f'{map_input}.yaml')}\n  - {os.path.join(pkg_maps, 'yaml', f'{map_input}.yaml')}")
        sys.exit(1)

    stem = Path(yaml_path).stem
    yaml_parent = Path(yaml_path).parent
    if yaml_parent.name == "yaml":
        base_dir = yaml_parent.parent
        output_json = str(base_dir / "json" / f"{stem}_graph.json")
        output_vis = str(base_dir / "png" / f"{stem}_graph_vis.png")
    else:
        output_json = str(yaml_parent / f"{stem}_graph.json")
        output_vis = str(yaml_parent / f"{stem}_graph_vis.png")

    print("==================================================================")
    print("  AMR Topological Roadmap Node Extractor")
    print(f"  Input Map YAML  : {yaml_path}")
    print(f"  Target JSON     : {output_json}")
    print(f"  Target Preview  : {output_vis}")
    print("==================================================================")

    # 2. Extract topological graph enforcing >=2x node density with k-NN LoS edge capping
    # Robot radius: 0.11m (22cm chassis diameter), Safety margin: 0.13m (Total 0.24m clearance)
    graph_data = extract_graph(
        map_yaml_path=yaml_path,
        robot_radius=args.robot_radius,
        safety_margin=args.safety_margin,
        global_search_radius=args.search_radius,
        step_corridor=args.step_corridor,
        step_medium=args.step_medium,
        step_open=args.step_open,
        max_neighbors=args.max_neighbors,
        min_density_multiplier=args.min_density_multiplier,
        output_json=output_json,
        output_vis=output_vis
    )

    nodes = graph_data.get("nodes", [])
    edges = graph_data.get("edges", [])

    print("")
    print("==================================================================")
    print(f"  ✅ Extraction Complete for '{stem}'!")
    print(f"  Total Roadmap Nodes : {len(nodes)}")
    print(f"  Total Valid Edges   : {len(edges)}")
    print(f"  JSON Graph File     : {output_json}")
    print(f"  Visual Image File   : {output_vis}")
    print("==================================================================")
    print(f"  You can now start navigation with:")
    print(f"    ./scripts/hardware/start_hardware_nav.sh 10.244.248.208 {stem}")
    print("==================================================================")


if __name__ == '__main__':
    main()

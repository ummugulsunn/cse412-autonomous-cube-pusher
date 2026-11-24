"""Re-anchor a map saved by SLAM Toolbox so that map frame == arena frame.

SLAM Toolbox starts the map frame at the robot's start pose. The official start pose
is (-2.4, -1.4, yaw 0) in the arena frame, so the map origin is shifted by that offset.
Usage:  ros2 run cube_pusher fix_map_origin <map.yaml> [start_x start_y]
"""
import sys

import yaml


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    path = sys.argv[1]
    sx = float(sys.argv[2]) if len(sys.argv) > 2 else -2.4
    sy = float(sys.argv[3]) if len(sys.argv) > 3 else -1.4
    with open(path) as f:
        data = yaml.safe_load(f)
    if data.get('arena_frame_fixed'):
        print('already fixed')
        return
    ox, oy, oth = data['origin']
    data['origin'] = [round(ox + sx, 4), round(oy + sy, 4), oth]
    data['arena_frame_fixed'] = True
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print(f'origin {ox:.3f},{oy:.3f} -> {data["origin"][0]:.3f},{data["origin"][1]:.3f}')


if __name__ == '__main__':
    main()

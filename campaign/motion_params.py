"""Write fer_moveit's motion server parameters with some values changed (for a sweep).

Reads the installed fer_moveit_motion_server.yaml, so nothing is copied by hand, sets the given
ros__parameters and writes the result. Pass it to the demo with motion_server_params_file:=...
(the demo then uses the file as it is: set the workspace and the ahead band in it too).

    python3 motion_params.py gain_3.yaml follow_gain=3.0 follow_feedforward_ahead_band=0.03
"""
import argparse
import os

from ament_index_python.packages import get_package_share_directory
import yaml


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out', help='output YAML file')
    ap.add_argument('values', nargs='+', help='name=value (value read as YAML)')
    args = ap.parse_args()
    src = os.path.join(get_package_share_directory('fer_moveit'), 'config',
                       'fer_moveit_motion_server.yaml')
    with open(src) as f:
        data = yaml.safe_load(f)
    params = data[next(iter(data))]['ros__parameters']
    changed = []
    for item in args.values:
        name, _, value = item.partition('=')
        if name not in params:
            raise SystemExit(f'{name}: not a motion server parameter in {src}')
        params[name] = yaml.safe_load(value)
        changed.append(f'{name} {params[name]}')
    with open(args.out, 'w') as f:
        f.write('# NON-DEFAULT motion server parameters: ' + ', '.join(changed) + '\n')
        yaml.safe_dump(data, f)
    print(f'{args.out}: ' + ', '.join(changed))


if __name__ == '__main__':
    main()

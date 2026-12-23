#!/usr/bin/env python3
# [cheesecake] loads program_config_files/*.json, fills missing keys from DEFAULTS, rejects typos and bad values
# [cheesecake] python3 config.py --shell <file>   prints shell variables for run.sh / install.sh
# [cheesecake] python3 config.py --selftest        offline check
import copy
import json
import os
import shlex
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PATH = os.path.join(HERE, 'program_config_files', 'slam_config.json')

# [cheesecake] defaults (used for any key the json leaves out)
DEFAULTS = {
    'lidar': {
        'port': '/dev/serial/by-id/CHANGE_ME',
        'baud': 230400,
        'product_name': 'LDLiDAR_LD19',
        'ccw': True,
        'tf': [0.0, 0.0, 0.18, 0.0, 0.0, 0.0],
        'crop': {'enabled': False, 'min_deg': 135.0, 'max_deg': 225.0},
    },
    'robot': {'base_frame': 'base_link', 'fake_odom': False},
    'speed': {'nav_max_vx': 0.15, 'nav_max_wz': 0.5, 'teleop_speed': 0.1, 'teleop_turn': 0.4},
    'detector': {
        'enabled': True,
        'gap': 0.10, 'leg_min': 0.05, 'leg_max': 0.25, 'pair_max': 0.50,
        'wall_min': 0.60, 'wall_max_bend': 0.05,
    },
    'slam': {'resolution': 0.025, 'max_range': 12.0, 'map_update_interval': 1.0, 'min_travel': 0.0, 'scan_interval': 0.2},
    'display': {'rviz': True, 'web': True, 'web_port': 8080, 'panel': True, 'panel_port': 8081},
    'paths': {'ldlidar_ws': '~/ldlidar_ws', 'maps_dir': 'maps'},
}


class ConfigError(Exception):
    pass


def _merge(base, user, where=''):
    for k, v in user.items():
        key = f'{where}{k}'
        if k not in base:
            raise ConfigError(f'unknown key "{key}" (typo?)')
        if isinstance(base[k], dict):
            if not isinstance(v, dict):
                raise ConfigError(f'"{key}" must be a section {{...}}')
            _merge(base[k], v, key + '.')
        else:
            base[k] = v


def _check(c):
    def num(path, v, lo=None, hi=None):
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ConfigError(f'"{path}" must be a number, got {v!r}')
        if (lo is not None and v < lo) or (hi is not None and v > hi):
            raise ConfigError(f'"{path}" = {v} is outside {lo}..{hi}')

    def flag(path, v):
        if not isinstance(v, bool):
            raise ConfigError(f'"{path}" must be true or false, got {v!r}')

    def text(path, v):
        if not isinstance(v, str) or not v:
            raise ConfigError(f'"{path}" must be a non-empty string')

    L, R, S, D = c['lidar'], c['robot'], c['speed'], c['detector']
    text('lidar.port', L['port'])
    num('lidar.baud', L['baud'], 9600, 3000000)
    text('lidar.product_name', L['product_name'])
    flag('lidar.ccw', L['ccw'])
    if not isinstance(L['tf'], list) or len(L['tf']) != 6:
        raise ConfigError('"lidar.tf" must be 6 numbers: [x, y, z, yaw, pitch, roll] (m, rad)')
    for i, v in enumerate(L['tf']):
        num(f'lidar.tf[{i}]', v, -10, 10)
    flag('lidar.crop.enabled', L['crop']['enabled'])
    num('lidar.crop.min_deg', L['crop']['min_deg'], 0, 360)
    num('lidar.crop.max_deg', L['crop']['max_deg'], 0, 360)
    text('robot.base_frame', R['base_frame'])
    flag('robot.fake_odom', R['fake_odom'])
    # [cheesecake] speed ceilings stop a typo (1.5 for 0.15) from sending a balancing robot off at speed
    num('speed.nav_max_vx', S['nav_max_vx'], 0.01, 1.0)
    num('speed.nav_max_wz', S['nav_max_wz'], 0.05, 3.0)
    num('speed.teleop_speed', S['teleop_speed'], 0.01, 1.0)
    num('speed.teleop_turn', S['teleop_turn'], 0.05, 3.0)
    flag('detector.enabled', D['enabled'])
    for k in ('gap', 'leg_min', 'leg_max', 'pair_max', 'wall_min', 'wall_max_bend'):
        num(f'detector.{k}', D[k], 0.001, 5.0)
    if D['leg_min'] >= D['leg_max']:
        raise ConfigError('"detector.leg_min" must be smaller than "detector.leg_max"')
    num('slam.resolution', c['slam']['resolution'], 0.01, 0.2)
    num('slam.max_range', c['slam']['max_range'], 1.0, 40.0)
    num('slam.map_update_interval', c['slam']['map_update_interval'], 0.2, 30.0)
    num('slam.min_travel', c['slam']['min_travel'], 0.0, 2.0)
    num('slam.scan_interval', c['slam']['scan_interval'], 0.05, 2.0)
    flag('display.rviz', c['display']['rviz'])
    flag('display.web', c['display']['web'])
    num('display.web_port', c['display']['web_port'], 1024, 65535)
    if not isinstance(c['display']['web_port'], int):
        raise ConfigError('"display.web_port" must be a whole number')
    flag('display.panel', c['display']['panel'])
    num('display.panel_port', c['display']['panel_port'], 1024, 65535)
    if not isinstance(c['display']['panel_port'], int):
        raise ConfigError('"display.panel_port" must be a whole number')
    if c['display']['web'] and c['display']['panel'] and c['display']['web_port'] == c['display']['panel_port']:
        raise ConfigError('"display.panel_port" must differ from "display.web_port"')
    text('paths.ldlidar_ws', c['paths']['ldlidar_ws'])
    text('paths.maps_dir', c['paths']['maps_dir'])


def load(path=DEFAULT_PATH):
    c = copy.deepcopy(DEFAULTS)
    if path:
        try:
            with open(path) as f:
                user = json.load(f)
        except FileNotFoundError:
            raise ConfigError(f'file not found: {path}')
        except json.JSONDecodeError as e:
            raise ConfigError(f'not valid JSON: line {e.lineno} column {e.colno}: {e.msg}')
        if not isinstance(user, dict):
            raise ConfigError('top level must be { ... }')
        _merge(c, user)
    _check(c)
    return c


def shell_vars(c):
    b = lambda v: 'true' if v else 'false'
    maps = os.path.expanduser(c['paths']['maps_dir'])
    if not os.path.isabs(maps):
        maps = os.path.join(HERE, maps)
    L = c['lidar']
    v = {
        'LIDAR_PORT': L['port'], 'LIDAR_BAUD': L['baud'], 'LIDAR_PRODUCT': L['product_name'],
        'LIDAR_CCW': b(L['ccw']), 'LIDAR_TF': ' '.join(str(x) for x in L['tf']),
        'LIDAR_CROP': b(L['crop']['enabled']),
        'LIDAR_CROP_MIN': L['crop']['min_deg'], 'LIDAR_CROP_MAX': L['crop']['max_deg'],
        'BASE_FRAME': c['robot']['base_frame'], 'FAKE_ODOM': '1' if c['robot']['fake_odom'] else '0',
        'MAX_VX': c['speed']['nav_max_vx'], 'MAX_WZ': c['speed']['nav_max_wz'],
        'TELEOP_SPEED': c['speed']['teleop_speed'], 'TELEOP_TURN': c['speed']['teleop_turn'],
        'DETECTOR': b(c['detector']['enabled']), 'RVIZ': b(c['display']['rviz']),
        'SLAM_RES': c['slam']['resolution'], 'SLAM_RANGE': c['slam']['max_range'], 'SLAM_UPDATE': c['slam']['map_update_interval'],
        'SLAM_TRAVEL': c['slam']['min_travel'], 'SLAM_SCAN_DT': c['slam']['scan_interval'],
        'WEB': b(c['display']['web']), 'WEB_PORT': c['display']['web_port'],
        'PANEL': b(c['display']['panel']), 'PANEL_PORT': c['display']['panel_port'],
        'LDLIDAR_WS': os.path.expanduser(c['paths']['ldlidar_ws']), 'MAPS_DIR': maps,
    }
    # [cheesecake] shlex.quote keeps eval in the scripts safe whatever the json holds
    return '\n'.join(f'{k}={shlex.quote(str(x))}' for k, x in v.items())


def selftest():
    import tempfile
    def write(obj):
        f = tempfile.NamedTemporaryFile('w', suffix='.json', delete=False)
        f.write(obj if isinstance(obj, str) else json.dumps(obj))
        f.close()
        return f.name
    c = load(write({'lidar': {'port': '/dev/x'}}))
    assert c['lidar']['port'] == '/dev/x' and c['lidar']['baud'] == 230400   # [cheesecake] defaults fill gaps
    for bad, msg in [({'lidar': {'prot': 'x'}}, 'unknown key'),
                     ({'speed': {'nav_max_vx': 1.5}}, 'outside'),
                     ({'lidar': {'tf': [0, 0, 0]}}, '6 numbers'),
                     ({'lidar': {'ccw': 'yes'}}, 'true or false'),
                     ({'detector': {'leg_min': 0.3}}, 'smaller'),
                     ({'display': {'web_port': 80}}, 'outside'),
                     ({'display': {'web_port': 8080.5}}, 'whole number'),
                     ({'display': {'panel': 'yes'}}, 'true or false'),
                     ({'display': {'panel_port': 80}}, 'outside'),
                     ({'display': {'panel_port': 8081.5}}, 'whole number'),
                     ({'display': {'panel_port': 8080}}, 'differ'),
                     ('{"lidar": ', 'not valid JSON')]:
        try:
            load(write(bad))
            raise AssertionError(f'accepted {bad}')
        except ConfigError as e:
            assert msg in str(e), (msg, str(e))
    sv = shell_vars(load(write({'lidar': {'port': "/dev/a b'; rm -rf ~"}})))
    assert "LIDAR_PORT='/dev/a b'\"'\"'; rm -rf ~'" in sv, sv   # [cheesecake] quoted, not executed
    assert load(DEFAULT_PATH)   # [cheesecake] shipped file must be valid
    print('selftest ok')


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        selftest()
    elif len(sys.argv) == 3 and sys.argv[1] == '--shell':
        try:
            print(shell_vars(load(sys.argv[2])))
        except ConfigError as e:
            print(f'echo {shlex.quote(f"ERROR: config {sys.argv[2]}: {e}")} >&2; exit 1')
            sys.exit(1)
    else:
        print(__doc__ or 'usage: config.py --shell <file> | --selftest')
        sys.exit(2)

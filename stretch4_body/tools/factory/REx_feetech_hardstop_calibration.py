#!/usr/bin/env python3
"""
Measure where each wrist joint first touches its hardstops, by hand, and save it as this robot's hardstop_deg.
"""
import argparse, csv, math, os, shutil, statistics, time
from stretch4_body.core.hello_utils import print_stretch_re_use, get_fleet_directory, read_fleet_yaml, write_fleet_yaml
from stretch4_body.core.robot_params import RobotParams
from stretch4_body.robot.robot_client import RobotClient

print_stretch_re_use()

JOINTS = ['wrist_yaw', 'wrist_pitch', 'wrist_roll']
VEL_PAD_DEG = 0.5      # pad_rad in FeetechSMHello.get_safe_velocity
MAX_SPREAD_DEG = 1.0   # touches of one end further apart than this are not saved
MAX_FROM_RANGE_DEG = 10.0  # a touch this far from range_deg is likely a mistake (wrong end, joint not homed): not saved
CONFIG_FN = 'stretch_configuration_params.yaml'

parser = argparse.ArgumentParser(description='Measure the wrist hardstops by hand and save them as hardstop_deg.')
parser.add_argument('--joints', nargs='+', default=JOINTS, choices=JOINTS)
parser.add_argument('--touches', type=int, default=1, help='touches per end, to check they repeat (default 1)')
args = parser.parse_args()

P = RobotParams.get_params()[1]
r = RobotClient(); r.startup(); time.sleep(0.5)


def status(j):
    r.pull_status()
    return r.status['end_of_arm'][j]


def homed_hardstop_deg(p):
    """Where homing puts the hardstop it presses on: range_deg[0] shifted by homing_offset_bias_t (see world_rad_to_ticks)."""
    dpt = 360.0 * p['eeprom_cfg']['angular_resolution'] / 4096.0
    pol = -1.0 if p['flip_encoder_polarity'] else 1.0
    zero_nom_t = int(p['range_deg'][0] / dpt) * p['gr'] * pol * -1
    return pol * (0 - (zero_nom_t + p.get('homing_offset_bias_t', 0))) * dpt / p['gr']


for j in args.joints:
    s = status(j)
    if not s.get('pos_calibrated'):
        print('%s is not homed. Home the robot first.' % j); os._exit(1)
if status(args.joints[0]).get('torque_enabled'):
    print('WARNING: the wrist torque is on. Turn the runstop on so the wrist is limp before pushing it by hand.')
print('For each prompt, push that joint by hand until it JUST touches the hardstop (do not press hard), then Enter.')
print('Type s and Enter to skip an end.\n')

rows, touches = [], {}
for j in args.joints:
    for end in ('low', 'high'):
        for k in range(args.touches):
            prompt = '%s %s hardstop' % (j, end) + (', touch %d/%d' % (k + 1, args.touches) if args.touches > 1 else '')
            if input(prompt + ', then Enter: ').strip().lower() == 's':
                break
            st = status(j)
            x = math.degrees(st['pos'])
            if st.get('torque_enabled'):
                print('   torque is on: this reading may be held by the servo, not your hand')
            print('   %.2f deg' % x)
            touches.setdefault((j, end), []).append(x)
            rows.append((time.strftime('%H:%M:%S'), j, end, k + 1, round(x, 3), int(bool(st.get('torque_enabled')))))

log_dir = os.path.expanduser('~/stretch_user/log')
fn = os.path.join(log_dir if os.path.isdir(log_dir) else '.', time.strftime('%Y%m%d_%H%M%S_wrist_hardstop_calibration.csv'))
with open(fn, 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['time', 'joint', 'end', 'touch', 'pos_deg', 'torque_enabled']); w.writerows(rows)
print('\nSaved', fn)

print('\njoint         end    mean touch  spread   range_deg  homed at   gear give   velocity stops at')
results = {}
for j in args.joints:
    p = P[j]
    ok = True
    means = []
    for i, end in enumerate(('low', 'high')):
        xs = touches.get((j, end))
        if not xs:
            print('%-12s  %-5s  skipped' % (j, end)); ok = False; continue
        m = statistics.mean(xs); spread = max(xs) - min(xs); means.append(m)
        pad = abs(p['range_pad_deg'][i]) + VEL_PAD_DEG
        stop = m + pad if end == 'low' else m - pad
        extra = '%9.2f  %+9.2f' % (homed_hardstop_deg(p), m - homed_hardstop_deg(p)) if end == 'low' else '%9s  %9s' % ('', '')
        print('%-12s  %-5s  %9.2f  %6.2f  %9.1f  %s   %9.2f' % (j, end, m, spread, p['range_deg'][i], extra, stop))
        if spread > MAX_SPREAD_DEG:
            print('   touches spread over %.1f deg: not saved, measure it again' % MAX_SPREAD_DEG); ok = False
        if abs(m - p['range_deg'][i]) > MAX_FROM_RANGE_DEG:
            print('   over %.0f deg from range_deg: not saved, check the joint was homed and the end was right' % MAX_FROM_RANGE_DEG)
            ok = False
    if ok:
        results[j] = [round(means[0], 1), round(means[1], 1)]

if not results:
    print('\nNothing to save.'); os._exit(0)
print('\nTo save in %s%s:' % (get_fleet_directory(), CONFIG_FN))
for j, v in results.items():
    print("   %s.hardstop_deg: %s   (now %s)" % (j, v, P[j].get('hardstop_deg')))
if input('Save these? Type yes: ').strip().lower() != 'yes':
    print('Not saved.'); os._exit(0)

cfg_path = get_fleet_directory() + CONFIG_FN
backup = cfg_path + time.strftime('.%Y%m%d_%H%M%S.bak')
shutil.copyfile(cfg_path, backup)
cp = read_fleet_yaml(CONFIG_FN)
for j, v in results.items():
    cp.setdefault(j, {})['hardstop_deg'] = v
write_fleet_yaml(CONFIG_FN, cp)
print('Saved. The old file is kept as', backup)
print('Restart stretch_body_server for the new limits to take effect.')
os._exit(0)

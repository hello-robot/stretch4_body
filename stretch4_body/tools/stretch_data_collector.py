#!/usr/bin/env python3
"""
stretch_data_collector: robot and host health in Stretch records (core/records.py).

Reads the status stretch_body_server already publishes (ServerStatusReader: sends nothing,
opens no device), the kernel journal and /sys. Tiers, triggers and format are in
docs/primer_data_collector.md.
"""
import argparse
import collections
import datetime
import glob
import json
import math
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path
from statistics import median

import psutil
import zmq

from stretch4_body.core import records
from stretch4_body.core.alert_rules import AlertRules, sample_of
from stretch4_body.core.baselines import Baselines
from stretch4_body.core.client_server import SERVER_ZMQ_SOCKET_DIR
from stretch4_body.core.power_state import PowerState
from stretch4_body.core.server_status_reader import ServerStatusReader
from stretch4_body.utils.file_access_utils import setup_shared_directory
from stretch4_body.version import __version__

KIND_ROBOT = 0x80
KIND_EVENT = 0x82
KIND_JOINTS = 0x84
KIND_POWER_EVENT = 0x85
KIND_POWER = 0x86
KIND_HOST = 0x87
KIND_NET = 0x88
KIND_USB = 0x89
KIND_SERVO = 0x8A
KIND_NAMES = {KIND_ROBOT: 'robot', KIND_EVENT: 'event', KIND_JOINTS: 'joints',
              KIND_POWER_EVENT: 'power_event', KIND_POWER: 'power', KIND_HOST: 'host',
              KIND_NET: 'net', KIND_USB: 'usb', KIND_SERVO: 'servo'}

RING_S = 180
POST_TRIGGER_S = 30
ROBOT_PERIOD_S = 0.05
HEALTH_PERIOD_S = 0.5
TEMP_PERIOD_S = 10.0
SILENT_S = 1.0
STATE_PERIOD_S = 10
PORT_LIVE = '%s/port_live' % SERVER_ZMQ_SOCKET_DIR
THROTTLE_MS = '/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_total_time_ms'

JOINTS = ('lift', 'arm', 'wheel_0', 'wheel_1', 'wheel_2',
          'wrist_yaw', 'wrist_pitch', 'wrist_roll', 'stretch_gripper', 'parallel_gripper')
JOINT = struct.Struct('<ffffI')
SERVOS = JOINTS[5:]
SERVO = struct.Struct('<5f')   # temperature (C)
SERVO_BITS = ('shutdown', 'hardware_error', 'input_voltage_error', 'overtemp_error',
              'overcurrent_error', 'motor_encoder_error', 'electrical_shock_error',
              'overload_error', 'stalled', 'stall_overload', 'torque_enabled', 'is_moving')

# Same 82-byte layout as the lab bridge's 20 Hz Snapshot (record.rs).
ROBOT = struct.Struct('<BB8f3f3ffIffff')
ROBOT_JOINTS = ('lift', 'arm', 'wrist_yaw', 'wrist_pitch', 'wrist_roll', 'stretch_gripper',
                'head_pan', 'head_tilt')

POWER_FLOATS = ('voltage', 'current', 'battery_current', 'current_charge', 'current_eoa',
                'temp', 'cpu_temp', 'voltage_cpu', 'current_cpu', 'voltage_5v0',
                'voltage_12v0', 'voltage_36v0')
POWER_FLAGS = ('runstop_event', 'charger_is_charging', 'adapter_connected', 'adapter_fault',
               'low_soc_alert', 'high_current_alert', 'high_current_eoa_alert', 'fan_on',
               'boot_detected')
POWER = struct.Struct('<12fBBBIHI')
POWER_EVENT = struct.Struct('<IIHBBhh')

HOST = struct.Struct('<fffffffffII')
HOST_FIELDS = ('cpu_busy_pct', 'load_1m', 'mem_available_mb', 'disk_free_mb', 'cpu_package_c',
               'nvme_c', 'collector_cpu_pct', 'loop_ms', 'loop_avg_hz', 'missed_loops',
               'status_gaps')

NET_STATS = ('rx_bytes', 'tx_bytes', 'rx_packets', 'tx_packets', 'rx_errors', 'tx_errors',
             'rx_dropped', 'tx_dropped', 'rx_crc_errors', 'rx_missed_errors', 'rx_fifo_errors',
             'rx_over_errors', 'tx_carrier_errors', 'collisions')
NET = struct.Struct('<16sBBbiI14Q')

USB = struct.Struct('<16sIII')

KERNEL_LINE = re.compile(
    r'Link is (Up|Down)|exceed max|usb \d+-[\d.]+: (USB disconnect|reset|new|device descriptor'
    r' read|device not accepting|Cannot enable|unable to enumerate)|over-?current|HC died|'
    r'disconnect from AP|deauthenticat|disassociat|Watchdog|hung|igc .*(error|fail)',
    re.IGNORECASE)
USB_LINE = re.compile(r'usb (\d+-[\d.]+): (USB disconnect|reset|device descriptor read|'
                      r'device not accepting|Cannot enable|unable to enumerate)')
MAC = re.compile(r'([0-9a-f]{2}:){5}[0-9a-f]{2}', re.IGNORECASE)


def wall_us():
    return int(time.time() * 1_000_000)


def mono_us():
    return time.monotonic_ns() // 1000


def num(v):
    return float('nan') if v is None else float(v)


def pack_joints(s):
    """One 100 Hz record: the status id, then per joint pos, vel, current (A), effort
    (%) and flags (the stepper's diag word, or SERVO_BITS for a servo). NaN when absent."""
    out = [struct.pack('<I', s['server']['status_id'])]
    base = s.get('omnibase') or {}
    eoa = s.get('end_of_arm') or {}
    for name in JOINTS:
        if name in ('lift', 'arm'):
            j = (s.get(name) or {}).get('motor')
        elif name.startswith('wheel'):
            j = base.get(name)
        else:
            j = eoa.get(name)
        if not j:
            out.append(JOINT.pack(math.nan, math.nan, math.nan, math.nan, 0))
        elif 'diag' in j:
            out.append(JOINT.pack(num(j['pos']), num(j['vel']), num(j['current']),
                                  num(j['effort_pct']), j['diag']))
        else:
            flags = sum(1 << i for i, k in enumerate(SERVO_BITS) if j.get(k))
            out.append(JOINT.pack(num(j['pos']), num(j['vel']), num(j['current_mA']) / 1000,
                                  num(j['effort']), flags))
    return b''.join(out)


def pack_robot(s):
    pp = s.get('power_periph') or {}
    eoa = s.get('end_of_arm') or {}
    base = s.get('omnibase') or {}
    lift = (s.get('lift') or {}).get('motor') or {}
    arm = (s.get('arm') or {}).get('motor') or {}
    homed = lift.get('pos_calibrated') and arm.get('pos_calibrated')
    flags = (1 | (2 if homed else 0) | (4 if pp.get('runstop_event') else 0)
             | (8 if 'stow' in s['routines']['active_routine'] else 0)
             | (16 if s['server']['lease_holder'] != 'None' else 0))
    contact = ((1 if lift.get('in_guarded_event') else 0) | (2 if arm.get('in_guarded_event') else 0)
               | (4 if any((base.get('wheel_%d' % i) or {}).get('in_guarded_event') for i in range(3)) else 0))
    pos = []
    for name in ROBOT_JOINTS:
        j = s.get(name) if name in ('lift', 'arm') else eoa.get(name)
        pos.append(num((j or {}).get('pos')))
    return ROBOT.pack(flags, contact, *pos,
                      num(base.get('x')), num(base.get('y')), num(base.get('theta')),
                      num(base.get('x_vel')), num(base.get('y_vel')), num(base.get('theta_vel')),
                      num(pp.get('voltage')), pp.get('bump_event_cnt') or 0,
                      num((s.get('lift') or {}).get('force')), num((s.get('arm') or {}).get('force')),
                      num(s['server']['control_loop']['execution_time_s']) * 1000, num(pp.get('cpu_temp')))


def pack_servo(eoa):
    return SERVO.pack(*(num((eoa.get(name) or {}).get('temp')) for name in SERVOS))


def pack_power(pp):
    flags = sum(1 << i for i, k in enumerate(POWER_FLAGS) if pp.get(k))
    power_state = (pp.get('power_diagnostics') or {}).get('power_state')
    return POWER.pack(*(num(pp.get(k)) for k in POWER_FLOATS), pp.get('battery_soc') or 0,
                      pp.get('battery_soh') or 0, 255 if power_state is None else power_state,
                      pp.get('state') or 0, flags, pp.get('bump_event_cnt') or 0)


def read_int(path):
    try:
        with open(path) as f:
            return int(f.read())
    except (OSError, ValueError):
        return -1


def net_records(sys_net='/sys/class/net', wireless='/proc/net/wireless'):
    """One NET payload per interface: name, up, carrier, Wi-Fi level (dBm, 0 when wired),
    speed (Mb/s, -1 when unknown), carrier_changes, then NET_STATS."""
    levels = {}
    try:
        with open(wireless) as f:
            for line in f.readlines()[2:]:
                name, rest = line.split(':', 1)
                levels[name.strip()] = int(float(rest.split()[2]))
    except OSError:
        pass
    out = []
    for path in sorted(glob.glob(os.path.join(sys_net, '*'))):
        name = os.path.basename(path)
        if name == 'lo' or name.startswith(('veth', 'docker', 'br-')):
            continue
        try:
            with open(os.path.join(path, 'operstate')) as f:
                up = f.read().strip() == 'up'
        except OSError:
            continue
        stats = [max(read_int(os.path.join(path, 'statistics', k)), 0) for k in NET_STATS]
        out.append(NET.pack(name.encode()[:16], up, max(read_int(os.path.join(path, 'carrier')), 0),
                            levels.get(name, 0), read_int(os.path.join(path, 'speed')),
                            max(read_int(os.path.join(path, 'carrier_changes')), 0), *stats))
    return out


def find_temp_inputs():
    """(cpu package, nvme) temperature files, found once. Each read costs milliseconds
    (an MSR read, an NVMe admin command), so they are read every TEMP_PERIOD_S."""
    cpu = nvme = None
    for zone in glob.glob('/sys/class/thermal/thermal_zone*'):
        with open(os.path.join(zone, 'type')) as f:
            if f.read().strip() == 'x86_pkg_temp':
                cpu = os.path.join(zone, 'temp')
    for hw in glob.glob('/sys/class/hwmon/hwmon*'):
        with open(os.path.join(hw, 'name')) as f:
            if f.read().strip() == 'nvme':
                nvme = os.path.join(hw, 'temp1_input')
    return cpu, nvme


class Collector:
    """Turns the status stream, kernel lines and host readings into records for disk;
    take() hands them over."""

    def __init__(self, now_us=wall_us, mono_us=mono_us, publish=lambda rec: None):
        self.now_us = now_us     # stamps the records
        self.mono_us = mono_us   # measures every interval, so a clock step cannot stretch one
        self.publish = publish   # the live stream: every record but the 100 Hz joints
        self.pending = []
        self.ring = collections.deque(maxlen=RING_S * 100)
        self.unsaved = 0   # records at the end of the ring that are not on disk yet
        self.save_until = 0
        self.last = None
        self.last_robot_us = 0
        self.last_power_seq = None
        self.last_status_us = None
        self.silent = False
        self.status_gaps = 0
        self.usb_counts = {}
        self.usb_written = {}
        self.devices = set(glob.glob('/dev/hello-*'))
        self.missing = set()

    def put(self, kind, t_us, payload):
        rec = records.record(kind, t_us, payload)
        self.pending.append(rec)
        self.publish(rec)

    def event(self, text, t_us=None):
        self.put(KIND_EVENT, t_us or self.now_us(), text.encode())

    def trigger(self, why):
        t = self.now_us()
        self.event('save 100 Hz ring: %s' % why, t)
        self.pending.extend(list(self.ring)[len(self.ring) - self.unsaved:])
        self.unsaved = 0
        self.save_until = self.mono_us() + POST_TRIGGER_S * 1_000_000

    def on_status(self, s):
        t, now = self.now_us(), self.mono_us()
        if self.silent:
            self.silent = False
            self.event('server status resumed', t)
        self.last_status_us = now
        rec = records.record(KIND_JOINTS, t, pack_joints(s))
        self.ring.append(rec)
        if now <= self.save_until:
            self.pending.append(rec)
        else:
            self.unsaved = min(self.unsaved + 1, len(self.ring))
        prev, self.last = self.last, s
        if prev is not None:
            gap = s['server']['status_id'] - prev['server']['status_id'] - 1
            if gap > 0:
                self.status_gaps += gap
            self.edges(prev, s, t)
        if self.running(s) and now - self.last_robot_us >= ROBOT_PERIOD_S * 1_000_000:
            self.last_robot_us = now
            self.put(KIND_ROBOT, t, pack_robot(s))
        self.power_events(s.get('power_periph') or {}, t)

    @staticmethod
    def running(s):
        return s['server']['lease_holder'] != 'None' or s['routines']['active_routine'] != 'routine_nop'

    def edges(self, prev, s, t):
        pp0, pp = prev.get('power_periph') or {}, s.get('power_periph') or {}
        if pp.get('runstop_event') != pp0.get('runstop_event'):
            self.event('runstop %s cause=%s' % ('on' if pp.get('runstop_event') else 'off',
                                                pp.get('runstop_cause')), t)
            if pp.get('runstop_event'):
                self.trigger('runstop')
        ps0 = (pp0.get('power_diagnostics') or {}).get('power_state_name')
        ps = (pp.get('power_diagnostics') or {}).get('power_state_name')
        if ps != ps0:
            self.event('power state %s -> %s' % (ps0, ps), t)
            self.trigger('power state %s' % ps)
        h0, h = (pp0.get('power_health') or {}).get('level'), (pp.get('power_health') or {}).get('level')
        if h != h0:
            self.event('power health %s: %s' % (h, (pp.get('power_health') or {}).get('summary')), t)
            if h in ('warn', 'fault'):
                self.trigger('power health %s' % h)
        gaps0 = (pp0.get('power_event_log') or {}).get('coverage_gap_count')
        gaps = (pp.get('power_event_log') or {}).get('coverage_gap_count')
        if gaps != gaps0:
            self.event('power event log coverage gaps %s' % gaps, t)
        if s['server']['state'] != prev['server']['state']:
            self.event('server state %s -> %s' % (prev['server']['state'], s['server']['state']), t)
        r0, r = prev['routines']['active_routine'], s['routines']['active_routine']
        if r != r0:
            self.event('routine %s -> %s' % (r0, r), t)
        if s['server']['lease_holder'] != prev['server']['lease_holder']:
            self.event('lease %s -> %s' % (prev['server']['lease_holder'], s['server']['lease_holder']), t)
        if self.running(prev) and not self.running(s):
            self.trigger('end of run')
        if self.joint_faults(s) & ~self.joint_faults(prev):
            self.trigger('joint fault %s' % ', '.join(
                n for i, n in enumerate(JOINTS) if (self.joint_faults(s) >> i) & 1))

    @staticmethod
    def joint_faults(s):
        """A bit per joint in JOINTS: stepper driver fault or safety event, servo error."""
        bits = 0
        base = s.get('omnibase') or {}
        eoa = s.get('end_of_arm') or {}
        for i, name in enumerate(JOINTS):
            if name in ('lift', 'arm'):
                j = (s.get(name) or {}).get('motor') or {}
            elif name.startswith('wheel'):
                j = base.get(name) or {}
            else:
                j = eoa.get(name) or {}
            if j.get('is_drv_fault') or j.get('in_safety_event') or any(j.get(k) for k in SERVO_BITS[:8]):
                bits |= 1 << i
        return bits

    def power_events(self, pp, t):
        events = (pp.get('power_event_log') or {}).get('events') or []
        if events and self.last_power_seq is not None and events[-1]['sequence'] < self.last_power_seq:
            self.last_power_seq = None
        for e in events:
            if self.last_power_seq is None or e['sequence'] > self.last_power_seq:
                self.pending.append(records.record(KIND_POWER_EVENT, t, POWER_EVENT.pack(
                    e['sequence'], e['timestamp_ms'], e['event_id'], e['source_raw'],
                    e['power_state'], e['data0'], e['data1'])))
        if events:
            self.last_power_seq = max(self.last_power_seq or 0, events[-1]['sequence'])

    def on_kernel_line(self, line):
        """A journalctl -o short-unix line: '<epoch.us> <host> kernel: <message>'."""
        stamp, _, rest = line.partition(' ')
        message = rest.split('kernel: ', 1)[-1].strip()
        if not KERNEL_LINE.search(message):
            return
        message = MAC.sub('xx:xx:xx:xx:xx:xx', message)
        self.event('kernel: %s' % message, int(float(stamp) * 1_000_000))
        m = USB_LINE.search(message)
        if m:
            counts = self.usb_counts.setdefault(m.group(1), [0, 0, 0])
            counts[0 if m.group(2) == 'reset' else 1 if m.group(2) == 'USB disconnect' else 2] += 1
        if m or 'Link is Down' in message:
            self.trigger(message[:60])

    def on_health(self, host_values, nets):
        t, now = self.now_us(), self.mono_us()
        if self.last_status_us is not None and not self.silent and now - self.last_status_us > SILENT_S * 1_000_000:
            self.silent = True
            self.event('server status silent for %.1f s' % ((now - self.last_status_us) / 1e6), t)
            self.trigger('server silent')
        if self.last is not None and not self.silent:
            self.put(KIND_POWER, t, pack_power(self.last.get('power_periph') or {}))
            self.put(KIND_SERVO, t, pack_servo(self.last.get('end_of_arm') or {}))
        loop = self.last['server']['control_loop'] if self.last is not None and not self.silent else {}
        self.put(KIND_HOST, t, HOST.pack(
            *host_values, num(loop.get('execution_time_s', math.nan)) * 1000,
            num(loop.get('avg_rate_hz')), loop.get('missed_loops', 0), self.status_gaps))
        self.pending.extend(records.record(KIND_NET, t, n) for n in nets)
        devices = set(glob.glob('/dev/hello-*'))
        for d in sorted(self.devices - devices):
            self.event('device gone %s' % d, t)
        for d in sorted(devices - self.devices):
            self.event('device back %s' % d, t)
        if self.devices - devices:
            self.trigger('device gone')
        self.missing = (self.missing | self.devices) - devices
        self.devices = devices
        if self.usb_counts != self.usb_written:
            self.pending.extend(records.record(KIND_USB, t, USB.pack(port.encode()[:16], *c))
                                for port, c in sorted(self.usb_counts.items()))
            self.usb_written = {k: list(v) for k, v in self.usb_counts.items()}

    def take(self):
        out, self.pending = sorted(self.pending, key=lambda r: r[1]), []
        return out


def counters(s):
    """Serial errors and contacts counted since the server started."""
    base, eoa = s.get('omnibase') or {}, s.get('end_of_arm') or {}
    motors = [m for m in [(s.get(n) or {}).get('motor') for n in ('lift', 'arm')]
              + [base.get('wheel_%d' % i) for i in range(3)] if m]
    links = [d['transport'][k] for d in motors + [s.get('power_periph') or {}] if d.get('transport') for k in ('sync', 'async')]
    servo = eoa.get('comm_errors') or {}
    return {'serial errors per min': sum(k['read_error'] + k['write_error'] for k in links)
            + servo.get('n_rx', 0) + servo.get('n_tx', 0),
            'contacts per min': sum(m['guarded_event'] for m in motors)}


def joint_values(s):
    """Tracking error and current of every joint that is moving."""
    out = {}
    base, eoa = s.get('omnibase') or {}, s.get('end_of_arm') or {}
    for name in JOINTS:
        j = (s.get(name) or {}).get('motor') if name in ('lift', 'arm') else base.get(name) or eoa.get(name)
        if j and j.get('is_moving_filtered', j.get('is_moving')):
            if 'err' in j:
                out['tracking error (rad)', name] = abs(j['err'])
            out['current (A)', name] = abs(j['current'] if 'current' in j else j['current_mA'] / 1000)
    return out


def lidar_interface(ip, route='/proc/net/route'):
    """The interface whose own subnet holds the lidar, or None."""
    addr = struct.unpack('<I', socket.inet_aton(ip))[0]
    with open(route) as f:
        for line in f.readlines()[1:]:
            name, dest, _, _, _, _, _, mask = line.split()[:8]
            if int(mask, 16) and addr & int(mask, 16) == int(dest, 16):
                return name
    return None


def round_trip_ms(lidar_ips):
    """Median round trip time the kernel keeps for the open TCP connections to other machines."""
    out = subprocess.run(['ss', '-tinH', 'state', 'established'], capture_output=True, text=True).stdout
    rtts, peer = [], ''
    for line in out.splitlines():
        if not line.startswith('\t'):
            peer = line.split()[3].rsplit(':', 1)[0].strip('[]')
        elif not peer.startswith(('127.', '::1', '::ffff:127.')) and peer not in lidar_ips:
            rtts += [float(v) for v in re.findall(r' rtt:([\d.]+)', line)]
    return median(rtts) if rtts else None


class Monitor:
    """Runs the power state, the alert rules and the baselines on the collector's latest status.
    Keeps state.json (now), events.jsonl (every change) and baselines.json beside the records."""

    def __init__(self, collector, store_dir, params, boot_id):
        self.c = collector
        self.p = params
        self.boot_id = boot_id
        self.robot = socket.gethostname().rsplit('-', 1)[-1]
        self.state_path = os.path.join(store_dir, 'state.json')
        self.events_path = os.path.join(store_dir, 'events.jsonl')
        self.learned_path = os.path.join(store_dir, 'baselines.json')
        last = read_json(self.state_path)
        if last:
            last['off_h'] = max(collector.now_us() / 1e6 - last['t'], 0) / 3600
        self.power = PowerState(params['power_state'])
        self.rules = AlertRules(params['alerts'], last if last and last['boot'] != boot_id and last['soc'] is not None else None)
        self.baselines = Baselines(params['baselines'], read_json(self.learned_path))
        self.power_now = None
        self.prev = None         # (t, counters, lidar packets)
        self.lidar_if = None
        self.next_write = self.next_save = 0
        self.slow = {}

    def tick(self, t, host_values, nets):
        c = self.c
        if c.last is None or not (c.last.get('power_periph') or {}).get('voltage'):
            return
        pp = c.last['power_periph']
        if c.silent:   # what the server said last is not how things are
            pp = dict(pp, voltage=math.nan, battery_current=math.nan, battery_soc=math.nan)
        before, self.power_now = self.power_now, self.power.update(t, pp)
        s = sample_of(dict(c.last, power_periph=pp), self.power_now['state'], c.missing, c.silent, read_int(THROTTLE_MS))
        changes = [(name, self.p['alerts'][name]['kind'], level, text) for name, level, text in self.rules.update(t, s)]
        if not c.silent:
            changes += [(name, kind, 'warn', text) for name, kind, text in
                        self.baselines.update(t, self.values(t, host_values, nets),
                                              all(level != 'fault' for _, level, _ in self.rules.active.values()))]
        for name, kind, level, text in changes:
            self.event(name, kind, level, 'raised' if text else 'cleared', text, bool(text))
            if text and level == 'fault':
                c.trigger('alert %s' % name)
        changed = before is not None and before['state'] != self.power_now['state']
        if changed:
            state = self.power_now['state']
            self.event('power_state', 'power', 'warn' if state in ('on_power_discharging', 'check') else 'info', state,
                       self.power_now['reason'], state == 'on_power_discharging')
        if changes or changed or t >= self.next_write:
            self.next_write = t + STATE_PERIOD_S
            self.write_state(t, s)
        if t >= self.next_save:
            self.next_save = t + 600
            write_json(self.learned_path, self.baselines.learned)

    def event(self, name, kind, level, state, reason, active):
        line = json.dumps({'id': name, 't': self.c.now_us() / 1e6, 'kind': kind, 'level': level, 'state': state,
                           'reason': reason, 'active': active})
        self.c.event('alert ' + line)
        with open(self.events_path, 'a') as f:
            f.write(line + '\n')

    def write_state(self, t, s, clean=False):
        wall = self.c.now_us() / 1e6
        s = dict(s, **{k: None if math.isnan(s[k]) else round(s[k], 2) for k in ('battery_soc', 'voltage', 'battery_current')})
        full = None
        if self.power_now['state'] == 'charging' and s['battery_soc'] is not None:
            full = round((100 - s['battery_soc']) / 100 * self.p['alerts']['pack_ah'] / max(self.rules.amps, 0.5) * 60)
        empty = self.rules.minutes_left() if self.rules.good and self.power_now['state'] != 'check' else None
        active = [(k, self.p['alerts'][k]['kind'], level, since, text) for k, (since, level, text) in self.rules.active.items()]
        active += [(k, kind, 'warn', since, text) for k, (since, kind, text) in self.baselines.active.items()]
        write_json(self.state_path, {
            'v': 1, 't': wall, 'robot': self.robot, 'boot': self.boot_id, 'clean': clean,
            'power': dict(self.power_now, since=wall - (t - self.power_now['since'])),
            'soc': s['battery_soc'], 'voltage': s['voltage'], 'battery_current': s['battery_current'],
            'min_to_empty': None if empty is None else round(empty), 'min_to_full': full, 'loop_hz': round(s['loop_hz'], 1),
            'values': {k: round(v, 4) for k, v in self.baselines.latest.items()},
            'learning': sorted(k for k, b in self.baselines.learned.items() if 'readings' in b),
            'alerts': [{'id': k, 'kind': kind, 'level': level, 'since': wall - (t - since), 'reason': text}
                       for k, kind, level, since, text in active]})

    def stop(self, t):
        if self.power_now:
            self.write_state(t, sample_of(self.c.last, self.power_now['state']), clean=True)
            write_json(self.learned_path, self.baselines.learned)

    def values(self, t, host_values, nets):
        """The numbers with a baseline, as {(kind, name): value}."""
        status, loop = self.c.last, self.c.last['server']['control_loop']
        out = joint_values(status)
        out['loop time (ms)', ''] = loop['execution_time_s'] * 1000
        out['loop jitter (Hz)', ''] = loop['std_rate_hz']
        out['CPU load (%)', ''] = host_values[0]
        if not math.isnan(host_values[4]):
            out['CPU temperature (C)', ''] = host_values[4]
        packets = None
        for n in nets:
            v = NET.unpack(n)
            name = v[0].rstrip(b'\0').decode()
            if v[3]:
                out['Wi-Fi level (dBm)', name] = v[3]
            if name == self.lidar_if:
                packets = v[6 + NET_STATS.index('rx_packets')]
        now = counters(status)
        if self.prev is None or t >= self.prev[0] + STATE_PERIOD_S:
            ips = self.p['lidar_ips']
            self.lidar_if = lidar_interface(ips[0])
            self.slow = {}
            rtt = round_trip_ms(ips)
            if rtt is not None:
                self.slow['round trip (ms)', ''] = rtt
            if self.prev is not None:
                dt = t - self.prev[0]
                for k, n in now.items():
                    if n >= self.prev[1][k]:
                        self.slow[k, ''] = (n - self.prev[1][k]) * 60 / dt
                if packets is not None and self.prev[2] is not None and packets - self.prev[2] > 10 * dt:
                    self.slow['lidar packets per s', ''] = (packets - self.prev[2]) / dt
            self.prev = (t, now, packets)
        out.update(self.slow)
        return out


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def write_json(path, data):
    with open(path + '.tmp', 'w') as f:
        json.dump(data, f)
    os.replace(path + '.tmp', path)


def open_live():
    """The live stream: each record encoded, with its kind as the first byte for subscribers to filter on."""
    setup_shared_directory(Path(SERVER_ZMQ_SOCKET_DIR))   # the server may start after us
    sock = zmq.Context.instance().socket(zmq.PUB)
    sock.setsockopt(zmq.SNDHWM, 200)
    sock.bind('ipc://%s' % PORT_LIVE)
    os.chmod(PORT_LIVE, 0o600)
    return sock


def live():
    """Print the live stream, one JSON object a line."""
    sock = zmq.Context.instance().socket(zmq.SUB)
    sock.setsockopt(zmq.SUBSCRIBE, b'')
    sock.connect('ipc://%s' % PORT_LIVE)
    while True:
        (kind, t_us, payload), = records.read_all(sock.recv()[1:])
        print(json.dumps({'t': t_us / 1e6, 'kind': KIND_NAMES[kind], **fields(kind, payload)}), flush=True)


def read_temps(paths):
    return tuple(read_int(p) / 1000 if p else math.nan for p in paths)


def host_values(store_dir, temps_c, me):
    return (psutil.cpu_percent(), os.getloadavg()[0], psutil.virtual_memory().available / 2**20,
            psutil.disk_usage(store_dir).free / 2**20, *temps_c, me.cpu_percent())


def write(store, recs):
    by_day = collections.defaultdict(list)
    for r in recs:
        by_day[records.day_of(r[1])].append(r)
    for chunk in by_day.values():
        store.write_chunk(chunk)


def run(store_dir, max_mb):
    from stretch4_body.core.robot_params import RobotParams   # needs the robot's fleet folder
    os.makedirs(store_dir, mode=0o700, exist_ok=True)
    store = records.DayFiles(store_dir)
    for path in glob.glob(os.path.join(store_dir, 'records-*.sr')):
        store.repair(path[-11:-3])
    live_socket = open_live()
    collector = Collector(publish=lambda rec: live_socket.send(bytes([rec[0]]) + rec[3]))
    with open('/proc/sys/kernel/random/boot_id') as f:
        boot_id = f.read().strip()
    collector.event('collector start body=%s boot=%s monotonic=%.3f' % (__version__, boot_id, time.monotonic()))

    params = RobotParams.get_params()[1]
    monitor = Monitor(collector, store_dir, dict(
        params['data_collector'], lidar_ips=params['sentry_lidar_idle']['lidar_ips']), boot_id)

    save = []
    signal.signal(signal.SIGUSR1, lambda *_: save.append(1))
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))

    journal = subprocess.Popen(
        ['journalctl', '-f', '-o', 'short-unix', '_TRANSPORT=kernel',
         '--cursor-file', os.path.join(store_dir, 'journal.cursor')]
        + ([] if os.path.exists(os.path.join(store_dir, 'journal.cursor')) else ['-n', '0']),
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
    journal_fd = journal.stdout.fileno()
    partial = b''
    reader = ServerStatusReader()
    poller = zmq.Poller()
    poller.register(journal_fd, zmq.POLLIN)
    temps = find_temp_inputs()
    me = psutil.Process()
    psutil.cpu_percent()
    me.cpu_percent()
    next_health = next_write = next_temp = time.monotonic()
    next_trim = next_write + 60
    offset = time.time() - time.monotonic()
    try:
        while not stop:
            if reader.socket is None and reader.open():
                poller.register(reader.socket, zmq.POLLIN)
            for sock, _ in poller.poll(100):
                if sock == journal_fd:
                    data = os.read(journal_fd, 65536)
                    if not data:
                        poller.unregister(journal_fd)
                        collector.event('kernel journal ended')
                    *lines, partial = (partial + data).split(b'\n')
                    for line in lines:
                        collector.on_kernel_line(line.decode(errors='replace'))
                else:
                    collector.on_status(reader.socket.recv_pyobj())
            if save:
                save.clear()
                collector.trigger('requested')
            now = time.monotonic()
            if now >= next_temp:
                next_temp += TEMP_PERIOD_S
                temps_c = read_temps(temps)
            if now >= next_health:
                next_health += HEALTH_PERIOD_S
                host, nets = host_values(store_dir, temps_c, me), net_records()
                collector.on_health(host, nets)
                monitor.tick(now, host, nets)
                step = time.time() - time.monotonic() - offset
                if abs(step) > 0.5:
                    collector.event('wall clock stepped %+.3f s' % step)
                    offset += step
            if now >= next_write:
                next_write += 1.0
                write(store, collector.take())
            if now >= next_trim:
                next_trim += 60
                store.trim(max_mb * 2**20, records.day_of(wall_us()))
    finally:
        collector.event('collector stop')
        write(store, collector.take())
        journal.terminate()
        reader.close()
        monitor.stop(time.monotonic())


def decode(kind, payload):
    if kind == KIND_EVENT:
        return payload.decode(errors='replace')
    if kind == KIND_JOINTS:
        (sid,) = struct.unpack_from('<I', payload)
        parts = ['status %d' % sid]
        for name, (p, v, a, e, flags) in zip(JOINTS, JOINT.iter_unpack(payload[4:])):
            if not math.isnan(p):
                parts.append('%s %.4f %.4f %.2fA %.1f%% 0x%x' % (name, p, v, a, e, flags))
        return '  '.join(parts)
    if kind == KIND_ROBOT:
        v = ROBOT.unpack(payload)
        pos = ' '.join('%s=%.4f' % (n, p) for n, p in zip(ROBOT_JOINTS, v[2:10]) if not math.isnan(p))
        return 'flags=0x%x contact=0x%x %s odom=%.3f,%.3f,%.3f vel=%.3f,%.3f,%.3f %.2fV bumps=%d force=%.1f,%.1f loop=%.2fms cpu=%.0fC' % (
            v[0], v[1], pos, *v[10:16], v[16], v[17], v[18], v[19], v[20], v[21])
    if kind == KIND_POWER_EVENT:
        return 'seq=%d pimu_ms=%d id=%d source=%d state=%d data0=%d data1=%d' % POWER_EVENT.unpack(payload)
    if kind == KIND_POWER:
        v = POWER.unpack(payload)
        flags = [k for i, k in enumerate(POWER_FLAGS) if (v[16] >> i) & 1]
        return ' '.join('%s=%.3f' % kv for kv in zip(POWER_FLOATS, v[:12])) + \
            ' soc=%d soh=%d power_state=%d state=0x%x bumps=%d %s' % (*v[12:16], v[17], ','.join(flags))
    if kind == KIND_HOST:
        return ' '.join('%s=%.4g' % kv for kv in zip(HOST_FIELDS, HOST.unpack(payload)))
    if kind == KIND_NET:
        v = NET.unpack(payload)
        return '%s up=%d carrier=%d level=%d speed=%d carrier_changes=%d %s' % (
            v[0].rstrip(b'\0').decode(), *v[1:6], ' '.join('%s=%d' % kv for kv in zip(NET_STATS, v[6:])))
    if kind == KIND_SERVO:
        return ' '.join('%s=%.0fC' % nc for nc in zip(SERVOS, SERVO.unpack(payload)) if not math.isnan(nc[1]))
    if kind == KIND_USB:
        v = USB.unpack(payload)
        return '%s resets=%d disconnects=%d errors=%d' % (v[0].rstrip(b'\0').decode(), *v[1:])
    return payload.hex()


def fields(kind, payload):
    """A record as a dict for the live stream; NaN becomes null."""
    if kind == KIND_POWER:
        v = POWER.unpack(payload)
        out = dict(zip(POWER_FLOATS, v[:12]), battery_soc=v[12], power_state=v[14],
                   **{k: bool(v[16] >> i & 1) for i, k in enumerate(POWER_FLAGS)})
    elif kind == KIND_HOST:
        out = dict(zip(HOST_FIELDS, HOST.unpack(payload)))
    elif kind == KIND_ROBOT:
        v = ROBOT.unpack(payload)
        out = dict(zip(ROBOT_JOINTS, v[2:10]), flags=v[0], contact=v[1], odom=v[10:13], vel=v[13:16],
                   voltage=v[16], bumps=v[17], lift_force=v[18], arm_force=v[19], loop_ms=v[20])
    else:
        return {'text': decode(kind, payload)}
    return {k: None if isinstance(v, float) and math.isnan(v) else v for k, v in out.items()}


def parse_time(text):
    """'30m', '2h' or '1d' ago, or a local ISO time such as '2026-12-17 14:05'."""
    m = re.fullmatch(r'(\d+)([mhd])', text)
    if m:
        return wall_us() - int(m.group(1)) * {'m': 60, 'h': 3600, 'd': 86400}[m.group(2)] * 1_000_000
    return int(datetime.datetime.fromisoformat(text).timestamp() * 1_000_000)


def build_parser():
    fleet = os.getenv('HELLO_FLEET_PATH', os.path.expanduser('~'))
    parser = argparse.ArgumentParser(
        prog='stretch_data_collector',
        description='Record robot and host health in Stretch records, or read them back. '
                    'With no option it runs the collector (the hello-data-collector user service).')
    parser.add_argument('--dir', default=os.path.join(fleet, 'log', 'stretch_records'),
                        help='the record store (default $HELLO_FLEET_PATH/log/stretch_records)')
    parser.add_argument('--max-mb', type=int, default=2048, help='store size cap, oldest days go first')
    parser.add_argument('--print', action='store_true', help='print records as text')
    parser.add_argument('--bundle', metavar='FILE', help='write the records of the window to one file for support')
    parser.add_argument('--file', help='read a bundle instead of the store')
    parser.add_argument('--from', dest='start', default='1h', help="window start: '30m', '2h', '1d' ago or '2026-12-17 14:05' (default 1h)")
    parser.add_argument('--to', dest='end', help='window end (default now)')
    parser.add_argument('--kind', action='append', choices=sorted(KIND_NAMES.values()), help='only these kinds')
    parser.add_argument('--live', action='store_true', help='print the live stream as JSON lines')
    parser.add_argument('--relearn', action='store_true', help='forget the learned baselines, after a repair')
    parser.add_argument('--save', action='store_true', help='ask the running collector to save its 100 Hz ring now')
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    if args.save:
        return subprocess.call(['systemctl', '--user', 'kill', '--kill-whom=main', '-s', 'USR1', 'hello-data-collector'])
    if args.live:
        return live()
    if args.relearn:
        unit = ['systemctl', '--user']
        subprocess.call(unit + ['stop', 'hello-data-collector'])
        write_json(os.path.join(args.dir, 'baselines.json'), {})
        return subprocess.call(unit + ['start', 'hello-data-collector'])
    if not (args.print or args.bundle or args.file):
        run(args.dir, args.max_mb)
        return 0
    start, end = parse_time(args.start), parse_time(args.end) if args.end else wall_us()
    kinds = {k for k, n in KIND_NAMES.items() if n in args.kind} if args.kind else None
    if args.file:
        with open(args.file, 'rb') as f:
            recs = [r for r in records.read_all(f.read())
                    if start <= r[1] <= end and (kinds is None or r[0] in kinds)]
    else:
        recs = records.DayFiles(args.dir).read(start, end, kinds)
    if args.bundle:
        with open(args.bundle, 'wb') as f:
            os.fchmod(f.fileno(), 0o600)
            f.write(b''.join(records.encode(*r) for r in recs))
        print('%d records written to %s; read with: stretch_data_collector --print --file %s --from 1d'
              % (len(recs), args.bundle, args.bundle))
    if args.print or not args.bundle:
        for kind, t_us, payload in recs:
            stamp = datetime.datetime.fromtimestamp(t_us / 1e6).strftime('%Y-%m-%d %H:%M:%S.%f')
            print('%s %-11s %s' % (stamp, KIND_NAMES.get(kind, hex(kind)), decode(kind, payload)))
    return 0


if __name__ == '__main__':
    sys.exit(main())

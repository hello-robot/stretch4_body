"""stretch_data_collector: the 100 Hz ring saved around a runstop, run-only robot view,
kernel lines, interface counters and a support bundle read back. No server, no devices."""
import copy
import json
import os

from stretch4_body.core import records
from stretch4_body.robot.robot_params_SE4 import nominal_params
from stretch4_body.tools import stretch_data_collector as dc

FIXTURE = os.path.join(os.path.dirname(__file__), 'fixtures', 'status_sample_4032_20260602.json')


def sample():
    s = json.load(open(FIXTURE))
    s = s[0] if isinstance(s, list) else s
    s['server']['lease_holder'] = 'None'
    s['routines']['active_routine'] = 'routine_nop'
    s['power_periph']['runstop_event'] = False
    return s


class Clock:
    def __init__(self):
        self.t = 1_781_000_000_000_000

    def __call__(self):
        return self.t


def feed(c, clock, s, n):
    for _ in range(n):
        s['server']['status_id'] += 1
        clock.t += 10_000
        c.on_status(copy.deepcopy(s))


def test_runstop_saves_the_ring_before_and_the_window_after():
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    s = sample()
    feed(c, clock, s, 500)
    assert [r for r in c.take() if r[0] == dc.KIND_JOINTS] == []
    s['power_periph']['runstop_event'] = True
    feed(c, clock, s, 1)
    feed(c, clock, s, dc.POST_TRIGGER_S * 100 + 50)
    got = c.take()
    joints = [r for r in got if r[0] == dc.KIND_JOINTS]
    assert len(joints) == 501 + dc.POST_TRIGGER_S * 100
    assert len({r[1] for r in joints}) == len(joints)
    assert any(r[2].startswith(b'runstop on') for r in got if r[0] == dc.KIND_EVENT)
    assert [r for r in got if r[0] == dc.KIND_ROBOT] == []


def test_a_clock_set_back_an_hour_changes_no_interval():
    wall, mono = Clock(), Clock()
    c = dc.Collector(now_us=wall, mono_us=mono)
    s = sample()
    s['server']['lease_holder'] = 'client-1'
    c.trigger('requested')
    wall.t -= 3600 * 1_000_000
    feed(c, mono, s, (dc.POST_TRIGGER_S + 10) * 100)
    got = c.take()
    assert len([r for r in got if r[0] == dc.KIND_JOINTS]) == dc.POST_TRIGGER_S * 100
    assert len([r for r in got if r[0] == dc.KIND_ROBOT]) == (dc.POST_TRIGGER_S + 10) * 20


def test_robot_view_at_20_hz_while_a_client_holds_the_lease():
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    s = sample()
    s['server']['lease_holder'] = 'client-1'
    feed(c, clock, s, 100)
    robot = [r for r in c.take() if r[0] == dc.KIND_ROBOT]
    assert len(robot) == 20
    assert 'lift=%.4f' % s['lift']['pos'] in dc.decode(dc.KIND_ROBOT, robot[0][2])


def test_kernel_lines_become_events_and_usb_counts():
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    c.on_kernel_line('1781000000.500000 robot kernel: usb 3-7.3: reset high-speed USB device number 9 using xhci_hcd')
    c.on_kernel_line('1781000001.000000 robot kernel: wlo1: disconnect from AP 00:11:22:33:44:55 for new auth')
    c.on_kernel_line('1781000002.000000 robot kernel: audit: type=1400 apparmor="DENIED"')
    events = [r for r in c.take() if r[0] == dc.KIND_EVENT and r[2].startswith(b'kernel')]
    assert [r[1] for r in events] == [1_781_000_000_500_000, 1_781_000_001_000_000]
    assert b'00:11' not in events[1][2]
    assert c.usb_counts == {'3-7.3': [1, 0, 0]}


def test_interface_counters_from_sysfs(tmp_path):
    eth = tmp_path / 'enp86s0'
    (eth / 'statistics').mkdir(parents=True)
    for name, value in (('operstate', 'up'), ('carrier', '1'), ('speed', '1000'), ('carrier_changes', '7')):
        (eth / name).write_text(value + '\n')
    for i, k in enumerate(dc.NET_STATS):
        (eth / 'statistics' / k).write_text('%d\n' % i)
    (tmp_path / 'lo').mkdir()
    text = dc.decode(dc.KIND_NET, dc.net_records(str(tmp_path), str(tmp_path / 'none'))[0])
    assert text.startswith('enp86s0 up=1 carrier=1 level=0 speed=1000 carrier_changes=7')
    assert 'rx_crc_errors=8' in text


def test_bundle_reads_back(tmp_path, capsys):
    store = records.DayFiles(str(tmp_path))
    t = dc.wall_us() - 60_000_000
    store.write_chunk([records.record(dc.KIND_EVENT, t, b'runstop on cause=None'),
                       records.record(dc.KIND_JOINTS, t + 1, dc.pack_joints(sample()))])
    out = str(tmp_path / 'bundle.sr')
    assert dc.main(['--dir', str(tmp_path), '--bundle', out, '--from', '5m']) == 0
    assert dc.main(['--file', out, '--print', '--from', '5m', '--kind', 'event']) == 0
    lines = capsys.readouterr().out.splitlines()
    assert lines[0].startswith('2 records written')
    assert lines[1].endswith('event       runstop on cause=None')


HOST = (10.0, 0.5, 9000.0, 50000.0, 60.0, 40.0, 1.5)


def test_health_tick_writes_power_and_a_device_gone_saves_the_ring(monkeypatch):
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    c.devices = {'/dev/hello-motor-lift'}
    monkeypatch.setattr(dc.glob, 'glob', lambda pattern: [])
    feed(c, clock, sample(), 1)
    c.on_health(HOST, [])
    got = c.take()
    power = [r for r in got if r[0] == dc.KIND_POWER]
    assert 'soc=100 soh=99' in dc.decode(dc.KIND_POWER, power[0][2])
    assert [r[2] for r in got if r[0] == dc.KIND_EVENT][:2] == [b'device gone /dev/hello-motor-lift',
                                                               b'save 100 Hz ring: device gone']


def test_a_parallel_gripper_is_recorded_with_its_temperature():
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    s = sample()
    s['end_of_arm']['parallel_gripper'] = dict(s['end_of_arm'].pop('stretch_gripper'), temp=61.0)
    feed(c, clock, s, 1)
    c.on_health((0.0,) * 7, [])
    servo, = [r for r in c.take() if r[0] == dc.KIND_SERVO]
    assert dc.decode(servo[0], servo[2]) == 'wrist_yaw=37C wrist_pitch=35C wrist_roll=37C parallel_gripper=61C'
    assert 'parallel_gripper' in dc.decode(dc.KIND_JOINTS, dc.pack_joints(s))
    assert dc.sample_of(s, 'charging')['servo_temps']['parallel_gripper'] == 61.0


def test_a_silent_server_is_an_event_and_stops_power_records():
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    feed(c, clock, sample(), 1)
    c.take()
    clock.t += 2_000_000
    c.on_health(HOST, [])
    got = c.take()
    assert [r for r in got if r[0] == dc.KIND_POWER] == []
    assert [r[2] for r in got if r[0] == dc.KIND_EVENT] == [b'server status silent for 2.0 s',
                                                           b'save 100 Hz ring: server silent']
    assert 'loop_ms=nan' in dc.decode(dc.KIND_HOST, [r for r in got if r[0] == dc.KIND_HOST][0][2])


def test_power_events_after_a_pimu_reboot_are_kept():
    clock = Clock()
    c = dc.Collector(now_us=clock, mono_us=clock)
    s = sample()

    def log(*seqs):
        s['power_periph']['power_event_log'] = {'events': [
            {'sequence': q, 'timestamp_ms': 0, 'event_id': 2, 'source_raw': 0, 'power_state': 0,
             'data0': 0, 'data1': 0} for q in seqs]}
    log(40, 41)
    feed(c, clock, s, 1)
    log(1)
    feed(c, clock, s, 1)
    seqs = [dc.POWER_EVENT.unpack(r[2])[0] for r in c.take() if r[0] == dc.KIND_POWER_EVENT]
    assert seqs == [40, 41, 1]


def test_monitor_writes_state_and_events(tmp_path, monkeypatch):
    clock = Clock()
    live = []
    c = dc.Collector(now_us=clock, mono_us=clock, publish=live.append)
    monkeypatch.setattr(dc, 'round_trip_ms', lambda lidar_ips: 12.0)
    monkeypatch.setattr(dc, 'lidar_interface', lambda ip: None)
    params = dict(nominal_params['data_collector'], lidar_ips=['192.168.1.201'])
    m = dc.Monitor(c, str(tmp_path), params, 'boot-1')
    s = sample()
    s['power_periph'].update(battery_current=-3.4, charger_is_charging=True, battery_soc=93, voltage=26.2, voltage_36v0=36.5)
    c.on_status(s)
    for i in range(400):
        clock.t += 500_000
        m.tick(i / 2, HOST, [])
    state = json.load(open(tmp_path / 'state.json'))
    assert (state['power']['state'], state['power']['reason']) == ('on_power_discharging', 'pack -3.4 A, input 36 V')
    assert 'not_charging' in [a['id'] for a in state['alerts']]
    assert state['values']['round trip (ms)'] == 12.0
    events = [json.loads(line) for line in open(tmp_path / 'events.jsonl')]
    assert [e['state'] for e in events if e['id'] == 'power_state'] == ['on_power_discharging']
    assert any(r[0] == dc.KIND_EVENT and b'not_charging' in r[2] for r in live)

    c.silent = True
    for i in range(400, 430):
        m.tick(i / 2, HOST, [])
    state = json.load(open(tmp_path / 'state.json'))
    assert (state['power']['state'], state['soc']) == ('check', None)
    m.stop(220)
    assert json.load(open(tmp_path / 'state.json'))['clean']

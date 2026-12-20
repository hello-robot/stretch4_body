# Data Collector

`stretch_data_collector` records robot and host health on the robot, all the time, so a field problem can be answered from data. It runs as the user service `hello-data-collector` (installed by `stretch_apply_settings`, item `data-collector`), keeps everything on the robot and writes binary Stretch records, not JSON.

It never disturbs the robot:

* It reads the status `stretch_body_server` already publishes, through `ServerStatusReader` (`stretch4_body/core/server_status_reader.py`), a subscriber that sends nothing to the server. The server publishes every control cycle whether anyone listens or not (`RobotServer.publish_status_msg`, `stretch4_body/robot/robot_server.py:256`, PUB socket with `CONFLATE` in `stretch4_body/core/client_server.py:65`), so the collector adds no work to the control loop.
* It never opens a device. `/dev/hello-power-periph` and the motor ports stay with the server.
* The unit runs it on the two low-power E-cores of the NUC 15 (12 and 13; the server's control and transport threads keep to 0 to 11, `scheduling: {'cpus': 'p+e'}` in `robot_params_SE4.py`), at `Nice=19`, idle I/O class, with `MemoryMax=200M`.
* Measured on a desktop P-core with a Stretch 4 status sample: 34 us to unpickle a status and 21 us to turn it into records (CRC included), about 0.6 % of one core at 100 Hz. The low-power cores are about three times slower. Every record is encoded when it is made, so saving the ring is a single write, not a burst of work. Temperatures are read every 10 s, as reading them costs milliseconds.

## What is recorded

| Tier | Rate | Kept | Contents |
|---|---|---|---|
| joints | 100 Hz | RAM ring of the last 180 s, written to disk around a trigger: the ring before it and 30 s after | status id, then per joint (lift, arm, three wheels, wrist yaw, pitch, roll, gripper) position, velocity, current, effort and flags: the stepper's `diag` word, or the servo's error bits |
| robot | 20 Hz | disk, while a run is on (a client holds the lease or a routine runs) | the robot view, in the lab bridge's 82-byte layout: homed, runstop, contacts, joint positions, odometry, base velocity, voltage, bumps, lift and arm force, the server's last cycle time (in the bridge's `loop_ms_p95` slot), CPU temperature |
| power, servo, host, net, usb | 2 Hz | disk, always | Wrist and gripper servo temperatures. PIMU power: voltages, currents, SOC, SOH, power state, flag word, alerts. Host: CPU busy, load, free memory, free disk, CPU and NVMe temperatures, the collector's own CPU, server loop time and rate, missed loops, status messages missed. Every network interface: up, carrier, Wi-Fi level, speed, `carrier_changes` and the kernel error counters (`rx_crc_errors`, `rx_missed_errors`, drops and more). USB resets, disconnects and errors per port, as counted from kernel lines |
| events | as they happen | disk | runstop on and off with its cause, power state and power health changes, server state, routine and lease changes, server silent for 1 s, `/dev/hello-*` devices gone or back, PIMU power events (one record per firmware sequence number), wall clock steps, and kernel lines about links (`Link is Down`, igc `exceed max`), USB (disconnect, reset, enumeration failures, over-current), Wi-Fi (disconnect, deauthentication) and watchdogs |

Triggers for the 100 Hz ring: runstop on, a joint fault (stepper driver fault or safety event, servo error), a power state change, power health going to warn or fault, a device gone, a USB disconnect or reset, a link going down, the server going silent, the end of a run, and `stretch_data_collector --save`.

Kernel lines are read with `journalctl -f _TRANSPORT=kernel` from a saved cursor, so after a power cut the next start picks up the previous boot's last kernel lines. Only lines matching the patterns above are kept and MAC addresses are masked. Nothing from user programs is read.

## Is it charging

`stretch4_body/core/power_state.py` gives one answer for every display, from the battery's own current reading (`battery_current`):

| State | When |
|---|---|
| `charging` | current into the pack |
| `discharging` | current out of the pack, no input power |
| `on_power_resting` | input power, and no pack current, or the charger is off with the gauge at 95 % or more |
| `on_power_discharging` | input power, but the pack drains. This is the alarm |
| `check` | a reading contradicts the pack current, or the battery does not answer |

A new state shows after it lasted 10 s. Two fields that look right are not used to decide: `charger_is_charging` only says the charger is enabled with an input present, and `current_charge` can read over 1 A with no input. `current` is no second opinion either, the PIMU computes it from the pack current. The witnesses are the 36 V rail, the charger current against the pack's, the power board's own INA228 current (P14 firmware) and the voltage trend over 2 min.

## Alerts and baselines

The rules in `stretch4_body/core/alert_rules.py` run twice a second on the live status. Their thresholds are in `data_collector['alerts']` in `robot_params_SE4.py`. They cover the battery gauge against its voltage, a gauge jump or a hard stop across a restart, input lost at the dock, draining on power, time to empty, pack capacity and resistance, charger restarts, battery alarms and link, temperature, a wrist or gripper servo at 60 C (it cuts out at 72 C), a USB device gone, the server silent, a stalled joint, CPU throttling, loop rate and CPU current.

`stretch4_body/core/baselines.py` learns what is normal on this robot and warns on a drift: tracking error and current per moving joint, contacts, loop time and jitter, serial errors, CPU, lidar packets, Wi-Fi level and network round trip. It learns only while no alert is active, then stays fixed. After a repair, `stretch_data_collector --relearn` starts over. Wrist and gripper have no tracking error, as the server does not publish their target, and camera frame rates are not visible from outside the program that opened the camera.

Beside the records:

* `state.json`, replaced every 10 s and on every change: power state, gauge, minutes to empty or full, latest readings, active alerts.
* `events.jsonl`, one line per alert raised or cleared and per change of the power state.
* `baselines.json`, what was learned.

The robot sends nothing out by itself. `stretch_data_collector --live` prints the robot, power, servo, host and event records as JSON lines as they are made, from a socket only the robot's user can open.

## Format and size

Stretch records, the lab's binary format (`stretch4_body/core/records.py`). Each record is a 16-byte header, little endian: magic `SR`, version, kind, payload length u16, Modbus CRC-16 of the payload, host wall clock in microseconds u64. Records are written once a second as a chunk and synced; one file per UTC day, `records-YYYYMMDD.sr`, with a time index `records-YYYYMMDD.srx`. A power cut loses at most the last second; on start the collector cuts a torn chunk off the end of every day file and rebuilds its index from the data.

Kinds: `0x80` robot, `0x82` event (UTF-8 text), `0x84` joints, `0x85` PIMU power event (the firmware's 16-byte entry), `0x86` power, `0x87` host, `0x88` net, `0x89` usb, `0x8A` servo. Layouts are the `struct` definitions at the top of `stretch4_body/tools/stretch_data_collector.py`.

Store: `$HELLO_FLEET_PATH/log/stretch_records` (owner-only), above 2 GB (`--max-mb`) the oldest days are deleted, today's file is always kept. Without a run or trigger a day is about 100 MB with three network interfaces (the 2 Hz net records are most of it), so the cap holds about three weeks; each trigger adds up to 4 MB; a run adds about 7 MB an hour.

## Reading it

```bash
stretch_data_collector --print --from 30m                      # everything in the last 30 minutes
stretch_data_collector --print --from '2026-12-17 14:05' --to '2026-12-17 14:10' --kind event --kind joints
stretch_data_collector --save                                  # keep the last 180 s of 100 Hz data now
stretch_data_collector --bundle support.sr --from 2h           # one file for support, nothing leaves the robot by itself
stretch_data_collector --print --file support.sr --from 1d
```

## Relation to the status logger

`SentryStatusLogger` (see [Robot Status Data and Server Logs](primer_status_log.md)) runs inside the server, starts a `RobotClient` that polls the same published status at 100 Hz and writes every sample as JSON, about 87 MB a minute by that page's measurement, so its 5 GB cap holds about an hour. The collector keeps the same source at a fraction of the size and for weeks, and adds host, network, USB and kernel data the logger never had. Once the collector has proven itself on robots, the logger can be turned off (`sentry_status_logger.enabled: 0`); until then both run, and `stretch_power_diagnostics --from-log` still reads the logger's files.

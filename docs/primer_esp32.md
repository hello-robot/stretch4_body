# ESP32

The ESP32 on the power board sequences system power with the Pimu (sleep, wake,
shutdown, the NUC shutdown pulse, the 12V, aux 20V and lidar rails). It also
connects the robot to Wi-Fi and publishes battery and power state to Firebase,
from which a remote user can ask the robot to sleep or wake.

It has two links:

* **UART to the Pimu**: the power handshake. It works with the NUC off, so it
  stays on the Pimu.
* **USB to the host** (`/dev/hello-esp32`): an RPC link, the same transport the
  Pimu and steppers use. Firmware `hello-esp.v0.2.0p1` and later answer it.
  Older firmware only printed text and has no RPC.

## Firmware

The firmware (`stretch_firmware_ii/arduino/hello_esp`) runs three FreeRTOS tasks:

| task | priority | does |
|---|---|---|
| power | highest | Pimu UART link and power state machine |
| rpc | middle | host RPC on the USB port |
| `loop()` | lowest | Wi-Fi and Firebase, which can block for seconds |

So a slow TLS handshake can't delay a Pimu handshake or an RPC reply. Nothing
prints to the USB port, because the port carries the RPC. Messages go to a log
ring buffer that the host reads.

Build it with `compile_and_upload.py`, which uses
`USBMode=default,UploadMode=cdc,CDCOnBoot=cdc` (TinyUSB CDC on the USB port).
Without `CDCOnBoot=cdc` the RPC is not on the USB port.

## RPC

| RPC | gives / takes |
|---|---|
| board info | board variant, firmware version |
| status | power state, reset reason, heap, loop times, 12V/aux 20V rails, adapter, the outputs as last driven, the Pimu link (its last `Samd_Status`, freshness, UART counters) |
| Wi-Fi status | state, SSID, RSSI, channel, BSSID, IP/gateway/netmask/DNS, MAC, hostname, attempts, disconnects, last disconnect reason |
| Firebase status | state, publish counts, last error, command stream health (events, age, restarts), whether the clock is set, the last power command (id, action, result) |
| Wi-Fi config (get/set) | SSID and password, saved to flash or not, applied now or not |
| Firebase config (get/set) | database URL, fleet ID and robot key, and optionally a user to sign in as (API key, email, password). Needs `hello-esp.v0.2.7p1` or later (the data under `robots/<fleet ID>/power/<robot key>`) |
| config | publish period, Wi-Fi retry period, Wi-Fi/Firebase enable, log level. Pushed at startup, not saved |
| trigger | Wi-Fi reconnect/disconnect/forget, Firebase restart/forget, Wi-Fi scan, reboot, clear log |
| Wi-Fi scan | up to 20 networks, strongest first |
| log | the log entries since the last read |

The layouts are in `EspRpc.h` (firmware) and `subsystem/esp32.py` (Stretch Body).
`test/test_esp32_protocol.py` checks that they agree.

## Stretch Body

The ESP32 is not part of the robot server. Stretch Body talks to it only directly,
over `/dev/hello-esp32`, and one process at a time can have the port.

* `subsystem/esp32.py`, class `Esp32`: the direct API.
* `stretch_esp32_jog`: status and set-up, using `Esp32`. It talks only to the ESP32.
  It prints the status, then offers a menu:
  * `w`, configure Wi-Fi: shows the current connection and the networks the ESP32
    sees, then connects to the one picked from the list, asking for its password.
    It can also use the network the robot's computer is on (from NetworkManager),
    or a hidden network.
  * `f`, configure Firebase: shows the current Firebase connection, then sets up
    remote sleep and wake (see [Firebase set-up](#firebase-set-up)), or takes the
    settings as typed.
  * `s`, print the status: system, power, Pimu link, Wi-Fi and Firebase. Enter, or
    any other key, does the same.
  * `q`, quit.

  Both wizards try new settings before saving them. Settings that work are saved
  to the ESP32's flash, and only there (see [Credentials](#credentials)). If they
  don't work, the wizard puts the ESP32 back as it was, and nothing is saved.
* `stretch_system_check` opens the ESP32 for a moment to check the Pimu link,
  Wi-Fi and Firebase.

```python
from stretch4_body.subsystem.esp32 import Esp32
e = Esp32()
if e.startup():
    s = e.status
    print(s['wifi']['state_name'], s['wifi']['ip'], s['firebase']['state_name'])
    e.set_wifi_config('MyNetwork', 'my password')
    e.push_command()
    for entry in e.read_log() or []:
        print(entry['level_name'], entry['text'])
    e.stop()
```

`python3 -m stretch4_body.subsystem.esp32` prints the status and the ESP32 log.

### What the robot server still sees

The ESP32 also reports to the Pimu over their UART link, as before. The Pimu puts
that into its own status, so `PowerPeriph` (and `RobotClient.power_periph`) still
has, with no ESP32 code in the server:

| `PowerPeriph.status` | from the ESP32 |
|---|---|
| `voltage_12v0`, `voltage_aux_cpu` | 12V and aux 20V rail voltages |
| `adapter_connected`, `adapter_fault` | charger adapter inputs |
| `connected_to_network` | Wi-Fi connected |
| `connected_to_firebase` | Firebase ready |

### Remote sleep and wake

An app sleeps and wakes the robot through the Realtime Database. Each robot's data
is under `robots/<fleet ID>/power/<robot key>/` (`<fleet ID>` is its `HELLO_FLEET_ID`):
the app writes a command with a unique id to `power_system_requests/power_command`, and the ESP32
writes the outcome to `power_system_requests/power_command_ack` and the robot's
status, with a `last_seen` heartbeat, to `power_system_status`. The contract is in
`stretch_firmware_ii/arduino/hello_esp/README.md`, "Firebase". `stretch_esp32_jog`
shows the last command and the stream health under Firebase. Firebase `READY` means
the command stream is live; `STREAM_CONNECTING` means started, but commands won't
arrive yet.

#### Trying it from the Firebase console

Without an app, write the command in the console's **Data** tab, under
`robots/<fleet ID>/power/<robot key>/`. Sleep shuts down the NUC.

* **Sleep:** add `power_system_requests/power_command` with three children,
  `action` = `sleep`, `id` = `s1` and `acknowledged` = `false`, in one **Add**.
* **Wake:** delete `power_command`, then add it again with `action` =
  `wake`, `id` = `w1` and `acknowledged` = `false`. The robot acts only on a new write
  of the whole node with a new `id` (`s2`, `w2`, ...): editing one field of a command
  is ignored. Once it has seen a command, the robot sets its `acknowledged` to `true`,
  and ignores a command that is already acknowledged. Setting it back to `false`
  doesn't run the command again: the robot also keeps the last `id` it acted on. `ts`
  can be left out (the console can't write a server timestamp): while the robot is
  online, a command without one is carried out.

Then `power_system_requests/power_command_ack` goes `pending`, then `done`, and
`power_command/acknowledged` turns `true`. After a sleep,
`power_system_status/power_state` goes `active`, `going_to_sleep` (about 20 s while the
NUC shuts down), `sleeping`, and `last_seen` keeps advancing (Wi-Fi stays up). A wake
sent during `going_to_sleep` stays `pending` until the robot is asleep, then `done`;
the NUC takes about 20 s more to boot. A robot that is shut down (`shutting_down`, then
`last_seen` stops) can't be woken remotely: press its power button.

### Firebase set-up

Remote sleep and wake needs a Firebase project with a Realtime Database. The
customer guide is "Remote Power Management" in stretch4_docs; this is the same for
developers.

Each robot's data is under `robots/<fleet ID>/power/<robot key>`. The key is 32
random URL-safe characters (192 bits) that `stretch_esp32_jog` makes, and it is held
nowhere else in the database: the path is the secret. The rules
(`Esp32Firebase.rules()`) let a read or a write in at `power/<robot key>` (for a key
shaped like one: 22 to 64 of `A-Z a-z 0-9 - _`, `KEY_SHAPE`), and give no read on
`robots`, `robots/<fleet ID>` or `robots/<fleet ID>/power`, so nobody can list the keys,
shallow reads included. Reading or writing a robot's data needs its key, and the data
doesn't carry the key. The ESP32 checks Google's TLS certificates, so the key, which is
in every request's path, can't be read in transit.

Signing in is optional. With a Firebase user (`rules(sign_in=True)`), reads and writes
also need a signed-in user assigned to the robot, the way web teleop assigns users
(`Esp32Firebase.ASSIGNED`: `assignments/<uid>/robots/<fleet ID>` true, directly or
through `uids/<uid>`, or the fleet's robot account). Nobody can write `assignments`
through these rules.

Anyone can write under `power/<some key>`: data under a key no robot has does nothing,
but it takes space. A database's own read rule above the robot rules (such as
`".read": "auth != null"` on `robots/$fleetId`) lets whoever it lets in list the keys:
rules can't take a read back further down.

hello-esp firmware before v0.2.7p1 kept the key in `robots/<fleet ID>/robot_key` and
sent it in every write; it doesn't work with these rules.

`stretch_esp32_jog`, `f`, then `n` ("set up Firebase"):

1. Takes the fleet ID from `$HELLO_FLEET_ID`, and keeps the robot's key, or makes one.
2. Asks whether to sign in as a Firebase user as well. The default is no. The user is
   asked for once the project is known: with the CLI, the tool reads the project's
   Web API key from its web app (`Esp32Firebase.web_api_key`, via `apps:list WEB` and
   `apps:sdkconfig WEB`; it offers to add a "Stretch power" web app if there is none),
   links to the project's Authentication pages, and asks only for the email and
   password. By hand, it asks for the API key too. Sign-in goes through Google's
   Identity Toolkit (`accounts:signInWithPassword`), which needs the key to find the
   project. Rules cover the whole database: with sign-in, every robot on it must sign
   in, and the tool says so before it publishes them over the rules without. The tool
   reads `assignments/<uid>` for the robot's user (its UID from the sign-in) and, after
   asking, adds only `assignments/<uid>/robots/<fleet ID>` = true if it is missing.

   The database may be shared (with web teleop, say), so the tool writes only that.
   If `robots/<fleet ID>` has this tool's earlier layout (`robot_key`,
   `power_system_status`, `power_system_requests`; `Esp32Firebase.old_layout`), it
   offers to keep the key from `robot_key` (the default: apps that know it then only
   need the new path), and once the rules work, to delete the earlier data
   (`remove_value`).
3. Sets up the database:
   * **With the [Firebase CLI](https://firebase.google.com/docs/cli)** installed
     (recommended: `curl -sL https://firebase.tools | bash`, or with Node.js 20+
     `sudo npm install -g firebase-tools`, then `firebase login`), it offers to do it
     all: pick or create a project, find its Realtime Database, and get the rules
     in force. It checks the rules by what they do, from the robot's computer the way
     the ESP32 connects (`Esp32Firebase.rules_work`): `robots/<fleet ID>/power` can't
     be read, the robot can write its data (a delete of a node that isn't there) and
     read its commands, and with sign-in, neither works without signing in. If that fails, it
     reads the rules in force (`database:get /.settings/rules`, comments included):
     * a new database's default rules (locked, or a test-mode date) or this tool's
       own, earlier versions included: it asks, then publishes the robot rules in
       their place, saying first what that does to other robots on the database
       (`rules_switch_warning`);
     * other rules: it keeps them, and merges the robot rules in
       (`Esp32Firebase.merge_rules`). If they have a `robots` > `$<wildcard>` entry
       (web teleop's `$fleetId`, say), it adds `power` under it, renamed to that
       wildcard, replacing an earlier version of it and removing this tool's earlier
       `power_system_status` and `power_system_requests`; if not, it adds `robots` >
       `$fleetId`. Nothing else
       changes, but comments in the rules are lost, so it saves the current rules to
       `firebase_rules_<database>_<time>.json` in the robot's fleet folder first,
       shows what it adds, and asks. Rules that can't be read as JSON are left to you
       (the by-hand steps).

     Then it waits until the rules work before it gives the ESP32 the settings. The
     CLI can't create a project's first database, so for a new project it asks you
     to click Create Database in the console, then goes on. A new project's ID is
     checked first (`validate_project_id`), and asked again if it is malformed or
     Google refuses it. Right after creating a project, Firebase can't
     list its databases for a minute or so: the tool retries for up to 90 s (Ctrl-C
     sets up by hand). The CLI must be logged in
     (`firebase login`): if it isn't, or its login has expired, the tool says to run
     `firebase login` (or `firebase login --reauth`), and goes back to the Firebase
     menu. An expired login still shows in `firebase login:list`; the CLI's `--json`
     error hides the cause, so `Esp32Firebase.run_cli` runs the CLI in a temporary
     directory and looks in its `firebase-debug.log` (`FirebaseAuthError`). For other
     failures it shows Google's reason from that log (`api_error_reason`), read from
     API error responses only.
   * **Without it**, it says so, shows how to install it, and asks whether to set up
     by hand instead (the default goes back to the menu). By hand, it prints the
     steps for the console: create the project and the database (locked mode),
     publish the rules over the defaults or merge them into other rules (`p` in the
     menu prints them), and delete this tool's earlier data under
     `robots/<fleet ID>` if it is there. Then it asks for the database URL, and checks
     the rules the same way.

   The suggested project ID is `$HELLO_FLEET_ID-pwr-mgmt`, lowercase (e.g.
   `stretch-se4-4024-pwr-mgmt`). The URL prompts default to that project's default
   database, `https://<project ID>-default-rtdb.firebaseio.com` (a `us-central1`
   database; other locations use `<name>.<region>.firebasedatabase.app`).
4. Tries the settings, and saves them to the ESP32's flash if Firebase comes up
   (`READY`).
5. Prints what the app needs: the database URL, the fleet ID, the robot key, and the
   robot's data URL (`Esp32Firebase.data_url`). `a` in the menu shows them again. To
   revoke a key, set a new one on the robot (`n`) and in the app, then delete
   `robots/<fleet ID>/power/<old key>` in the console.

`c` in the Firebase menu prints curl commands and a Python example that sleep and
wake this robot through the database, with its data URL (the robot key in it) filled
in, and a sign-in step first if the robot signs in as a user, with `<password>` to fill
in. The Python `power('sleep')` / `power('wake')` writes the command with a new id and
`acknowledged: false`, and waits for `power_command_ack`. They are made by
`command_snippets()` in `stretch_esp32_jog`.

Several robots can share a database: run `n` on each. Each uses its fleet ID and its
own key, and the rules are put in force once.

If Firebase doesn't come up, the last error says why. `401 unauthorized`: the rules
refused the robot (are the robot rules in force, and with sign-in, is the robot's user
assigned to it?).

The rules and the CLI steps are in `subsystem/esp32.py`, class `Esp32Firebase`.
`test/test_esp32_protocol.py` checks the rules in the Realtime Database emulator
where Java and the emulator are installed (`firebase setup:emulators:database`).

### Credentials

The Wi-Fi and Firebase credentials (Wi-Fi password, robot key, and the
Firebase password) are secrets, so they are kept only in the ESP32's flash. Nothing
writes them to the robot parameters or `stretch_configuration_params.yaml`.
`Esp32.get_wifi_config()` and `get_firebase_config()` read them back, passwords
included. If the ESP32 loses them (a flash erase, a new board), set it up again:
Wi-Fi with `w`, and Firebase with `n`, which makes a new robot key for the app.

For firmware older than `hello-esp.v0.2.0p1`, the only route is through the Pimu:
`PowerPeriph.send_network_info(ssid, password)` /
`send_firebase_info(url, api_key, user_email, user_password)`, which take the
credentials as arguments. That route carries no robot key: the ESP32 keeps the key
it has. ESP32 reset and
bootloader also go through the Pimu, so they work whatever the ESP32 firmware is
doing: `PowerPeriph.set_esp32_reset()` / `set_esp32_fw_update()`, or `g` / `e` in
`stretch_power_periph_jog -d`.

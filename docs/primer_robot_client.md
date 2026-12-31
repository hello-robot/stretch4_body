# Robot Client API

The `stretch4_body/robot/robot_client.py` file defines the `RobotClient`, which serves as the **user-facing Python API** for interacting with the Stretch 4 robot. Whether you are writing a simple script to move an arm or developing a complex  autonomous behavior, `RobotClient` is the entry point.

The `RobotClient`, in your python script, talks to the `RobotServer` (started with the `stretch_body_server --daemon` command in a terminal on the robot) using [ZMQ](https://zeromq.org/). This is a **many-to-one relationship** with leases and priorities; you can have multiple RobotClient instances running at the same time, but the first one to connect to the server will hold the lease until it stops sending commands.

> Note: `stretch_gamepad_teleop` also uses `RobotClient` and has a higher priority than the default priorty setting for client instances. Commands from gamepad teleop will override commands from any other script.

## 1. Typical Usage of the `RobotClient`

The typical usage involves instantiating the `RobotClient`, calling `startup()` to establish connections to the robot server, executing your behavior, and finally calling `stop()` to cleanly close the connections:

```python
from stretch4_body.robot.robot_client import RobotClient

robot = RobotClient()

if not robot.startup():
    raise Exception("Could not start the robot client.")

if not robot.is_homed():
    if input('Home Stretch? Note: Joints will move! [y/n]') == 'y':
        robot.home() # Warning! This will move the robot joints!
        
print("Stretch 4 is ready!")

robot.stop()
```

Alternatively, you can use it as a context manager to handle the cleanup automatically:

```python
import time
from stretch4_body.robot.robot_client import RobotClient

# Using a context manager ensures stop() is called automatically
with RobotClient() as robot:
    # Check if the robot needs to be homed
    if not robot.is_homed():
    if input('Home Stretch? Note: Joints will move! [y/n]') == 'y':
        robot.home() # Warning! This will move the robot joints!
        
    print("Stretch 4 is ready!")
```

## 2. Accessing Subsystems

The `RobotClient` aggregates all of the robot's hardware components into individual **subsystem clients**.&#x20;

The primary subsystems relate directly to the `RobotClient` as attributes. For example, `robot.arm`, `robot.lift`, `robot.omnibase`, and `robot.end_of_arm`.

### Example: Commanding Subsystems

```python
with RobotClient() as robot:
    # Command the arm to extend to 0.3 meters
    robot.arm.move_to(0.3)
    
    # Command the lift to move up by 0.1 meters
    robot.lift.move_by(0.1)
```

> Note: If you command a joint to move, but the joint is not homed, **it will not move.** The subsystem command will return `False` and print a warning that the joint is not homed. To home the robot, run `robot.home()` in your code, or use the cli command `stretch_robot_home` in a terminal.

## 3. The User Control Loop Design Pattern

Stretch is designed around Client and Server control loops. The Client relies on two primary functions: `pull_status()` and `push_command()`to communicate with the Server.

1. **`pull_status()`**: Fetches the latest sensor data, joint positions, and state from the robot server and updates the `robot.status` dictionary.&#x20;
2. **`push_command()`**: Takes all commands queued up in the various subsystems and flushes them to the robot hardware simultaneously.

### Deep Copy

Note that the dictionary returned by `pull_status()` is **deep-copied**. A reference to a key in an older `pull_status()` will retain the value of the old dictionary and will not be updated by a subsequent `pull_status()`.

Therefore, it it important to pull\_status() before acting on the status dictionary:

```python
with RobotClient() as robot:
    while True:
        # 1. Always pull_status inside the loop before accessing it
        robot.pull_status()
        # 2. Access the status dictionary
        print(f"{robot.arm.status['pos']=}")
        
        time.sleep(1/15) # 15Hz loop
```

### Rate Expectations

A typical user control loop runs between **10 Hz and 50 Hz**. Running faster than the Server's control loop (100 Hz) is unnecessary.

### Example: Control Loop

```python
with RobotClient() as robot:
    rate_hz = 20.0
    dt = 1.0 / rate_hz
    
    while True:
        # 1. Update the status dictionary with the latest hardware state
        robot.pull_status()
        
        # 2. Read the current position of the lift
        current_lift_pos = robot.status['lift']['pos']
        
        # 3. Calculate a new position based on some logic (e.g., following a target)
        target_lift_pos = current_lift_pos + 0.01 
        
        # 4. Queue the command (does not move the robot yet)
        robot.lift.move_to(target_lift_pos)
        
        # 5. Flush all queued commands to the hardware simultaneously
        robot.push_command()
        
        # 6. Sleep to maintain the loop rate
        time.sleep(dt)
```

## 4. The Status Dictionary Structure

When you call `robot.pull_status()`, the `RobotClient` populates a master dictionary accessible via `robot.status`. This dictionary acts as a snapshot of the robot's state at that exact moment.

The `robot.status` dictionary is organized by subsystem. Each subsystem provides its own set of keys reflecting its physical state.

### Common Subsystem Status Keys

For prismatic or revolute joints like the `arm` or `lift`, the status dictionary generally includes:

* **`pos`**: The current position (meters or radians).
* **`vel`**: The current velocity (m/s or rad/s).
* **`effort`**: The measured effort/torque.

For the `omnibase`, you will typically find odometry information such as `x`, `y`, and `theta`. For the `power_periph` (power system and IMU), you'll find system health data like `voltage` and `current`.

### Example: Working with Status Dictionaries

```python
with RobotClient() as robot:
    # Always pull the latest status before reading!
    robot.pull_status()
    
    # --- Reading Arm Status ---
    arm_pos = robot.status['arm']['pos']
    arm_effort = robot.status['arm']['effort']
    print(f"Arm Position: {arm_pos:.3f} m, Effort: {arm_effort:.2f}")
    
    # --- Reading End-Of-Arm (EOA) Status ---
    # The EOA structure depends on the tool configured (e.g., a gripper)
    if 'stretch_gripper' in robot.status['end_of_arm']:
        gripper_pos = robot.status['end_of_arm']['stretch_gripper']['pos']
        print(f"Gripper Position: {gripper_pos:.2f} rad")
        
    # --- Reading Power Status ---
    battery_v = robot.status['power_periph']['voltage']
    print(f"Battery Voltage: {battery_v:.2f} V")
```

### Direct Subsystem Status Access

You can also access a subsystem's status directly via the subsystem object, which points to the exact same dictionary:

```python
# These two lines return the identical value
pos_1 = robot.status['lift']['pos']
pos_2 = robot.lift.status['pos']
```

## 5. Blocking vs. Non-Blocking Calls

A crucial concept in Stretch's API is understanding when a command blocks the execution of your Python script and when it does not.

### Non-Blocking Calls (Asynchronous)

By default, subsystem commands like `move_to()`, `move_by()`, and `set_velocity()` simply queue the intent. When you call `robot.push_command()`, the command is sent to the server, and your script continues executing immediately. **The robot will move in the background.** This is essential for control loops (like the one shown above) where you need to continuously read sensors while the robot is moving.

### Blocking Calls (Synchronous)

Sometimes you want your script to wait until a motion is physically finished before executing the next line of code. You can achieve this by explicitly waiting for the motion to finish.

High-level routines, like `robot.home()` or `robot.stow()`, are typically blocking by default.

### Example: Waiting for Motion

```python
with RobotClient() as robot:
    # Command the arm to move (Non-blocking)
    robot.arm.move_to(0.5)
    robot.push_command()
    
    # Wait until the arm has finished its trajectory (Blocking)
    robot.wait_on_motion_finish(['arm'])
    
    print("Arm has reached its destination. Moving the lift.")
    
    # Now command the lift
    robot.lift.move_to(0.8)
    robot.push_command()
    robot.wait_on_motion_finish(['lift'])
```

## 6. Remote Connection Clients

The `RobotClient` sits on top of a network communication layer (ZMQ), and doesn't have to be running on the robot's physical computer. You can run your Python scripts from your laptop to control the robot remotely over WiFi or a tunnel.

### Enabling Network Access on the Robot

By default, the Stretch Body Server only accepts connections from programs running on the robot itself. To let other machines connect, open `$HELLO_FLEET_PATH/$HELLO_FLEET_ID/stretch_user_params.yaml` on the robot in a text editor and add the following. If the file already has a `robot:` or `server:` section, add `enable_network_access` under the existing section rather than repeating it.

```yaml
robot:
  server:
    enable_network_access: '*'   # or one of the robot's IP addresses, e.g. '192.168.1.105'
```

| Value | Behavior |
| :--- | :--- |
| `'*'` | Listen on all of the robot's network interfaces (Wi-Fi, Ethernet, VPN, ...). |
| An IP address of the robot | Listen only on the interface that has that IP address. |
| `null`, or the line removed | Network access disabled. Only clients on the robot can connect (the default). |

Keep the quotes around `'*'`: a bare `*` is not valid YAML. The value must be `'*'`, `null`, or an IP address the robot actually has, or the server won't start. Use `hostname -I` on the robot to list its addresses.

The running server isn't affected until you restart it:

```bash
stretch_body_server --restart
```

The server log confirms the setting with a line like `Stretch Body Server network access is ENABLED on ALL interfaces (TCP ports 23114-23116)`. Remote clients connect over TCP ports **23114**, **23115**, and **23116**, so these must not be blocked by a firewall between the two machines.

> [!WARNING]
> Network access without authentication is not secure. The server exchanges pickled Python objects, so any machine that can reach these ports can command the robot **and run arbitrary code on it**, and the traffic is unencrypted. The server log prints a `NOT SECURE` warning at startup in this case. Turn on authentication as described below. If you can't, only enable network access on networks you trust, and set `enable_network_access` to a specific IP address so the robot listens only on the network you intend to use.

### Securing Network Access with Authentication

With `enable_network_auth: True`, the network ports use [CurveZMQ](http://curvezmq.org/) public-key authentication and encryption, which works much like SSH keys:

* The robot has a **server key**. Each remote machine pins the robot's public server key, so it only ever talks to that robot, and all traffic is encrypted.
* Each remote machine has a **client key**. The robot only accepts clients whose public key you have authorized on it.

Secret keys never leave the machine that created them, and only public keys are copied between machines. Keys are stored in `~/.config/stretch4_body/server_auth/`, with secret keys readable only by their owner, as SSH keys are. The server and client refuse to use a secret key file that other users can read. Clients on the robot itself connect locally and need no keys.

Manage keys with `stretch_body_server_auth`:

**1. On the robot**, create its server key:

```bash
stretch_body_server_auth server-init
```

**2. On the robot**, add both settings to `$HELLO_FLEET_PATH/$HELLO_FLEET_ID/stretch_user_params.yaml`:

```yaml
robot:
  server:
    enable_network_access: '*'   # or one of the robot's IP addresses
    enable_network_auth: True
```

**3. On each remote machine**, create a client key. The command prints the public key and the exact `authorize` command to run on the robot:

```bash
stretch_body_server_auth client-init
```

**4. On each remote machine**, pin the robot's server key. Copy it over a channel you trust, such as SSH, rather than a chat message or email:

```bash
ssh <user>@<robot_ip> stretch_body_server_auth server-key        # prints the robot's key
stretch_body_server_auth trust <robot_ip> '<robot_server_key>'
```

**5. On the robot**, authorize each remote machine, then restart the server:

```bash
stretch_body_server_auth authorize <machine_name> '<client_public_key>'
stretch_body_server --restart
```

Keep keys in single quotes. They contain characters such as `$`, `#` and `&` that the shell would otherwise interpret. The commands the tool prints are already quoted.

The server log should now say `network access is ENABLED ... with authentication`. No code changes are needed: `RobotClient(ip_address='<robot_ip>')` finds the pinned key for that address and authenticates automatically. The address must match the one you passed to `trust` exactly. Once a robot's key is pinned, the client always authenticates to it and never falls back to an unauthenticated connection.

| Command | Where | Purpose |
| :--- | :--- | :--- |
| `stretch_body_server_auth list` | either | Show this machine's keys, authorized clients and pinned robots |
| `stretch_body_server_auth revoke <machine_name>` | robot | Remove a client (restart the server to apply) |
| `stretch_body_server_auth untrust <robot_ip>` | remote | Forget a robot's pinned key |
| `stretch_body_server_auth server-init --force` | robot | Replace the robot's key. Every client must re-pin it with `trust --force` |

If `trust` reports that a *different* key is already pinned for a robot, find out why before using `--force`. It means either the robot's key was regenerated or another machine is answering at that address.

### Connecting from a Remote Machine

Once network access is enabled on the robot (and, if authentication is on, this machine's keys are set up), instantiate the `RobotClient` with the robot's IP address:

```python
# Connect to a Stretch robot over the local network
REMOTE_IP = "192.168.1.105"

with RobotClient(ip_address=REMOTE_IP) as robot:
    robot.pull_status()
    print("Successfully connected to the remote robot!")
    print(f"Current battery voltage: {robot.status['power_periph']['voltage']}")
```

### Multiple User Access

If multiple Ubuntu User Accounts are logged in to the robot at the same time (e.g. using [RDP or remote access](https://docs.hello-robot.com/stretch4_docs/working-with-stretch/general_use/connecting-to-stretch?q=user#untethered_setup)), there might only be **one instance** of the Server (`stretch_body_server --daemon`) running at a time.

By default, inter-user access to the server is disabled to avoid versioning conflicts. However, if you would still like to connect to another user's Server, you can pass the `allow_different_user_connection=True` parameter during startup:

```python
robot = RobotClient()
robot.startup(allow_different_user_connection=True)
robot.pull_status()
```

Note that if you try to connect to another user's server without the `allow_different_user_connection` parameter, you will get this error:

```
StretchBodyClient: A server is already running, but it was started by a different user (Username).
StretchBodyClient: You can run `stretch_body_server --kill` to forcefully end the other user's session.
```

## 7. Architecture Visualization

The following diagram illustrates the hierarchy and data flow from your user application down to the physical hardware.

```mermaid
graph TD
    USER_CODE["User Application Code<br/>(Your Script)"]:::user
    
    RC["RobotClient<br/>(Aggregator)"]:::client
    
    subgraph Subsystems
        ARM["ArmClient"]:::sub
        LIFT["LiftClient"]:::sub
        BASE["OmniBaseClient"]:::sub
        EOA["EndOfArmClient"]:::sub
        ROUTINES["RoutinesClient"]:::sub
    end
    
    COMM_LAYER["Communication Layer<br/>(SubsystemClient / RPC)"]:::comm
    ROBOT_SERVER["Robot Server<br/>(Runs on Robot Hardware)"]:::server
    
    %% API Interactions
    USER_CODE -->|"Calls pull_status() / push_command()"| RC
    USER_CODE -->|"Calls move_to(), etc."| ARM
    USER_CODE -->|Calls routines| ROUTINES
    
    %% Aggregation
    RC --> ARM
    RC --> LIFT
    RC --> BASE
    RC --> EOA
    RC --> ROUTINES
    
    %% Communication
    ARM --> COMM_LAYER
    LIFT --> COMM_LAYER
    BASE --> COMM_LAYER
    EOA --> COMM_LAYER
    ROUTINES --> COMM_LAYER
    RC --> COMM_LAYER
    
    %% Network Boundary
    COMM_LAYER <-->|ZeroMQ / TCP / IPC| ROBOT_SERVER
    
    classDef user fill:#e88d3e,stroke:#333,stroke-width:2px,color:#fff;
    classDef client fill:#57a661,stroke:#333,stroke-width:2px,color:#fff;
    classDef sub fill:#4f81c7,stroke:#333,stroke-width:2px,color:#fff;
    classDef comm fill:#a859b3,stroke:#333,stroke-width:2px,color:#fff;
    classDef server fill:#d9534f,stroke:#333,stroke-width:2px,color:#fff;
```

## RobotClient Best Practices

When writing code to control the Stretch robot via `RobotClient`:

1. **Always Pull Before Reading:** The status dictionaries are not magically updated in the background. You MUST call `robot.pull_status()` at the start of your loop before reading `robot.status` or `robot.subsystem.status`.
2. **Commands are Queued:** Calling `robot.arm.move_to()` simply queues the command locally. It does nothing until you call `robot.push_command()`.
3. **Execution is Asynchronous:** `robot.push_command()` returns immediately. If you need to wait for a motion to finish before executing the next step (e.g. a simple sequence script), you must use `robot.wait_on_motion_finish(['subsystem_name'])`.
4. **End of Arm (EOA) Dynamism:** Be aware that `robot.end_of_arm` and `robot.status['end_of_arm']` are dynamic based on the tool attached. Do not hardcode a specific gripper key without checking if it exists (e.g. check for `'stretch_gripper'`).
5. **Always Cleanup:** Use `with RobotClient() as robot:` or explicitly call `robot.stop()` to ensure the connection to the server is terminated cleanly.



## Troubleshooting

### robot.startup() is returning False

If you are not able to call RobotClient's `startup()` method or are getting a message, such as the snippet below, it means that the client is unable to connect to the Robot Server.

```
===============================================
                  
StretchBodyClient: Not able to connect to Stretch Body Server. Check that server is running
StretchBodyClient: Try running the server with stretch_body_server --launch
                  
===============================================
```

You can resolve this by running `stretch_body_server --print` in a terminal to see the server logs and check for any errors. If you do not see any errors, you can run `stretch_body_server --restart` to restart it and tail the logs. Check the logs for any startup errors and resolve them.

#### Connecting to a remote robot with `ip_address`

If you created the client with `RobotClient(ip_address=...)`, the error looks like this instead:

```
StretchBodyClient: Not able to connect to the Stretch Body Server at 192.168.1.105 (TCP ports 23114-23116).
StretchBodyClient: Check that the server is running on that robot (stretch_body_server --launch).
StretchBodyClient: Network access is disabled on the server by default.
StretchBodyClient: On the remote robot, in ${HELLO_FLEET_PATH}/${HELLO_FLEET_ID}/stretch_user_params.yaml, set:

robot:
  server:
    enable_network_access: '*' # or ip address of the remote machine

StretchBodyClient: then restart its server.
```

Check the following on the robot you are connecting to:

1. **The server is running.** Run `stretch_body_server --print` on the robot.
2. **Network access is enabled.** Set `enable_network_access` in the robot's `stretch_user_params.yaml`, then run `stretch_body_server --restart`. See [Enabling Network Access on the Robot](#enabling-network-access-on-the-robot).
3. **The IP address is correct and reachable.** Run `hostname -I` on the robot to list its addresses, then `ping <robot_ip>` from your machine. If network access is enabled on a specific IP address, connect to that exact address.
4. **The ports are open.** TCP ports 23114-23116 must not be blocked by a firewall between the two machines.
5. **Authentication is set up, if the robot requires it.** If the robot refused the connection, the error says why and how to fix it instead of the message above. The possible reasons are: this machine's key isn't authorized, no robot key is pinned for that address, the pinned key doesn't match the robot's, or authentication is on for only one of the two machines. The same text is available in code as `robot.client.connection_error`, and the robot's log (`stretch_body_server --logs`) records each refusal too. With `enable_network_auth: True`, the client must have a client key authorized on the robot and the robot's key pinned under the same address passed as `ip_address`. Run `stretch_body_server_auth list` on both machines and compare the keys, and restart the robot's server after authorizing a new client. See [Securing Network Access with Authentication](#securing-network-access-with-authentication).

If the server fails to start after you enable network access, check its log. The value must be `null`, `'*'`, or an IP address assigned to the robot. This can also happen when `enable_network_access` is set to an IP address the robot no longer has, for example after its Wi-Fi address changed. Update it to the robot's current address, or to `'*'` to listen on all interfaces, then run `stretch_body_server --restart`.

#### Common Causes of Server Start Failure

**Detached or wrong gripper or end-of-arm tool**

A common cause of the server failing to start is a detached gripper or end-of-arm tool. You can run `stretch_configure_tool` or (`stretch_configure_tool -d` if the server is offline) to select the right end-of-arm tool or no tool.

**E-fuse reset**

In very rare cases, your robot's joints may have triggered an e-fuse, which is like a circuit breaker to protect your robot's electrical components. To reset an e-fuse, turn off the robot and unplug the battery for 10 seconds, then plug it in again. You could also run `REx_actuator_control --all` to power cycle all the robot's joints while the robot is turned on. You will need to call `stretch_robot_home` to recalibrate the joints after doing this.&#x20;

### move\_by or move\_to is not working

If your joint's move\_by or move\_to is not responding, check that:

1. You have called `robot.push_command()` to tell the robot serverto execute queue'd commands.
2. Your joint is homed. You can home by running `stretch_robot_home` from a terminal. Warning: the robot's joints will move when you run this command!


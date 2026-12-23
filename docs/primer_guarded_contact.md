# Guarded Contact Primer

Guarded contact stops a joint when it pushes on something it shouldn't, such as a person, a table or the robot itself. The motor's current is compared with what the motion needs, and a contact is flagged when the joint is working harder than expected.

This primer covers:
1. How guarded contact works.
2. How to tune model_1 for the lift on your own robot.
3. How to use the API, and which strength level to choose.

## 1. How it works

### Strength levels

Every joint takes the same five settings:

| Setting | Meaning |
|---|---|
| `off` | No guarded contact. |
| `very_low_strength` | Stops on the lightest contact the joint can detect. May trip falsely on rough motion. |
| `low_strength` | Light contact. **The default for the lift and the arm.** |
| `medium_strength` | Moderate force. The default for the base. |
| `high_strength` | Only a firm push stops the joint. |

"Strength" means how hard the joint may push before it stops, so a lower strength is a more sensitive joint. The old "sensitivity" names (`sensitivity_low`, `high_sensitivity_manipulation`, ...) are still accepted and log a deprecation warning. `sensitivity_high` and the `high_sensitivity_*` names map to `very_low_strength`.

The level set for a joint applies to every model that joint runs.

### The models

A joint can run more than one contact model at a time. Its params list them under `guarded_contact.models`. A contact from any of them counts.

**model_0: the firmware**

- Runs in the stepper firmware at its full control rate, so it always runs, with or without the Stretch Body Server.
- Expects current to follow `coeff_acc * a_des + intercept`, and adds a margin set by `coeff_sensitivity`. The strength levels map to `coeff_sensitivity` 0.0, 0.2, 0.5 and 1.0.
- Is simple and robust, but its fixed margin has to cover friction, the cable drag over the lift's travel, and starting from rest. That makes it coarse.

**model_1: a learned friction model (lift today)**

- Runs in Python under the Stretch Body Server (SBS), at 100 Hz, in `SentryGuardedContactModel`.
- Predicts the current from where the joint is and how it is moving, using a table fit to this robot (`FrictionStateTableModel`). It flags a contact when the measured current goes past the prediction by more than its noise band plus a margin in Newtons (`extra_N`):

  | Level | very_low | low | medium | high |
  |---|---|---|---|---|
  | `extra_N` | 0 | 5 | 10 | 20 |

- At `very_low_strength`, the band is set so the noise on this robot "just" never trips a contact.
- The fitted table is read from `~/stretch_user/<robot>/calibration_guarded_contact/`. The newest file is loaded when the SBS starts.

**model_2: a learned link model (arm)**

The arm is four telescoping links. From the shoulder, the first three travel 140 mm each and the last travels 130 mm. They slide one at a time, the one with the least friction first. So the current at a given arm position depends on which link is sliding, and that depends on the path the arm took to get there. A partial stroke can sit 0.4 A away from a full stroke at the same position.

- model_2 tracks how far each link is extended, from the arm position alone. Each direction has its own order, which is fit per robot from its sweep. On one SE4 arm, link 4 slides last both ways, and links 1–3 come back in roughly the reverse of the order they went out.
- It predicts the current from:
  - a constant and a speed term per direction,
  - the coiled cable's spring (linear in arm position),
  - a friction table for whichever link is sliding, over that link's own extension. A rub or high point lands on the link it belongs to.
- The link positions are only certain at either end of travel, so the state counts as a guess until the arm has been within 5 mm of an end. Homing does that. While it's a guess, model_2 uses model_1's wider noise band. A jump in position, for example after a pause, makes the state a guess again.
- It runs under the SBS like model_1, by the same monitor, and with the same strength levels and responses.
- Arms differ. On some, the links don't slide in the same order every time, which no link order can predict. The fit compares model_2 with model_1 on moves neither was fit on, and says whether model_2 suits the arm.

**The backstop**

- While model_1 is running, model_0 is moved to `high_strength`. It only catches what model_1 misses, so it doesn't trip on the friction model_1 already accounts for.
- When model_1 isn't running, model_0 works at the set level. That happens without the SBS, when a routine pauses model_1, or when no model file has been fit.

**No model file**

If `model_1` or `model_2` is listed but no model file of its type has been fit for this robot, the joint warns at startup and carries on with model_0 at the set level. Nothing else changes, so a new robot works before model_1 is tuned.

Each joint's models in `robot_params_SE4.py`:

| Joint | `models` | Default strength | Response to a software model contact |
|---|---|---|---|
| lift | `[model_0, model_1]` | `low_strength` | `float` |
| arm | `[model_0, model_2]` | `low_strength` | `yield` |
| base | firmware only | `medium_strength` | (firmware) |
| wrist and gripper | servo current check | `medium_strength` | hold position |

### What happens on a contact

**model_0 contacts**

The firmware handles these itself, as before.

**Software (model_1) contacts**

These run the joint's *contact response*, set under `guarded_contact.response.type`:

| Type | What the joint does | Use when |
|---|---|---|
| `float` | Goes limp at once. | Someone may be pinned or pushing on it; it should give way immediately. The lift default. |
| `stop` | Holds where it is, stiff. | The joint must not drop or move, for example while carrying something. |
| `yield` | Holds where it is, then relaxes over `yield_ramp_s` (1 s) and ends limp. | A middle ground: it stops crisply, then gives way if the push keeps on. |

**Latch**

After a contact, motion commands that drive *into* the contact are refused. The latch clears in any of these cases:
- Such commands stop for `latch_release_s` (0.5 s).
- The joint is commanded to stop.
- The joint is commanded the other way.

This stops a held gamepad stick from driving straight back into the contact. Moving away is always allowed.

**Takeover**

Any new motion command ends the response, and the joint follows that command.

**Sound**

Under the SBS, `SentryGuardedContactSound` plays a short sound when a contact starts on any joint. It plays at most once per 0.5 s, and not while paused.

**Traces**

Each software contact writes a trace: 1 s before the contact to 2 s after. Traces are saved in `~/stretch_user/<robot>/log/guarded_contact/`. Plot the latest with:

```
REx_joint_sweep --lift --contacts       # the last contact
REx_joint_sweep --lift --contacts 5     # the last five
```

## 2. Tuning model_1 for the lift on your robot

model_1 is fit to your robot's own friction. Fit it again after:
- a lift belt, motor or drive is replaced,
- the cable routing changes,
- contacts start to feel too heavy or to trip falsely.

All of the tools below talk to the robot directly. **Stop the Stretch Body Server first.** The robot must be homed. The lift moves through its whole range, so clear the space around it.

### Step 1: Log a sweep

```
REx_joint_sweep --lift --model_sweep --tag lift_ff1
```

- The lift sweeps up and down at several speeds and accelerations.
- It then makes `--jog_moves` short moves (60 by default), which measure the noise when a motion starts.
- It takes a few minutes, then asks whether to save the data. Answer `y`.

### Step 2: Fit the model and set the friction feedforward

```
REx_joint_sweep --fit_model lift_ff1
```

The fit prints:
- How well each predictor fits the data, held out.
- A noise check: how many false contacts each level would have tripped on this data. `very_low_strength` should show none, or almost none.
- **Friction feedforward gains** for the lift motor.
- Plots of the fit, with the threshold lines for each level.

The feedforward gains let the firmware supply the current that friction needs itself. The motor's PID then only reacts to what is left, which includes contacts. Copy the printed gains into `~/stretch_user/<robot>/stretch_user_params.yaml`:

```yaml
hello-motor-lift:
  gains:
    ff_friction_pos: ...
    ff_friction_neg: ...
    ff_viscous_pos: ...
    ff_viscous_neg: ...
    ff_vel_smooth: ...
```

The feedforward gains need stepper firmware with friction feedforward (protocol p9).

### Step 3: Sweep and fit again on the feedback signal

With the feedforward running, the PID's share of the current (`current_feedback`) is a cleaner signal for contacts. Sweep again and fit on that signal:

```
REx_joint_sweep --lift --model_sweep --tag lift_ff2
REx_joint_sweep --fit_model lift_ff2 --fit_signal current_feedback --signal_filter_hz 4
```

1. Check the noise check and the plots.
2. When the fit asks "Save as the lift guarded contact calibration for the Stretch Body Server (y/n)?", answer `y`.
3. The model is saved to `~/stretch_user/<robot>/calibration_guarded_contact/`.

If you skip step 2's feedforward, you can still fit and save on the default `current` signal. It works, but the start-of-motion noise is larger, so contacts take more force.

### Step 4: Try it

1. Start the Stretch Body Server. The log names the model_1 file the lift loaded, or warns that there is none.
2. Drive the lift with the gamepad and push on it by hand, up and down, at each level. The contact force should feel about the same in both directions.
3. Look at the traces with `REx_joint_sweep --lift --contacts`.

If you get false contacts while moving freely at `low_strength`:
- Check the trace: where did the current leave the band?
- Sweep and fit again. A sweep taken while the lift was cold, or with a different tool, may not match.

### Optional: Force calibration

`extra_N` is in Newtons. The lift's current-to-force conversion defaults to the value measured on SE4 lifts. To measure your own robot with a force gauge:

```
REx_joint_sweep --lift --calibrate_force
```

The tool prints step-by-step instructions. It writes the result to your robot's configuration params, and that overrides the default.

### Optional: Motor gains

`REx_stepper_ctrl_tuning --lift` is a GUI for the lift motor's PID gains. It runs test motions, plots how the joint follows, and saves gains. Most users don't need it. If you do change the gains, sweep and fit again afterwards.

### The arm (model_2)

The arm uses the same tools as the lift. Stop the SBS, home the robot, and clear the space around the arm.

```
REx_joint_sweep --arm --model_sweep --tag arm_0
REx_joint_sweep --fit_model arm_0
```

**The sweep** (about 10 minutes) runs in three phases:
1. Full strokes at four speeds.
2. A path phase: partial strokes from each end, then nested loops. This shows how the current depends on the path, and it's what lets the fit tell the cable spring from the link friction.
3. 60 short jog moves.

**The fit** works in two steps:
1. It fits model_1, shows its plots, and asks whether to save it.
2. It fits model_2:
   - It tries every out-and-in order of the links and prints the best few. Orders that only swap the three 140 mm links count as one.
   - It compares model_2 with model_1 on moves neither was fit on: the held-out full stroke, the nested loops, the last move back to the bottom, and the last third of the jog moves.
   - It shows model_2's plots: its error on those moves, each link's friction table, and its noise at the start of a motion.
   - It recommends model_2 only if it is at least 10% better than model_1 in both directions, then asks whether to save it.

**Choosing the arm's model.** The arm's `models` is `[model_0, model_2]`. If the fit doesn't recommend model_2 on your arm, set the arm's models in `stretch_user_params.yaml`:
- to `[model_0, model_1]`, and save model_1's fit, or
- to `[model_0]` alone.

`REx_joint_sweep --arm --calibrate_force` writes the drive to both model_1 and model_2.

## 3. Using the API

The same calls work on the robot directly (`stretch4_body.robot.Robot`) and through the SBS (`RobotClient`).

### Set the strength level

```python
robot.set_guarded_contact_sensitivity('low_strength')        # every joint
robot.lift.set_guarded_contact_sensitivity('medium_strength')  # one joint
robot.arm.disable_guarded_contact()                          # same as 'off'
robot.arm.enable_guarded_contact('low_strength')
robot.lift.get_guarded_contact_modes()
# ['off', 'very_low_strength', 'low_strength', 'medium_strength', 'high_strength']
```

The wrist joints and the base take the same calls. Passing `None` gives `medium_strength`. An unknown name is refused, and the joint keeps its current level.

The level stays until it is changed again. When the robot starts, each joint is set to its `guarded_contact.default_strength`.

### Which level to use

| Situation | Level |
|---|---|
| Near people, teleop, open space. The usual choice. | `low_strength` |
| Touching gently: feeling for a surface, closing on a fragile object, the lightest stop. Expect the odd false stop on fast or jerky moves. | `very_low_strength` |
| Tasks that meet resistance on purpose: opening a drawer, wiping a table, carrying a payload near the limit. | `medium_strength` |
| Heavy work where a false stop costs more than force: pushing a door, lifting near the rated load. Watch the robot closely. | `high_strength` |
| Only where the joint is meant to push hard against something, and only briefly. Turn it back on afterwards. | `off` |

### Strength for a single move

A single move can use its own strength for each direction without changing the joint's level. This reaches the firmware (model_0) only:

```python
robot.lift.move_by(0.1, contact_strength_pos='medium_strength', contact_strength_neg='low_strength')
```

### Contact response

The response is normally set in params. You can also change it at run time (directly, not through the SBS client):

```python
robot.lift.set_contact_response('stop')   # 'float', 'stop' or 'yield'
```

### Reading contacts

```python
s = robot.lift.status
s['in_guarded_event']                        # any model, right now
s['guarded_contact']['source']               # 'model_0', 'model_1' or None
s['guarded_contact']['model_1']['guarded_events']  # count since startup
s['contact_response']                        # what the response is doing
```

### Pausing model_1

A routine that moves a joint in ways the model wasn't fit for, such as homing or pushing on purpose, can pause model_1 and resume it afterwards. While it is paused, model_0 works at the set level.

```python
robot.lift.pause_software_guarded_contact()
...
robot.lift.resume_software_guarded_contact()
```

## 4. Params

Each joint has a `guarded_contact` block in `robot_params_SE4.py`. You can override any of it in `stretch_user_params.yaml`:

```yaml
lift:
  guarded_contact:
    default_strength: low_strength   # the level set at startup
    models: [model_0, model_1]       # [model_0] turns model_1 off
    response:
      type: float                    # float, stop or yield
      yield_ramp_s: 1.0              # yield: how long it takes to go limp
      latch_release_s: 0.5
```

- The model_1 margins (`model_1.levels.<level>.extra_N`) and the drive conversion are in the same block.
- `--calibrate_force` writes the drive conversion to the configuration params.
- The sound is set under `sentry_guarded_contact_sound` (`enabled`, `sound`, `min_interval_s`).

## 5. The code

| File | What it holds |
|---|---|
| `core/guarded_contact_names.py` | The levels, the deprecated names, and param warnings. |
| `core/guarded_contact.py` | `GuardedContact`: the joint's models, the level, the backstop and status. |
| `core/guarded_contact_model.py` | model_1: `FrictionStateTableModel`, `GuardedContactMonitor` and `ModelGuardedContact`. model_2: `LinkState`, `LinkOrderTableModel` and `LinkModelGuardedContact`. |
| `core/guarded_contact_link_fit.py` | Fitting model_2: the link order search and the friction tables. |
| `core/contact_response.py` | Float, stop and yield, the latch, and contact traces. |
| `behavior/sentries/sentry_guarded_contact_model.py` | Steps model_1 at 100 Hz under the SBS. |
| `behavior/sentries/sentry_guarded_contact_sound.py` | The contact sound. |
| `subsystem/end_of_arm/servo_guarded_contact.py` | The wrist and gripper's current check. |
| `tools/factory/REx_joint_sweep.py` | The sweep, the fit, force calibration and contact plots. |
| `tools/factory/REx_stepper_ctrl_tuning.py` | The motor gain tuning GUI. |

#!/usr/bin/env python3
"""
Tune the position controller gains of the lift or arm.

Live view (default): sliders for the gains, a choice of test motion, and live plots of position, tracking error
and feedback current while the test runs. Each run's ringing, tracking and settling (see core/stepper_tuning.py)
are listed so runs can be compared, and Save writes the slider gains to stretch_user_params.yaml.

--compare: run the standard test for each of several gain sets in turn, print the comparison and a
recommendation, and offer to save the chosen gains. Needs no display (eg over ssh).

The live view uses matplotlib with the Tk backend, never Qt: the robot code imports opencv-python, which points Qt
at its own plugins, and a Qt window then fails to start. It draws only 2D plots: the pip matplotlib installed for
stretch4_body sits alongside the Ubuntu one, whose mpl_toolkits (3D) shadows the pip one.
"""
import argparse
import copy
import os
import threading
import time

import numpy as np

import stretch4_body.core.hello_utils as hu
import stretch4_body.core.stepper_tuning as st

GAINS = ['pKp_d', 'pKi_d', 'pKd_d', 'pKi_limit', 'pLPF']
SLIDER_MAX = {'pKp_d': 300.0, 'pKi_d': 100.0, 'pKd_d': 4.0, 'pKi_limit': 400.0, 'pLPF': 200.0}  # Or twice the present value
WINDOW_S = 8.0  # Seconds of data in the live plots
REDRAW_MS = 100


def start_joint(joint_name):
    """Start the joint for tuning. Returns the device and the (bottom, top) range of travel to test over (m)."""
    if joint_name == 'lift':
        import stretch4_body.subsystem.lift as ll
        device = ll.Lift()
    else:
        import stretch4_body.subsystem.arm as aa
        device = aa.Arm()
    if not device.startup():
        raise SystemExit(1)
    if joint_name == 'lift':
        # The same payload feedforward for the tool as the robot applies
        try:
            device.set_i_feedforward_payload(device.robot_params[device.robot_params['robot']['tool']]['i_feedforward_payload'])
        except KeyError:
            pass
    lo, hi = device.params['range_m']
    x_range = (lo + 0.005, hi - 0.005) if joint_name == 'lift' else (lo + 0.003, hi)  # As REx_joint_sweep
    device.set_soft_motion_limit_min(x=x_range[0])
    device.set_soft_motion_limit_max(x=x_range[1])
    device.motor.disable_sync_mode()
    device.set_guarded_contact_sensitivity('high_strength')  # Firmware guarded contact as a backstop only
    device.push_command()
    device.pull_status()
    return device, x_range


class TuningGui:
    def __init__(self, device, joint_name, x_range, rate_hz, n_jogs):
        import matplotlib
        matplotlib.use('TkAgg')
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Slider, Button, RadioButtons
        self.plt = plt
        self.device, self.joint_name, self.x_range, self.rate_hz = device, joint_name, x_range, rate_hz
        self.m_per_rad = device.motor_rad_to_translate_m(1.0)
        self.original = copy.deepcopy(device.motor.gains)
        self.tests = {'Stroke 0.1 m/s': ([0], 0), 'Stroke 0.3 m/s': ([1], 0), f'{n_jogs} jog moves': ([], n_jogs),
                      'Full test (as --compare)': (None, n_jogs)}
        self.test_name = list(self.tests)[-1]
        self.results = []
        self.live = None
        self.worker = None
        self.stop_event = threading.Event()
        self.message = 'Set the gains, pick a test and press Run. Keep a hand on the runstop.'
        self.shown_results = -1

        self.fig = plt.figure(figsize=(16, 9.5))
        self.fig.canvas.manager.set_window_title(f'{joint_name.capitalize()} controller tuning')
        left, width = 0.06, 0.56
        self.ax_pos = self.fig.add_axes([left, 0.70, width, 0.25])
        self.ax_err = self.fig.add_axes([left, 0.45, width, 0.22], sharex=self.ax_pos)
        self.ax_fb = self.fig.add_axes([left, 0.20, width, 0.22], sharex=self.ax_pos)
        self.l_cmd, = self.ax_pos.plot([], [], '--', color='tab:orange', label='commanded')
        self.l_pos, = self.ax_pos.plot([], [], color='tab:blue', label='measured')
        self.l_err, = self.ax_err.plot([], [], color='tab:red')
        self.l_fb, = self.ax_fb.plot([], [], color='tab:green')
        self.ax_pos.set_ylabel('Position (m)')
        self.ax_pos.legend(loc='upper left')
        self.ax_err.set_ylabel('Tracking error (mm)\n+ = lagging')
        self.ax_fb.set_ylabel('Feedback current (A)\n(PID part)')
        self.ax_fb.set_xlabel('Time (s)')
        for ax in (self.ax_pos, self.ax_err, self.ax_fb):
            ax.grid(True)
        for ax in (self.ax_pos, self.ax_err):
            ax.tick_params(labelbottom=False)
        self.ax_err.axhline(0, color='k', linewidth=0.5)
        self.ax_fb.axhline(0, color='k', linewidth=0.5)

        self.sliders = {}
        for i, g in enumerate(GAINS):
            v = float(self.original[g])
            ax = self.fig.add_axes([0.73, 0.92 - 0.045 * i, 0.20, 0.03])
            s = Slider(ax, g, 0.0, max(SLIDER_MAX[g], 2.0 * v), valinit=v)
            s.on_changed(self._on_slider)
            self.sliders[g] = s
        ax = self.fig.add_axes([0.70, 0.50, 0.26, 0.17])
        ax.set_title('Test motion', fontsize=10)
        self.radio = RadioButtons(ax, list(self.tests), active=len(self.tests) - 1)
        self.radio.on_clicked(self._on_test)
        self.buttons = []
        for i, (label, cb, color) in enumerate([('Run', self._on_run, 'limegreen'), ('Stop', self._on_stop, 'salmon'),
                                                ('Reset gains', self._on_reset, '0.85'), ('Save', self._on_save, 'lightskyblue')]):
            b = Button(self.fig.add_axes([0.70 + 0.066 * i, 0.43, 0.06, 0.05]), label, color=color)
            b.on_clicked(cb)
            self.buttons.append(b)  # Keep a reference, or the button stops working
        self.status_text = self.fig.text(0.70, 0.40, '', fontsize=9, va='top', wrap=True)
        self.table_text = self.fig.text(0.02, 0.15, '', fontsize=7.5, family='monospace', va='top')

        self.timer = self.fig.canvas.new_timer(interval=REDRAW_MS)
        self.timer.add_callback(self._redraw)
        self.timer.start()
        self.fig.canvas.mpl_connect('close_event', self._on_close)
        print(st.METRICS_LEGEND)

    # ---- controls ----------------------------------------------------------------------------------

    def gains_from_sliders(self):
        """The slider values that differ from the gains the joint started with."""
        return {g: float(s.val) for g, s in self.sliders.items() if abs(float(s.val) - float(self.original[g])) > 1e-9}

    def _busy(self):
        return self.worker is not None and self.worker.is_alive()

    def _on_slider(self, _):
        if not self._busy():
            self.message = 'Gains changed. They are sent when you press Run.'

    def _on_test(self, label):
        self.test_name = label

    def _on_run(self, _):
        if self._busy():
            self.message = 'A test is running. Stop it first.'
            return
        gains = self.gains_from_sliders()
        self.stop_event.clear()
        self.worker = threading.Thread(target=self._run_test, args=(self.test_name, gains), daemon=True)
        self.worker.start()

    def _on_stop(self, _):
        if self._busy():
            self.stop_event.set()

    def _on_reset(self, _):
        if self._busy():
            self.message = 'A test is running. Stop it first.'
            return
        for s in self.sliders.values():
            s.reset()
        self.message = 'Sliders back to the gains the joint started with. They are sent when you press Run.'

    def _on_save(self, _):
        if self._busy():
            self.message = 'A test is running. Stop it first.'
            return
        from tkinter import messagebox
        gains = self.gains_from_sliders()
        if not gains:
            self.message = 'The sliders hold the gains the joint started with. Nothing to save.'
            return
        motor = self.device.motor.name
        if not messagebox.askyesno('Save gains', f'Save {st.gain_label(gains)} to {motor} in stretch_user_params.yaml?',
                                   parent=self.fig.canvas.get_tk_widget()):
            return
        lines = st.save_gains(motor, gains)
        print('\n'.join(lines))
        self.message = f'Saved {st.gain_label(gains)}. Restart stretch_body_server (or any running program) to use them.'

    # ---- the test, in the worker thread (the only thread that talks to the joint) -------------------

    def _run_test(self, test_name, gains):
        profiles, n_jogs = self.tests[test_name]
        label = st.gain_label(gains)
        guard = st.make_guard(self.device)

        def on_sample(log):
            self.live = log
            if self.stop_event.is_set():
                raise st.TuneAbort('stopped')
            guard(log)

        try:
            self.message = f'Running {test_name} with {label}...'
            st.apply_gains(self.device, self.original, gains)
            log = st.run_tune_test(self.device, self.x_range, self.rate_hz, n_jogs, profiles, on_sample=on_sample)
            metrics = st.tune_metrics(log, self.m_per_rad, self.rate_hz)
            self.message = f'Done: {test_name} with {label}.'
        except st.TuneAbort as e:
            self.device.motor.enable_safety()
            self.device.push_command()
            metrics = {'aborted': str(e)}
            self.message = f'Stopped: {e}.' + (' Release the runstop before the next run.' if str(e) == 'runstop' else '')
        except Exception as e:  # Keep the window usable, and the joint safe, whatever went wrong
            self.device.motor.enable_safety()
            self.device.push_command()
            metrics = {'aborted': f'error: {e}'}
            self.message = f'Error: {e}'
        is_current = not gains
        self.results.append({'gains': gains, 'label': f'{label} [{test_name.split(" (")[0]}]', 'metrics': metrics,
                             'is_current': is_current and test_name == list(self.tests)[-1]})
        if 'aborted' not in metrics:
            print('\n' + '\n'.join(st.comparison_table(self.results)))
            if test_name == list(self.tests)[-1]:
                full = [r for r in self.results if r['label'].endswith('[Full test]')]  # Only these are measured alike
                print('\nFull tests so far:\n' + '\n'.join(st.comparison_table(full)))
                st.recommend_gain_set(full)

    # ---- display, in the GUI thread -----------------------------------------------------------------

    def _redraw(self):
        log = self.live
        if log is not None:
            keys = ('ts', 'pos', 'err', 'current_feedback')
            n = min(len(log[k]) for k in keys)  # The worker may be part way through appending a sample
            if n > 1:
                t = np.array(log['ts'][:n])
                i0 = np.searchsorted(t, t[-1] - WINDOW_S)
                t = t[i0:]
                pos = np.array(log['pos'][i0:n])
                err_m = np.array(log['err'][i0:n]) * self.m_per_rad
                self.l_pos.set_data(t, pos)
                self.l_cmd.set_data(t, pos + err_m)
                self.l_err.set_data(t, err_m * 1000.0)
                self.l_fb.set_data(t, log['current_feedback'][i0:n])
                self.ax_pos.set_xlim(max(0.0, t[-1] - WINDOW_S), max(WINDOW_S, t[-1]))
                for ax in (self.ax_pos, self.ax_err, self.ax_fb):
                    ax.relim()
                    ax.autoscale_view(scalex=False)
        self.status_text.set_text(self.message)
        if len(self.results) != self.shown_results:
            self.shown_results = len(self.results)
            lines = st.comparison_table(self.results[-8:]) if self.results else []
            self.table_text.set_text('\n'.join(lines))
        self.fig.canvas.draw_idle()

    def _on_close(self, _):
        self.stop_event.set()
        if self.worker is not None:
            self.worker.join(timeout=5.0)

    def run(self):
        self.plt.show()


def main():
    parser = argparse.ArgumentParser(description='Tune the position controller gains of the lift or arm: a live view with '
                                                 'sliders, or --compare to measure several gain sets in turn.')
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--lift', help='Tune the lift', action='store_true')
    group.add_argument('--arm', help='Tune the arm', action='store_true')
    parser.add_argument('--compare', nargs='+', metavar='GAINS',
                        help="Measure each gain set in turn on the same test and compare them, without the live view. "
                             "Each is 'name=value[,name=value...]', eg pKp_d=90 pKp_d=125,pKd_d=1.0. The present gains are "
                             "always measured too")
    parser.add_argument('--jogs', help='Jog moves in the full test', type=int, default=16)
    parser.add_argument('--rate_hz', help='Control and logging rate (Hz)', type=float, default=100.0)
    parser.add_argument('--tag', help='Name for the saved --compare results', type=str, default='tune')
    args = parser.parse_args()
    joint_name = 'lift' if args.lift else 'arm'

    if not args.compare and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise SystemExit(f'The live view needs a display. Without one, use --compare: '
                         f'REx_stepper_ctrl_tuning --{joint_name} --compare <gain sets>')
    hu.print_stretch_re_use()
    device, x_range = start_joint(joint_name)
    original = copy.deepcopy(device.motor.gains)
    try:
        if args.compare:
            st.compare_gain_sets(device, joint_name, args.compare, x_range, args.rate_hz, args.jogs, args.tag)
        else:
            TuningGui(device, joint_name, x_range, args.rate_hz, args.jogs).run()
    finally:
        device.motor.gains = original  # The motor's gains in RAM; saved gains apply from the next start
        device.motor.set_gains()
        device.motor.enable_safety()
        device.push_command()
        device.stop()


if __name__ == '__main__':
    main()

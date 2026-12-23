#!/usr/bin/env python3

import argparse
import time
import numpy as np
from scipy.optimize import curve_fit
import stretch4_body.core.hello_utils as hu
import stretch4_body.core.guarded_contact_model as gcm
from stretch4_body.core.stepper_tuning import STROKE_LOG_KEYS, JOG_LOG_KEYS, run_strokes, run_jog, run_path, reversal_targets
hu.print_stretch_re_use()

parser=argparse.ArgumentParser(description='Run sweeps to characterize friction and other disturbances ')

group1 = parser.add_mutually_exclusive_group(required=True)
group1.add_argument("--arm", help="Run a full-range sweep on the arm joint", action="store_true")
group1.add_argument("--lift", help="Run a full-range sweep on the lift joint", action="store_true")
group1.add_argument("--compare", help="Compare data for provided tags", nargs='+', type=str)
group1.add_argument("--report", help="Generate a PDF report for the provided tag", action="store_true")
group1.add_argument("--model_tags", help="Build a predictive current model for provided tags", nargs='+', type=str)
group1.add_argument("--fit_model", help="Fit and compare current predictors on --model_sweep data for provided tags (held-out residuals)", nargs='+', type=str)

parser.add_argument("--test_model", help="Load and test a predictive model directory name", type=str)
parser.add_argument("--generate_model_data", help="Generate model data", action="store_true")
parser.add_argument("--model_sweep", help="With --arm/--lift: log full-range sweeps at several speeds/accelerations, no live plot", action="store_true")
parser.add_argument("--calibrate_force", help="With --arm/--lift: calibrate the drive for guarded contact by pushing into a force gauge (step by step instructions are shown). Needs a model from --fit_model", action="store_true")
parser.add_argument("--calib_trials", help="Gauge trials per direction for --calibrate_force", type=int, default=3)
parser.add_argument("--calib_thresh_A", help="Current error that ends each --calibrate_force trial (A)", type=float, default=0.4)
parser.add_argument("--moving_mass_kg", help="Mass moved by the lift for --calibrate_force (URDF: lift carriage to wrist 4.56 kg + SG4 gripper 0.34 kg)", type=float, default=4.9)
parser.add_argument("--jog_moves", help="Short jog moves at the end of --model_sweep, to calibrate the start-of-motion noise", type=int, default=60)
parser.add_argument("--reversals", help="Reversal positions for the path phase at the end of --model_sweep: partial strokes from "
                    "fully in and from fully out, and nested loops, to show how the current depends on the path taken "
                    "(telescoping arm). Default 10 for the arm, 0 (skip) for the lift", type=int, default=None)
parser.add_argument("--rate_hz", help="Logging rate for --model_sweep", type=float, default=100.0)
parser.add_argument("--fit_signal", help="Current signal --fit_model fits: 'current' (total, firmware low pass filtered), "
                    "'current_unfiltered' (total, no filter lag, noisier) or 'current_feedback' (the PID part only: "
                    "what is left after the firmware's feedforward. Use it once the friction feedforward gains are set)",
                    choices=['current', 'current_unfiltered', 'current_feedback'], default='current')
parser.add_argument("--signal_filter_hz", help="Low pass filter (Hz) on the --fit_signal before fitting; guarded contact model_1 applies the same. "
                    "0 for none. Useful on 'current_feedback', which is unfiltered", type=float, default=0.0)
parser.add_argument("--tag", help="Tag to prefix saved data run", type=str, default="default_sweep")
parser.add_argument("--contacts", help="With --arm/--lift: plot the joint's latest guarded contact traces (this many, default 1), "
                    "as logged under stretch_body_server. Does not start the joint", nargs='?', type=int, const=1)
parser.add_argument("--tune", nargs="*", help=argparse.SUPPRESS)  # Moved to REx_stepper_ctrl_tuning --compare
parser.add_argument("--ncycle", "--nsweep", dest="ncycle", help="Number of full cycles (up then down / extend then retract)", type=int, default=3)

args=parser.parse_args()
if args.tune is not None:
    joint = 'arm' if args.arm else 'lift'
    raise SystemExit(f"Gain tuning has moved: REx_stepper_ctrl_tuning --{joint} (a live view with sliders), or "
                     f"REx_stepper_ctrl_tuning --{joint} --compare <gain sets> for the side-by-side comparison.")

if args.contacts is not None:
    import stretch4_body.core.contact_response as cr
    joint = 'arm' if args.arm else 'lift'
    paths = cr.latest_traces(joint, args.contacts)
    if not paths:
        raise SystemExit(f"No {joint} contact traces in {cr.trace_dir()}. They are logged under stretch_body_server "
                         f"while {joint}.guarded_contact.response.trace is 1 and model_1 is running.")
    for path in paths:
        print(path)
    cr.plot_traces(paths)
    raise SystemExit(0)


if args.arm:
    import stretch4_body.subsystem.arm as aa
    arm = aa.Arm()
    if not arm.startup():
        exit(1)
    xtop = arm.params['range_m'][1]
    xbottom = arm.params['range_m'][0]+.003
    arm.set_soft_motion_limit_max(x=xtop)
    arm.set_soft_motion_limit_min(x=xbottom)
    arm.motor.disable_sync_mode()
    arm.motor.disable_guarded_mode()
    arm.push_command()
    arm.pull_status()
    print('Arm selected')


if args.lift:
    import stretch4_body.subsystem.lift as ll
    lift = ll.Lift()
    if not lift.startup():
        exit(1)
    # Same payload feedforward for the tool as the robot applies, so data taken here matches the robot in use
    try:
        lift.set_i_feedforward_payload(lift.robot_params[lift.robot_params['robot']['tool']]['i_feedforward_payload'])
    except KeyError:
        pass
    xtop = lift.params['range_m'][1]-.005
    xbottom = lift.params['range_m'][0]+.005
    lift.set_soft_motion_limit_max(x=xtop)
    lift.set_soft_motion_limit_min(x=xbottom)
    lift.motor.disable_sync_mode()
    lift.motor.disable_guarded_mode()
    lift.push_command()
    lift.pull_status()
    print('Lift selected')



def collect_data(test_name,device, x_start, x_end, v_des, a_des,n_cycle):
    import matplotlib
    matplotlib.use('TkAgg')
    import matplotlib.pyplot as plt
    plt.ion()
    fig, ax = plt.subplots()
    ax.set_title(f"Joint Sweep: {test_name}")
    ax.set_xlabel("Position (m)")
    ax.set_ylabel("Current (A)")
    line, = ax.plot([], [], 'r-')
    plt.show(block=False)

    def update_plot(log):
        line.set_data(log['pos'], log['current'])
        ax.relim()
        ax.autoscale_view()
        fig.canvas.draw()
        fig.canvas.flush_events()

    print('Collecting data for ', test_name)
    log = run_strokes(device, x_start, x_end, v_des, a_des, n_cycle, on_sample=update_plot)
    print('Finished collecting data for ', test_name)
    timestamp = time.strftime("%Y%m%d-%H%M%S")
    tmp_path = f"/tmp/{args.tag}_{test_name}_{timestamp}.png"
    fig.savefig(tmp_path)
    print(f"Saved plot to {tmp_path}")

    plt.ioff()
    plt.show(block=False)
    return log['ts'],log['dir'],log['sweep'],log['current'], log['pos'], log['vel'], tmp_path

def process_data(test_name, device_name, x_start, x_end, v_des, a_des, ts,dir,sweep,current, pos, vel,pad_accel_t=0.1):
    print('Processing data for ',test_name, 'and device',device_name)
    data_processed={'test_name':test_name,'device_name':device_name,'x_start':x_start,'x_end':x_end,'v_des':v_des,'a_des':a_des,'test_time':time.time()}
    data_processed['ts']=ts

    data_processed['all'] = {}
    data_processed['all']['current'] = current
    data_processed['all']['pos'] = pos
    data_processed['all']['vel'] = vel
    data_processed['all']['dir'] = dir
    data_processed['all']['ts'] = ts
    data_processed['all']['sweep'] = sweep

    current_arr = np.array(current)
    pos_arr = np.array(pos)
    vel_arr = np.array(vel)
    ts_arr = np.array(ts)
    dir_arr = np.array(dir)
    sweep_arr = np.array(sweep)

    #These are the features to compute for each segment
    data_processed['all']['max_curr'] = float(np.max(current_arr)) if len(current_arr) > 0 else None
    data_processed['all']['min_curr'] = float(np.min(current_arr)) if len(current_arr) > 0 else None
    data_processed['all']['std_curr'] = float(np.std(current_arr)) if len(current_arr) > 0 else None
    #data_processed['all']['hysteresis']=None

    t_accel = v_des / a_des + pad_accel_t
    accel_indices = []
    const_vel_indices = []
    deccel_indices = []
    
    for s in np.unique(sweep_arr):
        sweep_idx = np.where(sweep_arr == s)[0]
        if len(sweep_idx) == 0:
            continue
            
        ts_sweep = ts_arr[sweep_idx]
        ts_start = ts_sweep[0]
        ts_end = ts_sweep[-1]
        
        t_rel = ts_sweep - ts_start
        total_time_sweep = ts_end - ts_start
        
        accel_mask = t_rel <= t_accel
        deccel_mask = t_rel >= (total_time_sweep - t_accel)
        const_vel_mask = ~(accel_mask | deccel_mask)
        
        accel_indices.extend(sweep_idx[accel_mask])
        deccel_indices.extend(sweep_idx[deccel_mask])
        const_vel_indices.extend(sweep_idx[const_vel_mask])
        
    accel_indices = np.array(accel_indices, dtype=int)
    deccel_indices = np.array(deccel_indices, dtype=int)
    const_vel_indices = np.array(const_vel_indices, dtype=int)
    
    def populate_phase_data(phase_dict, indices):
        phase_dict['ts'] = ts_arr[indices].tolist() if len(indices) else []
        phase_dict['current'] = current_arr[indices].tolist() if len(indices) else []
        phase_dict['pos'] = pos_arr[indices].tolist() if len(indices) else []
        phase_dict['vel'] = vel_arr[indices].tolist() if len(indices) else []
        phase_dict['dir'] = dir_arr[indices].tolist() if len(indices) else []
        phase_dict['sweep'] = sweep_arr[indices].tolist() if len(indices) else []
        
        curr = current_arr[indices]
        phase_dict['max_curr'] = float(np.max(curr)) if len(curr) > 0 else None
        phase_dict['min_curr'] = float(np.min(curr)) if len(curr) > 0 else None
        phase_dict['std_curr'] = float(np.std(curr)) if len(curr) > 0 else None

    #Now pull out segment of motion without accel
    data_processed['constant_vel_phase']={}
    populate_phase_data(data_processed['constant_vel_phase'], const_vel_indices)

    # Now pull out segment of motion during accel
    data_processed['accel_phase'] = {}
    populate_phase_data(data_processed['accel_phase'], accel_indices)

    # Now pull out segment of motion during deccel
    data_processed['deccel_phase'] = {}
    populate_phase_data(data_processed['deccel_phase'], deccel_indices)

    print("--- Phase Stats [max, min, std] (A) ---")
    def print_phase(name, phase):
        print(f"{name:15s}: max={phase.get('max_curr')}, min={phase.get('min_curr')}, std={phase.get('std_curr')}")
    print_phase("All", data_processed['all'])
    print_phase("Accel", data_processed['accel_phase'])
    print_phase("Constant Vel", data_processed['constant_vel_phase'])
    print_phase("Deccel", data_processed['deccel_phase'])
    print("---------------------------------------")

    return data_processed

def display_data(processed_data):
    import matplotlib.pyplot as plt
    import time
    
    test_name = processed_data['test_name']
    
    fig, axs = plt.subplots(1, 2, figsize=(10, 4))
    fig.suptitle(f"Joint Sweep Phases: {test_name}")
    
    phases = [
        ('all', 'All Data', axs[0]),
        ('constant_vel_phase', 'Constant Velocity Phase', axs[1])
        # ('accel_phase', 'Acceleration Phase', axs[0, 1]),
        # ('deccel_phase', 'Deceleration Phase', axs[1, 1])
    ]
    
    for key, title, ax in phases:
        phase_data = processed_data.get(key, {})
        if len(phase_data.get('pos', [])) > 0:
            ax.plot(phase_data['pos'], phase_data['current'], 'b.', markersize=2)
        ax.set_title(title)
        ax.set_xlabel("Position (m)")
        ax.set_ylabel("Current (A)")
        ax.grid(True)
        
    plt.tight_layout()
    import os
    timestamp = time.strftime("%Y%m%d-%H%M%S")
    tmp_path = f"/tmp/{args.tag}_{test_name}_phases_{timestamp}.png"
    fig.savefig(tmp_path)
    print(f"Saved phase plots to {tmp_path}")
    
    plt.show(block=False)
    return [tmp_path]

def save_data(processed_data, display_images, joint_name):
    import os, json, shutil
    fleet_dir = hu.get_fleet_path()
    log_dir = os.path.join(fleet_dir, 'log', f'sweep_{joint_name}', args.tag)
    os.makedirs(log_dir, exist_ok=True)
    
    test_name = processed_data['test_name']
    json_path = os.path.join(log_dir, f"{args.tag}_{test_name}_data.json")
    
    with open(json_path, 'w') as f:
        json.dump(processed_data, f, indent=2)
    print(f"Saved processed data to {json_path}")
    
    for img in display_images:
        dest = os.path.join(log_dir, os.path.basename(img))
        shutil.copy(img, dest)
        print(f"Saved plot to {dest}")
        
    return json_path

def compare_data(tags):
    import os, json, glob, time
    import matplotlib
    matplotlib.use('TkAgg')
    import matplotlib.pyplot as plt
    
    try:
        from fpdf import FPDF
        has_fpdf = True
    except ImportError:
        print("fpdf2 not installed. Cannot generate report. Run: pip install fpdf2")
        has_fpdf = False

    fleet_dir = hu.get_fleet_path()
    
    if has_fpdf:
        pdf = FPDF()
        pdf.set_auto_page_break(auto=True, margin=15)
        pdf.add_page()
        pdf.set_font("helvetica", "B", 16)
        pdf.cell(0, 10, f"Joint Sweep Comparison", new_x="LMARGIN", new_y="NEXT", align="C")
        pdf.set_font("helvetica", "", 12)
        pdf.cell(0, 10, f"Tags: {', '.join(tags)}", new_x="LMARGIN", new_y="NEXT", align="C")
        pdf.ln(5)

    all_data = {t: [] for t in tags}
    for t in tags:
        arm_dir = os.path.join(fleet_dir, 'log', 'sweep_arm', t)
        lift_dir = os.path.join(fleet_dir, 'log', 'sweep_lift', t)
        
        json_files = []
        if os.path.exists(arm_dir):
            json_files.extend(glob.glob(os.path.join(arm_dir, f"{t}_*_data.json")))
        if os.path.exists(lift_dir):
            json_files.extend(glob.glob(os.path.join(lift_dir, f"{t}_*_data.json")))
            
        if not json_files:
            print(f"Warning: No log files found for tag '{t}' in arm or lift directories.")
            continue
        
        for jf in json_files:
            with open(jf, 'r') as f:
                all_data[t].append(json.load(f))
                
    test_names = set()
    for t in tags:
        for d in all_data[t]:
            test_names.add(d['test_name'])
            
    for test_name in test_names:
        print(f"\n{'='*40}")
        print(f"Comparison for Test: {test_name}")
        print(f"{'='*40}")
        
        if has_fpdf:
            pdf.add_page()
            pdf.set_font("helvetica", "B", 14)
            pdf.cell(0, 10, f"Test: {test_name}", new_x="LMARGIN", new_y="NEXT")
            pdf.ln(5)
            
            pdf.set_font("helvetica", "B", 10)
            col_w_phase = 45
            col_w_tag = 35
            col_w_curr = 30
            pdf.cell(col_w_phase, 8, "Phase")
            pdf.cell(col_w_tag, 8, "Tag")
            pdf.cell(col_w_curr, 8, "Max Curr (A)")
            pdf.cell(col_w_curr, 8, "Min Curr (A)")
            pdf.cell(col_w_curr, 8, "Std Curr (A)", new_x="LMARGIN", new_y="NEXT")
            pdf.set_font("helvetica", "", 10)
        
        fig, axs = plt.subplots(1, 2, figsize=(10, 4))
        fig.suptitle(f"Joint Sweep Phases Comparison: {test_name}")
        phases = [
            ('all', 'All Data', axs[0]),
            ('constant_vel_phase', 'Constant Velocity Phase', axs[1])
            # ('accel_phase', 'Acceleration Phase', axs[0, 1]),
            # ('deccel_phase', 'Deceleration Phase', axs[1, 1])
        ]
        
        print(f"{'Phase':<25} | {'Tag':<15} | {'Max Curr (A)':<15} | {'Min Curr (A)':<15} | {'Std Curr (A)':<15}")
        print("-" * 92)
        
        for key, title, ax in phases:
            for t in tags:
                tests_for_tag = [d for d in all_data[t] if d['test_name'] == test_name]
                if not tests_for_tag:
                    continue
                d = sorted(tests_for_tag, key=lambda x: x.get('test_time', 0))[-1]
                
                phase_data = d.get(key, {})
                
                if len(phase_data.get('pos', [])) > 0:
                    ax.plot(phase_data['pos'], phase_data['current'], '.', markersize=2, label=t)
                
                max_c = phase_data.get('max_curr')
                min_c = phase_data.get('min_curr')
                std_c = phase_data.get('std_curr')
                
                max_s = f"{max_c:.4f}" if max_c is not None else "N/A"
                min_s = f"{min_c:.4f}" if min_c is not None else "N/A"
                std_s = f"{std_c:.4f}" if std_c is not None else "N/A"
                
                print(f"{title:<25} | {t:<15} | {max_s:<15} | {min_s:<15} | {std_s:<15}")
                
                if has_fpdf:
                    pdf.cell(col_w_phase, 8, title)
                    pdf.cell(col_w_tag, 8, t)
                    pdf.cell(col_w_curr, 8, max_s)
                    pdf.cell(col_w_curr, 8, min_s)
                    pdf.cell(col_w_curr, 8, std_s, new_x="LMARGIN", new_y="NEXT")
            
            ax.set_title(title)
            ax.set_xlabel("Position (m)")
            ax.set_ylabel("Current (A)")
            ax.grid(True)
            ax.legend()
            
        plt.tight_layout()
        
        if has_fpdf:
            timestamp = time.strftime("%Y%m%d-%H%M%S")
            tmp_img_path = f"/tmp/compare_{test_name}_{timestamp}.png"
            fig.savefig(tmp_img_path)
            pdf.ln(5)
            pdf.image(tmp_img_path, x=20, w=160)
            
        plt.show(block=True)
        
    if has_fpdf and test_names:
        report_dir = os.path.join(fleet_dir, 'log', 'sweep_compare')
        os.makedirs(report_dir, exist_ok=True)
        joined_tags = "_".join(tags)
        report_path = os.path.join(report_dir, f"{joined_tags}_compare_report.pdf")
        
        if len(report_path) > 250:
            report_path = os.path.join(report_dir, f"compare_report_{time.strftime('%Y%m%d-%H%M%S')}.pdf")
            
        pdf.output(report_path)
        print(f"\nSaved comparison PDF report to {report_path}")
        try:
            import subprocess
            subprocess.Popen(['xdg-open', report_path])
        except Exception as e:
            print(f"Could not launch PDF viewer: {e}")

def generate_report(tag):
    import os, json, glob
    try:
        from fpdf import FPDF
    except ImportError:
        print("fpdf2 not installed. Cannot generate report. Run: pip install fpdf2")
        return

    fleet_dir = hu.get_fleet_path()
    
    found_any = False
    for joint_name in ['arm', 'lift']:
        log_dir = os.path.join(fleet_dir, 'log', f'sweep_{joint_name}', tag)
        if not os.path.exists(log_dir):
            continue
            
        json_files = glob.glob(os.path.join(log_dir, f"{tag}_*_data.json"))
        if not json_files:
            continue
            
        found_any = True
        pdf = FPDF()
        pdf.set_auto_page_break(auto=True, margin=15)
        
        json_files.sort()
        
        for jf in json_files:
            with open(jf, 'r') as f:
                data = json.load(f)
                
            test_name = data.get('test_name', 'Unknown Test')
            
            pdf.add_page()
            pdf.set_font("helvetica", "B", 16)
            pdf.cell(0, 10, f"Joint Sweep [{joint_name}]: {test_name}", new_x="LMARGIN", new_y="NEXT", align="C")
            pdf.ln(5)
            
            pdf.set_font("helvetica", "B", 12)
            pdf.cell(0, 8, f"Parameters:", new_x="LMARGIN", new_y="NEXT")
            pdf.set_font("helvetica", "", 10)
            pdf.cell(0, 6, f"  x_start: {data.get('x_start')} m", new_x="LMARGIN", new_y="NEXT")
            pdf.cell(0, 6, f"  x_end: {data.get('x_end')} m", new_x="LMARGIN", new_y="NEXT")
            pdf.cell(0, 6, f"  v_des: {data.get('v_des')} m/s", new_x="LMARGIN", new_y="NEXT")
            pdf.cell(0, 6, f"  a_des: {data.get('a_des')} m/s^2", new_x="LMARGIN", new_y="NEXT")
            pdf.ln(5)
            
            pdf.set_font("helvetica", "B", 12)
            pdf.cell(0, 8, "Phase Statistics (Current in Amps):", new_x="LMARGIN", new_y="NEXT")
            
            pdf.set_font("helvetica", "B", 10)
            col_width = 45
            pdf.cell(col_width, 8, "Phase")
            pdf.cell(col_width, 8, "Max Curr (A)")
            pdf.cell(col_width, 8, "Min Curr (A)")
            pdf.cell(col_width, 8, "Std Curr (A)", new_x="LMARGIN", new_y="NEXT")
            
            pdf.set_font("helvetica", "", 10)
            phases = [("All Data", data.get("all", {})), 
                      ("Constant Vel", data.get("constant_vel_phase", {}))]
                      
            for p_name, p_data in phases:
                if not p_data: continue
                max_c = p_data.get('max_curr')
                min_c = p_data.get('min_curr')
                std_c = p_data.get('std_curr')
                max_s = f"{max_c:.4f}" if max_c is not None else "N/A"
                min_s = f"{min_c:.4f}" if min_c is not None else "N/A"
                std_s = f"{std_c:.4f}" if std_c is not None else "N/A"
                
                pdf.cell(col_width, 8, p_name)
                pdf.cell(col_width, 8, max_s)
                pdf.cell(col_width, 8, min_s)
                pdf.cell(col_width, 8, std_s, new_x="LMARGIN", new_y="NEXT")
                
            pdf.ln(5)
            
            img_pattern = os.path.join(log_dir, f"{tag}_{test_name}_*.png")
            images = glob.glob(img_pattern)
            phases_img = None
            reg_img = None
            for img in images:
                if "_phases_" in img:
                    phases_img = img
                else:
                    reg_img = img
            
            if phases_img or reg_img:
                pdf.set_font("helvetica", "B", 12)
                pdf.cell(0, 8, "Plots:", new_x="LMARGIN", new_y="NEXT")
                
            if reg_img:
                pdf.image(reg_img, x=20, w=160)
                pdf.ln(5)
            if phases_img:
                pdf.image(phases_img, x=20, w=160)
                
        if found_any:
            report_path = os.path.join(log_dir, f"{tag}_report.pdf")
            pdf.output(report_path)
            print(f"Saved PDF report to {report_path}")
            try:
                import subprocess
                subprocess.Popen(['xdg-open', report_path])
            except Exception as e:
                print(f"Could not launch PDF viewer: {e}")
            
    if not found_any:
        print(f"No data found for tag '{tag}' in arm or lift log directories.")

def build_model(tags):
    import os, json, glob
    import numpy as np
    import matplotlib
    matplotlib.use('TkAgg')
    import matplotlib.pyplot as plt
    from stretch4_body.core.robot_params import RobotParams
    
    fleet_dir = hu.get_fleet_path()
    params = RobotParams().get_params()[1]
    
    joint_ranges = {
        'arm': params.get('arm', {}).get('range_m', [0.0, 0.5]),
        'lift': params.get('lift', {}).get('range_m', [0.0, 1.1])
    }
    
    all_data = {t: [] for t in tags}
    found_any = False
    
    for t in tags:
        for joint_name in ['arm', 'lift']:
            log_dir = os.path.join(fleet_dir, 'log', f'sweep_{joint_name}', t)
            if not os.path.exists(log_dir):
                continue
            json_files = glob.glob(os.path.join(log_dir, f"{t}_*_data.json"))
            for jf in json_files:
                with open(jf, 'r') as f:
                    all_data[t].append((joint_name, json.load(f)))
                    found_any = True
                    
    if not found_any:
        print("No data found for tags.")
        return

    found_joints = set()
    for t in tags:
        for jn, d in all_data[t]:
            found_joints.add(jn)
            
    for joint_name in found_joints:
        tag_data_extend = {}
        tag_data_retract = {}
        
        has_joint_data = False
        root_a_des = 1.0 # default if absent
        
        for t in tags:
            tag_data_extend[t] = {'pos': [], 'curr': []}
            tag_data_retract[t] = {'pos': [], 'curr': []}
            
            for jn, d in all_data[t]:
                if jn == joint_name and d['test_name'] == 'generate_model_data':
                    has_joint_data = True
                    root_a_des = d.get('a_des', root_a_des)
                    # Use 'all' data instead of 'constant_vel_phase'
                    cv = d.get('all', {})
                    if not cv: continue
                    pos = np.array(cv.get('pos', []))
                    curr = np.array(cv.get('current', []))
                    dirs = np.array(cv.get('dir', []))
                    
                    mask_ext = (dirs == True)
                    tag_data_extend[t]['pos'].extend(pos[mask_ext])
                    tag_data_extend[t]['curr'].extend(curr[mask_ext])
                    
                    mask_ret = (dirs == False)
                    tag_data_retract[t]['pos'].extend(pos[mask_ret])
                    tag_data_retract[t]['curr'].extend(curr[mask_ret])
                    
        if not has_joint_data:
            print(f"No 'generate_model_data' data found for {joint_name} model generation.")
            continue
            
        # Aggregate across all tags for model fitting
        pos_extend_all = np.concatenate([tag_data_extend[t]['pos'] for t in tags if tag_data_extend[t]['pos']]) if any(tag_data_extend[t]['pos'] for t in tags) else np.array([])
        curr_extend_all = np.concatenate([tag_data_extend[t]['curr'] for t in tags if tag_data_extend[t]['curr']]) if any(tag_data_extend[t]['curr'] for t in tags) else np.array([])
        
        pos_retract_all = np.concatenate([tag_data_retract[t]['pos'] for t in tags if tag_data_retract[t]['pos']]) if any(tag_data_retract[t]['pos'] for t in tags) else np.array([])
        curr_retract_all = np.concatenate([tag_data_retract[t]['curr'] for t in tags if tag_data_retract[t]['curr']]) if any(tag_data_retract[t]['curr'] for t in tags) else np.array([])
        
        range_m = joint_ranges[joint_name]
        
        def fit_envelope_max(x, y, deg=3, num_bins=20):
            if len(x) == 0: return None, None
            bins = np.linspace(np.min(x), np.max(x), num_bins+1)
            b_cent = []
            max_c = []
            for i in range(num_bins):
                m = (x >= bins[i]) & (x <= bins[i+1])
                if np.any(m):
                    b_cent.append((bins[i]+bins[i+1])/2.0)
                    max_c.append(np.max(y[m]))
            if len(b_cent) < deg + 1:
                return None, None
            poly = np.polyfit(b_cent, max_c, deg)
            model_fn = np.poly1d(poly)
            residual = np.max(y - model_fn(x))
            poly[-1] += max(0, residual)
            return poly, np.poly1d(poly)

        def fit_envelope_min(x, y, deg=3, num_bins=20):
            if len(x) == 0: return None, None
            bins = np.linspace(np.min(x), np.max(x), num_bins+1)
            b_cent = []
            min_c = []
            for i in range(num_bins):
                m = (x >= bins[i]) & (x <= bins[i+1])
                if np.any(m):
                    b_cent.append((bins[i]+bins[i+1])/2.0)
                    min_c.append(np.min(y[m]))
            if len(b_cent) < deg + 1:
                return None, None
            poly = np.polyfit(b_cent, min_c, deg)
            model_fn = np.poly1d(poly)
            # Find the MOST negative residual (meaning data went lower than the curve)
            residual = np.min(y - model_fn(x))
            # Shift the intercept DOWN by that magnitude to effectively lower the floor
            poly[-1] += min(0, residual)
            return poly, np.poly1d(poly)

        poly_ext, model_ext = fit_envelope_max(pos_extend_all, curr_extend_all)
        poly_ret, model_ret = fit_envelope_min(pos_retract_all, curr_retract_all)
        
        model_data = {
            'joint_name': joint_name,
            'range_m': range_m,
            'tags_used': tags,
            'extending_poly': poly_ext.tolist() if poly_ext is not None else None,
            'retracting_poly': poly_ret.tolist() if poly_ret is not None else None
        }
        
        joined_tags = "_".join(tags)
        model_dir = os.path.join(fleet_dir, 'log', f'sweep_{joint_name}', 'model', joined_tags)
        os.makedirs(model_dir, exist_ok=True)
        model_path = os.path.join(model_dir, f"{joint_name}_max_current_model.json")
        with open(model_path, 'w') as f:
            json.dump(model_data, f, indent=2)
        print(f"Saved model to {model_path}")
        
        fig, axs = plt.subplots(1, 2, figsize=(12, 5))
        fig.suptitle(f"Predictive Current Model: {joint_name} (Extending vs Retracting)")
        
        axs[0].set_title("Extending (dir=True)")
        for t in tags:
            p = tag_data_extend[t]['pos']
            c = tag_data_extend[t]['curr']
            if len(p) > 0:
                axs[0].plot(p, c, '.', markersize=2, label=t)
        if model_ext is not None:
            x_eval = np.linspace(range_m[0], range_m[1], 100)
            axs[0].plot(x_eval, model_ext(x_eval), 'r-', linewidth=2, label="Max Expected Current")
            
        axs[1].set_title("Retracting (dir=False)")
        for t in tags:
            p = tag_data_retract[t]['pos']
            c = tag_data_retract[t]['curr']
            if len(p) > 0:
                axs[1].plot(p, c, '.', markersize=2, label=t)
        if model_ret is not None:
            x_eval = np.linspace(range_m[0], range_m[1], 100)
            axs[1].plot(x_eval, model_ret(x_eval), 'r-', linewidth=2, label="Min Expected Current")
            
        # Add firmware threshold representations
        motor_name = f'hello-motor-{joint_name}'
        m_params = params.get(motor_name, {})
        gains = m_params.get('gains', {})
        guarded = m_params.get('guarded_contact', {})
        
        c_acc_pos = gains.get('coeff_acc_pos', 0.0)
        c_int_pos = gains.get('coeff_intercept_pos', 0.0)
        c_acc_neg = gains.get('coeff_acc_neg', 0.0)
        c_int_neg = gains.get('coeff_intercept_neg', 0.0)
        
        
        def eff_to_amps(e):
            mA_per_tick = (3300.0 / 4096.0) / 0.424
            return e * mA_per_tick / 1000.0
            
        x_horiz = [range_m[0], range_m[1]]
        
        # Extending threshold
        for sens_name, color, style in [('very_low_strength', 'b', '-'), ('low_strength', 'm', ':'),
                                        ('medium_strength', 'g', '--'), ('high_strength', 'c', '-.')]:
            sens_dict = guarded.get(sens_name, {})
            c_sens_p = sens_dict.get('coeff_sensitivity_pos', 0.0)
            eff_pos = c_acc_pos * root_a_des + c_int_pos + c_sens_p * 1500.0
            amp_pos = eff_to_amps(eff_pos)
            axs[0].plot(x_horiz, [amp_pos, amp_pos], color=color, linestyle=style, linewidth=2, label=f"FW Thresh {sens_name}")
            
            c_sens_n = sens_dict.get('coeff_sensitivity_neg', 0.0)
            eff_neg = c_acc_neg * root_a_des + c_int_neg - c_sens_n * 1500.0
            amp_neg = eff_to_amps(eff_neg)
            axs[1].plot(x_horiz, [amp_neg, amp_neg], color=color, linestyle=style, linewidth=2, label=f"FW Thresh {sens_name}")
            
        for ax in axs:
            ax.set_xlabel("Position (m)")
            ax.set_ylabel("Current (A)")
            ax.grid(True)
            ax.legend()
            
        plt.tight_layout()
        img_path = os.path.join(model_dir, f"{joint_name}_max_current_model.png")
        fig.savefig(img_path)
        print(f"Saved model plot to {img_path}")
        plt.show(block=True)
        
def test_model(joint_name, model_tag):
    import os, json
    import numpy as np
    import matplotlib
    matplotlib.use('TkAgg')
    import matplotlib.pyplot as plt
    from stretch4_body.core.robot_params import RobotParams
    
    fleet_dir = hu.get_fleet_path() 
    model_dir = os.path.join(fleet_dir, 'log', f'sweep_{joint_name}', 'model', model_tag)
    model_path = os.path.join(model_dir, f"{joint_name}_max_current_model.json")
    
    if not os.path.exists(model_path):
        print(f"Model file not found at {model_path}. Please build it first using --model_tags")
        return
        
    with open(model_path, 'r') as f:
        model_data = json.load(f)
        
    poly_ext_coeff = model_data.get('extending_poly')
    poly_ret_coeff = model_data.get('retracting_poly')
    range_m = model_data.get('range_m', [0.0, 0.5])
    
    if poly_ext_coeff is None or poly_ret_coeff is None:
        print("Model data is missing polynomial coefficients.")
        return
        
    model_ext = np.poly1d(poly_ext_coeff)
    model_ret = np.poly1d(poly_ret_coeff)
    
    margin = 0.75 # Amps
    
    fig, axs = plt.subplots(1, 2, figsize=(12, 5))
    fig.suptitle(f"Testing Model: {model_tag}  (+/- {margin}A margin)")
    
    x_eval = np.linspace(range_m[0], range_m[1], 100)
    
    axs[0].set_title("Extending (dir=True)")
    axs[0].plot(x_eval, model_ext(x_eval), 'r-', linewidth=2, label="Expected Max Current")
    axs[0].plot(x_eval, model_ext(x_eval) + margin, 'r--', linewidth=2, label="Safety Threshold")
    
    axs[1].set_title("Retracting (dir=False)")
    axs[1].plot(x_eval, model_ret(x_eval), 'r-', linewidth=2, label="Expected Min Current")
    axs[1].plot(x_eval, model_ret(x_eval) - margin, 'r--', linewidth=2, label="Safety Threshold")
    
    for ax in axs:
        ax.set_xlabel("Position (m)")
        ax.set_ylabel("Current (A)")
        ax.grid(True)
        ax.legend()
        ax.set_ylim(-3.0, 3.0) 
        
    plt.tight_layout()
    plt.show(block=False)
    plt.pause(0.1)
    
    input("Press Enter to begin test execution... (Will trip MODE_SAFETY if limits exceeded)")
    
    if joint_name == 'arm':
        import stretch4_body.subsystem.arm as aa
        device = aa.Arm()
        if not device.startup():
            print("Failed to start arm")
            return
            
        device.motor.disable_sync_mode()
        device.motor.disable_guarded_mode()
        device.push_command()
        device.pull_status()
        
        # Configure test constraints identical to measure_full_range
        x_start = 0.003
        x_end = 0.55
        v_des = 0.4
        a_des = 0.4
        
    elif joint_name == 'lift':
        import stretch4_body.subsystem.lift as lift
        device = lift.Lift()
        if not device.startup():
            print("Failed to start lift")
            return
            
        device.motor.disable_sync_mode()
        device.motor.disable_guarded_mode()
        device.push_command()
        device.pull_status()
        
        x_start = 0.05 * device.params['range_m'][1]
        x_end = 0.9 * device.params['range_m'][1]
        v_des = 0.05
        a_des = 0.1
    else:
        print(f"Unknown joint name {joint_name}")
        return
        
    pad_accel = 0.1
    ts_start = time.time()
    
    # Init extending sweep
    pos_ext_rt = []
    curr_ext_rt = []
    pos_ret_rt = []
    curr_ret_rt = []
    safety_tripped = False
    
    for cycle in range(10):
        if safety_tripped:
            break
            
        print(f"--- Cycle {cycle+1}/10 ---")
        
        print(f"Executing Extending (-> {x_end}m)...")
        device.move_to(x_end, v_des, a_des)
        device.push_command()
        time.sleep(pad_accel)
        
        # We will poll while target not met
        while device.status['pos'] < (x_end - 0.02):
            device.pull_status()
            p = device.status['pos']
            c = device.motor.status['current']
            
            pos_ext_rt.append(p)
            curr_ext_rt.append(c)
            
            limit = model_ext(p) + margin
            if c > limit:
                print(f"!!! EXTENDING SAFETY TRIPPED !!! @ Pos: {p:.3f}m | Curr: {c:.2f}A (Limit max: {limit:.2f}A)")
                device.motor.set_command(mode=device.motor.MODE_SAFETY)
                device.push_command()
                safety_tripped = True
                break
                
            # Draw live marker
            axs[0].plot(p, c, 'b.', markersize=4)
            fig.canvas.draw()
            fig.canvas.flush_events()
            time.sleep(0.01)
            
        if not safety_tripped:
            print("Extending target met without boundary violations. Pausing.")
            time.sleep(1.0)
            
            # Init retracting sweep
            print(f"Executing Retracting (-> {x_start}m)...")
            device.move_to(x_start, v_des, a_des)
            device.push_command()
            time.sleep(pad_accel)
            
            while device.status['pos'] > (x_start + 0.02):
                device.pull_status()
                p = device.status['pos']
                c = device.motor.status['current']
                
                pos_ret_rt.append(p)
                curr_ret_rt.append(c)
                
                limit = model_ret(p) - margin
                if c < limit:
                    print(f"!!! RETRACTING SAFETY TRIPPED !!! @ Pos: {p:.3f}m | Curr: {c:.2f}A (Limit min: {limit:.2f}A)")
                    device.motor.set_command(mode=device.motor.MODE_SAFETY)
                    device.push_command()
                    safety_tripped = True
                    break
                    
                axs[1].plot(p, c, 'b.', markersize=4)
                fig.canvas.draw()
                fig.canvas.flush_events()
                time.sleep(0.01)
                
            if not safety_tripped:
                time.sleep(1.0) # Pause before next cycle
            
    device.stop()
    print("Test Execution Block Complete. Close chart to exit.")
    plt.show(block=True)

# #################################################3
# Motion profile for the full-range sweep, per joint
FULL_RANGE_PROFILE = {
    'arm':  {'v_des': 0.02, 'a_des': 1.0, 'pad_accel_t': 0.1},
    'lift': {'v_des': 0.1,  'a_des': 0.5, 'pad_accel_t': 0.2},
}

def measure_full_range(device, joint_name):
    test_name='measure_full_range'
    x_start = xbottom
    x_end = xtop
    v_des = FULL_RANGE_PROFILE[joint_name]['v_des']
    a_des = FULL_RANGE_PROFILE[joint_name]['a_des']
    pad_accel_t = FULL_RANGE_PROFILE[joint_name]['pad_accel_t']
    ts,dir,sweep,current, pos, vel, tmp_path=collect_data(test_name, device, x_start, x_end, v_des, a_des, args.ncycle)
    processed_data=process_data(test_name, joint_name, x_start, x_end, v_des, a_des, ts,dir,sweep,current, pos, vel,pad_accel_t)
    display_images=display_data(processed_data)
    if display_images is None:
        display_images = []
    display_images.insert(0, tmp_path)
    return processed_data, display_images

# (v_des m/s, a_des m/s^2) profiles for --model_sweep. Spread so velocity and acceleration terms are identifiable.
MODEL_SWEEP_PROFILES = {
    'arm':  [(0.05, 0.2), (0.1, 0.4), (0.2, 0.2), (0.3, 0.4)],
    'lift': [(0.05, 0.2), (0.1, 0.5), (0.2, 0.3), (0.3, 0.5)],
}

# Path phase of --model_sweep (see reversal_targets): one speed profile, and how many reversal positions by default
PATH_PROFILE = (0.1, 0.4)
DEFAULT_REVERSALS = {'arm': 10, 'lift': 0}

# Jog phase of --model_sweep: short moves like teleoperation makes, to measure the current error at the start of motion.
# Breakaway after a dwell and restarts after a guarded contact (safety mode) are not in the full-range strokes.
def model_sweep_path(joint_name, tag):
    import os
    return os.path.join(hu.get_fleet_path(), 'log', f'sweep_{joint_name}', tag, f"{tag}_model_sweep.json")

def collect_model_sweep(device, joint_name):
    """
    Log full-range cycles at each MODEL_SWEEP_PROFILES entry at args.rate_hz, with no live plotting,
    then args.jog_moves short jog moves (see run_jog).
    Returns a dict with the settings and 'samples': per-sample lists (STROKE_LOG_KEYS plus
    'profile', 'v_des', 'a_des'). Stroke index 'sweep' restarts at 0 for each profile.
    Path samples (see reversal_targets) have profile -2, and 'sweep' is the index of the move in data['path'].
    Jog samples have profile -1, and 'sweep' is the jog move index.
    """
    profiles = MODEL_SWEEP_PROFILES[joint_name]
    data = {'test_name': 'model_sweep', 'device_name': joint_name, 'x_start': xbottom, 'x_end': xtop,
            'rate_hz': args.rate_hz, 'n_cycle': args.ncycle, 'test_time': time.time(),
            'profiles': [{'v_des': v, 'a_des': a} for v, a in profiles],
            'samples': {k: [] for k in STROKE_LOG_KEYS + ['profile', 'v_des', 'a_des']}}
    for i, (v_des, a_des) in enumerate(profiles):
        print(f'--- Profile {i+1}/{len(profiles)}: v={v_des} m/s, a={a_des} m/s^2 ---')
        log = run_strokes(device, xbottom, xtop, v_des, a_des, args.ncycle, rate_hz=args.rate_hz)
        n = len(log['ts'])
        print(f'Logged {n} samples at {n/log["ts"][-1]:.1f} Hz (requested {args.rate_hz} Hz)')
        for k in STROKE_LOG_KEYS:
            data['samples'][k].extend(log[k])
        data['samples']['profile'].extend([i]*n)
        data['samples']['v_des'].extend([v_des]*n)
        data['samples']['a_des'].extend([a_des]*n)
    n_rev = args.reversals if args.reversals is not None else DEFAULT_REVERSALS[joint_name]
    if n_rev > 0:
        v_des, a_des = PATH_PROFILE
        targets, kinds = reversal_targets((xbottom, xtop), n_rev)
        print(f'--- Path: {len(targets)} moves (partial strokes from each end, then nested loops) at v={v_des} m/s ---')
        log = run_path(device, targets, v_des, a_des, args.rate_hz)
        n = len(log['ts'])
        for k in JOG_LOG_KEYS:
            data['samples'][k].extend(log[k])
        data['samples']['profile'].extend([-2] * n)
        data['path'] = {'targets': targets, 'kinds': kinds, 'v_des': v_des, 'a_des': a_des}
    if args.jog_moves > 0:
        print(f'--- Jog: {args.jog_moves} short moves with dwells and restarts from safety mode ---')
        log = run_jog(device, args.jog_moves, args.rate_hz, (xbottom, xtop))
        n = len(log['ts'])
        for k in JOG_LOG_KEYS:
            data['samples'][k].extend(log[k])
        data['samples']['profile'].extend([-1] * n)
        data['jog_moves'] = args.jog_moves
    return data

def save_model_sweep(data, joint_name):
    import os, json
    path = model_sweep_path(joint_name, args.tag)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(data, f)
    print(f"Saved model sweep data to {path}")

FF_FRACTION = 0.85     # Feed forward this much of the measured friction, so it never over-compensates
FF_VEL_SMOOTH_MPS = 0.005  # The Coulomb term ramps in below this commanded speed

def print_friction_feedforward_gains(joint_name, S, cruise, is_pos):
    """
    Print friction feedforward gains for the stepper (firmware protocol P9 and up), from the total current
    the joint needs at constant velocity in each direction: current = c0 + c1*|vel|.
    The firmware adds, on top of i_feedforward: +(ff_friction_pos + ff_viscous_pos*|v|) when commanded
    positive, -(ff_friction_neg + ff_viscous_neg*|v|) when commanded negative.
    The total current is a property of the mechanism, so this holds with the feedforward already on or off.
    """
    import numpy as np
    from stretch4_body.core.robot_params import RobotParams
    params = RobotParams.get_params()[1]
    jp = params.get(joint_name, {})
    if joint_name == 'lift' and 'pinion_t' in jp and 'belt_pitch_m' in jp:
        rad_per_m = 2 * np.pi / (jp['pinion_t'] * jp['belt_pitch_m'])  # As Lift.translate_to_motor_rad
    elif joint_name == 'arm' and {'chain_pitch', 'chain_sprocket_teeth', 'gr_spur'} <= set(jp):
        rad_per_m = 2 * np.pi * jp['gr_spur'] / (jp['chain_pitch'] * jp['chain_sprocket_teeth'])  # As Arm.translate_to_motor_rad
    else:
        return
    i_ff = jp.get('i_feedforward', 0.0)
    if 'current_feedforward' in S:  # As logged with the joint at rest: includes the payload feedforward
        i_ff = float(np.median(S['current_feedforward'][~S['mg_moving'].astype(bool)]))
    c = {}
    for d in (True, False):
        m = cruise & (is_pos == d)
        c[d] = np.linalg.lstsq(np.c_[np.ones(m.sum()), np.abs(S['vel'][m])], S['current'][m], rcond=None)[0]
    gains = {'ff_friction_pos': FF_FRACTION * max(0.0, c[True][0] - i_ff),
             'ff_friction_neg': FF_FRACTION * max(0.0, i_ff - c[False][0]),
             'ff_viscous_pos': FF_FRACTION * c[True][1] / rad_per_m,
             'ff_viscous_neg': -FF_FRACTION * c[False][1] / rad_per_m,
             'ff_vel_smooth': FF_VEL_SMOOTH_MPS * rad_per_m}
    print(f"\nTotal current at constant velocity: positive {c[True][0]:.2f} A {c[True][1]:+.2f} A per m/s, "
          f"negative {c[False][0]:.2f} A {c[False][1]:+.2f} A per m/s. Feedforward at rest is {i_ff:.2f} A.")
    print(f"Friction feedforward gains at {FF_FRACTION*100:.0f}% of this (firmware P9 and up), for hello-motor-{joint_name} gains:")
    for k, v in gains.items():
        print(f"  {k}: {v:.4f}")

def sustained_by_motion(residual, run_idx, profile, pos, moving, persistence):
    """
    Per sample, the distance since its motion started and the error sustained over persistence samples
    (gcm.motion_tracks, gcm.sustained_error), as the guarded contact monitor sees them. Each run and phase is
    tracked on its own.
    """
    dist = np.zeros(len(residual))
    sustained = np.full(len(residual), np.nan)
    for ri in np.unique(run_idx):
        for pi in np.unique(profile[run_idx == ri]):
            idx = np.where((run_idx == ri) & (profile == pi))[0]
            dist[idx], ok = gcm.motion_tracks(pos[idx], moving[idx], persistence)
            sustained[idx] = gcm.sustained_error(residual[idx], ok, persistence)
    return dist, sustained


def count_false_trips(residual, noise, dist, travel_dir, moving, sel, persistence, noise_margin):
    """
    Samples of sel where a monitor with this noise would trip at very_low_strength (no added force: in amps the
    force conversion cancels). One trip at most per motion.
    """
    edges_n = np.array(gcm.NOISE_DIST_EDGES_M)
    b = np.clip(np.searchsorted(edges_n, dist, side='right') - 1, 0, len(edges_n) - 1)
    thr = noise_margin * np.where(travel_dir > 0, np.array(noise['pos'])[b], np.array(noise['neg'])[b])
    trips, run, tripped = [], 0, False
    for i in np.where(sel)[0]:
        if not moving[i] or (i > 0 and not moving[i - 1]):
            run, tripped = 0, False
        if moving[i] and abs(residual[i]) > thr[i]:
            run += 1
            if run == persistence and not tripped:
                trips.append(i)
                tripped = True
        else:
            run = 0
    return trips


def report_path_dependence(joint_name, tags, runs, S, run_idx, cur, pred, dirs, w, path, prof, holdout, moving, centers):
    """
    How well a model fit on full-range strokes predicts the path phase (partial strokes and nested loops, see
    reversal_targets). On a joint whose current depends only on position, direction and speed, the path follows
    the full-stroke curves. On a telescoping joint the sliding link depends on where every link is, so a stroke
    that starts part way may follow a different curve until the links are back in the order a full stroke has.
    Prints the residual per part of the path and plots, per direction:
      the position part of the current (measured less the fit's constant and speed terms) on full strokes and on
      each path move, coloured by where that move started; and the path residual against the distance since the
      move started, which shows how far the path effect carries.
    """
    import os
    import matplotlib.pyplot as plt
    cruise = moving & ~S['mg_accel'].astype(bool)
    resid = cur - pred
    # Each path move: its kind, and where it started
    kind = np.full(len(cur), '', dtype=object)
    start = np.full(len(cur), np.nan)
    dist = np.full(len(cur), np.nan)
    for ri in np.unique(run_idx[path]):
        kinds = runs[ri].get('path', {}).get('kinds', [])
        for si in np.unique(S['sweep'][path & (run_idx == ri)]):
            idx = np.where(path & (run_idx == ri) & (S['sweep'] == si))[0]
            kind[idx] = kinds[si] if si < len(kinds) else '?'
            start[idx] = S['pos'][idx[0]]
            dist[idx] = np.abs(S['pos'][idx] - S['pos'][idx[0]])
    print(f"\n=== {joint_name}: the fstate+table model (fit on full strokes) on the path phase, moving samples (A) ===")
    print(f"{'Part':<10} | {'Dir':<3} | {'Samples':>7} | {'Mean':>7} | {'RMS':>7} | {'99.9%':>7} | {'Max':>7}")
    print('-' * 64)
    rows = [('full', prof & holdout)] + [(k, path & (kind == k)) for k in ('outward', 'inward', 'nested', 'to_top', 'to_bottom')]
    for name, sel in rows:
        for d, d_name in [(True, 'pos'), (False, 'neg')]:
            m = sel & moving & (S['dir'].astype(bool) == d)
            if m.sum() < 10:
                continue
            e = resid[m]
            print(f"{name:<10} | {d_name:<3} | {int(m.sum()):7d} | {e.mean():+7.3f} | {np.sqrt(np.mean(e**2)):7.3f} | "
                  f"{np.percentile(np.abs(e), 99.9):7.3f} | {np.abs(e).max():7.3f}")
    print("('full' is the held-out full-range cycle. A path part much worse than it depends on the path taken.)")

    fig, axs = plt.subplots(2, 2, figsize=(17, 9))
    fig.suptitle(f"Path dependence: {joint_name}. Model fit on full-range strokes; path moves coloured by start position")
    cmap = plt.get_cmap('viridis')
    lo, hi = np.nanmin(start), np.nanmax(start)
    for row, (d, d_name) in enumerate([(True, 'pos'), (False, 'neg')]):
        dir_sel = S['dir'].astype(bool) == d
        coeff = dirs[d_name]['coeff']
        part = cur - coeff[0] - coeff[1] * np.abs(S['vel'])  # Position part: what the table should explain
        ax = axs[row, 0]
        m = prof & cruise & dir_sel & ((w > 0.99) if d else (w < 0.01))
        ax.plot(S['pos'][m], part[m], '.', color='0.6', markersize=1, label='Full-range strokes')
        for si_start in np.unique(start[path & dir_sel & cruise]):
            m = path & dir_sel & cruise & (start == si_start)
            ax.plot(S['pos'][m], part[m], '.', color=cmap((si_start - lo) / max(hi - lo, 1e-6)), markersize=1.5)
        ax.plot(centers, dirs[d_name]['table'], 'k-', linewidth=1.5, label='Fitted table')
        ax.set_title(f"Position part of the current, dir={d_name} (cruise only)")
        ax.set_xlabel("Position (m)")
        ax.set_ylabel("Current less constant and speed terms (A)")
        ax.grid(True)
        ax.legend(fontsize=8)
        ax = axs[row, 1]
        m = path & dir_sel & moving
        sc = ax.scatter(dist[m] * 1000.0, resid[m], c=start[m], cmap=cmap, vmin=lo, vmax=hi, s=2)
        ax.set_title(f"Path residual against distance since the move started, dir={d_name}")
        ax.set_xlabel("Distance since move start (mm)")
        ax.set_ylabel("Measured - predicted (A)")
        ax.grid(True)
        fig.colorbar(sc, ax=ax, label='Move start position (m)')
    plt.tight_layout()
    model_dir = os.path.join(hu.get_fleet_path(), 'log', f'sweep_{joint_name}', 'model', "_".join(tags))
    os.makedirs(model_dir, exist_ok=True)
    img_path = os.path.join(model_dir, f"{joint_name}_path_dependence.png")
    fig.savefig(img_path)
    print(f"Saved plot to {img_path}")


def fit_model_2(joint_name, tags, runs, S, run_idx, cur, w, length_m, holdout, prof, jog, path, moving,
                current_signal, residual_1, noise_1, m2_params):
    """
    Fit guarded contact model_2 (a link order model, for the telescoping arm: see core/guarded_contact_link_fit.py)
    to the same sweep as model_1, and compare the two on moves neither was fit on, so the robot runs the model that
    suits its arm: arms differ (which link is stiffest, rubs), and on some the links do not slide in the same order
    every time, which a link order model can not predict.
    Fit on the training full-range cycles and the path's two ladders. Checked on the held-out full-range cycle, the
    path's nested loops and its last move back to the bottom, and the last third of the jog moves.
    residual_1, noise_1: model_1's error on every sample, and its noise
    """
    import os, json
    import matplotlib.pyplot as plt
    import stretch4_body.core.guarded_contact_link_fit as lf
    pos, vel = S['pos'], S['vel']
    persistence = m2_params.get('persistence_samples', 5)
    noise_margin = m2_params.get('noise_margin', 1.25)
    travel = m2_params['link_travel_m']
    print(f"\n=== {joint_name}: guarded contact model_2 (link order model, links of {', '.join(f'{t*1000:.0f}' for t in travel)} mm) ===")
    if not path.any():
        print("This sweep has no path phase (partial strokes), which model_2 needs to tell the cable spring from the "
              "link friction. Record a new one: REx_joint_sweep --arm --model_sweep (the path phase is on by default).")
        return
    kind = np.full(len(pos), '', dtype=object)
    for ri in np.unique(run_idx[path]):
        kinds = runs[ri].get('path', {}).get('kinds', [])
        m = path & (run_idx == ri)
        kind[m] = [kinds[i] if i < len(kinds) else '' for i in S['sweep'][m]]
    ladder = path & np.isin(kind, ['outward', 'inward', 'to_top'])
    settled = moving & ((w > 0.99) | (w < 0.01))
    train = settled & ((prof & ~holdout) | ladder)
    segments = [np.where(run_idx == ri)[0] for ri in np.unique(run_idx)]
    fields, search = lf.fit_link_order_model(pos, vel, cur, w, segments, train, travel, m2_params.get('x_in_m', 0.0),
                                             m2_params.get('bin_m', 0.005))
    print("Best link orders (extending | retracting, shoulder link 1), training error:")
    for r in search[:5]:
        print(f"  {lf.order_text(r['order_pos']):<16} | {lf.order_text(r['order_neg']):<16} RMS {r['train_rms_A']:.4f} A")
    close = [r for r in search[1:] if r['train_rms_A'] - search[0]['train_rms_A'] < 0.002]
    if close:
        print(f"  ({len(close)} other order(s) fit within 0.002 A of the best. If they differ only among links that behave "
              f"alike, it does not matter; if the best orders disagree widely, the order is not repeatable on this arm)")
    print(f"Cable spring {fields['coeff_spring_A_per_m']:.2f} A/m")

    cruise = moving & ~S['mg_accel'].astype(bool)
    model = {'joint_name': joint_name, 'model_type': gcm.LinkOrderTableModel.MODEL_TYPE, 'tags_used': tags,
             'current_signal': current_signal, 'signal_filter_hz': args.signal_filter_hz,
             'max_vel_fit_mps': float(S['v_des'][prof].max()), **fields,
             'friction_length_m': length_m, 'friction_deadband_m': gcm.FrictionState(length_m).deadband_m,
             'sync_tol_m': m2_params.get('sync_tol_m', 0.005), 'order_search': search[:10]}
    for d, is_d in (('pos', w > 0.5), ('neg', w < 0.5)):
        model['directions'][d]['total_const_A'] = float(np.mean(S['current'][cruise & settled & is_d]))

    # As the Stretch Body Server would run it
    pred, travel_dir, _ = lf.predict_series(model, pos, vel, segments)
    residual = cur - pred
    dist, sustained = sustained_by_motion(residual, run_idx, S['profile'], pos, moving, persistence)
    _, sustained_1 = sustained_by_motion(residual_1, run_idx, S['profile'], pos, moving, persistence)
    jog_move = np.where(jog, S['sweep'], -1)
    n_jog = int(jog_move.max()) if jog.any() else 0
    jog_train = jog & (jog_move <= int(2 * n_jog / 3))
    check = (prof & holdout) | (path & np.isin(kind, ['nested', 'to_bottom'])) | (jog & ~jog_train)
    build = ~check
    noise_check = gcm.noise_envelope(np.where(build, sustained, np.nan), travel_dir, dist)
    trips = count_false_trips(residual, noise_check, dist, travel_dir, moving, check, persistence, noise_margin)
    n_motions = int(np.sum(check & moving & ~np.r_[False, moving[:-1]]))
    noise = gcm.noise_envelope(sustained, travel_dir, dist)
    model['noise'] = dict(noise, dist_edges_m=list(gcm.NOISE_DIST_EDGES_M))
    # While the link state is a guess (after a start or a pause, until the arm reaches an end): no better than model_1
    model['noise_unsynced'] = {d: [max(a, b) for a, b in zip(noise[d], noise_1[d])] for d in ('pos', 'neg')}
    model['persistence_samples'] = persistence
    model['noise_check'] = {'false_trips_at_sensitivity_0': len(trips), 'motions': n_motions, 'noise_margin': noise_margin}

    # Head to head on the check moves, after the first 2 cm of each motion (the start is covered by the noise by distance)
    late = check & (dist > 0.02) & ~np.isnan(sustained) & ~np.isnan(sustained_1)
    worst = {}
    print(f"\nModel_1 against model_2 on moves neither was fit on: largest error sustained {persistence} samples, "
          f"after the first 2 cm of a motion (A)")
    print(f"  {'Model':<8} | {'extending':>9} | {'retracting':>10}")
    for name, sus in (('model_1', sustained_1), ('model_2', sustained)):
        worst[name] = [float(np.max(sus[late & (travel_dir == d)])) if np.any(late & (travel_dir == d)) else np.nan for d in (1, -1)]
        print(f"  {name:<8} | {worst[name][0]:9.2f} | {worst[name][1]:10.2f}")
    better = all(b < 0.9 * a for a, b in zip(worst['model_1'], worst['model_2']))
    print(f"Noise check: {len(trips)} false trips at very_low_strength on the {n_motions} check motions (noise margin {noise_margin})")
    for i in trips[:10]:
        print(f"  at {pos[i]:.3f} m, {dist[i]*1000:.1f} mm into a {'positive' if travel_dir[i] > 0 else 'negative'} motion, "
              f"error {residual[i]:+.2f} A")

    drive = m2_params.get('drive', {'force_per_amp_N': 1.0, 'efficiency': 1.0})
    n_per_A = {d: gcm.contact_force_per_amp(model['directions']['pos' if d > 0 else 'neg']['total_const_A'], d,
                                            drive['force_per_amp_N'], drive['efficiency']) for d in (1, -1)}
    def threshold_A(d, level, noise_A):
        return noise_margin * noise_A + m2_params.get(level, {}).get('extra_N', 0.0) / n_per_A[d]
    levels = [('very_low_strength', 'b', '-'), ('low_strength', 'g', '-'), ('medium_strength', 'orange', '--'), ('high_strength', 'r', ':')]
    print(f"\nGuarded contact model_2 thresholds (drive {drive['force_per_amp_N']} N/A, efficiency {drive['efficiency']}):")
    print(f"{'Strength':<17} | {'Dir':<3} | {'At motion start':>18} | {'After 5 cm':>18}")
    for lv, _, _ in levels:
        for d, dn in ((1, 'pos'), (-1, 'neg')):
            a0, a1 = threshold_A(d, lv, noise[dn][0]), threshold_A(d, lv, noise[dn][-1])
            print(f"{lv:<17} | {dn:<3} | {a0:5.2f} A = {a0*n_per_A[d]:5.1f} N | {a1:5.2f} A = {a1*n_per_A[d]:5.1f} N")

    model_dir = os.path.join(hu.get_fleet_path(), 'log', f'sweep_{joint_name}', 'model', "_".join(tags))
    os.makedirs(model_dir, exist_ok=True)
    model_path = os.path.join(model_dir, f"{joint_name}_link_model.json")
    with open(model_path, 'w') as f:
        json.dump(model, f, indent=2)
    print(f"Saved model_2 to {model_path}")

    fig, axs = plt.subplots(2, 3, figsize=(19, 9))
    fig.suptitle(f"Guarded contact model_2 (link order): {joint_name}, tags {', '.join(tags)}. Extending "
                 f"{lf.order_text(model['order_pos'])}, retracting {lf.order_text(model['order_neg'])} (shoulder link 1)")
    for row, (d, dn) in enumerate(((1, 'pos'), (-1, 'neg'))):
        m = check & moving & (travel_dir == d)
        ax = axs[row, 0]
        ax.plot(pos[m], residual_1[m], '.', color='0.7', markersize=2, label='model_1')
        ax.plot(pos[m], residual[m], 'b.', markersize=2, label='model_2')
        for lv, color, ls in levels:
            th = threshold_A(d, lv, noise[dn][-1])
            ax.axhline(th, color=color, linestyle=ls, linewidth=1.5, label=f"model_2 threshold, {lv} ({th*n_per_A[d]:.0f} N)")
            ax.axhline(-th, color=color, linestyle=ls, linewidth=1.5)
        ax.set_title(f"Error on the check moves, dir={dn} (thresholds after 5 cm)")
        ax.set_xlabel("Position (m)")
        ax.set_ylabel("Measured - predicted (A)")
        ax.grid(True)
        ax.legend(fontsize=7)
        ax = axs[row, 1]
        order = model['order_pos'] if d > 0 else model['order_neg']
        for li, table in enumerate(model['directions'][dn]['tables_A']):
            x = np.arange(len(table)) * model['bin_m'] * 1000.0
            ax.plot(x, table, '-', label=f"link {li+1} ({['1st', '2nd', '3rd'][order.index(li)] if order.index(li) < 3 else str(order.index(li)+1)+'th'} to slide)")
        ax.set_title(f"Friction table per link, dir={dn}")
        ax.set_xlabel("Link extension (mm)")
        ax.set_ylabel("Current offset (A)")
        ax.grid(True)
        ax.legend(fontsize=8)
        ax = axs[row, 2]
        sel = (travel_dir == d) & ~np.isnan(sustained)
        x_mm = np.maximum(dist * 1000.0, 0.05)
        ax.plot(x_mm[sel & ~check], sustained[sel & ~check], '.', color='b', markersize=2, alpha=0.4, label='Fit moves')
        ax.plot(x_mm[sel & check], sustained[sel & check], '.', color='m', markersize=2, alpha=0.5, label='Check moves')
        e_mm = np.maximum(np.array(gcm.NOISE_DIST_EDGES_M) * 1000.0, 0.05)
        x_step = np.r_[e_mm, 200.0]
        ax.step(x_step, np.r_[noise[dn], noise[dn][-1]], where='post', color='k', linewidth=1.5, label='Noise (largest seen)')
        for lv, color, ls in levels:
            th = [threshold_A(d, lv, v) for v in noise[dn]]
            ax.step(x_step, np.r_[th, th[-1]], where='post', color=color, linestyle=ls, linewidth=1.5, label=f"Threshold, {lv}")
        ax.set_xscale('log')
        ax.set_xlim(0.05, 200.0)
        ax.set_title(f"Start of motion, dir={dn}: error sustained {persistence} samples")
        ax.set_xlabel("Distance since motion start (mm)")
        ax.set_ylabel("|Measured - predicted| (A)")
        ax.grid(True, which='both', alpha=0.4)
        ax.legend(fontsize=7)
    plt.tight_layout()
    img_path = os.path.join(model_dir, f"{joint_name}_link_model.png")
    fig.savefig(img_path)
    print(f"Saved plot to {img_path}")
    plt.show(block=True)

    if better:
        print(f"\nRecommended: model_2. It is better than model_1 in both directions on this {joint_name}.")
    else:
        print(f"\nNot recommended: model_2 is not clearly better than model_1 on this {joint_name} (it needs to be 10% better "
              f"in both directions). On some arms the links do not slide in the same order every time, which it can not "
              f"predict. Keep model_1 (or model_0 alone) in {joint_name}: guarded_contact: models.")
    ans = input(f"Save as the {joint_name} guarded contact model_2 calibration for the Stretch Body Server (y/n)? ")
    if ans.lower() == 'y':
        print(f"Saved calibration to {gcm.save_model(model)}")
        print(f"Guarded contact model_2 uses it from the next start of the Stretch Body Server, if 'model_2' is in "
              f"{joint_name}: guarded_contact: models.")


def fit_model(tags, bin_m=0.01):
    """
    Fit current predictors to --model_sweep data and report residuals on held-out data
    (the last cycle of every profile of every tag). Per direction of travel:
      firmware-style : c0 + c1*a_des (constant over the stroke, like the firmware threshold)
      poly3(pos)     : cubic in position only (what --model_tags fits)
      base           : g + b*|v| + m*a_ref, a_ref from the commanded trapezoid
      base+poly5(pos): base plus a degree 5 polynomial in position
      base+table(pos): base plus a position lookup table (bin_m bins), fit jointly
    and across both directions:
      fstate+table   : blends the two direction models (g + b*|v| + table(pos), no acceleration term)
                       by a friction state w in [0,1] that relaxes toward the direction of travel
                       over a travelled distance friction_length_m. It covers reversals, starts,
                       stops and holding, where the current depends on the last direction moved.
    Saves the fstate+table model, with per-bin residual sigma, and a residual plot.

    Noise: the jog moves are not used to fit the model. With the model's error over all the data, the largest
    error sustained over model_1's persistence window is found per direction and per distance since the motion
    started (gcm.noise_envelope). It sets the guarded contact model_1 threshold at very_low_strength (no added force).
    It is checked first by building it from the training cycles and the first 2/3 of the jog moves, and counting
    false trips at very_low_strength on the held-out cycle and the last 1/3 of the jog moves. The saved noise uses all the data.

    On request, also saves the model as a new guarded contact calibration, which the joint's guarded contact
    model_1 loads at the next start of the Stretch Body Server (if model_1 is in its guarded_contact.models).
    """
    import os, json
    import matplotlib
    matplotlib.use('TkAgg')
    import matplotlib.pyplot as plt
    from numpy.polynomial import Polynomial
    from stretch4_body.core.robot_params import RobotParams
    robot_params = RobotParams.get_params()[1]

    found_any = False
    for joint_name in ['arm', 'lift']:
        m1_params = robot_params[joint_name].get('guarded_contact', {}).get('model_1', {})
        persistence = m1_params.get('persistence_samples', 5)
        noise_margin = m1_params.get('noise_margin', 1.25)
        runs = []
        for t in tags:
            path = model_sweep_path(joint_name, t)
            if os.path.exists(path):
                with open(path, 'r') as f:
                    runs.append(json.load(f))
        if not runs:
            continue
        found_any = True

        # Flatten all runs into arrays, with a unique id per stroke
        keys = set.intersection(*[set(r['samples']) for r in runs])
        S = {k: np.concatenate([np.array(r['samples'][k]) for r in runs]) for k in keys}
        run_idx = np.concatenate([np.full(len(r['samples']['ts']), i) for i, r in enumerate(runs)])
        # model_1 reads the same status field the model was fit on (model['current_signal'])
        current_signal = args.fit_signal
        if current_signal not in S:
            print(f"{joint_name}: '{current_signal}' was not logged in every run of {tags}. Rerun --model_sweep to log it.")
            return
        print(f"{joint_name}: fitting on '{current_signal}'"
              + (f", low pass filtered at {args.signal_filter_hz} Hz" if args.signal_filter_hz > 0 else ''))
        # Filter each run (and each part of a run: timestamps restart) as model_1 would see it
        cur = gcm.SignalFilter(args.signal_filter_hz).filter_series(S[current_signal], S['ts'] + 1e6 * run_idx)
        pos, absv = S['pos'], np.abs(S['vel'])
        is_pos = S['dir'].astype(bool)
        moving = S['mg_moving'].astype(bool)
        cycle = S['sweep'] // 2
        prof = S['profile'] >= 0  # Full-range strokes: the model is fit on these
        jog = S['profile'] == -1  # Jog moves and the path (profile -2) are only used for the noise and to check the fit
        path = S['profile'] == -2
        a_ref = np.zeros(len(cur))
        holdout = np.zeros(len(cur), dtype=bool)
        for ri in np.unique(run_idx):
            for pi in np.unique(S['profile'][(run_idx == ri) & prof]):
                in_prof = (run_idx == ri) & (S['profile'] == pi)
                if cycle[in_prof].max() < 1:
                    print(f"Need at least 2 cycles per profile to hold one out ({joint_name}, tag {tags[ri]}).")
                    return
                holdout |= in_prof & (cycle == cycle[in_prof].max())
                # Commanded acceleration, rebuilt from the trapezoid timing of each stroke
                for si in np.unique(S['sweep'][in_prof]):
                    idx = np.where(in_prof & (S['sweep'] == si) & moving)[0]
                    if len(idx) < 3:
                        continue
                    t = S['ts'][idx]
                    a = S['a_des'][idx[0]]
                    t_acc = min(S['v_des'][idx[0]] / a, (t[-1] - t[0]) / 2.0)
                    sgn = 1.0 if is_pos[idx[0]] else -1.0
                    a_ref[idx[t <= t[0] + t_acc]] = sgn * a
                    a_ref[idx[t >= t[-1] - t_acc]] = -sgn * a
        train = moving & ~holdout & prof
        test = moving & holdout

        edges = np.arange(pos[moving & prof].min(), pos[moving & prof].max() + bin_m, bin_m)
        centers = 0.5 * (edges[:-1] + edges[1:])

        def bin_stat(x, y, fn, min_n=1):
            which = np.digitize(x, edges) - 1
            out = np.array([fn(y[which == i]) if np.sum(which == i) >= min_n else np.nan for i in range(len(centers))])
            ok = ~np.isnan(out)
            return np.interp(centers, centers[ok], out[ok])

        def friction_state(length_m):
            # w=1: friction fully opposing positive travel, w=0: negative travel.
            # Every profile (and the jog) starts just after a negative move to x_start, so w starts at 0.
            w = np.zeros(len(cur))
            for ri in np.unique(run_idx):
                for pi in np.unique(S['profile'][run_idx == ri]):
                    idx = np.where((run_idx == ri) & (S['profile'] == pi))[0]
                    fs = gcm.FrictionState(length_m, w=0.0)  # Same tracker as the Stretch Body Server runs
                    for i in idx:
                        w[i] = fs.step(pos[i])
            return w

        def fit_fstate(length_m):
            w = friction_state(length_m)
            A = np.c_[np.ones(len(cur)), absv]
            dirs = {}
            for d, d_name in [(True, 'pos'), (False, 'neg')]:
                tr = ~holdout & moving & prof & ((w > 0.99) if d else (w < 0.01))  # Fit each direction where its friction is fully developed
                table = np.zeros(len(centers))
                for _ in range(10):
                    coeff = np.linalg.lstsq(A[tr], cur[tr] - np.interp(pos[tr], centers, table), rcond=None)[0]
                    table = bin_stat(pos[tr], cur[tr] - A[tr] @ coeff, np.mean)
                    coeff[0] += table.mean()
                    table -= table.mean()
                dirs[d_name] = {'coeff': coeff, 'table': table, 'pred': A @ coeff + np.interp(pos, centers, table)}
            p = dirs['neg']['pred'] + w * (dirs['pos']['pred'] - dirs['neg']['pred'])
            return p, w, dirs

        names = ['firmware-style', 'poly3(pos)', 'base', 'base+poly5(pos)', 'base+table(pos)', 'fstate+table']
        pred = {n: np.zeros(len(cur)) for n in names}
        model = {'joint_name': joint_name, 'model_type': gcm.FrictionStateTableModel.MODEL_TYPE, 'tags_used': tags,
                 'current_signal': current_signal, 'signal_filter_hz': args.signal_filter_hz,
                 'max_vel_fit_mps': float(S['v_des'][prof].max()), 'bin_centers_m': centers.tolist(), 'directions': {}}
        for d, d_name in [(True, 'pos'), (False, 'neg')]:
            tr = train & (is_pos == d)
            al = is_pos == d
            one = np.ones(len(cur))

            A = np.c_[one, S['a_des']]
            pred['firmware-style'][al] = (A @ np.linalg.lstsq(A[tr], cur[tr], rcond=None)[0])[al]

            pred['poly3(pos)'][al] = Polynomial.fit(pos[tr], cur[tr], 3)(pos[al])

            A = np.c_[one, absv, a_ref]
            coeff = np.linalg.lstsq(A[tr], cur[tr], rcond=None)[0]
            base = A @ coeff
            pred['base'][al] = base[al]

            r = cur - base
            pred['base+poly5(pos)'][al] = base[al] + Polynomial.fit(pos[tr], r[tr], 5)(pos[al])

            # Acceleration always happens at the stroke ends, so position features there get mistaken
            # for inertia if the base is fit first. Fit base and table together by alternating.
            table = np.zeros(len(centers))
            for _ in range(20):
                coeff = np.linalg.lstsq(A[tr], cur[tr] - np.interp(pos[tr], centers, table), rcond=None)[0]
                table = bin_stat(pos[tr], cur[tr] - A[tr] @ coeff, np.mean)
                coeff[0] += table.mean()  # Keep the table zero-mean, the constant belongs to the base
                table -= table.mean()
            base = A @ coeff
            pred['base+table(pos)'][al] = base[al] + np.interp(pos[al], centers, table)
            r_tr = cur[tr] - base[tr] - np.interp(pos[tr], centers, table)
            sigma = bin_stat(pos[tr], r_tr, np.std, min_n=5)

        # Friction state model: pick the friction length by training error over every sample, including reversals and holds
        lengths = [0.0005, 0.00075, 0.001, 0.00125, 0.0015, 0.002, 0.0025, 0.003, 0.004, 0.006]
        length_m = min(lengths, key=lambda L: np.mean((cur - fit_fstate(L)[0])[~holdout & prof]**2))
        pred['fstate+table'], w, dirs = fit_fstate(length_m)
        model['friction_length_m'] = length_m
        model['friction_deadband_m'] = gcm.FrictionState(length_m).deadband_m
        for d, d_name in [(True, 'pos'), (False, 'neg')]:
            tr = ~holdout & prof & ((w > 0.5) == d)
            sigma = bin_stat(pos[tr], (cur - pred['fstate+table'])[tr], np.std, min_n=5)
            cruise = tr & moving & ~S['mg_accel'].astype(bool)
            model['directions'][d_name] = {'coeff_const_A': dirs[d_name]['coeff'][0], 'coeff_vel_A_per_mps': dirs[d_name]['coeff'][1],
                                           'total_const_A': float(np.mean(S['current'][cruise])),
                                           'table_A': dirs[d_name]['table'].tolist(), 'sigma_A': sigma.tolist()}

        print(f"\n=== {joint_name}: held-out residuals (A), {int(test.sum())} test / {int(train.sum())} train samples ===")
        print(f"Bus voltage during data: {S['voltage'].min():.2f} to {S['voltage'].max():.2f} V (too narrow a range to fit a voltage term)")
        print(f"{'Model':<18} | {'Dir':<3} | {'Phase':<9} | {'RMS':>7} | {'99.9%':>7} | {'Max':>7}")
        print('-' * 64)
        metrics = []
        for n in names:
            for d, d_name in [(True, 'pos'), (False, 'neg')]:
                for ph_name, ph in [('const vel', a_ref == 0), ('acc/dec', a_ref != 0)]:
                    m = test & (is_pos == d) & ph
                    if not m.any():
                        continue
                    e = np.abs(cur[m] - pred[n][m])
                    row = {'model': n, 'dir': d_name, 'phase': ph_name, 'rms': float(np.sqrt(np.mean(e**2))),
                           'p999': float(np.percentile(e, 99.9)), 'max': float(e.max())}
                    metrics.append(row)
                    print(f"{n:<18} | {d_name:<3} | {ph_name:<9} | {row['rms']:7.4f} | {row['p999']:7.4f} | {row['max']:7.4f}")
            print('-' * 64)
        e = np.abs(cur - pred['fstate+table'])[holdout]
        print(f"fstate+table over every held-out sample, including holds: RMS {np.sqrt(np.mean(e**2)):.4f}, max {e.max():.4f}, friction length {length_m*1000:.2f} mm")
        model['holdout_metrics'] = metrics
        if path.any():
            report_path_dependence(joint_name, tags, runs, S, run_idx, cur, pred['fstate+table'], dirs, w, path, prof, holdout, moving, centers)

        # ---- Noise: largest sustained error by distance since the start of a motion ----
        residual = cur - pred['fstate+table']
        travel_dir = np.where(w >= 0.5, 1, -1)
        dist, sustained = sustained_by_motion(residual, run_idx, S['profile'], pos, moving, persistence)
        jog_move = np.where(jog, S['sweep'], -1)
        n_jog = int(jog_move.max()) if jog.any() else 0
        jog_train = jog & (jog_move <= int(2 * n_jog / 3))
        path_train = path & ((S['sweep'] // 2) % 2 == 0)  # Alternate out-and-back pairs of the path
        noise_sel = (prof & ~holdout) | jog_train | path_train
        val_sel = (prof & holdout) | (jog & ~jog_train) | (path & ~path_train)
        noise_check = gcm.noise_envelope(np.where(noise_sel, sustained, np.nan), travel_dir, dist)

        n_motions = int(np.sum(val_sel & moving & ~np.r_[False, moving[:-1]]))
        trips = count_false_trips(residual, noise_check, dist, travel_dir, moving, val_sel, persistence, noise_margin)
        print(f"\nNoise check: built from training cycles + jog moves 1-{int(2*n_jog/3)}"
              f"{' + half the path' if path.any() else ''}, tested on the held-out cycle + "
              f"jog moves {int(2*n_jog/3)+1}-{n_jog}{' + the other half' if path.any() else ''} ({n_motions} motions): "
              f"{len(trips)} false trips at very_low_strength (noise margin {noise_margin})")
        for i in trips[:10]:
            print(f"  at {pos[i]:.3f} m, {dist[i]*1000:.1f} mm into a {'positive' if travel_dir[i] > 0 else 'negative'} motion, "
                  f"error {residual[i]:+.2f} A{' (jog)' if jog[i] else ''}{' (path)' if path[i] else ''}")
        if not jog.any():
            print("  This sweep has no jog moves, so starts after a dwell or a contact are not covered. "
                  "Record a new sweep to include them.")
        noise = gcm.noise_envelope(sustained, travel_dir, dist)
        model['noise'] = dict(noise, dist_edges_m=list(gcm.NOISE_DIST_EDGES_M))
        model['persistence_samples'] = persistence
        model['noise_check'] = {'false_trips_at_sensitivity_0': len(trips), 'motions': n_motions, 'noise_margin': noise_margin}

        # Thresholds this model gives guarded contact model_1, with the drive calibration in the robot params
        drive = m1_params.get('drive', {'force_per_amp_N': 1.0, 'efficiency': 1.0})
        n_per_A = {}
        for d, d_name in [(1, 'pos'), (-1, 'neg')]:
            n_per_A[d] = gcm.contact_force_per_amp(model['directions'][d_name]['total_const_A'], d,
                                                   drive['force_per_amp_N'], drive['efficiency'])
        def threshold_A(d, level, noise_A):
            return noise_margin * noise_A + m1_params.get(level, {}).get('extra_N', 0.0) / n_per_A[d]
        sensitivities = [('very_low_strength', 'b', '-'), ('low_strength', 'g', '-'), ('medium_strength', 'orange', '--'), ('high_strength', 'r', ':')]
        added = ', '.join(f"{lv} {m1_params.get(lv, {}).get('extra_N', 0.0):g} N" for lv, _, _ in sensitivities)
        print(f"\nGuarded contact model_1 thresholds with this model (drive {drive['force_per_amp_N']} N/A, "
              f"efficiency {drive['efficiency']}, margin {noise_margin}, added force {added}):")
        print(f"{'Strength':<15} | {'Dir':<3} | {'At motion start':>22} | {'After 5 cm':>22}")
        for sens, _, _ in sensitivities:
            for d, d_name in [(1, 'pos'), (-1, 'neg')]:
                a0, a1 = threshold_A(d, sens, noise[d_name][0]), threshold_A(d, sens, noise[d_name][-1])
                print(f"{sens:<15} | {d_name:<3} | {a0:6.2f} A = {a0*n_per_A[d]:6.1f} N   | {a1:6.2f} A = {a1*n_per_A[d]:6.1f} N")

        print_friction_feedforward_gains(joint_name, S, ~holdout & prof & moving & ~S['mg_accel'].astype(bool), is_pos)

        model_dir = os.path.join(hu.get_fleet_path(), 'log', f'sweep_{joint_name}', 'model', "_".join(tags))
        os.makedirs(model_dir, exist_ok=True)
        model_path = os.path.join(model_dir, f"{joint_name}_current_model.json")
        with open(model_path, 'w') as f:
            json.dump(model, f, indent=2)
        print(f"Saved fstate+table model to {model_path}")

        fig, axs = plt.subplots(2, 3, figsize=(19, 9))
        fig.suptitle(f"Current predictors: {joint_name}, tags {', '.join(tags)}, fit on {current_signal}" + (f" ({args.signal_filter_hz} Hz)" if args.signal_filter_hz > 0 else ""))
        for row, (d, d_name) in enumerate([(True, 'pos'), (False, 'neg')]):
            dn = 1 if d else -1
            m = test & (is_pos == d)
            for n, style in [('poly3(pos)', 'r.'), ('base+table(pos)', 'y.'), ('fstate+table', 'b.')]:
                axs[row, 0].plot(pos[m], cur[m] - pred[n][m], style, markersize=2, label=n)
            for sens, color, ls in sensitivities:
                th = threshold_A(dn, sens, noise[d_name][-1])
                axs[row, 0].axhline(th, color=color, linestyle=ls, linewidth=1.5,
                                    label=f"Threshold, {sens} ({th*n_per_A[dn]:.0f} N)")
                axs[row, 0].axhline(-th, color=color, linestyle=ls, linewidth=1.5)
            axs[row, 0].set_title(f"Held-out residual, dir={d_name} (thresholds after 5 cm of motion)")
            axs[row, 0].set_ylabel("Measured - predicted (A)")

            # Start of motion: sustained error against distance since the motion started
            ax = axs[row, 2]
            sel = (travel_dir == dn) & ~np.isnan(sustained)
            x_mm = np.maximum(dist * 1000.0, 0.05)
            ax.plot(x_mm[sel & prof], sustained[sel & prof], '.', color='b', markersize=2, alpha=0.4, label='Full-range strokes')
            ax.plot(x_mm[sel & jog], sustained[sel & jog], '.', color='m', markersize=3, alpha=0.6, label='Jog moves')
            if path.any():
                ax.plot(x_mm[sel & path], sustained[sel & path], '.', color='g', markersize=2, alpha=0.4, label='Path (partial strokes)')
            e_mm = np.maximum(np.array(gcm.NOISE_DIST_EDGES_M) * 1000.0, 0.05)
            x_step = np.r_[e_mm, 200.0]
            ax.step(x_step, np.r_[noise[d_name], noise[d_name][-1]], where='post', color='k', linewidth=1.5, label='Noise (largest seen)')
            for sens, color, ls in sensitivities:
                th = [threshold_A(dn, sens, v) for v in noise[d_name]]
                ax.step(x_step, np.r_[th, th[-1]], where='post', color=color, linestyle=ls, linewidth=1.5, label=f"Threshold, {sens}")
            ax.set_xscale('log')
            ax.set_xlim(0.05, 200.0)
            ax.set_title(f"Start of motion, dir={d_name}: error sustained {persistence} samples")
            ax.set_xlabel("Distance since motion start (mm)")
            ax.set_ylabel("|Measured - predicted| (A)")
            ax.grid(True, which='both', alpha=0.4)
            ax.legend(fontsize=8)
            md = model['directions'][d_name]
            table, sigma = np.array(md['table_A']), np.array(md['sigma_A'])
            axs[row, 1].plot(centers, table, 'b-', label='Position table')
            axs[row, 1].fill_between(centers, table - 3*sigma, table + 3*sigma, color='b', alpha=0.2, label='+/- 3 sigma')
            axs[row, 1].set_title(f"Position table, dir={d_name}")
            axs[row, 1].set_ylabel("Current offset (A)")
            for ax in axs[row, :2]:
                ax.set_xlabel("Position (m)")
                ax.grid(True)
                ax.legend(fontsize=8)
        plt.tight_layout()
        img_path = os.path.join(model_dir, f"{joint_name}_current_model.png")
        fig.savefig(img_path)
        print(f"Saved plot to {img_path}")
        plt.show(block=True)

        ans = input(f"Save as the {joint_name} guarded contact model_1 calibration for the Stretch Body Server (y/n)? ")
        if ans.lower() == 'y':
            print(f"Saved calibration to {gcm.save_model(model)}")
            print(f"Guarded contact model_1 uses it from the next start of the Stretch Body Server, if 'model_1' is in "
                  f"{joint_name}: guarded_contact: models.")

        m2_params = robot_params[joint_name].get('guarded_contact', {}).get('model_2', {})
        if m2_params.get('link_travel_m'):
            fit_model_2(joint_name, tags, runs, S, run_idx, cur, w, length_m, holdout, prof, jog, path, moving,
                        current_signal, residual, noise, m2_params)

    if not found_any:
        print("No model sweep data found for tags. Collect it with --arm/--lift --model_sweep --tag <tag>")

def run_contact_trial(device, predictor, d, thresh_A, max_travel_m=0.15, v_des=0.02, a_des=0.1, backoff_m=0.01, rate_hz=100.0):
    """
    Move slowly in direction d (+1/-1) until the current error from the model shows a contact, then put the
    joint in safety mode and return to the start.
    Returns {'peak_residual_A': largest current error opposing the motion, 'predicted_A': prediction at the
    trip, 'pos': trip position} or None if there was no contact within max_travel_m.
    """
    from stretch4_body.core.guarded_contact_model import GuardedContactMonitor
    lo, hi = device.get_soft_motion_limits()

    # Back off first so the friction state is known exactly when the trial starts
    device.pull_status()
    x_home = device.status['pos']  # Returned to after the trial, so every trial starts from the same place
    x0 = min(hi, max(lo, x_home - d * backoff_m))
    device.move_to(x0)
    device.push_command()
    time.sleep(0.2)
    device.wait_while_is_moving(timeout=10.0)
    device.pull_status()
    predictor.reset(w=1.0 if d < 0 else 0.0)  # Last motion was in direction -d

    # Unit drive so the monitor's 'force' is the current error in amps
    monitor = GuardedContactMonitor(predictor, persistence_samples=5, drive={'force_per_amp_N': 1.0, 'efficiency': 1.0}, noise_margin=0.0)
    target = min(hi, x0 + max_travel_m) if d > 0 else max(lo, x0 - max_travel_m)
    device.move_to(target, v_m=v_des, a_m=a_des)
    device.push_command()

    from collections import deque
    ts_start = time.time()
    ts_trip = None
    peak = 0.0
    recent = deque(maxlen=int(0.2 * rate_hz))  # Current errors over the last 0.2 s, to find the peak around the trip
    predicted_at_trip = None
    pos_at_trip = None
    period = 1.0 / rate_hz
    t_next = ts_start
    while True:
        device.pull_status()
        m = device.motor.status
        moving = bool(m['is_mg_moving'])
        current = m.get(predictor.current_signal, m['current'])  # Same signal the model was fit on
        if monitor.step(device.status['pos'], device.status['vel'], current, thresh_A, moving and ts_trip is None,
                        ts=m['timestamp']):
            device.motor.enable_safety()
            device.push_command()
            ts_trip = time.time()
            predicted_at_trip = monitor.status['current_predicted']
            pos_at_trip = device.status['pos']
        # A contact opposes the motion: current error of sign d. Peak from 0.2 s before the trip to 0.3 s after.
        recent.append(d * monitor.status['current_residual'])
        if ts_trip is not None:
            peak = max(peak, max(recent))
        if ts_trip is None and not moving and time.time() - ts_start > 0.5:
            break  # Reached the end of travel without a contact
        if ts_trip is not None and time.time() - ts_trip > 0.3:
            break  # Allow for the filtered current to peak after the trip
        t_next += period
        time.sleep(max(0.0, t_next - time.time()))

    device.move_to(x_home)
    device.push_command()
    time.sleep(0.2)
    device.wait_while_is_moving(timeout=15.0)
    if ts_trip is None:
        return None
    return {'peak_residual_A': peak, 'predicted_A': predicted_at_trip, 'pos': pos_at_trip}

CALIBRATE_FORCE_OVERVIEW = """
==================== Guarded contact force calibration: {joint} ====================
The {joint} is pushed slowly into a force gauge, {trials} times in each direction. After each push you
type in the gauge's peak reading. This measures the contact force per amp of current error in each
direction, so that guarded contact model_1 can use the same force threshold in both directions.

You need:
  - A push-pull force gauge with a peak (max) hold mode, reading in N, range at least 50 N, flat tip.
  - A way to fix the gauge rigidly: a clamp or gauge stand on something that will not move.
    A gauge held by hand gives inconsistent readings. If you must hand-hold it, brace your hand
    against something rigid and keep it still.

Before you start:
  - Stop the Stretch Body Server (this tool talks to the motors directly).
  - Use the same tool and arm extension as when the model sweep was recorded (normally arm retracted).
  - Make sure the robot base cannot move and nothing else is near the {joint}.

The gauge reading does not need to be accurate, only consistent: the efficiency comes from the ratio
of the two directions, in which a gauge scale error cancels.
"""

CALIBRATE_FORCE_PLACEMENT = {
    'lift': {
        1: """Contact point: a rigid, flat spot on the TOP of the arm, close to the mast (not out at the wrist, where
the arm flexes). Fix the gauge ABOVE that spot, pointing straight DOWN, with its axis vertical.
The lift moving up presses the arm into the gauge tip.""",
        -1: """Contact point: a rigid, flat spot on the UNDERSIDE of the arm, close to the mast. Fix the gauge BELOW
that spot, pointing straight UP, with its axis vertical, eg clamped to a stand on the floor or the base.
The lift moving down presses the arm onto the gauge tip.""",
    },
    'arm': {
        1: """Contact point: a rigid, flat face at the END of the arm (the wrist end), facing outward. Fix the gauge in
FRONT of that face, pointing back toward the mast, with its axis horizontal and along the arm.
The arm extending presses into the gauge tip.""",
        -1: """Contact point: a rigid, flat face of the end of the arm that faces the MAST (eg the back of the wrist
mount). Fix the gauge between that face and the mast, pointing outward along the arm, with its axis
horizontal. The arm retracting presses that face into the gauge tip. Keep the gauge clear of the mast and lift.""",
    },
}

def move_to_start_position(device, joint_name):
    """Let the user choose where the joint starts its trials from."""
    lo, hi = device.get_soft_motion_limits()
    while True:
        device.pull_status()
        x = device.status['pos']
        ans = input(f"\nThe {joint_name} is at {x:.3f} m (range {lo:.3f} to {hi:.3f} m). Pick a start position with room to fit\n"
                    f"the gauge. Enter a position in m to move there, or press Enter to stay here: ")
        if ans.strip() == '':
            return
        try:
            x_new = float(ans)
        except ValueError:
            print("Not a number.")
            continue
        if not lo <= x_new <= hi:
            print(f"Out of range ({lo:.3f} to {hi:.3f} m).")
            continue
        device.move_to(x_new, v_m=0.1, a_m=0.2)
        device.push_command()
        time.sleep(0.2)
        device.wait_while_is_moving(timeout=30.0)

def calibrate_force(device, joint_name):
    """
    Calibrate the drive of a joint for guarded contact model_1: the contact force per amp of current error
    from the model, in each direction. See core/guarded_contact_model.contact_force_per_amp.

    The joint is pushed into a force gauge several times in each direction. In each direction the gauge
    force over the peak current error gives newtons per amp: force_per_amp*efficiency where the motor drives
    the load, force_per_amp/efficiency where the load drives the motor (lift moving down).
      efficiency comes from the ratio of the two directions, in which any scale error of the gauge cancels.
      force_per_amp for the lift comes from gravity: the hold currents up and down and the moving mass,
      independent of the gauge. The gauge's own estimate is printed to check the gauge scale against it.
    """
    # The model the joint runs, if it has one: model_2 (link order) first, as it is the more accurate where it suits the arm
    predictor, path = None, None
    for mt in (gcm.LinkOrderTableModel.MODEL_TYPE, gcm.FrictionStateTableModel.MODEL_TYPE):
        if ('model_2' if mt == gcm.LinkOrderTableModel.MODEL_TYPE else 'model_1') in device.params.get('guarded_contact', {}).get('models', []):
            predictor, path = gcm.load_latest_model(joint_name, model_type=mt)
            if predictor is not None:
                break
    if predictor is None:
        predictor, path = gcm.load_latest_model(joint_name, model_type=gcm.FrictionStateTableModel.MODEL_TYPE)
    if predictor is None:
        print(f"No guarded contact model for {joint_name}. Make one first with --model_sweep and --fit_model.")
        return
    print(f"Using model {path} (on {predictor.current_signal})")
    device.set_guarded_contact_sensitivity('high_strength')  # Firmware contact detection as a backstop
    device.push_command()

    words = {'lift': {1: 'up', -1: 'down'}, 'arm': {1: 'out', -1: 'in'}}[joint_name]
    print(CALIBRATE_FORCE_OVERVIEW.format(joint=joint_name, trials=args.calib_trials))
    input("Press Enter when ready...")

    trials = {1: [], -1: []}
    for d in (1, -1):
        print(f"\n=== Part {1 if d > 0 else 2} of 2: {joint_name} moving {words[d]} into the gauge ===")
        if d < 0:
            input("Remove the gauge and any fixture from part 1, so nothing is in the way, then press Enter...")
        print(CALIBRATE_FORCE_PLACEMENT[joint_name][d])
        move_to_start_position(device, joint_name)
        print(f"\nNow fix the gauge in place 2 to 10 cm {words[d]} from the contact point, as above, and set it to peak mode in N.")
        print(f"Each trial: the {joint_name} backs off 1 cm, then moves {words[d]} at 2 cm/s (at most 15 cm) until it presses on the gauge,")
        print(f"stops, and comes back here. Keep the gauge in the same place for all {args.calib_trials} trials.")
        while len(trials[d]) < args.calib_trials:
            input(f"\nTrial {len(trials[d])+1}/{args.calib_trials}: zero the gauge, keep hands clear, then press Enter...")
            r = run_contact_trial(device, predictor, d, args.calib_thresh_A)
            if r is None:
                print(f"No contact within 15 cm. Move the gauge closer (2 to 10 cm {words[d]} from the contact point) and try again.")
                continue
            ans = input(f"Contact at {r['pos']:.3f} m, peak current error {r['peak_residual_A']:.2f} A.\n"
                        f"Enter the gauge's peak force in N (blank to discard this trial): ")
            if ans.strip() == '':
                continue
            try:
                r['force_N'] = float(ans)
            except ValueError:
                print("Not a number. Trial discarded.")
                continue
            if r['force_N'] < 3.0:
                print(f"Warning: {r['force_N']} N is near the bottom of most gauges' range. Consider --calib_thresh_A "
                      f"{2 * args.calib_thresh_A:.1f} for larger forces.")
            r['n_per_A'] = r['force_N'] / r['peak_residual_A']
            trials[d].append(r)
            print(f"  {r['n_per_A']:.1f} N/A")

    print("\n=== Results ===")
    n_per_A = {}
    motoring = {}
    for d in (1, -1):
        v = np.array([r['n_per_A'] for r in trials[d]])
        n_per_A[d] = float(np.mean(v))
        motoring[d] = predictor.total_current(d) * d > 0
        print(f"Moving {words[d]:<4}: {n_per_A[d]:6.1f} N/A (spread {np.std(v)/np.mean(v)*100:.0f}%), "
              f"motor {'drives the load' if motoring[d] else 'is driven by the load'}")

    if motoring[1] != motoring[-1]:
        r_m = n_per_A[1] if motoring[1] else n_per_A[-1]
        r_g = n_per_A[-1] if motoring[1] else n_per_A[1]
        efficiency = float(np.sqrt(r_m / r_g))
        k_gauge = float(np.sqrt(r_m * r_g))
    else:
        # The motor drives the load both ways (eg the arm): efficiency can not be separated, and does not affect symmetry
        efficiency = 1.0
        k_gauge = float(np.mean(list(n_per_A.values())))
    if efficiency > 1.0:
        print(f"Measured efficiency {efficiency:.2f} is over 1, which is not physical. Limiting it to 1.0. "
              f"Check the gauge readings and try more trials.")
        efficiency = 1.0
    print(f"Drive efficiency: {efficiency:.2f} (from the ratio of the two directions; independent of gauge scale)")
    print(f"Force per amp from gauge: {k_gauge:.1f} N/A")

    force_per_amp = k_gauge
    if joint_name == 'lift':
        i_up, i_down = predictor.total_current(1), predictor.total_current(-1)
        weight = args.moving_mass_kg * 9.81
        # Hold currents: up i_up = W/(k*eta) + c, down i_down = W*eta/k - c, for gravity W and constant friction c
        k_gravity = weight * (efficiency + 1.0 / efficiency) / (i_up + i_down)
        friction_A = i_up - weight / (k_gravity * efficiency)
        print(f"Force per amp from gravity: {k_gravity:.1f} N/A (moving mass {args.moving_mass_kg} kg, hold currents "
              f"{i_up:.2f} A up / {i_down:.2f} A down, leaving {friction_A:.2f} A of constant friction)")
        if friction_A < 0:
            print(f"Warning: negative constant friction is not physical. Efficiency must be at least "
                  f"{np.sqrt(i_down / i_up):.2f} to match the hold currents. Check the gauge readings and try more trials.")
        print(f"Gauge reads {k_gauge/k_gravity:.2f}x the gravity estimate. Using the gravity estimate.")
        force_per_amp = k_gravity

    print(f"\nWith this calibration, each 10 N added to the threshold is a current error of:")
    for d in (1, -1):
        npa = gcm.contact_force_per_amp(1.0 if motoring[d] else -1.0, 1, force_per_amp, efficiency)
        print(f"  moving {words[d]:<4}: {10.0/npa:.2f} A  ({npa:.1f} N/A)")

    ans = input(f"\nSave {joint_name} drive calibration (force_per_amp_N={force_per_amp:.1f}, efficiency={efficiency:.2f}) "
                f"to stretch_configuration_params.yaml (y/n)? ")
    if ans.lower() == 'y':
        names = [n for n in ('model_1', 'model_2') if n in device.params.get('guarded_contact', {})]
        for n in names:  # The drive is the joint's, the same for each model
            key = f'{joint_name}.guarded_contact.{n}.drive'
            device.write_configuration_param_to_YAML(key + '.force_per_amp_N', round(force_per_amp, 2), force_creation=True)
            device.write_configuration_param_to_YAML(key + '.efficiency', round(efficiency, 3), force_creation=True)
        print(f"Saved. Used by guarded contact {' and '.join(names)} from the next start of the Stretch Body Server.")

def generate_model_data_arm():
    test_name='generate_model_data'
    x_start=0.003
    x_end=0.55
    v_des=0.4
    a_des=0.6
    pad_accel_t=0.1
    ts,dir,sweep,current, pos, vel, tmp_path=collect_data(test_name, arm, x_start, x_end, v_des, a_des, args.ncycle)
    processed_data=process_data(test_name, 'arm', x_start, x_end, v_des, a_des, ts,dir,sweep,current, pos, vel,pad_accel_t)
    display_images=display_data(processed_data)
    if display_images is None:
        display_images = []
    display_images.insert(0, tmp_path)
    return processed_data, display_images

def generate_model_data_lift():
    test_name='generate_model_data'
    x_start = 0.05 * lift.params['range_m'][1]
    x_end = 0.9 * lift.params['range_m'][1]
    v_des = 0.05
    a_des = 0.1
    pad_accel_t=0.1
    ts,dir,sweep,current, pos, vel, tmp_path=collect_data(test_name, lift, x_start, x_end, v_des, a_des, args.ncycle)
    processed_data=process_data(test_name, 'lift', x_start, x_end, v_des, a_des, ts,dir,sweep,current, pos, vel,pad_accel_t)
    display_images=display_data(processed_data)
    if display_images is None:
        display_images = []
    display_images.insert(0, tmp_path)
    return processed_data, display_images
# #################################################3

if args.compare:
    compare_data(args.compare)
elif args.report:
    generate_report(args.tag)
elif args.model_tags:
    build_model(args.model_tags)
elif args.fit_model:
    fit_model(args.fit_model)
elif args.calibrate_force:
    joint_name = 'arm' if args.arm else 'lift'
    device = arm if args.arm else lift
    calibrate_force(device, joint_name)
    device.stop()
elif args.model_sweep:
    joint_name = 'arm' if args.arm else 'lift'
    device = arm if args.arm else lift
    data = collect_model_sweep(device, joint_name)
    device.stop()
    device.push_command()
    ans = input("Save data (y/n)? ")
    if ans.lower() == 'y':
        save_model_sweep(data, joint_name)
        print(f"Fit a guarded contact model to it with: REx_joint_sweep --fit_model {args.tag}")
elif args.test_model:
    if args.arm:
        test_model('arm', args.test_model)
    elif args.lift:
        test_model('lift', args.test_model)
    else:
        print("Please specify --arm or --lift when using --test_model")
elif args.generate_model_data:
    if args.arm:
        joint_name = 'arm'
        device = arm
        results = []
        res = generate_model_data_arm()
        if res:
            results.append(res)
        device.stop()
        device.push_command()
        if results:
            ans = input("Save data (y/n)? ")
            if ans.lower() == 'y':
                for pd, imgs in results:
                    save_data(pd, imgs, joint_name)
                if args.tag:
                    generate_report(args.tag)
    elif args.lift:
        joint_name = 'lift'
        device = lift
        results = []
        res = generate_model_data_lift()
        if res:
            results.append(res)
        device.stop()
        device.push_command()
        if results:
            ans = input("Save data (y/n)? ")
            if ans.lower() == 'y':
                for pd, imgs in results:
                    save_data(pd, imgs, joint_name)
                if args.tag:
                    generate_report(args.tag)
    else:
        print("Please specify --arm or --lift when using --generate_model_data")
elif args.arm or args.lift:
    joint_name = 'arm' if args.arm else 'lift'
    device = arm if args.arm else lift
    results = [measure_full_range(device, joint_name)]

    device.stop()
    device.push_command()

    ans = input("Save data (y/n)? ")
    if ans.lower() == 'y':
        for pd, imgs in results:
            save_data(pd, imgs, joint_name)
        if args.tag:
            generate_report(args.tag)

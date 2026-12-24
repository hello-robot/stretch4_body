#!/usr/bin/env python3
import json
import os
import time
import argparse
import sys
import glob
import subprocess
import tempfile
import rerun as rr
from colorama import Fore, Back, Style, init
from collections import defaultdict
from datetime import datetime
from stretch4_body.robot.robot_client import RobotClient

init(autoreset=True)

def is_field_selected(path, selected_fields):
    if not selected_fields or 'all' in selected_fields:
        return True
    for sf in selected_fields:
        if sf == 'all':
            return True
        if path == sf or path.startswith(sf + '.'):
            return True
    return False

def get_file_timestamp(filepath):
    """
    Get the timestamp of a log file.
    Attempts to parse the timestamp from the filename (e.g., status_YYYYMMDD_HHMMSS.json)
    to handle files copied/transferred across systems where mtime is overwritten.
    Falls back to os.path.getmtime if parsing fails.
    """
    basename = os.path.basename(filepath)
    try:
        dt = datetime.strptime(basename, "status_%Y%m%d_%H%M%S.json")
        return dt.timestamp()
    except Exception:
        return os.path.getmtime(filepath)

def get_status_log_files(log_dir, export_dir, pattern='status_*.json', duration=90 * 60):
    files = glob.glob(os.path.join(log_dir, pattern))
    for logger_dir in (os.path.expanduser('~/stretch_logger/data'),
                       os.path.join(os.path.dirname(log_dir), 'stretch_logger')):
        if not glob.glob(os.path.join(logger_dir, 'records-*.sr')):
            continue
        logger = os.path.expanduser('~/stretch_logger/bin/stretch-logger')
        if not os.access(logger, os.X_OK):
            logger = 'stretch-logger'
        end_time = time.time()
        try:
            subprocess.run([
                logger, 'export', '--dir', logger_dir,
                '--from', str(end_time - duration), '--to', str(end_time),
                '--out', export_dir,
            ], check=True, capture_output=True)
        except (OSError, subprocess.CalledProcessError):
            print('Warning: stretch-logger export failed; using legacy status logs.')
            break
        exported = {os.path.basename(f): f for f in glob.glob(os.path.join(export_dir, 'status_*.json'))}
        ranges = []
        for f in exported.values():
            with open(f) as stream:
                batch = json.load(stream)
            if batch:
                ranges.append((batch[0]['timestamp'], batch[-1]['timestamp']))
        if ranges:
            for f in files:
                with open(f) as stream:
                    batch = json.load(stream)
                remaining = [s for s in batch if not any(start <= s['timestamp'] <= end for start, end in ranges)]
                if not remaining:
                    continue
                name = os.path.basename(f)
                if len(remaining) != len(batch) or name in exported:
                    if name in exported:
                        with open(exported[name]) as stream:
                            remaining.extend(json.load(stream))
                        remaining.sort(key=lambda s: s['timestamp'])
                    f = os.path.join(export_dir, name)
                    with open(f, 'w') as stream:
                        json.dump(remaining, stream)
                exported[name] = f
            files = list(exported.values())
        break
    return sorted(files, key=get_file_timestamp)

def flatten_status(d, parent_key='robot', sep='.'):
    """
    Recursively flatten a dictionary into dot-separated paths.
    Only includes scalar leaf values (int, float, bool).
    """
    items = []
    for k, v in d.items():
        if k == "timestamp":
            continue
        new_key = f"{parent_key}{sep}{k}" if parent_key else k
        if isinstance(v, dict):
            items.extend(flatten_status(v, new_key, sep=sep).items())
        elif isinstance(v, (int, float, bool, str)):
            items.append((new_key, v))
    return dict(items)

def filter_dict_by_fields(d, selected_fields, current_path="robot"):
    if not selected_fields or 'all' in selected_fields:
        return d
        
    filtered = {}
    for k, v in d.items():
        if k == "timestamp" and current_path == "robot":
            continue
            
        new_path = f"{current_path}.{k}" if current_path else k
        
        match = False
        full_match = False
        for sf in selected_fields:
            if sf == 'all':
                match = True
                full_match = True
                break
            if new_path == sf or new_path.startswith(sf + '.'):
                match = True
                full_match = True
                break
            if sf.startswith(new_path + '.'):
                match = True
                break
                
        if match:
            if full_match:
                filtered[k] = v
            elif isinstance(v, dict):
                filtered_sub = filter_dict_by_fields(v, selected_fields, new_path)
                if filtered_sub:
                    filtered[k] = filtered_sub
                    
    return filtered

def print_status_pretty(d, depth=0):
    for k, v in d.items():
        if k == "timestamp" and depth == 0:
            continue
        if depth == 0:
            prefix = "- "
        else:
            prefix = "-" * (4 * depth) + " "
            
        if isinstance(v, dict):
            print(f"{prefix}{k}:")
            print_status_pretty(v, depth + 1)
        elif isinstance(v, float):
            print(f"{prefix}{k}: {v:.4f}")
        else:
            print(f"{prefix}{k}: {v}")

def log_selected_fields(flat_status, selected_fields):
    for path, value in flat_status.items():
        match = False
        if selected_fields:
            for sf in selected_fields:
                if sf == 'all':
                    match = True
                    break
                if path == sf or path.startswith(sf + '.'):
                    match = True
                    break
        else:
            match = True
            
        if match:
            rr_path = path.replace('.', '/')
            # If boolean, cast to int
            if isinstance(value, bool):
                val = 1 if value else 0
                rr.log(rr_path, rr.Scalars(val))
            elif isinstance(value, (int, float)):
                rr.log(rr_path, rr.Scalars(value))

def extract_all_groups(d, current_path="robot"):
    """
    Recursively extract all valid group prefixes and their corresponding leaf paths.
    """
    groups = {}
    
    def traverse(node, path):
        leaves = []
        for k, v in node.items():
            if k == "timestamp" and path == "robot":
                continue
            
            new_path = f"{path}.{k}" if path else k
            
            if isinstance(v, dict):
                sub_leaves = traverse(v, new_path)
                leaves.extend(sub_leaves)
            elif isinstance(v, (int, float, bool, str)):
                leaves.append(new_path)
                
        if leaves:
            groups[path] = leaves
        return leaves

    traverse(d, current_path)
    return groups

def get_default_fields(sample_status):
    """
    Returns the default set of fields to visualize.
    """
    flat = flatten_status(sample_status, parent_key='robot')
    paths = sorted(list(flat.keys()))
    
    # Defaults: server, base x/y/theta, wrist orientation, and non-motor joint positions
    defaults = ['robot.server', 'robot.base.x', 'robot.base.y', 'robot.base.theta']
    if 'end_of_arm' in sample_status: # These are None until the wrist is homed, so not in flat
        defaults += ['robot.end_of_arm.tool_right_handed', 'robot.end_of_arm.camera_upright', 'robot.end_of_arm.tool_facing', 'robot.end_of_arm.tool_side']
    # Battery charge and voltage, and whether the charger adapter is supplying power
    power_fields = ['robot.power_periph.battery_soc', 'robot.power_periph.voltage',
                    'robot.power_periph.adapter_voltage_present']
    defaults += [k for k in power_fields if k in flat]
    joint_positions = [
        k for k in paths 
        if (k.endswith('.pos') or k.endswith('.pos_pct')) 
        and not isinstance(flat[k], bool) 
        and 'motor' not in k 
        and 'in_collision_stop' not in k
    ]
    return defaults + joint_positions

def build_recursive_menu(sample_status):
    """
    Displays an interactive recursive menu grouped by subsystem.
    Returns a list of selected field prefixes.
    """
    flat = flatten_status(sample_status, parent_key='robot')
    all_paths = sorted(list(flat.keys()))
    
    # Build a tree structure for navigation
    tree = {}
    for path in all_paths:
        parts = path.split('.')
        curr = tree
        for part in parts:
            if part not in curr:
                curr[part] = {}
            curr = curr[part]

    selected_fields = set()
    current_path_parts = ['robot']
    show_groups = True
    
    def get_node(path_parts):
        curr = tree
        for p in path_parts:
            if p in curr:
                curr = curr[p]
            else:
                return None
        return curr

    def is_selected(path):
        if path in selected_fields:
            return True
        # If any parent is selected, it's implicitly selected (recursive)
        parts = path.split('.')
        for i in range(1, len(parts)):
            parent = '.'.join(parts[:i])
            if parent in selected_fields:
                return True
        return False

    def get_selection_info(path, node):
        """Returns (total_fields_under, selected_fields_under)"""
        total = 0
        selected = 0
        
        def count_recursive(p, n):
            nonlocal total, selected
            if not n: # Leaf
                total += 1
                if is_selected(p):
                    selected += 1
            else:
                for child_name, child_node in n.items():
                    count_recursive(f"{p}.{child_name}", child_node)
        
        count_recursive(path, node)
        return total, selected

    def toggle_recursive(path, node, state):
        if state:
            selected_fields.add(path)
        else:
            if path in selected_fields:
                selected_fields.remove(path)
            
        # Recursive toggle for children
        if node:
            for child_name, child_node in node.items():
                child_path = f"{path}.{child_name}"
                toggle_recursive(child_path, child_node, state)

    while True:
        os.system('clear' if os.name == 'posix' else 'cls')
        curr_path_str = '.'.join(current_path_parts)
        curr_node = get_node(current_path_parts)
        
        n_selected = sum(1 for p in all_paths if is_selected(p))

        print(f"{Fore.CYAN}{Style.BRIGHT}=== Stretch Status: choose the fields to show ==={Style.RESET_ALL}")
        print(f"{Fore.YELLOW}Path: {Fore.WHITE}{Style.BRIGHT}{curr_path_str}{Style.RESET_ALL}")
        if n_selected:
            print(f"{Fore.GREEN}Selected: {n_selected} field{'s' if n_selected != 1 else ''}{Style.RESET_ALL}\n")
        else:
            print(f"{Fore.GREEN}Selected: none (the default fields will be shown){Style.RESET_ALL}\n")
        
        items = sorted(curr_node.keys())
        index_to_item = {}
        
        if len(current_path_parts) > 1:
            print(f"  {Fore.WHITE}0: .. (Go up){Style.RESET_ALL}")
            index_to_item[0] = '..'

        visible_idx = 1
        for item in items:
            item_path = f"{curr_path_str}.{item}"
            item_node = curr_node[item]
            is_group = len(item_node) > 0
            
            if not show_groups and is_group:
                continue
                
            idx = visible_idx
            visible_idx += 1
            
            if is_group:
                total, sel = get_selection_info(item_path, item_node)
                if sel == total:
                    check = f"{Fore.GREEN}[x]{Style.RESET_ALL}"
                elif sel > 0:
                    check = f"{Fore.YELLOW}[/]{Style.RESET_ALL}"
                else:
                    check = "[ ]"
                
                count_str = f" {Fore.BLACK}{Style.BRIGHT}({sel}/{total}){Style.RESET_ALL}" if sel > 0 else ""
                type_indicator = f"{Fore.BLUE}> {Style.RESET_ALL}"
                color = Fore.CYAN
                print(f" {idx:2d}: {check} {type_indicator}{color}{item}{count_str}{Style.RESET_ALL}")
            else:
                check = f"{Fore.GREEN}[x]{Style.RESET_ALL}" if is_selected(item_path) else "[ ]"
                print(f" {idx:2d}: {check}   {Fore.WHITE}{item}{Style.RESET_ALL}")
            
            index_to_item[idx] = item

        def cmd(keys, text):
            print(f"  {Fore.WHITE}{Style.BRIGHT}{keys:<10}{Style.RESET_ALL} {text}")

        print(f"\n{Fore.YELLOW}Commands:{Style.RESET_ALL}")
        cmd("<number>", "Select/unselect a field, or open a group (>)")
        cmd("t <number>", "Select/unselect a whole group without opening it")
        if len(current_path_parts) > 1:
            cmd("0", "Go up one level")
        cmd("h", "Show only fields" if show_groups else "Show groups too")
        cmd("q", "Quit")

        start_what = f"{n_selected} selected field{'s' if n_selected != 1 else ''}" if n_selected else "the default fields"
        print(f"\n{Fore.GREEN}{Style.BRIGHT}Press ENTER to start showing {start_what}.{Style.RESET_ALL}")

        try:
            choice = input(f"{Fore.CYAN}> {Style.RESET_ALL}").strip().lower()
        except (EOFError, KeyboardInterrupt):
            sys.exit(0)

        # Enter starts. 'f' (the old key) and a few natural words still work
        if choice in ('', 'f', 's', 'start', 'done', 'go'):
            if not selected_fields:
                return get_default_fields(sample_status)
            return list(selected_fields)
        if choice in ('q', 'quit', 'exit'):
            sys.exit(0)
        if choice == 'h':
            show_groups = not show_groups
            continue
        if choice in ('..', 'b', 'back'):
            choice = '0'

        # Handle "t index"
        toggle_only = False
        if choice.startswith('t '):
            toggle_only = True
            choice = choice[2:].strip()
            
        try:
            val = int(choice)
            if val == 0 and 0 in index_to_item:
                current_path_parts.pop()
                continue
            
            if val in index_to_item:
                item = index_to_item[val]
                item_path = f"{curr_path_str}.{item}"
                item_node = curr_node[item]
                is_group = len(item_node) > 0
                
                if is_group and not toggle_only:
                    current_path_parts.append(item)
                else:
                    # Toggle selection
                    new_state = not is_selected(item_path)
                    toggle_recursive(item_path, item_node, new_state)
            else:
                print(f"{Fore.RED}No item {val} here. Type a number from the list.{Style.RESET_ALL}")
                time.sleep(1.5)
        except ValueError:
            print(f"{Fore.RED}Didn't understand '{choice}'. Type a number, or press ENTER to start.{Style.RESET_ALL}")
            time.sleep(1.5)

def setup_rerun_blueprint(rs, selected_fields, fields_x=None, fields_y=None):
    """
    Sets up a Rerun blueprint so that graphs are organized into fewer 
    TimeSeries views instead of spanning hundreds of default views.
    Also handles Spatial2DViews for custom X-Y plots.
    """
    try:
        import rerun.blueprint as rrb
        
        ts_views = []
        if not selected_fields or 'all' in selected_fields:
            for k in rs.keys():
                if k == "timestamp":
                    continue
                ts_views.append(rrb.TimeSeriesView(origin=f"robot/{k}", name=k, visible=False))
            
            ts_views.append(rrb.TimeSeriesView(
                origin="robot/server/control_loop/avg_rate_hz",
                name="server.control_loop.avg_rate_hz",
                visible=True
            ))
        else:
            for sf in selected_fields:
                if sf == 'all':
                    ts_views.append(rrb.TimeSeriesView(origin="/", name="Data"))
                else:
                    ts_views.append(rrb.TimeSeriesView(origin=sf.replace('.', '/'), name=sf))
                    
        xy_views = []
        if fields_x and fields_y:
            for x_f, y_f in zip(fields_x, fields_y):
                path = f"xy_plot/{x_f}_vs_{y_f}"
                name_x = x_f[6:] if x_f.startswith("robot.") else x_f
                name_y = y_f[6:] if y_f.startswith("robot.") else y_f
                display_name = f"{name_y} vs {name_x}"
                xy_views.append(rrb.Spatial2DView(origin=path, name=display_name))
                
        all_views = ts_views + xy_views
        if not all_views:
            return

        if len(all_views) == 1:
            layout = all_views[0]
        elif len(all_views) <= 4:
            layout = rrb.Grid(*all_views)
        else:
            layout = rrb.Tabs(*all_views)
            
        blueprint = rrb.Blueprint(layout)
        rr.send_blueprint(blueprint)
    except Exception as e:
        # Fallback to default auto-layout if rerun.blueprint is unavailable
        pass

def validate_selected_fields_or_exit(rs, selected_fields):
    if not selected_fields or 'all' in selected_fields:
        return
    
    flat = flatten_status(rs, parent_key='robot')
    paths = flat.keys()
    
    invalid_parts = []
    for part in selected_fields:
        match = False
        for p in paths:
            if part == p or p.startswith(part + '.'):
                match = True
                break
        if not match:
            invalid_parts.append(part)
            
    if invalid_parts:
        print(f"\n[!] Error: The following fields provided via --fields do not exist: {', '.join(invalid_parts)}")
        sys.exit(1)


def validate_xy_fields_or_exit(rs, fields_x, fields_y):
    if not fields_x or not fields_y:
        return
    
    flat = flatten_status(rs, parent_key='robot')
    paths = flat.keys()
    
    invalid_parts = []
    non_numeric_parts = []
    for part in fields_x + fields_y:
        if part not in paths:
            invalid_parts.append(part)
        elif isinstance(flat[part], str):
            non_numeric_parts.append(f"{part}={flat[part]}")
            
    if invalid_parts:
        print(f"\n[!] Error: The following fields provided via --fields_x or --fields_y do not exist: {', '.join(invalid_parts)}")
        sys.exit(1)
    if non_numeric_parts:
        print(f"\n[!] Error: The following fields provided via --fields_x or --fields_y are not numeric and cannot be plotted: {', '.join(non_numeric_parts)}")
        sys.exit(1)


def log_xy_fields(flat_status, fields_x, fields_y):
    if not fields_x or not fields_y:
        return
        
    if not hasattr(log_xy_fields, "histories"):
        log_xy_fields.histories = {}
        
    for x_field, y_field in zip(fields_x, fields_y):
        if x_field in flat_status and y_field in flat_status:
            x_val = flat_status[x_field]
            y_val = flat_status[y_field]
            if isinstance(x_val, bool):
                x_val = 1 if x_val else 0
            if isinstance(y_val, bool):
                y_val = 1 if y_val else 0
            
            if isinstance(x_val, (int, float)) and isinstance(y_val, (int, float)):
                key = f"{x_field}_vs_{y_field}"
                if key not in log_xy_fields.histories:
                    log_xy_fields.histories[key] = {'x': [], 'y': []}
                
                hist = log_xy_fields.histories[key]
                hist['x'].append(x_val)
                hist['y'].append(y_val)
                # Cap the history at 2000 points to keep plotting extremely fast and memory-bounded
                if len(hist['x']) > 2000:
                    hist['x'].pop(0)
                    hist['y'].pop(0)
                
                try:
                    import numpy as np
                    from matplotlib.figure import Figure
                    from matplotlib.backends.backend_agg import FigureCanvasAgg
                    
                    fig = Figure(figsize=(7, 6), dpi=100)
                    canvas = FigureCanvasAgg(fig)
                    ax = fig.add_subplot(111)
                    
                    # Create scatter plot with semi-transparent points to visualize density
                    ax.scatter(hist['x'], hist['y'], color='blue', alpha=0.6, s=15)
                    
                    # Label axes clearly with units/names
                    name_x = x_field[6:] if x_field.startswith("robot.") else x_field
                    name_y = y_field[6:] if y_field.startswith("robot.") else y_field
                    ax.set_title(f"{name_y} vs {name_x}")
                    ax.set_xlabel(name_x.split('.')[-1])
                    ax.set_ylabel(name_y.split('.')[-1])
                    ax.grid(True, linestyle='--', alpha=0.5)
                    
                    fig.tight_layout()
                    canvas.draw()
                    rgba = np.asarray(canvas.buffer_rgba())
                    rgb = rgba[:, :, :3]
                    
                    path = f"xy_plot/{x_field}_vs_{y_field}"
                    rr.log(path, rr.Image(rgb))
                except Exception as e:
                    # Fail silently to avoid breaking the telemetry loop if matplotlib errors out
                    pass


# The selection in use, once it is settled, so the exit message can show
# the command that reproduces it
_session = {'args': None, 'fields': None}


def compact_fields(fields):
    """Drop fields already covered by a selected parent group, e.g. robot.lift.pos under robot.lift."""
    fields = sorted(set(fields))
    return [f for f in fields
            if not any(f.startswith(other + '.') for other in fields if other != f)]


def build_rerun_command(args, selected_fields):
    """The stretch_status command line that shows the same selection again, without the menu."""
    import shlex
    cmd = ['stretch_status']
    if args.import_file is not None:
        cmd += ['--import', args.import_file]
        if args.start_seconds_offset is not None:
            cmd += ['--start_seconds_offset', f'{args.start_seconds_offset:g}']
        if args.end_seconds_offset is not None:
            cmd += ['--end_seconds_offset', f'{args.end_seconds_offset:g}']
    elif args.rate != 50:
        cmd += ['--rate', f'{args.rate:g}']
    if selected_fields and 'all' not in selected_fields:
        cmd += ['--fields'] + compact_fields(selected_fields)
    if args.fields_x and args.fields_y:
        cmd += ['--fields_x'] + args.fields_x + ['--fields_y'] + args.fields_y
    if args.rerun:
        cmd.append('--rerun')
    return ' '.join(shlex.quote(c) for c in cmd)


def main():
    try:
        _main()
    except KeyboardInterrupt:
        print()
    finally:
        if _session['args'] is not None:
            print(f"\n{Fore.CYAN}To show this selection again, run:{Style.RESET_ALL}")
            print(f"  {build_rerun_command(_session['args'], _session['fields'])}")


def _main():
    parser = argparse.ArgumentParser(
        description=(
            "Visualize Stretch status.\n\n"
            "This tool allows you to visualize, replay, and export robot telemetry data.\n"
            "To replay saved telemetry runs, use --import <zip_file>. You can also filter the replay window\n"
            "from the start and end of the import using --start_seconds_offset and --end_seconds_offset.\n"
            "If --rerun is specified with --import, the whole file is imported and dumped into Rerun."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Plot omnibase velocities as time-series in Rerun
  stretch_status --fields robot.omnibase.x_vel robot.omnibase.y_vel robot.omnibase.theta_vel --rerun

  # Plot current (y-axis) vs velocity (x-axis) for the omnibase wheels
  stretch_status \\
    --fields robot.omnibase.x_vel robot.omnibase.y_vel robot.omnibase.theta_vel \\
    --fields_y robot.omnibase.wheel_0.current robot.omnibase.wheel_1.current robot.omnibase.wheel_2.current \\
    --fields_x robot.omnibase.wheel_0.vel robot.omnibase.wheel_1.vel robot.omnibase.wheel_2.vel \\
    --rate 1 --rerun
"""
    )
    parser.add_argument(
        "--history",
        type=float,
        default=None,
        help="Read from offline logs. Specify how many minutes ago to show.",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=50,
        help="Rate at which to pull status in live mode. Defaults to 50 Hz.",
    )
    parser.add_argument(
        "--fields",
        nargs="+",
        default=None,
        help="List of field prefixes (e.g. robot.power_periph.voltage robot.lift)",
    )
    parser.add_argument(
        "--rerun",
        action="store_true",
        help="Visualize the status in Rerun alongside console output.",
    )
    parser.add_argument(
        "--interactive", "-i",
        action="store_true",
        help="Choose fields to visualize via an interactive menu.",
    )
    parser.add_argument(
        "--export",
        type=str,
        default=None,
        help="Export all available telemetry history to a zip file in the specified directory.",
    )
    parser.add_argument(
        "--import",
        dest="import_file",
        type=str,
        default=None,
        help="Import and replay a zip file of exported history.",
    )
    parser.add_argument(
        "--start_seconds_offset",
        type=float,
        default=None,
        help="Start offset in seconds relative to the beginning of the imported file (only works with --import).",
    )
    parser.add_argument(
        "--end_seconds_offset",
        type=float,
        default=None,
        help="End offset in seconds relative to the end of the imported file (only works with --import).",
    )

    parser.add_argument(
        "--fields_x",
        nargs="+",
        default=None,
        help="List of field prefixes/paths for the X-axis of 2D plots",
    )
    parser.add_argument(
        "--fields_y",
        nargs="+",
        default=None,
        help="List of field prefixes/paths for the Y-axis of 2D plots",
    )
    args = parser.parse_args()

    fields_x = args.fields_x
    fields_y = args.fields_y

    if (fields_x and not fields_y) or (fields_y and not fields_x):
        parser.error("Both --fields_x and --fields_y must be provided together.")

    if fields_x and fields_y:
        if len(fields_x) != len(fields_y):
            parser.error("The number of fields in --fields_x and --fields_y must match.")

    if (args.start_seconds_offset is not None or args.end_seconds_offset is not None) and args.import_file is None:
        parser.error("The --start_seconds_offset and --end_seconds_offset flags can only be used when --import is specified.")

    if args.export is not None and args.import_file is None:
        output_dir = os.path.expanduser(args.export)
        if not os.path.isdir(output_dir):
            print(f"Error: Export directory {output_dir} does not exist.")
            return
        fleet_path = os.getenv("HELLO_FLEET_PATH", os.path.expanduser("~"))
        log_dir = os.path.join(fleet_path, "log", "stretch_status")
        export_dir = tempfile.TemporaryDirectory(dir=output_dir)
        files = get_status_log_files(log_dir, export_dir.name, pattern='*.json')
        if not files and not os.path.exists(log_dir):
            print(f"Log directory {log_dir} does not exist.")
            return

        if not files:
            print(f"No status log files found in {log_dir} to export.")
            return

        import zipfile
        from datetime import datetime
        iso_time = datetime.now().isoformat().replace(':', '-')
        zip_filename = f"stretch_status_{iso_time}.zip"
        zip_path = os.path.join(output_dir, zip_filename)
        
        print(f"Exporting data to {zip_path}...")
        with zipfile.ZipFile(zip_path, 'w', zipfile.ZIP_DEFLATED) as zf:
            for f in files:
                zf.write(f, os.path.basename(f))
        
        size_mb = os.path.getsize(zip_path) / (1024 * 1024)
        print(f"Export complete: {zip_path} ({size_mb:.2f} MB)")
        return
    
    def _start_rerun():
        rr.init("stretch_status", spawn=False)
        rr.spawn(memory_limit="5GB")

    selected_fields = args.fields
    menu_shown = False

    if args.import_file is not None:
        import zipfile
        zip_path = os.path.expanduser(args.import_file)
        if not os.path.exists(zip_path):
            print(f"Error: Import file {zip_path} does not exist.")
            return

        try:
            from tqdm import tqdm
        except ImportError:
            class tqdm:
                def __init__(self, iterable=None, total=None, desc="", unit="", **kwargs):
                    self.iterable = iterable
                    self.total = total or (len(iterable) if iterable else None)
                    self.desc = desc
                    self.n = 0

                def __iter__(self):
                    if self.iterable is not None:
                        for item in self.iterable:
                            yield item
                            self.n += 1
                    print()

        with zipfile.ZipFile(zip_path, 'r') as zf:
            file_names = sorted([n for n in zf.namelist() if n.endswith('.json')])
            if not file_names:
                print("Error: No status log files found in the import archive.")
                return

            min_ts = None
            max_ts = None

            # Find min_ts from the first file with data
            for f_name in file_names:
                try:
                    with zf.open(f_name) as file:
                        batch = json.loads(file.read().decode('utf-8'))
                        if batch and isinstance(batch, list):
                            for rs in batch:
                                min_ts = rs.get("timestamp")
                                if min_ts is not None:
                                    break
                            if min_ts is not None:
                                break
                except Exception:
                    pass

            # Find max_ts from the last file with data
            for f_name in reversed(file_names):
                try:
                    with zf.open(f_name) as file:
                        batch = json.loads(file.read().decode('utf-8'))
                        if batch and isinstance(batch, list):
                            for rs in reversed(batch):
                                max_ts = rs.get("timestamp")
                                if max_ts is not None:
                                    break
                            if max_ts is not None:
                                break
                except Exception:
                    pass

            start_time_ts = None
            end_time_ts = None
            if min_ts is not None and args.start_seconds_offset is not None:
                start_time_ts = min_ts + args.start_seconds_offset
            if max_ts is not None and args.end_seconds_offset is not None:
                end_time_ts = max_ts - args.end_seconds_offset

            if args.rerun:
                print("Warning: Rerun has a memory cap of 5GB. For very large imported logs, older frames may be evicted by Rerun's memory manager.")

            print(f"Importing history from {zip_path}...")

            times_by_field = defaultdict(list)
            values_by_field = defaultdict(list)

            imported_count = 0
            for f_name in tqdm(file_names, desc="Importing status files", unit="file"):
                with zf.open(f_name) as file:
                    try:
                        batch = json.loads(file.read().decode('utf-8'))
                        for rs in batch:
                            t = rs.get("timestamp", 0.0)
                            if start_time_ts is not None and t < start_time_ts:
                                continue
                            if end_time_ts is not None and t > end_time_ts:
                                continue

                            if not menu_shown:
                                if selected_fields:
                                    validate_selected_fields_or_exit(rs, selected_fields)
                                elif args.interactive:
                                    selected_fields = build_recursive_menu(rs)
                                elif args.rerun:
                                    selected_fields = ['all']
                                else:
                                    selected_fields = get_default_fields(rs)

                                if fields_x and fields_y:
                                    validate_xy_fields_or_exit(rs, fields_x, fields_y)

                                if args.rerun:
                                    _start_rerun()
                                    setup_rerun_blueprint(rs, selected_fields, fields_x, fields_y)

                                menu_shown = True
                                _session.update(args=args, fields=selected_fields)
                                
                            if args.rerun:
                                t = rs.get("timestamp", time.time())
                                flat_status = flatten_status(rs)
                                for path, value in flat_status.items():
                                    if is_field_selected(path, selected_fields):
                                        if isinstance(value, bool):
                                            val = 1.0 if value else 0.0
                                        elif isinstance(value, (int, float)):
                                            val = float(value)
                                        else:
                                            continue
                                        times_by_field[path].append(t)
                                        values_by_field[path].append(val)

                                # TODO: add ability to log xy_fields when importing a file
                                # log_selected_fields(flat_status, selected_fields)
                                # if fields_x and fields_y:
                                #     log_xy_fields(flat_status, fields_x, fields_y)

                            else:
                                print("\n=== Status ===")
                                filtered_rs = filter_dict_by_fields(rs, selected_fields)
                                print_status_pretty(filtered_rs)

                            imported_count += 1
                    except Exception as e:
                        print(f"Error reading {f_name} from zip: {e}")

        if args.rerun and times_by_field:
            print(f"\nBulk-sending {len(times_by_field)} signals across {imported_count} frames to Rerun...")
            import numpy as np
            for path, vals in values_by_field.items():
                if not vals:
                    continue
                rr_path = path.replace('.', '/')
                ts = np.array(times_by_field[path], dtype=np.float64)
                vs = np.array(vals, dtype=np.float64)
                time_col = rr.TimeColumn('log_time', timestamp=ts)
                scalars_col = rr.Scalars.columns(scalars=vs)
                rr.send_columns(rr_path, indexes=[time_col], columns=scalars_col)
            print(f"Successfully bulk-logged {imported_count} status frames to Rerun.")

        print("Finished reading imported history.")
    else:
        # Live mode
        print("Starting live mode...")
        r = RobotClient()
        if not r.startup():
            print("Failed to start RobotClient")
            return

        rate_hz = args.rate
        sleep_time = 1.0 / rate_hz
        print(f"Pulling status at {rate_hz} Hz...")

        try:
            while True:
                r.pull_status()
                rs = r.status.copy()
                if "timestamp" not in rs:
                    rs['timestamp'] = time.time()
                
                if not menu_shown:
                    if selected_fields:
                        validate_selected_fields_or_exit(rs, selected_fields)
                    elif args.interactive:
                        selected_fields = build_recursive_menu(rs)
                    else:
                        selected_fields = get_default_fields(rs)
                    
                    if fields_x and fields_y:
                        validate_xy_fields_or_exit(rs, fields_x, fields_y)

                    if args.rerun:
                        _start_rerun()
                        setup_rerun_blueprint(rs, selected_fields, fields_x, fields_y)
                        
                    menu_shown = True
                    _session.update(args=args, fields=selected_fields)

                print("\n=== Status ===")
                filtered_rs = filter_dict_by_fields(rs, selected_fields)
                print_status_pretty(filtered_rs)
                
                if args.rerun:
                    t = rs.get("timestamp", time.time())
                    rr.set_time("log_time", timestamp=t)
                    flat_status = flatten_status(rs)
                    log_selected_fields(flat_status, selected_fields)
                    if fields_x and fields_y:
                        log_xy_fields(flat_status, fields_x, fields_y)
                
                time.sleep(sleep_time)
        except KeyboardInterrupt:
            r.stop()
            print("Stopped live mode.")

if __name__ == "__main__":
    main()

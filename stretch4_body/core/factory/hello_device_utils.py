

import re
import time
import requests
import os
import fcntl
import subprocess
import sys
import glob
import yaml
from subprocess import Popen, PIPE
import usb.core
import stretch4_body.core.hello_utils as hello_utils
import stretch4_body.core.robot_params
import stretch4_body.core.device

import serial
from colorama import Fore, Style


# ###################################
class stream_tee(object):
    # Based on https://gist.github.com/327585 by Anand Kunal
    # http://www.tentech.ca/2011/05/stream-tee-in-python-saving-stdout-to-file-while-keeping-the-console-alive/
    def __init__(self, stream1, stream2):
        self.stream1 = stream1
        self.stream2 = stream2
        self.__missing_method_name = None  # Hack!

    def __getattribute__(self, name):
        return object.__getattribute__(self, name)

    def __getattr__(self, name):
        self.__missing_method_name = name  # Could also be a property
        return getattr(self, '__methodmissing__')

    def __methodmissing__(self, *args, **kwargs):
        # Emit method call to the log copy
        callable2 = getattr(self.stream2, self.__missing_method_name)
        callable2(*args, **kwargs)

        # Emit method call to stdout (stream 1)
        callable1 = getattr(self.stream1, self.__missing_method_name)
        return callable1(*args, **kwargs)


# ###################################
def check_internet():
    url = "http://github.com"
    timeout = 10
    for i in range(10):
        print('Attempting to reach internet. Try %d of 10' % (i + 1))
        try:
            requests.get(url, timeout=timeout)
            print("Connected to the GitHub")
            return {'success': 1}
        except (requests.ConnectionError, requests.Timeout) as exception:
            print("Failed to establish internet connection.")
            time.sleep(0.5)
    return {'success': 0}


# ###################################
def exec_process(cmdline, silent, input=None, **kwargs):
    """Execute a subprocess and returns the returncode, stdout buffer and stderr buffer.
       Optionally prints stdout and stderr while running."""
    try:
        sub = subprocess.Popen(cmdline, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, **kwargs)
        stdout, stderr = sub.communicate(input=input)
        returncode = sub.returncode
        if not silent:
            sys.stdout.write(stdout.decode('utf-8'))
            sys.stderr.write(stderr.decode('utf-8'))
    except OSError as e:
        if e.errno == 2:
            raise RuntimeError('"%s" is not present on this system' % cmdline[0])
        else:
            raise
    if returncode != 0:
        raise RuntimeError('Got return value %d while executing "%s", stderr output was:\n%s' % (
        returncode, " ".join(os.fsdecode(c) for c in cmdline), stderr.rstrip(b"\n").decode('utf-8', 'replace')))
    return stdout


# ###################################
def get_device_ttyACMx(device):
    # Return the ACMx of a symlinked device, eg 'ttyACM0' given /dev/hello-motor-arm
    try:
        ACMx = Popen("ls -l %s" % device, shell=True, bufsize=64, stdin=PIPE, stdout=PIPE,
                     close_fds=True).stdout.read().strip().split()[-1]
        ACMx = ACMx.decode("utf-8")
        return ACMx
    except IndexError:
        return None


def get_all_ttyACMx():
    # Return list of ACMx names eg ['ttyACM0','ttyACM1']
    ACMx_all = Popen("ls -l /dev/ttyACM*", shell=True, bufsize=64, stdin=PIPE, stdout=PIPE,
                     close_fds=True).stdout.read().strip().split()
    ret = []
    for line in ACMx_all:
        l = line.decode("utf-8")
        if l.find('ttyACM') != -1:
            ret.append(l[5:])
    return ret

def get_hello_ttyACMx_mapping():
    mapping={}
    mapping['hello'] = {'hello-motor-arm': None, 'hello-motor-omni-0': None, 'hello-motor-omni-1': None,'hello-power-periph': None, 'hello-motor-omni-2': None, 'hello-motor-lift': None, 'hello-esp32': None,'hello-pixart-j3':None}
    mapping['missing']=[]
    mapping['ACMx']={}

    for d in mapping['hello']:
        x = get_device_ttyACMx('/dev/'+d)
        if x is not None:
            mapping['hello'][d] = x
        else:
            mapping['missing'].append(d)

    att = get_all_ttyACMx()
    for a in att:
        mapping['ACMx'][a]=None
        for h in mapping['hello']:
            if mapping['hello'][h]==a:
                mapping['ACMx'][a]=h
    return mapping

def is_device_present(device):
    try:
        exec_process(['ls', device], True)
        return True
    except RuntimeError as e:
        return False


def find_steppers_on_bus():
    s = []
    device_names = ['/dev/hello-motor-arm', '/dev/hello-motor-lift', '/dev/hello-motor-omni-0',
                    '/dev/hello-motor-omni-1','/dev/hello-motor-omni-2']
    for d in device_names:
        if is_device_present(d):
            s.append(d)
    return s


# ###################################

def place_arduino_in_bootloader(port):
    print('Putting %s into bootloader mode.'%port)
    arduino = serial.Serial(port, baudrate=1200)
    with arduino:  # the reset part is actually optional but the sleep is nice to have either way.
        arduino.setDTR(False)
        time.sleep(0.1)
        arduino.flushInput()
        arduino.setDTR(True)
        time.sleep(0.1)
        arduino.setDTR(False)
        time.sleep(0.1)
        arduino.flushInput()
        arduino.setDTR(True)
        time.sleep(0.5)


def find_arduinos():
    devs = []
    all = usb.core.find(find_all=True)
    for dev in all:
        if dev.idVendor == 0x239a and dev.idProduct == 0x8022:
            devs.append(dev)
    return devs


def find_ftdis():
    devs = []
    all = usb.core.find(find_all=True)
    for dev in all:
        if dev.idVendor == 0x0403 and dev.idProduct == 0x6001:
            devs.append(dev)
    return devs


# ###################################
def get_dmesg():
    return exec_process(['sudo', 'dmesg', '-c'], True)


def find_arduino():
    """
    Assumes Arduino data is already on dmesg
    """
    dmesg_data = get_dmesg()
    lines = dmesg_data.split(b'\n')
    for idx in range(len(lines)):
        if lines[idx].find(b'Product: Hello') > 0:
            board = lines[idx][lines[idx].find(b'Product: ') + 9:]
            idx = min(idx + 2, len(lines) - 1)
            if lines[idx].find(b'SerialNumber') > 0:
                sn = lines[idx][lines[idx].find(b'SerialNumber') + 14:]
                if lines[idx].find(b'SerialNumber') > 0:
                    sn = lines[idx][lines[idx].find(b'SerialNumber') + 14:]
                    idx = min(idx + 1, len(lines) - 1)
                    if lines[idx].find(b'ttyACM') > 0:
                        port = b'/dev/' + lines[idx][
                                          lines[idx].find(b'ttyACM'):lines[idx].find(b'ttyACM') + 7]  # only ttyACM0-9
                        if (is_device_present(port)):
                            print('---------------------------')
                            print('Found board %s with SerialNumber %s on port %s' % (board, sn, port))
                            return {'board': board, 'serial': sn, 'port': port}
    print('No Arduino device device found')
    return {'board': None, 'serial': None, 'port': None}


def find_ftdi_sn():
    try:
        x = exec_process([b'sudo', b'lsusb', b'-d', b'0403:6001', b'-v'], True).split(b'\n')
        for ln in x:
            if ln.find(b'iSerial') >= 0:
                sn = ln.split(b' ')[-1]
                return sn
    except RuntimeError:
        print('FTDI device not found')
        return None


def find_shoulder_hub():
    lsusb_out = Popen("lsusb | grep '1a40:0101'", shell=True, bufsize=64, stdin=PIPE, stdout=PIPE,
                      close_fds=True).stdout.read().strip().split()
    # Note: User periphs using Terminus may ID false positive
    if len(lsusb_out):
        bus = lsusb_out[1]
        device = lsusb_out[3][:-1]
        port = "/dev/bus/usb/%s/%s" % (bus, device)
        print('Found shoulder hub IC on bus at %s' % port)
        return {'success': 1}
    else:
        print('Terminus USB2 hub not found')
        return {'success': 0}


def find_ftdi_port():
    lsusb_out = Popen("lsusb | grep -i %s" % 'Future', shell=True, bufsize=64, stdin=PIPE, stdout=PIPE,
                      close_fds=True).stdout.read().strip().split()
    if len(lsusb_out):
        bus = lsusb_out[1]
        device = lsusb_out[3][:-1]
        return "/dev/bus/usb/%s/%s" % (bus, device)
    else:
        print('FTDI port not found')
        return None


# ###################################

def create_arduinocli_config_file(firmware_path):
    arduino_config = {'board_manager': {'additional_urls': []},
                        'daemon': {'port': '50051'},
                        'directories': {'data': os.environ['HOME'] + '/.arduino15',
                                        'downloads': os.environ['HOME'] + '/.arduino15/staging',
                                        'user': firmware_path + '/arduino'},
                        'library': {'enable_unsafe_install': False},
                        'logging': {'file': '', 'format': 'text', 'level': 'info'},
                        'metrics': {'addr': ':9090', 'enabled': True},
                        'sketch': {'always_export_binaries': False},
                        'telemetry': {'addr': ':9090', 'enabled': True}}
    with open(firmware_path + '/arduino-cli.yaml', 'w') as yaml_file:
        yaml.dump(arduino_config, yaml_file, default_flow_style=False)
    return firmware_path + '/arduino-cli.yaml'

def compile_arduino_firmware(sketch_name, repo_path, config_file=None):
    """
    :param sketch_name: eg 'hello_stepper'
    :return T if success:
    """
    text='------------------------ Compile Arduino Firmware {} ------------------------'.format(sketch_name)
    print(Style.BRIGHT + Fore.BLUE + text + Style.RESET_ALL)
    config_file_option = f' --config-file {config_file}' if config_file else ''
    compile_command = f'arduino-cli compile{config_file_option} --fqbn hello-robot:samd:{sketch_name} {repo_path}/arduino/{sketch_name}'
    print(f'Running: {compile_command}')
    c = Popen(compile_command, shell=True, bufsize=64, stdin=PIPE, stdout=PIPE, close_fds=True).stdout.read().strip()
    return c.find(b'Sketch uses') > -1


def burn_arduino_firmware(port, sketch_name, repo_path, config_file=None, verbose=False):
    text='------------------------ Flashing firmware %s | %s ------------------------' % (port, sketch_name)
    print(Style.BRIGHT + Fore.BLUE + text + Style.RESET_ALL)

    port_name = Popen("ls -l " + port, shell=True, bufsize=64, stdin=PIPE, stdout=PIPE, close_fds=True).stdout.read().strip().split()[-1]
    port_name=port_name.decode("utf-8")
    if '/dev/' != port_name[:5]:
        port_name = f"/dev/{port_name}"
    if port_name is not None:
        config_file_option = f' --config-file {config_file}' if config_file else ''
        upload_command = f'arduino-cli upload{config_file_option} -p {port_name} --fqbn hello-robot:samd:{sketch_name} {repo_path}/arduino/{sketch_name}'
        print(f'Running: {upload_command}')
        u = Popen(upload_command, shell=True, bufsize=64, stdin=PIPE, stdout=PIPE, close_fds=True).stdout.read().strip()
        uu = u.split(b'\n')
        if verbose:
            #Pretty print the result
            for l in uu:
                k=l.split(b'\r')
                if len(k)==1:
                    print(k[0].decode('utf-8'))
                else:
                    for m in k:
                        print(m.decode('utf-8'))
            print('################')
        success=uu[-1]==b'CPU reset.'
        if not success:
            print('Firmware flash. Failed to upload to %s'% ( port))
            return False
        print('Success in firmware flash')
        return True
    else:
        print('Firmware flash. Failed to find device %s' % ( port))
        return False

def burn_bootloader(sketch):
    print('-------- Burning bootlader ------------')
    cmd = 'arduino-cli burn-bootloader -b hello-robot:samd:%s -P sam_ice' % sketch
    cmdl = ['arduino-cli', 'burn-bootloader', '-b', 'hello-robot:samd:%s' % sketch, '-P', 'sam_ice']
    print(cmd)
    u = subprocess.call(cmdl)
    return u == 0


# ##################################

def reset_arduino_usb():
    USBDEVFS_RESET = 21780
    lsusb_out = Popen("lsusb | grep -i Arduino", shell=True, bufsize=64, stdin=PIPE, stdout=PIPE,close_fds=True).stdout.read()
    if type(lsusb_out)==bytes:
        lsusb_out=lsusb_out.decode('utf-8')
    lsusb_out=lsusb_out.strip().split('\n')
    for d in lsusb_out:
        dd=d.split(' ')
        bus = dd[1]
        device = dd[3][:-1]
        try:
            print('Resetting Arduino. Bus:', bus, 'Device: ', device)
            f = open("/dev/bus/usb/%s/%s" % (bus, device), 'w', os.O_WRONLY)
            fcntl.ioctl(f, USBDEVFS_RESET, 0)
        except Exception as msg:
            print("failed to reset device: %s" % msg)



# ##############################################################

def run_firmware_flash(port, sketch, repo_path=''):
    # Return board serial # / success
    print('### Running Firmware Flash on port %s and sketch %s' % (port, sketch))
    print('###################################################################')
    if burn_bootloader(sketch):
        print('SUCCESS: Burned bootloader')
    else:
        print('FAIL: Could not burn bootlaoder')
        return {'success': 0, 'sn': None}
    time.sleep(2.0)
    if is_device_present(port):
        print('SUCCESS: Found PCBA on %s' % port)
    else:
        print('FAIL: Did not find PCBA on %s' % port)
        return {'success': 0, 'sn': None}

    if compile_arduino_firmware(sketch, repo_path):
        print('SUCCESS: Found compiled sketch %s' % sketch)
    else:
        print('FAIL: Could not compile sketch %s' % sketch)
        return {'success': 0, 'sn': None}

    get_dmesg()
    if burn_arduino_firmware(port, sketch, repo_path):
        print('SUCCESS: Flashed sketch %s' % sketch)
    else:
        print('FAIL: Could not flash sketch %s' % sketch)
        return {'success': 0, 'sn': None}
    time.sleep(2.0)
    x = find_arduino()
    if x['serial'] is not None:
        print('###################################################################')
        print('SUCCESS: Firmware flash complete')
        return {'success': 1, 'sn': x['serial']}
    else:
        print('###################################################################')
        print('Failure: could not find board SN')
        return {'success': 0, 'sn': x['serial']}


# ######################## RDK Tools ##########################################
def modify_bashrc(env_var, env_var_val):
    f = open(os.environ['HOME'] + '/.bashrc', 'r')
    x = f.readlines()
    x_out = ''
    for xx in x:
        if xx.find(env_var) > 0:
            x_out = x_out + 'export ' + env_var + '=' + env_var_val + '\n'
        else:
            x_out = x_out + xx
    f.close()
    f = open(os.environ['HOME'] + '/.bashrc', 'w')
    f.write(x_out)
    f.close()


def add_arduino_udev_line_etc(device_name, serial_no):
    f = open('/etc/udev/rules.d/95-hello-arduino.rules', 'r')
    x = f.readlines()
    x_out = ''
    overwrite = False
    uline = 'KERNEL=="ttyACM*", ATTRS{idVendor}=="239a", ATTRS{idProduct}=="8022",MODE:="0666", ATTRS{serial}=="' + serial_no + '", SYMLINK+="' + device_name + '", ENV{ID_MM_DEVICE_IGNORE}="1"\n'
    for xx in x:
        if xx.find(device_name) > 0 and xx[0] != '#':
            overwrite = True
            x_out = x_out + uline
            print('Overwriting existing entry...')
        else:
            x_out = x_out + xx
    if not overwrite:
        print('Creating new entry...')
        x_out = x_out + uline
    f.close()
    f = open('/tmp/95-hello-arduino.rules', 'w')
    f.write(x_out)
    f.close()
    os.system('sudo cp /tmp/95-hello-arduino.rules /etc/udev/rules.d')


def add_arduino_udev_line(device_name, serial_no, fleet_dir):
    f = open(fleet_dir + 'udev/95-hello-arduino.rules', 'r')
    x = f.readlines()
    x_out = ''
    overwrite = False
    uline = 'KERNEL=="ttyACM*", ATTRS{idVendor}=="239a", ATTRS{idProduct}=="8022",MODE:="0666", ATTRS{serial}=="' + serial_no + '", SYMLINK+="' + device_name + '", ENV{ID_MM_DEVICE_IGNORE}="1"\n'
    for xx in x:
        if xx.find(device_name) > 0 and xx[0] != '#':
            overwrite = True
            x_out = x_out + uline
            print('Overwriting existing entry...')
        else:
            x_out = x_out + xx
    if not overwrite:
        print('Creating new entry...')
        x_out = x_out + uline
    f.close()
    f = open(fleet_dir + 'udev/95-hello-arduino.rules', 'w')
    f.write(x_out)
    f.close()


def add_ftdi_udev_line(device_name, serial_no, fleet_dir):
    f = open(fleet_dir + 'udev/99-hello-feetech.rules', 'r')
    x = f.readlines()
    x_out = ''
    overwrite = False
    uline = 'SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", ATTR{device/latency_timer}="1", ATTRS{serial}=="' + serial_no + '", SYMLINK+="' + device_name + '"'
    for xx in x:
        if xx.find(device_name) > 0 and xx[0] != '#':
            overwrite = True
            x_out = x_out + uline + '\n'
            print('Overwriting existing entry...')
        else:
            x_out = x_out + xx
    if not overwrite:
        print('Creating new entry...')
        x_out = x_out + uline + '\n'
    f.close()
    f = open(fleet_dir + 'udev/99-hello-feetech.rules', 'w')
    f.write(x_out)
    f.close()


def get_serial_nos_from_udev(udev_file_full_path, device_name):
    sns = []
    try:
        f = open(udev_file_full_path, 'r')
        x = f.readlines()
        f.close()
        lines = []
        for xx in x:
            if xx.find(device_name) > 0 and xx[0] != '#':
                lines.append(xx)
        for l in lines:
            ll = l.split(',')
            for q in ll:
                if q.find('serial') > -1:
                    s = q[q.find('"') + 1:q.rfind('"')]
                    if len(s) == 8 or len(s) == 32:  # FTDI or Arduino
                        sns.append(s)
    except:
        pass
    return sns


def assign_arduino_to_robot(device_name, is_stepper=False, robot_sn=None):
    """
    This expects only a single arduino device on the bus
    Tie the uC serial number to device_name under udev
    Also update the YAML with the serial number if a stepper
    The YAML writing requres the HELLO_FLEET_ID to be set in advance
    """
    if robot_sn is None:
        fleet_dir = hello_utils.get_fleet_directory()
    else:
        fleet_dir = os.environ['HELLO_FLEET_PATH'] + '/' + robot_sn + '/'
    a = find_arduinos()
    if len(a) != 1:
        print('Error: Only one Arduino should be on the bus')
    else:
        sn = str(a[0].serial_number)
        add_arduino_udev_line(device_name, sn, fleet_dir)
        if is_stepper:
            print('Setting serial number in YAML for %s to %s' % (device_name, sn))
            d = stretch4_body.core.device.Device(req_params=False)
            d.write_configuration_param_to_YAML(device_name + '.serial_no', sn, fleet_dir=fleet_dir)
        return {'success': 1, 'sn': sn}
    return {'success': 0, 'sn': None}


def assign_dynamixel_to_robot(device_name, robot_sn=None):
    """
    This expects only a single FTDI device on the bus
    Tie the FTDI serial number to device_name under udev
    """
    print('A', hello_utils.get_fleet_directory())
    print('B', os.environ['HELLO_FLEET_PATH'], robot_sn)
    if robot_sn is None:
        fleet_dir = hello_utils.get_fleet_directory()
    else:
        fleet_dir = os.environ['HELLO_FLEET_PATH'] + '/' + robot_sn + '/'
    f = find_ftdis()
    if len(f) != 1:
        print('Error: Only one FTDI should be on the bus')
    else:
        sn = f[0].serial_number
        add_ftdi_udev_line(device_name, sn, fleet_dir)
        return {'success': 1, 'sn': sn}
    return {'success': 0, 'sn': None}


def find_tty_devices():
    """
    Returns a dictionary of USB device details of tty class in the ttyUSB* and ttyACM* namespace.
    """
    devices_dict = {}
    ttyUSB_dev_list = glob.glob('/dev/ttyUSB*')
    ttyACM_dev_list = glob.glob('/dev/ttyACM*')
    for d in ttyACM_dev_list:
        devices_dict[d] = {"serial": extract_udevadm_info(d, 'ID_SERIAL_SHORT'),
                           "vendor": extract_udevadm_info(d, 'ID_VENDOR'),
                           "vendor_id": extract_udevadm_info(d, 'ID_VENDOR_ID'),
                           "model": extract_udevadm_info(d, 'ID_MODEL'),
                           "model_id": extract_udevadm_info(d, 'ID_MODEL_ID'),
                           "path": extract_udevadm_info(d, 'DEVPATH')}
    for d in ttyUSB_dev_list:
        devices_dict[d] = {"serial": extract_udevadm_info(d, 'ID_SERIAL_SHORT'),
                           "vendor": extract_udevadm_info(d, 'ID_VENDOR'),
                           "vendor_id": extract_udevadm_info(d, 'ID_VENDOR_ID'),
                           "model": extract_udevadm_info(d, 'ID_MODEL'),
                           "model_id": extract_udevadm_info(d, 'ID_MODEL_ID'),
                           "path": extract_udevadm_info(d, 'DEVPATH')}
    return devices_dict


def extract_udevadm_info(usb_port, ID_NAME=None):
    """
    Extracts usb device attributes with the given attribute ID_NAME

    example ID_NAME:
    ID_SERIAL_SHORT
    ID_MODEL
    DEVPATH
    ID_VENDOR_FROM_DATABASE
    ID_VENDOR
    """
    value = None
    dname = bytes(usb_port[5:], 'utf-8')
    out = exec_process([b'udevadm', b'info', b'-n', dname], True)
    if ID_NAME is None:
        value = out.decode(encoding='UTF-8')
    else:
        for a in out.split(b'\n'):
            a = a.decode(encoding='UTF-8')
            if "{}=".format(ID_NAME) in a:
                value = a.split('=')[-1]
    return value


# ###################################
# hello-esp32 udev rule: the stock rule matches the ESP32 on vendor/product ID only;
# discovery and firmware flashing pin it to the board's USB serial number as well.

ESP32_RULES_NAME = '96-hello-esp32.rules'
ESP32_ETC_RULES = os.path.join('/etc/udev/rules.d', ESP32_RULES_NAME)
ESP32_VENDOR_ID = '303a'   # Espressif
ESP32_PRODUCT_ID = '1001'  # USB-Serial-JTAG (same in app and ROM bootloader)
_ESP32_SYMLINK_PAT = re.compile(r'SYMLINK\+="hello-esp32"')
_ESP32_SERIAL_PAT = re.compile(r'ATTRS\{serial\}=="([^"]*)"')


def esp32_serial_match(serial_no):
    """udev match value for an ESP32's USB serial, its MAC address. Older firmware
    (and the ROM bootloader) report it with colons, B8:F8:62:CF:C6:2C, newer firmware
    without, B8F862CFC62C; the board switches between them across a flash, so the rule
    matches both."""
    key = serial_no.replace(':', '').upper()
    if len(key) != 12:
        return serial_no
    return key + '|' + ':'.join(key[i:i + 2] for i in range(0, 12, 2))


def esp32_rule_line(serial_no):
    return (f'KERNEL=="ttyACM*", ATTRS{{idVendor}}=="{ESP32_VENDOR_ID}", '
            f'ATTRS{{idProduct}}=="{ESP32_PRODUCT_ID}",MODE:="0666", '
            f'ATTRS{{serial}}=="{esp32_serial_match(serial_no)}", '
            f'SYMLINK+="hello-esp32", ENV{{ID_MM_DEVICE_IGNORE}}="1"\n')


def set_esp32_rule(lines, serial_no):
    """Replace every active hello-esp32 rule in `lines` with one that also
    matches on serial (the stock rule matches on vendor/product only), or
    append one if there is none."""
    out, written = [], False
    for line in lines:
        if _ESP32_SYMLINK_PAT.search(line) and not line.lstrip().startswith('#'):
            if not written:
                out.append(esp32_rule_line(serial_no))
                written = True
        else:
            out.append(line)
    if not written:
        if out and not out[-1].endswith('\n'):
            out[-1] += '\n'
        out.append(esp32_rule_line(serial_no))
    return out


def _make_rules_readable(path):
    """If the rules file exists but this user can't read it (an /etc copy left at
    0600 by an older tool), set it to 644 with sudo."""
    if os.path.isfile(path) and not os.access(path, os.R_OK):
        subprocess.run(['sudo', 'chmod', '644', path], check=False)


def get_esp32_rule_serials(rules_path):
    """Serial numbers pinned by the active hello-esp32 rules in `rules_path`
    (None for a rule with no serial match). None if the file can't be read."""
    _make_rules_readable(rules_path)
    try:
        with open(rules_path, 'r') as f:
            lines = f.readlines()
    except OSError:
        return None
    serials = []
    for line in lines:
        if _ESP32_SYMLINK_PAT.search(line) and not line.lstrip().startswith('#'):
            m = _ESP32_SERIAL_PAT.search(line)
            serials.append(m.group(1) if m else None)
    return serials


def find_esp32_ports(all_tty=None):
    """[(port, serial)] for every Espressif USB-Serial-JTAG tty on the bus.
    Without `all_tty`, queries each ttyACM port itself and skips ports that vanish
    mid-scan, as they do while the ESP32 re-enumerates after a flash."""
    if all_tty is not None:
        return [(k, v.get('serial')) for k, v in sorted(all_tty.items())
                if v.get('vendor_id') == ESP32_VENDOR_ID and v.get('model_id') == ESP32_PRODUCT_ID]
    found = []
    for port in sorted(glob.glob('/dev/ttyACM*')):
        try:
            out = exec_process(['udevadm', 'info', '-q', 'property', '-n', port], True)
        except RuntimeError:
            continue  # port went away (or isn't ready) between the glob and udevadm
        props = dict(l.split('=', 1) for l in out.decode('utf-8', 'replace').splitlines() if '=' in l)
        if props.get('ID_VENDOR_ID') == ESP32_VENDOR_ID and props.get('ID_MODEL_ID') == ESP32_PRODUCT_ID:
            found.append((port, props.get('ID_SERIAL_SHORT')))
    return found


def _write_rules_644(path, lines, sudo=False):
    """Write a udev rules file and leave it at mode 644. Without `sudo`, it first
    tries as this user (making an existing read-only copy writable), and falls back
    to sudo if that fails. Returns True on success."""
    import tempfile
    if not sudo:
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            if os.path.exists(path):
                os.chmod(path, 0o644)  # fleet copies can be left read-only (0444)
            with open(path, 'w') as f:
                f.writelines(lines)
            os.chmod(path, 0o644)
            return True
        except OSError:
            pass
    with tempfile.NamedTemporaryFile(mode='w', suffix='.rules', delete=False) as tmp:
        tmp.writelines(lines)
        tmp_path = tmp.name
    ret = subprocess.run(['sudo', 'cp', tmp_path, path], check=False).returncode
    os.remove(tmp_path)
    if ret == 0:
        ret = subprocess.run(['sudo', 'chmod', '644', path], check=False).returncode
    return ret == 0


def push_esp32_udev(serial_no):
    """Pin hello-esp32 to this ESP32's serial in 96-hello-esp32.rules, in the
    fleet directory and in /etc (mode 644), then reload udev."""
    import click

    click.secho(f"  Assigning hello-esp32 → serial {serial_no}", fg='cyan')
    fleet_rules = os.path.join(hello_utils.get_fleet_directory(), 'udev', ESP32_RULES_NAME)

    for path in (fleet_rules, ESP32_ETC_RULES):
        lines = []
        _make_rules_readable(path)
        if os.path.isfile(path):
            try:
                with open(path, 'r') as f:
                    lines = f.readlines()
            except OSError as e:
                click.secho(f"  [WARN] Unable to read {path}: {e}", fg='yellow')
                return False
        new_lines = set_esp32_rule(lines, serial_no)
        if not _write_rules_644(path, new_lines, sudo=(path != fleet_rules)):
            click.secho(f"  [WARN] Failed to write {path}", fg='yellow')
            return False

    subprocess.run(['sudo', 'udevadm', 'control', '--reload'], check=False)
    subprocess.run(['sudo', 'udevadm', 'trigger'], check=False)
    subprocess.run(['udevadm', 'settle', '--timeout=5'], check=False)
    click.secho("  ✓ ESP32 udev rules updated.", fg='green', bold=True)
    return True


def ensure_esp32_udev(timeout=30.0):
    """Make sure the hello-esp32 udev rule is pinned to the serial of the ESP32
    on the bus, e.g. after flashing. Finds the board by vendor/product ID, so it
    works even when a stale rule keeps /dev/hello-esp32 from appearing.
    Returns True if the rule matches (or was updated to match) the board."""
    import click

    ts = time.time()
    found = find_esp32_ports()
    while not found and time.time() - ts < timeout:
        time.sleep(0.5)
        found = find_esp32_ports()
    if not found:
        click.secho("  [WARN] No ESP32 (Espressif 303a:1001) on the bus; can't check its udev rule.", fg='yellow')
        return False
    if len(found) > 1:
        click.secho(f"  [WARN] {len(found)} Espressif devices found ({[k for k, _ in found]}); "
                    "expected one. Leaving the hello-esp32 udev rule as is.", fg='yellow')
        return False
    port, serial_no = found[0]
    if not serial_no:
        click.secho(f"  [WARN] ESP32 at {port} reports no serial number.", fg='yellow')
        return False

    fleet_rules = os.path.join(hello_utils.get_fleet_directory(), 'udev', ESP32_RULES_NAME)
    want = esp32_serial_match(serial_no)
    if all(get_esp32_rule_serials(p) == [want] for p in (ESP32_ETC_RULES, fleet_rules)):
        click.secho(f"  hello-esp32 udev rule already matches serial {want}.", fg='green')
        return True
    click.secho(f"  hello-esp32 udev rule does not match ESP32 serial {serial_no} at {port}; updating it.",
                fg='yellow')
    return push_esp32_udev(serial_no)

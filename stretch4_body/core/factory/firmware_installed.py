import os

import click
import stretch4_body.core.stepper

import stretch4_body.core.device
import stretch4_body.core.hello_utils
from stretch4_body.core.factory.firmware_version import FirmwareVersion
from stretch4_body.core.robot_params import RobotParams

STEPPER_PREFIX = 'hello-motor-'
# Robot params sections of the non-stepper boards, each naming its port in 'usb_name'
USB_NAME_SECTIONS = ('power_periph', 'esp32')
# The PixArt J3 line sensor has no robot params section: its port is fixed in the line sensor code
PIXART_DEVICE = 'hello-pixart-j3'


def device_names() -> tuple[str, ...]:
    """
    List the robot's firmware-carrying boards, as named in the robot params.

    Steppers are the 'hello-motor-*' sections that carry stepper gains. The power board
    and ESP32 are named by the device file in their section's 'usb_name' (e.g.
    '/dev/hello-power-periph' -> 'hello-power-periph'). The PixArt J3 is always included,
    since it has no params section.

    Returns:
        The device names: steppers in sorted order, then the other boards.
    """
    _, robot_params = RobotParams.get_params()
    steppers = sorted(name for name, section in robot_params.items()
                      if name.startswith(STEPPER_PREFIX) and isinstance(section, dict) and 'gains' in section)
    others = [os.path.basename(robot_params[section]['usb_name']) for section in USB_NAME_SECTIONS
              if isinstance(robot_params.get(section), dict) and robot_params[section].get('usb_name')]
    return tuple(steppers + others + [PIXART_DEVICE])


def read_installed_firmware(use_device: dict[str, bool]) -> tuple['FirmwareInstalled', bool]:
    """
    Read the installed firmware without disturbing a running stretch_body_server.

    When the server is running, the boards it owns are read through
    RobotClient.get_firmware_info(). When it is not, every board is queried directly
    over USB. A running server that predates the firmware_info query can't be read
    without stopping it, so that raises instead of stopping the server.

    Args:
        use_device: Mapping from device name to whether to include it.

    Returns:
        A tuple of the FirmwareInstalled table and whether it was read through the server.

    Raises:
        RuntimeError: If the server is running but does not support the firmware_info query.
    """
    from stretch4_body.robot.robot_client import RobotClient

    client = RobotClient()
    try:
        running = client.startup(verbose=False, allow_different_user_connection=True)
    except Exception:
        running = False
    if running:
        try:
            info = client.get_firmware_info()
        finally:
            client.stop()
        if info is None:
            raise RuntimeError('The running stretch_body_server cannot report firmware versions. '
                               'Update hello-robot-stretch4-body and restart the server '
                               '(stretch_body_server --restart), or stop it to query the boards directly.')
        return FirmwareInstalled.from_server(use_device, info), True
    client.stop()
    return FirmwareInstalled(use_device), False


class FirmwareInstalled():
    """
    Pull the current installed firmware off the robot uCs
    Build config_info of form:
    {'hello-motor-arm': {'board_info': {'board_version': u'Stepper.Irma.V1',
       'firmware_version': u'Stepper.v0.0.1p1',
       'protocol_version': u'p1'},
      'installed_protocol_valid': True,
      'supported_protocols': ['p0', 'p1']}}
    """

    def __init__(self, use_device):
        """
        use_device has form of:
        {'hello-motor-lift': True, 'hello-motor-arm': True, 'hello-motor-right-wheel': True, 'hello-motor-left-wheel': True, 'hello-pimu': True, 'hello-wacc': True}

        config_info is a dict like:

        {'hello-motor-lift': {'board_info': {'board_variant': 'Stepper.0',
           'firmware_version': 'Stepper.v0.3.0p2',
           'protocol_version': 'p2',
           'hardware_id': 0},
          'supported_protocols': ['p0', 'p1', 'p2'],
          'installed_protocol_valid': True,
          'version': 'Stepper.v0.3.0p2'},...}
        """
        self.use_device = use_device
        self.config_info = {d: None for d in device_names()}
        print('Collecting information...')
        for device in self.use_device.keys():
            if self.use_device[device]:
                if device == 'hello-power-periph':
                    from stretch4_body.subsystem.power_periph import PowerPeriph
                    dd = PowerPeriph(backend=0)
                elif device == 'hello-esp32':
                    self.config_info[device] = self._esp32_config_info()
                    continue
                elif device == 'hello-pixart-j3':
                    self.config_info[device] = self._unknown_config_info()
                    continue
                else:
                    dd = stretch4_body.core.stepper.Stepper('/dev/' + device, backend=0)
                if not dd.startup():
                    click.secho('Unable to communicate with device %s'%device,fg="red", bold=True)
                    dd.stop()
                else:
                    if dd.board_info['firmware_version'] is not None:  # Was able to pull board info from device
                        self.config_info[device] = {}
                        self.config_info[device]['board_info'] = dd.board_info.copy()
                        try:
                            self.config_info[device]['supported_protocols'] = list(dd._supported_protocols.keys())
                        except AttributeError:
                            # Older versions of stretch body used a different represenation
                            if hasattr(dd, 'valid_firmware_protocol'):
                                self.config_info[device]['supported_protocols'] = [dd.valid_firmware_protocol]
                            else:
                                self.config_info[device]['supported_protocols'] = ['p0'] # Fallback or whatever is safe
                        self.config_info[device]['installed_protocol_valid'] = (
                                    dd.board_info['protocol_version'] in self.config_info[device]['supported_protocols'])
                        self.config_info[device]['version'] = FirmwareVersion(self.config_info[device]['board_info']['firmware_version'])
                    else:
                        self.config_info[device] = None
                    dd.stop()

    @classmethod
    def from_server(cls, use_device: dict[str, bool], firmware_info: dict[str, dict]) -> 'FirmwareInstalled':
        """
        Build the installed-firmware table from what a running stretch_body_server reports.

        The server owns the steppers and power board, so their firmware comes from
        RobotClient.get_firmware_info() and the server keeps running. The ESP32 is not
        owned by the server and is queried directly, and the PixArt J3 is reported as
        unknown, exactly as when querying the boards directly.

        Args:
            use_device: Mapping from device name to whether to include it.
            firmware_info: The reply of RobotClient.get_firmware_info().

        Returns:
            A FirmwareInstalled whose config_info has the same form as a direct query.
        """
        self = cls.__new__(cls)
        self.use_device = use_device
        self.config_info = {d: None for d in device_names()}
        for device, enabled in use_device.items():
            if not enabled:
                continue
            if device == 'hello-esp32':
                self.config_info[device] = self._esp32_config_info()
            elif device == 'hello-pixart-j3':
                self.config_info[device] = self._unknown_config_info()
            elif device in firmware_info:
                info = firmware_info[device]
                self.config_info[device] = self._config_info_from_board_info(
                    info['board_info'], info.get('supported_protocols') or [])
        return self

    @staticmethod
    def _config_info_from_board_info(board_info: dict, supported_protocols: list[str]) -> dict:
        """
        Build one device's config_info entry from its board info.

        Args:
            board_info: The board's board_info dict, with at least firmware_version and
                protocol_version.
            supported_protocols: Firmware protocols this stretch4_body supports for the board.

        Returns:
            A config_info entry with board_info, supported_protocols,
            installed_protocol_valid and version.
        """
        return {
            'board_info': dict(board_info),
            'supported_protocols': list(supported_protocols),
            'installed_protocol_valid': board_info.get('protocol_version') in supported_protocols,
            'version': FirmwareVersion(board_info['firmware_version']),
        }

    @staticmethod
    def _unknown_config_info(supported_protocols=None):
        """A device that is present but can't report its firmware version."""
        return {
            'board_info': {
                'board_version': 'Unknown',
                'firmware_version': 'Unknown',
                'protocol_version': 'Unknown',
                'hardware_id': 0
            },
            'supported_protocols': supported_protocols or ['Unknown'],
            'installed_protocol_valid': True,
            'version': FirmwareVersion('Unknown')
        }

    def _esp32_config_info(self):
        """
        Firmware v0.2.0p1 and later report their version over RPC. Older firmware has no
        RPC, so a present ESP32 that doesn't answer is reported as 'Unknown' (p0).
        """
        import os
        from stretch4_body.subsystem.esp32 import Esp32, ESP32_USB_NAME
        if not os.path.exists(ESP32_USB_NAME):
            return None
        dd = Esp32()
        try:
            if dd.startup() or dd.board_info['firmware_version'] is not None:
                info = {'board_info': dd.board_info.copy(),
                        'supported_protocols': list(dd.FIRMWARE_PROTOCOLS),
                        'installed_protocol_valid': dd.board_info['protocol_version'] in dd._supported_protocols,
                        'version': FirmwareVersion(dd.board_info['firmware_version'])}
                return info
        finally:
            dd.stop()
        return self._unknown_config_info(list(Esp32.FIRMWARE_PROTOCOLS))

    def is_version_known(self, device_name):
        """False for a device present on firmware that can't report its version (PixArt J3, ESP32 before RPC)."""
        return self.is_device_valid(device_name) and self.config_info[device_name]['version'].valid

    def get_supported_protocols(self, device_name):
        if self.is_device_valid(device_name):
            return self.config_info[device_name]['supported_protocols']
        return None

    def get_version(self, device_name):
        if self.is_device_valid(device_name):
            return self.config_info[device_name]['version']
        return None
    
    def get_hw_id(self, device_name):
        if self.is_device_valid(device_name):
            return (self.config_info[device_name]['board_info']['hardware_id'])
        return None

    def is_device_valid(self, device_name):
        return self.config_info[device_name] is not None

    def is_protocol_supported(self, device_name, p):
        """
        Provide 'p0', etc
        """
        return self.is_device_valid(device_name) and p in self.config_info[device_name]['supported_protocols']

    def max_protocol_supported(self, device_name):
        if not self.is_version_known(device_name):
            return 'p99'
        x = [int(x[1:]) for x in self.config_info[device_name]['supported_protocols']]
        return 'p' + str(max(x))

    def pretty_print(self):
        click.secho(' Currently Installed Firmware '.center(110, '#'), fg="cyan", bold=True)
        for device in self.config_info:
            # config_info lists every board in the robot params, which a caller's use_device may not
            if self.use_device.get(device, False):
                click.secho('------------ %s ------------' % device.upper(), fg="white", bold=True)
                if self.config_info[device]:
                    if not self.is_version_known(device):
                        click.secho('Device is present, but current version is not available.', fg="yellow")
                    else:
                        click.echo('Installed Firmware: %s' % self.config_info[device]['board_info']['firmware_version'])
                        x = " , ".join(["{}"] * len(self.config_info[device]['supported_protocols'])).format(
                            *self.config_info[device]['supported_protocols'])
                        click.echo('Installed Stretch Body supports protocols: ' + x)
                        if self.config_info[device]['installed_protocol_valid']:
                            click.secho('Installed protocol %s : VALID' % self.config_info[device]['board_info'][
                                'protocol_version'])
                        else:
                            click.secho('Installed protocol %s : INVALID' % self.config_info[device]['board_info'][
                                'protocol_version'], fg="yellow")
                else:
                    click.secho('Device not found')

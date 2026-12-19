import importlib
import os
import threading
import time

from stretch4_body.behavior.sentries.sentry import Sentry
from stretch4_body.core.feetech.port_handler import PortHandler
from stretch4_body.core.feetech.scservo_def import COMM_SUCCESS
from stretch4_body.core.feetech.sms_sts import sms_sts
from stretch4_body.core.robot_params import RobotParams
import stretch4_body.core.hello_utils as hu


class SentryToolSwap(Sentry):
    """
    Handles the end of arm tool being swapped over the quick connect while the server runs, or while it
    was off. Once servos of the tool fall off the bus, the EndOfArmLoop is stopped, and when it fails to
    start the servos of the tool that are not on the bus are found. The bus is then polled in the background. When a tool is connected, its servo IDs are matched against the supported tools
    (as stretch_configure_tool does). A detected tool is saved as robot.tool in stretch_user_params.yaml
    and the server is reinitialized, which loads the tool's params, robot models and sentries.
    The tool then needs homing.
    When the EndOfArmLoop failed to start though all servos of the tool answer (eg. the tool was connected while
    the server started), the server is reinitialized once.
    A tool is never guessed: when its servos match no supported tool, or more than one (eg. a bare wrist
    and the tablet, or a built-in tool and a user tool with the same servo IDs), it is not loaded.
    Until a tool is detected, what to do is logged every warn_period_s and published in status['message'].
    """
    # Set across a reinit, so that an end of arm that fails to start with its servos on the bus is restarted only once
    RESTARTED_ENV = 'STRETCH_TOOL_SWAP_RESTARTED'

    def __init__(self, robot):
        Sentry.__init__(self, name='sentry_tool_swap', robot=robot)
        self.restarted = os.environ.pop(self.RESTARTED_ENV, None) is not None
        # state: attached | detached (tool missing) | unresolved (a tool is connected, but which one is not known) | detected
        self.status = {'state': 'attached', 'message': None, 'missing_joints': [], 'matching_tools': [], 'detected_tool': None}
        self.thread = None
        self.do_exit = threading.Event()
        self.ts_last_warning = 0.0

    def step(self):
        if self.status['state'] in ('detached', 'unresolved') and time.time() - self.ts_last_warning > self.params['warn_period_s']:
            self._warn()
        if self.status['state'] != 'attached':
            return
        offline_motors = self.robot.eoa_loop.status.get('offline_motors')
        if not offline_motors and self.robot.eoa_loop.status.get('failed_to_start'):
            offline_motors = self._find_missing_servos()
        if not offline_motors:
            return
        self.robot.eoa_loop.stop()
        self.robot.eoa_loop.pull_status() # Take in the status it posted before stopping, so that it is not applied later
        self.robot.eoa_loop.status['is_homed'] = False
        for joint in offline_motors:
            self.robot.eoa_loop.status.pop(joint, None) # The joint is gone until a tool is connected
        self.status['missing_joints'] = sorted(offline_motors)
        self._set_tool_missing()
        self.thread = threading.Thread(target=self._wait_for_tool, args=(set(offline_motors.values()),), daemon=True)
        self.thread.start()

    def stop(self):
        self.do_exit.set()
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join()
        return True

    def _find_missing_servos(self):
        """The servo IDs of the configured tool's joints that are not on the bus, once the EndOfArmLoop failed to start"""
        servos = {j: self.robot_params.get(j, {}).get('id') for j in self.robot_params[self.robot.eoa_name].get('devices', {})}
        on_bus = self._ping(set(servos.values()))
        missing = {j: i for j, i in servos.items() if i not in on_bus}
        if missing:
            return missing
        if not self.restarted:
            # eg. the tool was connected while the server started
            self.logger.warning(f'The end of arm failed to start, though the servos of tool {self.robot.eoa_name} answer now. Reinitializing the server.')
            os.environ[self.RESTARTED_ENV] = '1'
            self.status.update({'state': 'detected', 'message': None, 'detected_tool': self.robot.eoa_name})
            self.robot.reinit_requested = True
        else:
            self._set_state('unresolved', f'The end of arm failed to start, though the servos of tool {self.robot.eoa_name} answer. '
                                          f'See the errors above, or run `stretch_configure_tool` to set the tool.')
        return missing

    def _set_state(self, state, message, matching_tools=()):
        """Logs the message when it changes, and then every warn_period_s from step()"""
        if (state, message) == (self.status['state'], self.status['message']):
            return
        self.status.update({'state': state, 'message': message, 'matching_tools': list(matching_tools)})
        self._warn()

    def _warn(self):
        self.ts_last_warning = time.time()
        self.logger.warning(self.status['message'])

    def _set_tool_missing(self):
        self._set_state('detached', f"End of arm tool {self.robot.eoa_name} is missing: {', '.join(self.status['missing_joints'])} is not on the bus, "
                                    f"so the end of arm is stopped. Connect a tool to detect it, or run `stretch_configure_tool` to set the tool.")

    def _wait_for_tool(self, offline_ids):
        from stretch4_body.tools.stretch_configure_tool import get_tool_ids
        module = importlib.import_module(RobotParams.param_module_name)
        tool_ids = get_tool_ids(self.robot_params, module, self.robot_params['supported_eoa'])
        remaining_ids = tool_ids.get(self.robot.eoa_name, set()) - offline_ids # Still on the bus
        last_ids = None
        while not self.do_exit.wait(self.params['poll_period_s']):
            ids = self._ping(set().union(*tool_ids.values()))
            # Wait for the bus to settle, as the servos of a tool may come back one at a time
            if ids != last_ids:
                last_ids = ids
                continue
            # A tool is connected once a servo besides the remaining ones answers
            if not ids - remaining_ids:
                self._set_tool_missing() # eg. a tool that could not be detected was removed again
                continue
            matches = self._match_tools(tool_ids, ids)
            if len(matches) == 1:
                tool = matches[0]
                self.logger.warning(f'Detected tool {tool}. Saving it to stretch_user_params.yaml and reinitializing the server. Home the tool once it restarts.')
                if tool != self.robot.eoa_name:
                    self._save_tool(tool)
                self.status.update({'state': 'detected', 'message': None, 'matching_tools': matches, 'detected_tool': tool})
                self.robot.reinit_requested = True
                return
            if matches:
                self._set_state('unresolved', f"A tool with servos {sorted(ids)} is connected, but they match more than one tool: {', '.join(matches)}. "
                                              f"Run `stretch_configure_tool` to set which one is attached.", matches)
            else:
                self._set_state('unresolved', f"A tool with servos {sorted(ids)} is connected, but they do not match a supported tool. "
                                              f"Run `stretch_configure_tool` to set the tool.")

    @staticmethod
    def _match_tools(tool_ids, ids):
        """The tools with the most servo IDs, all of them on the bus. More than one when tools share servo IDs"""
        matches = [t for t in tool_ids if tool_ids[t] and tool_ids[t] <= ids]
        return [t for t in matches if len(tool_ids[t]) == max(len(tool_ids[m]) for m in matches)]

    def _ping(self, ids):
        """The servo IDs that answer a ping on the end of arm bus"""
        port = PortHandler(self.robot_params['end_of_arm']['usb_name'])
        try:
            if not port.setBaudRate(self.robot_params['end_of_arm']['baud']):
                return set()
            packet_handler = sms_sts(port)
            return {i for i in ids if packet_handler.ping(i)[1] == COMM_SUCCESS}
        except OSError: # eg. the USB device is gone
            return set()
        finally:
            if port.is_open:
                port.closePort()

    @staticmethod
    def _save_tool(tool):
        user_params = hu.read_fleet_yaml('stretch_user_params.yaml')
        user_params.setdefault('robot', {})['tool'] = tool
        hu.write_fleet_yaml('stretch_user_params.yaml', user_params, header=RobotParams.get_user_params_header())

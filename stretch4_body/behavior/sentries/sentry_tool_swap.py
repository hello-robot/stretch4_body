import importlib
import threading

from stretch4_body.behavior.sentries.sentry import Sentry
from stretch4_body.core.feetech.port_handler import PortHandler
from stretch4_body.core.feetech.scservo_def import COMM_SUCCESS
from stretch4_body.core.feetech.sms_sts import sms_sts
from stretch4_body.core.robot_params import RobotParams
import stretch4_body.core.hello_utils as hu


class SentryToolSwap(Sentry):
    """
    Handles the end of arm tool being swapped over the quick connect while the server runs.
    Once servos of the tool fall off the bus, the EndOfArmLoop is stopped and the bus is polled in
    the background. When a tool is connected, its servo IDs are matched against the supported tools
    (as stretch_configure_tool does). A detected tool is saved as robot.tool in stretch_user_params.yaml
    and the server is reinitialized, which loads the tool's params, robot models and sentries.
    The tool then needs homing.
    """
    def __init__(self, robot):
        Sentry.__init__(self, name='sentry_tool_swap', robot=robot)
        self.status = {'state': 'attached', 'detected_tool': None} # attached | detached | detected
        self.thread = None
        self.do_exit = threading.Event()

    def step(self):
        if self.status['state'] != 'attached':
            return
        offline_ids = self.robot.eoa_loop.status.get('offline_ids')
        if not offline_ids:
            return
        self.logger.warning(f'End of arm servos {sorted(offline_ids)} fell off the bus. Stopping the EndOfArmLoop until a tool is connected.')
        self.robot.eoa_loop.stop()
        self.robot.eoa_loop.status['is_homed'] = False
        self.status['state'] = 'detached'
        self.thread = threading.Thread(target=self._wait_for_tool, args=(set(offline_ids),), daemon=True)
        self.thread.start()

    def stop(self):
        self.do_exit.set()
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join()
        return True

    def _wait_for_tool(self, offline_ids):
        from stretch4_body.tools.stretch_configure_tool import get_tool_ids
        module = importlib.import_module(RobotParams.param_module_name)
        tool_ids = get_tool_ids(self.robot_params, module, self.robot_params['supported_eoa'])
        remaining_ids = tool_ids.get(self.robot.eoa_name, set()) - offline_ids # Still on the bus
        last_ids, unknown_ids = None, None
        while not self.do_exit.wait(self.params['poll_period_s']):
            ids = self._ping(set().union(*tool_ids.values()))
            # A tool is connected once a servo besides the remaining ones answers. Wait for the bus to
            # settle first, as the servos of a tool may come back one at a time.
            if ids - remaining_ids and ids == last_ids and ids != unknown_ids:
                tool = self._match_tool(tool_ids, ids)
                if tool is not None:
                    self.logger.warning(f'Detected tool {tool}. Saving it to stretch_user_params.yaml and reinitializing the server. Home the tool once it restarts.')
                    if tool != self.robot.eoa_name:
                        self._save_tool(tool)
                    self.status.update({'state': 'detected', 'detected_tool': tool})
                    self.robot.reinit_requested = True
                    return
                unknown_ids = ids # Warn once for this set of servos
            last_ids = ids

    def _match_tool(self, tool_ids, ids):
        """
        The tool with the most servo IDs, all of them on the bus, else None.
        Tools can share IDs (eg. the tablet and a bare wrist). The configured tool is kept when it is
        one of them, otherwise which tool is attached is ambiguous.
        """
        matches = [t for t in tool_ids if tool_ids[t] and tool_ids[t] <= ids]
        if not matches:
            self.logger.warning(f'Servos {sorted(ids)} on the end of arm bus do not match a supported tool. Run stretch_configure_tool to set it.')
            return None
        best = [t for t in matches if len(tool_ids[t]) == max(len(tool_ids[m]) for m in matches)]
        if self.robot.eoa_name in best:
            return self.robot.eoa_name
        if len(best) > 1:
            self.logger.warning(f'Servos {sorted(ids)} on the end of arm bus match tools {best}. Run stretch_configure_tool to set which one is attached.')
            return None
        return best[0]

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

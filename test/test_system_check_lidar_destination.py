import sys
import types
import unittest
from unittest import mock

with mock.patch.object(sys, 'argv', ['stretch_system_check']):
    from stretch4_body.tools import stretch_system_check as ssc


def _fake_ptc_client(destination):
    ptc = types.ModuleType('stretch4_pyhesai_wrapper.ptc_client')
    for name in ('FILTER_NAMES', 'PTP_STATUS_NAMES', 'RETURN_MODE_NAMES'):
        setattr(ptc, name, {})
    for name in ('FILTER_STRONG', 'PTP_LOCK_OFFSET_US', 'PTP_STATUS_LOCKED',
                 'RETURN_MODE_LAST_AND_STRONGEST'):
        setattr(ptc, name, 0)
    for name in ('get_lidar_ptp_status', 'get_point_cloud_config',
                 'get_ptp_lock_offset_us', 'get_return_mode'):
        setattr(ptc, name, mock.Mock(side_effect=RuntimeError('no lidar')))
    ptc.get_destination = mock.Mock(return_value=destination)
    return ptc


class TestLidarDestination(unittest.TestCase):

    def _check(self, destination):
        modules = {
            'stretch4_pyhesai_wrapper': types.ModuleType('stretch4_pyhesai_wrapper'),
            'stretch4_pyhesai_wrapper.ptc_client': _fake_ptc_client(destination),
        }
        with mock.patch.dict(sys.modules, modules), \
                mock.patch.object(ssc, 'print_result') as result, \
                mock.patch.object(ssc, 'print_warn') as warn:
            ssc._check_lidar_ptc('127.0.0.1')
        return [c.args for c in result.call_args_list], [c.args[0] for c in warn.call_args_list]

    def test_destination_other_than_broadcast_or_host_is_flagged(self):
        results, warnings = self._check(('192.168.1.140', 2368))
        self.assertIn('Destination = 192.168.1.140:2368  (expected: 255.255.255.255 or 127.0.0.1)', warnings)

        results, warnings = self._check(('255.255.255.255', 2368))
        self.assertIn((True, 'Destination = 255.255.255.255:2368'), results)
        self.assertFalse([w for w in warnings if w.startswith('Destination')])


if __name__ == '__main__':
    unittest.main()

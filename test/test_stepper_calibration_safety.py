"""Offline unit tests for stepper serial verification and pre-flash calibration guards."""

from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import click
import pytest

from stretch4_body.core.factory import firmware_utils as fwu
from stretch4_body.core.factory.firmware_updater import FirmwareUpdater
from stretch4_body.core.stepper import StepperCalibration


def _make_valid_table(offset_deg: float = 0.0) -> list[float]:
    """
    Create a synthetic 16,384-entry encoder calibration table in [0, 360).

    Args:
        offset_deg: Angular offset in degrees added to every entry modulo 360.

    Returns:
        A 16,384-element list of floats representing calibrated angles in degrees.
    """
    n = fwu.STEPPER_CALIBRATION_TABLE_LEN
    return [((i * 360.0 / n) + offset_deg) % 360.0 for i in range(n)]


def _make_updater_stub(
    target_devices: list[str],
    force_overwrite: bool = False,
    no_prompts: bool = True,
    dummy: bool = False,
) -> FirmwareUpdater:
    """
    Build a FirmwareUpdater instance without invoking hardware discovery in __init__.

    Args:
        target_devices: Device names to include in updater.target.
        force_overwrite: Value for force_overwrite_encoder_values state flag.
        no_prompts: Value for no_prompts state flag.
        dummy: Value for dummy mode flag.

    Returns:
        A minimally configured FirmwareUpdater instance suitable for offline tests.
    """
    updater = FirmwareUpdater.__new__(FirmwareUpdater)
    updater.ready_to_run = True
    updater.args = SimpleNamespace(
        dummy=dummy,
        no_prompts=no_prompts,
        verbose=False,
        install_version=False,
        force_overwrite_encoder_values=force_overwrite,
    )
    updater.state = {
        'dummy': dummy,
        'no_prompts': no_prompts,
        'verbose': False,
        'repo_path': '',
        'force_overwrite_encoder_values': force_overwrite,
    }
    updater.target = {dev: 'hello-stepper2.v0.1.8p8' for dev in target_devices}
    updater.fw_installed = MagicMock()
    updater.fw_installed.is_device_valid.return_value = True
    updater.print_upload_warning = MagicMock()
    updater.do_device_flash = MagicMock(return_value=(False, True))
    return updater


class TestVerifyStepperCalibrationIdentity:
    """Unit tests for verify_stepper_calibration_identity."""

    def test_passes_when_serials_match_and_table_valid(self) -> None:
        """Verify identity check passes when live serial, config serial, and YAML are valid."""
        ok, msg = fwu.verify_stepper_calibration_identity(
            'hello-motor-arm',
            live_serial='FCA2B4C053474D364D202020FF022711',
            configured_serial='FCA2B4C053474D364D202020FF022711',
            calibration_data=_make_valid_table(),
        )
        assert ok is True
        assert 'FCA2B4C053474D364D202020FF022711' in msg

    def test_fails_on_live_vs_configured_serial_mismatch(self) -> None:
        """Verify identity check fails and reports both serials on a board swap mismatch."""
        ok, msg = fwu.verify_stepper_calibration_identity(
            'hello-motor-arm',
            live_serial='FCA2B4C053474D364D202020FF022711',
            configured_serial='030422DE5350325446202020FF130F13',
            calibration_data=_make_valid_table(),
        )
        assert ok is False
        assert 'FCA2B4C053474D364D202020FF022711' in msg
        assert '030422DE5350325446202020FF130F13' in msg

    def test_fails_when_live_serial_missing(self) -> None:
        """Verify identity check fails when the live USB serial cannot be read."""
        with patch.object(fwu, 'get_live_device_serial', return_value=None):
            ok, msg = fwu.verify_stepper_calibration_identity(
                'hello-motor-arm',
                configured_serial='030422DE5350325446202020FF130F13',
                calibration_data=_make_valid_table(),
            )
        assert ok is False
        assert 'Could not read live USB serial' in msg

    def test_fails_when_configured_serial_na(self) -> None:
        """Verify identity check fails when stretch_configuration_params.yaml has NA."""
        ok, msg = fwu.verify_stepper_calibration_identity(
            'hello-motor-arm',
            live_serial='FCA2B4C053474D364D202020FF022711',
            configured_serial='NA',
            calibration_data=_make_valid_table(),
        )
        assert ok is False
        assert 'No serial_no configured' in msg

    @pytest.mark.parametrize(
        'bad_table',
        [
            [],
            [1.0, 2.0, 3.0],
            [0.0] * fwu.STEPPER_CALIBRATION_TABLE_LEN,
        ],
    )
    def test_fails_on_invalid_calibration_table(self, bad_table: list[float]) -> None:
        """Verify identity check rejects empty, truncated, and all-zero YAML tables."""
        ok, msg = fwu.verify_stepper_calibration_identity(
            'hello-motor-arm',
            live_serial='FCA2B4C053474D364D202020FF022711',
            configured_serial='FCA2B4C053474D364D202020FF022711',
            calibration_data=bad_table,
        )
        assert ok is False
        assert 'Missing or invalid encoder calibration YAML' in msg


class TestCompareEncoderCalibrationTables:
    """Unit tests for compare_encoder_calibration_tables."""

    def test_identical_and_wraparound_tables_match(self) -> None:
        """Verify wraparound near 0/360 degrees is treated as a small angular difference."""
        live = [359.999, 0.001, 180.0]
        yaml_tbl = [0.001, 359.999, 180.002]
        matches, max_diff, num_mismatched = fwu.compare_encoder_calibration_tables(live, yaml_tbl)
        assert matches is True
        assert num_mismatched == 0
        assert max_diff == pytest.approx(0.002, abs=1e-6)

    def test_shifted_tables_mismatch(self) -> None:
        """Verify an angular offset between live flash and YAML is flagged."""
        live = _make_valid_table(offset_deg=0.0)
        yaml_tbl = _make_valid_table(offset_deg=12.5)
        matches, max_diff, num_mismatched = fwu.compare_encoder_calibration_tables(live, yaml_tbl)
        assert matches is False
        assert num_mismatched == fwu.STEPPER_CALIBRATION_TABLE_LEN
        assert max_diff == pytest.approx(12.5, abs=1e-3)

    def test_length_mismatch_fails(self) -> None:
        """Verify tables of different lengths fail comparison."""
        matches, max_diff, num_mismatched = fwu.compare_encoder_calibration_tables([1.0, 2.0], [1.0])
        assert matches is False
        assert max_diff == float('inf')
        assert num_mismatched == 1


class TestFirmwareUpdaterCalibrationGuards:
    """Offline tests for FirmwareUpdater pre-flight serial and live-vs-YAML guards."""

    def test_run_aborts_before_flashing_on_serial_mismatch(self) -> None:
        """Verify FirmwareUpdater.run() aborts without calling do_device_flash on serial mismatch."""
        updater = _make_updater_stub(['hello-motor-arm', 'hello-motor-lift'])
        with patch.object(
            fwu,
            'verify_stepper_calibration_identity',
            return_value=(False, 'Serial number mismatch for hello-motor-arm'),
        ):
            result = updater.run()
        assert result is False
        updater.do_device_flash.assert_not_called()

    def test_verify_flash_passes_when_tables_match(self) -> None:
        """Verify matching live flash and YAML tables allow flashing to proceed."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=False)
        table = _make_valid_table(offset_deg=42.0)
        mock_motor = MagicMock()
        mock_motor.hw_valid = True
        mock_motor.status = {'calibration_rcvd': True}
        mock_motor.read_encoder_calibration_from_flash.return_value = table
        mock_motor.read_encoder_calibration_from_YAML.return_value = list(table)

        with patch('stretch4_body.core.stepper.Stepper', return_value=mock_motor):
            assert updater.verify_stepper_flash_matches_yaml('hello-motor-arm') is True
        mock_motor.stop.assert_called_once()

    def test_verify_flash_allows_uncalibrated_board_recovery(self) -> None:
        """Verify a board with calibration_rcvd=False can proceed using serial-verified YAML."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=False)
        mock_motor = MagicMock()
        mock_motor.hw_valid = True
        mock_motor.status = {'calibration_rcvd': False}

        with patch('stretch4_body.core.stepper.Stepper', return_value=mock_motor):
            assert updater.verify_stepper_flash_matches_yaml('hello-motor-arm') is True
        mock_motor.read_encoder_calibration_from_flash.assert_not_called()
        mock_motor.stop.assert_called_once()

    def test_verify_flash_aborts_by_default_on_diff_without_flag(self) -> None:
        """Verify live-vs-YAML mismatch aborts without prompting unless force flag is set."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=False, no_prompts=True)
        mock_motor = MagicMock()
        mock_motor.hw_valid = True
        mock_motor.status = {'calibration_rcvd': True}
        mock_motor.read_encoder_calibration_from_flash.return_value = _make_valid_table(0.0)
        mock_motor.read_encoder_calibration_from_YAML.return_value = _make_valid_table(90.0)

        with (
            patch('stretch4_body.core.stepper.Stepper', return_value=mock_motor),
            patch('click.confirm') as mock_confirm,
        ):
            assert updater.verify_stepper_flash_matches_yaml('hello-motor-arm') is False
        mock_confirm.assert_not_called()

    def test_verify_flash_with_force_flag_prompts_default_no_and_aborts_if_declined(self) -> None:
        """Verify --force-overwrite-encoder-values still prompts (default=False) even with no_prompts=True."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=True, no_prompts=True)
        mock_motor = MagicMock()
        mock_motor.hw_valid = True
        mock_motor.status = {'calibration_rcvd': True}
        mock_motor.read_encoder_calibration_from_flash.return_value = _make_valid_table(0.0)
        mock_motor.read_encoder_calibration_from_YAML.return_value = _make_valid_table(90.0)

        with (
            patch('stretch4_body.core.stepper.Stepper', return_value=mock_motor),
            patch('click.confirm', return_value=False) as mock_confirm,
        ):
            assert updater.verify_stepper_flash_matches_yaml('hello-motor-arm') is False
        mock_confirm.assert_called_once()
        assert mock_confirm.call_args.kwargs.get('default') is False

    def test_verify_flash_with_force_flag_aborts_on_eof_or_click_abort(self) -> None:
        """Verify non-interactive stdin (EOF/Abort) safely declines the force overwrite prompt."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=True, no_prompts=True)
        mock_motor = MagicMock()
        mock_motor.hw_valid = True
        mock_motor.status = {'calibration_rcvd': True}
        mock_motor.read_encoder_calibration_from_flash.return_value = _make_valid_table(0.0)
        mock_motor.read_encoder_calibration_from_YAML.return_value = _make_valid_table(90.0)

        with (
            patch('stretch4_body.core.stepper.Stepper', return_value=mock_motor),
            patch('click.confirm', side_effect=click.Abort),
        ):
            assert updater.verify_stepper_flash_matches_yaml('hello-motor-arm') is False

    def test_verify_flash_with_force_flag_proceeds_only_when_explicitly_confirmed(self) -> None:
        """Verify --force-overwrite-encoder-values proceeds when user explicitly confirms yes."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=True, no_prompts=True)
        mock_motor = MagicMock()
        mock_motor.hw_valid = True
        mock_motor.status = {'calibration_rcvd': True}
        mock_motor.read_encoder_calibration_from_flash.return_value = _make_valid_table(0.0)
        mock_motor.read_encoder_calibration_from_YAML.return_value = _make_valid_table(90.0)

        with (
            patch('stretch4_body.core.stepper.Stepper', return_value=mock_motor),
            patch('click.confirm', return_value=True) as mock_confirm,
        ):
            assert updater.verify_stepper_flash_matches_yaml('hello-motor-arm') is True
        mock_confirm.assert_called_once()
        assert mock_confirm.call_args.kwargs.get('default') is False

    def test_run_aborts_before_flashing_on_live_vs_yaml_diff(self) -> None:
        """Verify FirmwareUpdater.run() never calls do_device_flash when live flash differs from YAML."""
        updater = _make_updater_stub(['hello-motor-arm'], force_overwrite=False, no_prompts=True)
        with (
            patch.object(fwu, 'verify_stepper_calibration_identity', return_value=(True, 'ok')),
            patch.object(updater, 'verify_stepper_flash_matches_yaml', return_value=False),
        ):
            assert updater.run() is False
        updater.do_device_flash.assert_not_called()


class TestStepperCalibrationReadGuard:
    """Offline tests for StepperCalibration.read_encoder_calibration_from_YAML serial guard."""

    def test_raises_on_serial_mismatch(self) -> None:
        """Verify reading calibration YAML raises ValueError when live USB serial disagrees."""
        cal = StepperCalibration()
        cal.usb = '/dev/hello-motor-arm'
        cal.robot_params = {'hello-motor-arm': {'serial_no': '030422DE5350325446202020FF130F13'}}

        with patch.object(fwu, 'get_live_device_serial', return_value='FCA2B4C053474D364D202020FF022711'):
            with pytest.raises(ValueError, match='Serial number mismatch'):
                cal.read_encoder_calibration_from_YAML()

    def test_returns_yaml_data_when_serials_match(self) -> None:
        """Verify reading calibration YAML succeeds when live USB serial matches config."""
        cal = StepperCalibration()
        cal.usb = '/dev/hello-motor-arm'
        cal.robot_params = {'hello-motor-arm': {'serial_no': 'FCA2B4C053474D364D202020FF022711'}}
        expected = _make_valid_table(15.0)

        with (
            patch.object(fwu, 'get_live_device_serial', return_value='FCA2B4C053474D364D202020FF022711'),
            patch('stretch4_body.core.stepper.read_fleet_yaml', return_value=expected) as mock_read,
        ):
            result = cal.read_encoder_calibration_from_YAML()
        assert result == expected
        mock_read.assert_called_once_with(
            'calibration_steppers/hello-motor-arm_FCA2B4C053474D364D202020FF022711.yaml'
        )


class TestCheckAllStepperCalibrationIdentities:
    """Offline tests for the system-check stepper identity helper."""

    def test_flags_only_mismatched_stepper(self) -> None:
        """Verify check_all_stepper_calibration_identities isolates the mismatched motor."""
        def fake_verify(dev: str) -> tuple[bool, str]:
            if dev == 'hello-motor-arm':
                return False, 'Serial number mismatch for hello-motor-arm'
            return True, f'{dev} verified'

        with patch.object(fwu, 'verify_stepper_calibration_identity', side_effect=fake_verify):
            results = fwu.check_all_stepper_calibration_identities()

        assert len(results) == 5
        by_dev = {dev: (ok, msg) for dev, ok, msg in results}
        assert by_dev['hello-motor-arm'][0] is False
        assert 'mismatch' in by_dev['hello-motor-arm'][1]
        for dev in ('hello-motor-lift', 'hello-motor-omni-0', 'hello-motor-omni-1', 'hello-motor-omni-2'):
            assert by_dev[dev][0] is True

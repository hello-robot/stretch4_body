import logging

logger = logging.getLogger(__name__)
import datetime
import depthai as dai


def log_eeprom_calibration(device: dai.Device):
    """Logs the calibration stored on the device's EEPROM next to the sensors it is supposed to describe."""
    try:
        calib = device.readCalibration()
        eeprom = calib.eepromToJson()
    except Exception as e:
        logger.warning(f"Could not read the EEPROM calibration: {e}")
        return

    batch_time = eeprom.get("batchTime", 0)
    batch_date = datetime.datetime.fromtimestamp(batch_time).strftime("%Y-%m-%d") if batch_time else "unknown"
    lines = [
        f"EEPROM: product {eeprom.get('productName') or '?'}, board {eeprom.get('boardName') or '?'} "
        f"rev {eeprom.get('boardRev') or '?'}, batch date {batch_date}."
    ]

    sensors = {feature.socket: feature for feature in device.getConnectedCameraFeatures()}
    calibrated_sockets = sorted((dai.CameraBoardSocket(socket) for socket, _ in eeprom.get("cameraData", [])), key=int)
    if not calibrated_sockets:
        lines.append("No camera calibration stored on the EEPROM.")

    for socket in calibrated_sockets:
        M, calib_w, calib_h = calib.getDefaultIntrinsics(socket)
        sensor = sensors.get(socket)
        sensor_desc = f"{sensor.sensorName} {sensor.width}x{sensor.height}" if sensor else "no sensor connected"
        lines.append(
            f"{socket.name}: sensor {sensor_desc} | calibration {calib_w}x{calib_h}, "
            f"model {calib.getDistortionModel(socket).name}, spec HFOV {calib.getFov(socket):.1f} deg, "
            f"fx {M[0][0]:.2f} fy {M[1][1]:.2f} cx {M[0][2]:.2f} cy {M[1][2]:.2f}"
        )

    if len(calibrated_sockets) >= 2:
        try:
            left, right = calib.getStereoLeftCameraId(), calib.getStereoRightCameraId()
            lines.append(f"Stereo pair: left {left.name}, right {right.name}, baseline {calib.getBaselineDistance(left, right):.2f} cm")
        except Exception as e:
            lines.append(f"Stereo pair: unavailable ({e})")

    logger.info("\n    ".join(["Calibration:"] + lines))


def luxonis_list_devices():
    devices = dai.Device.getAllAvailableDevices()

    for info in devices:
        with dai.Device(maxUsbSpeed=dai.UsbSpeed.SUPER_PLUS, nameOrDeviceId=info.deviceId) as device:
            logger.info(f"""
    Device Name: {device.getProductName()}.
    USB port: {info.name}.
    Device ID: {info.deviceId}.
    Connected cameras: {device.getCameraSensorNames()}.
    Platform: {info.platform}.
    info: {info}. {device.isPipelineRunning()=}

    {device.getConnectedCameraFeatures()=}
    """)

            log_eeprom_calibration(device)

            temp_data = device.getChipTemperature()
            logger.info(f"Average Temperature: {temp_data.average:.2f}°C")

            crash_dump = device.getCrashDump()
            crash_reports = crash_dump.crashReports

            if len(crash_reports) > 0:
                logger.info(f"Crash dump found! {[ss.context for crash_report in crash_reports for s in crash_report.threadCallstack for ss in s.callStack]}")
            else:
                logger.info("No crash dump found")

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    luxonis_list_devices()

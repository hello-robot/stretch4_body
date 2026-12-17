class SensorError(RuntimeError):
    """A sensor could not be opened, or stopped delivering data."""


class SensorTimeoutError(SensorError):
    """A requested stream did not deliver a new synchronized frame in time."""


class SensorConnectionError(SensorError):
    """The Stretch Body Server did not answer a request for sensor data."""

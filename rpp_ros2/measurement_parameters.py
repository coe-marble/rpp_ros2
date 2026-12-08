"""Axis selections and layout helpers for ROS measurement sources."""

from rpp_common.parameter_helpers import append_namespace

COORDINATES = (
    "x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz",
    "vroll", "vpitch", "vyaw", "ax", "ay", "az",
)
CHANNEL_AXES = {
    "pose": {"x", "y", "z"},
    "orientation": {"roll", "pitch", "yaw"},
    "angular_velocity": {"vroll", "vpitch", "vyaw"},
    "linear_acceleration": {"ax", "ay", "az"},
    "twist": {"vx", "vy", "vz"},
}
PLANAR_CONSTRAINTS = {"z", "roll", "pitch", "vz", "vroll", "vpitch", "az"}

# Coordinate kinds and quantities from rpp_interfaces/common/constants.capnp.
EUCLIDEAN, CONTINUOUS_ANGLE = 1, 2
LINEAR_POSITION, LINEAR_VELOCITY, LINEAR_ACCELERATION = 1, 2, 3
ANGULAR_POSITION, ANGULAR_VELOCITY = 4, 5
QUANTITIES = (
    (LINEAR_POSITION,) * 3 + (ANGULAR_POSITION,) * 3
    + (LINEAR_VELOCITY,) * 3 + (ANGULAR_VELOCITY,) * 3
    + (LINEAR_ACCELERATION,) * 3
)


def get_sensor_axes(sensor: str, *, simulation: bool = False) -> list[bool]:
    if sensor == "imu":
        selected = CHANNEL_AXES["orientation"] | CHANNEL_AXES["angular_velocity"]
        if not simulation:
            selected |= CHANNEL_AXES["linear_acceleration"]
    else:
        selected = CHANNEL_AXES[sensor]
    return [coordinate in selected for coordinate in COORDINATES]


def get_measurements(
        *, resource: str, channels: tuple[str, ...], constrain_to_planar: bool) -> list[dict]:
    if not resource:
        raise ValueError("The measurement resource must be nonempty")
    world_frame = append_namespace("map")
    body_frame = append_namespace("base_link")
    measurements = []
    for channel in channels:
        selected = CHANNEL_AXES[channel]
        if constrain_to_planar:
            selected = selected | PLANAR_CONSTRAINTS
        fields = [
            dict(
                name=f"{resource}.{coordinate}",
                kind=CONTINUOUS_ANGLE if 3 <= index < 6 else EUCLIDEAN,
                quantity=QUANTITIES[index],
                size=1,
                frameId=world_frame if index < 6 else body_frame,
                childFrameId=body_frame,
                resource=resource,
            )
            for index, coordinate in enumerate(COORDINATES)
            if coordinate in selected
        ]
        measurements.append(dict(fields=fields))
    return measurements

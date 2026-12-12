"""Static geometry of the Robonika Gazebo model, in the base_link frame."""

import math
import xml.etree.ElementTree as ET

import numpy as np


def _xyz(element):
    return np.fromstring(element.findtext("pose", "0 0 0"), sep=" ", count=3)


class MotorAllocator:
    """Map [lift, roll, pitch, yaw] to four nonnegative speed magnitudes."""

    def __init__(self, model_file, motors_file):
        model = ET.parse(model_file).getroot().find("model")
        motors = ET.parse(motors_file).getroot()
        # standard_vtol inertial offsets are zero or on unrotated links.
        # Include the forward displacement of the LiDAR in the CG.
        links = {link.get("name"): link for link in model.findall("link")}
        masses = [float(link.findtext("inertial/mass")) for link in links.values()]
        self.mass = sum(masses)
        origins = [_xyz(link) + _xyz(link.find("inertial")) for link in links.values()]
        cg = np.average(origins, axis=0, weights=masses)
        columns, limits = [], []
        for i in range(4):
            name = f"rotor_{i}"
            plugin = motors.find(f"plugin[linkName='{name}']")
            if (plugin is None or plugin.findtext("commandSubTopic") != f"motor_{i}"
                    or plugin.findtext("actuator_number") != "0"):
                raise ValueError(f"Unexpected direct motor mapping for {name}")
            x, y, _ = _xyz(links[name]) - cg
            k = float(plugin.findtext("motorConstant"))
            drag = float(plugin.findtext("momentConstant"))
            direction = {"ccw": 1, "cw": -1}[plugin.findtext("turningDirection")]
            columns.append(k * np.array([1.0, y, -x, -direction * drag]))
            limits.append(float(plugin.findtext("maxRotVelocity")))
        self.matrix = np.column_stack(columns)
        self.inverse = np.linalg.inv(self.matrix)
        self.limits_squared = np.square(limits)
        self.collective = self.inverse[:, 0]
        if not np.all(self.collective > 0) or not np.all(self.limits_squared > 0):
            raise ValueError("Invalid lift geometry or speed limits")
        self.max_lift = float(np.min(self.limits_squared / self.collective))

    def allocate(self, lift, torque):
        if not math.isfinite(lift) or not all(map(math.isfinite, torque)):
            raise ValueError("Invalid collective lift or torque")
        # Preserve collective lift. Scale the differential command as a unit
        # to avoid changing the requested torque direction when saturated.
        base = self.collective * min(self.max_lift, max(0.0, lift))
        delta = self.inverse[:, 1:] @ torque
        scale = 1.0
        for b, d, limit in zip(base, delta, self.limits_squared):
            if d > 0:
                scale = min(scale, (limit - b) / d)
            elif d < 0:
                scale = min(scale, -b / d)
        speeds = np.sqrt(np.clip(base + max(0.0, scale) * delta, 0, self.limits_squared))
        if not all(map(math.isfinite, speeds)):
            raise ValueError("Non-finite motor speed")
        # The longitudinal propeller is idle throughout multicopter flight.
        return (*speeds.tolist(), 0.0), scale < 1.0 or not 0 <= lift <= self.max_lift

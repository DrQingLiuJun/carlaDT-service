"""HAUT registration between XINGYING world metres and CARLA map metres.

The translation was set from 30 stationary samples on 2026-12-11.
The Rcar1 geometric centre aligned to the rightmost SVG lane (X=55.810811)
and the Rcar3 geometric centre to the lowest SVG lane (Y=11.770270).
A second stationary calibration on 2026-12-11 used Rcar1 and Rcar3 parked
nose to nose without contact. The CAD envelopes overlapped by about 18 mm
with the nominal offsets. Split the longitudinal residual evenly between
the two cars and leave about 1.5 mm of rendered clearance. The sample only
constrains their combined offset. See config/mocap_registration.json.
"""
import json
import math
import os
from pathlib import Path

REGISTRATION_PATH = Path(__file__).resolve().parents[1] / 'config/mocap_registration.json'
with REGISTRATION_PATH.open(encoding='utf-8') as source:
    REGISTRATION = json.load(source)

X_SCALE = float(os.environ.get('CARLADT_FLEET_X_SCALE', '15.50'))
X_OFFSET = float(os.environ.get('CARLADT_FLEET_X_OFFSET', REGISTRATION['map_origin_x']))
Y_SCALE = float(os.environ.get('CARLADT_FLEET_Y_SCALE', str(X_SCALE)))
Y_ANCHOR_MAP = float(os.environ.get('CARLADT_FLEET_Y_MAP', REGISTRATION['map_origin_y']))
Y_ANCHOR_MOCAP = float(os.environ.get('CARLADT_FLEET_Y_MOCAP', '0.0'))
Y_SIGN = float(os.environ.get('CARLADT_FLEET_Y_SIGN', '-1'))
TABLE_SIZE_M = (9.0, 3.2)
PHYSICAL_VEHICLE_M = (0.2778, 0.2014, 0.1822)
VEHICLE_CONTACT_TRIM_M = REGISTRATION.get('vehicle_contact_trim_m', {})
VEHICLE_CENTER_FORWARD_M = {
    car: offset + VEHICLE_CONTACT_TRIM_M.get(car, 0.0)
    for car, offset in REGISTRATION['vehicle_center_forward_m'].items()
}
GEOMETRIC_CENTER_FRAME = 'vehicle_geometric_center'


def mocap_to_map(x, y, yaw):
    """Transform a position already expressed in motion-capture world metres."""
    return (X_OFFSET + X_SCALE * x,
            Y_ANCHOR_MAP + Y_SIGN * Y_SCALE * (y - Y_ANCHOR_MOCAP),
            yaw * Y_SIGN)


def map_to_mocap(x, y, map_yaw):
    """Transform a position and heading to motion-capture world units."""
    return ((x - X_OFFSET) / X_SCALE,
            Y_ANCHOR_MOCAP + (y - Y_ANCHOR_MAP) / (Y_SIGN * Y_SCALE),
            map_yaw / Y_SIGN)


def rigid_to_center(car, x, y, yaw):
    """Move the reported rigid-body origin forward to the geometric centre."""
    distance = VEHICLE_CENTER_FORWARD_M.get(car, 0.0)
    return x + distance * math.cos(yaw), y + distance * math.sin(yaw)


def map_to_body_mocap(x, y, map_yaw, *, car=None):
    """Convert a geometric target to the reference point tracked on the vehicle."""
    center_x, center_y, yaw = map_to_mocap(x, y, map_yaw)
    distance = VEHICLE_CENTER_FORWARD_M.get(car, 0.0)
    return center_x - distance * math.cos(yaw), center_y - distance * math.sin(yaw), yaw


def display_frame():
    """Expose the map registration and physical dimensions to the browser."""
    return dict(x_scale=X_SCALE, x_offset=X_OFFSET,
                y_scale=Y_SCALE, y_sign=Y_SIGN,
                y_anchor_map=Y_ANCHOR_MAP, y_anchor_mocap=Y_ANCHOR_MOCAP,
                front_offset=0.0, vehicle_center_forward_m=VEHICLE_CENTER_FORWARD_M,
                sand_table_m=TABLE_SIZE_M, physical_vehicle_m=PHYSICAL_VEHICLE_M)

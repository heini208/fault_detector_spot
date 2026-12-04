"""ROS camera messages for sensing tests, with calibration and raw units explicit."""

import struct

from sensor_msgs.msg import CameraInfo, Image


def pinhole_camera_info(
    width, height, *, fx, fy, cx, cy, frame_id="", projection=False,
):
    """Build raw intrinsics and, when requested, matching processed intrinsics."""
    info = CameraInfo()
    info.header.frame_id = frame_id
    info.width = width
    info.height = height
    info.k = [
        fx, 0.0, cx,
        0.0, fy, cy,
        0.0, 0.0, 1.0,
    ]
    if projection:
        info.p = [
            fx, 0.0, cx, 0.0,
            0.0, fy, cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
    return info


def depth_image(
    values, width, height, *, encoding="32FC1", frame_id="",
    bigendian=False, step=None,
):
    """Encode millimetres for 16UC1 or metres for 32FC1, including row padding."""
    sample_format = {"16UC1": "H", "32FC1": "f"}[encoding]
    sample = struct.Struct((">" if bigendian else "<") + sample_format)
    step = step or width * sample.size
    rows = []
    for row_index in range(height):
        row = values[row_index * width:(row_index + 1) * width]
        rows.append(
            b"".join(
                sample.pack(int(value) if encoding == "16UC1" else value)
                for value in row
            )
            + bytes(step - width * sample.size)
        )
    image = Image()
    image.header.frame_id = frame_id
    image.width = width
    image.height = height
    image.encoding = encoding
    image.is_bigendian = bigendian
    image.step = step
    image.data = b"".join(rows)
    return image

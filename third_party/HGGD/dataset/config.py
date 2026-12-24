import logging

import numpy as np
import open3d as o3d

camera = 'realsense'
logging.warn(f'Using {camera} camera now!')
_custom_intrinsic = None


def set_custom_intrinsic(intrinsic):
    """Set the calibrated intrinsics of the input frame, without aliasing it."""
    global _custom_intrinsic
    if intrinsic is None:
        _custom_intrinsic = None
        return
    value = np.asarray(intrinsic, dtype=np.float64)
    if (value.shape != (3, 3) or not np.isfinite(value).all()
            or value[0, 0] <= 0 or value[1, 1] <= 0
            or not np.allclose(value[2], [0, 0, 1])):
        raise ValueError('Expected a finite 3x3 calibrated intrinsic matrix')
    _custom_intrinsic = value.copy()


def get_camera_intrinsic(camera=camera):
    if _custom_intrinsic is not None:
        return _custom_intrinsic.copy()
    if camera == 'kinect':
        intrinsics = np.array([[631.55, 0, 638.43], [0, 631.21, 366.50],
                               [0, 0, 1]])
    elif camera == 'realsense':
        intrinsics = np.array([[927.17, 0, 651.32], [0, 927.37, 349.62],
                               [0, 0, 1]])
    else:
        raise ValueError(
            'Camera format must be either "kinect" or "realsense".')
    return intrinsics


# # realsense
# intrinsics = np.array([[927.16973877, 0, 651.31506348],
#                        [0, 927.36688232, 349.62133789], [0, 0, 1]])

# # kinect
# intrinsics = np.array([[631.55, 0, 638.43],
#                        [0, 631.21, 366.50], [0, 0, 1]])

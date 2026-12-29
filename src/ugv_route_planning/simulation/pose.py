"""Pure conversions of PhysX XYZW poses and fixed-joint anchors."""
import math


def pose(state):
    x, y, z, qx, qy, qz, qw = state
    # Root's visual/drive front is +Y in bbd1fa2, not the usual +X.
    heading = math.atan2(1-2*(qx*qx+qz*qz), 2*(qx*qy-qw*qz))
    roll = math.atan2(2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy))
    pitch = math.asin(max(-1., min(1., 2*(qw*qy-qz*qx))))
    return x, y, z, heading, roll, pitch


def rotate(q, v):
    x, y, z, w = q
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def anchor(state, local):
    offset = rotate(state[3:], local)
    return tuple(state[i]+offset[i] for i in range(3))

"""Append-only scans shared by the Isaac container and a read-only ROS process."""
import json
import time

from .lidar import (BASE_FRAME, BEAMS, MOUNT, PERIOD_NS, RANGE_MAX, RANGE_MIN, RATE_HZ,
                    SCAN_FRAME, SCHEMA, WORLD_FRAME, Scan, acquire, ros_base_pose, sample_stride)


def profile(source):
    return dict(schema=SCHEMA, source=source, beams=BEAMS, rate_hz=RATE_HZ,
                range_m=[RANGE_MIN, RANGE_MAX], mount_xyz_m=list(MOUNT),
                truth_frame=WORLD_FRAME, base_frame=BASE_FRAME, scan_frame=SCAN_FRAME)


class ScanWriter:
    def __init__(self, stream, source):
        self.stream = stream
        self.count = 0
        self.returns = 0
        self.info = profile(source)
        self._write(self.info)

    def _write(self, record):
        self.stream.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")
        self.stream.flush()

    def append(self, scan):
        scan.validate()
        if scan.stamp_ns != (self.count + 1)*PERIOD_NS:
            raise ValueError("Missing or repeated scan")
        self._write(vars(scan))
        self.count += 1
        self.returns += sum(r is not None for r in scan.ranges_m)

    def finish(self):
        if not self.count or not self.returns:
            raise RuntimeError("No LiDAR returns. Check scene queries and run duration.")
        summary = dict(scans=self.count, valid_returns=self.returns)
        self._write(summary)
        return summary


class SurfaceLog:
    """Optional diagnostic file. Keep collision identities out of sensor observations."""
    def __init__(self, stream):
        self.stream = stream
        self.paths = []

    def append(self, scan):
        if len(self.paths) != BEAMS:
            raise ValueError("Expected one surface query per beam")
        paths = [path if r is not None else None for path, r in zip(self.paths, scan.ranges_m)]
        if any(r is not None and not path for path, r in zip(paths, scan.ranges_m)):
            raise ValueError("No collider for a valid return")
        self.stream.write(json.dumps([scan.stamp_ns, paths], separators=(",", ":")) + "\n")
        self.paths.clear()


class PhysxRecorder(ScanWriter):
    def __init__(self, stream, dt, cast):
        self.stride = sample_stride(dt)
        self.cast = cast
        super().__init__(stream, "physx_raycast_all")

    def step(self, step, body):
        if step % self.stride == 0:
            stamp = step // self.stride * PERIOD_NS
            scan = acquire(stamp, ros_base_pose(body), self.cast)
            self.append(scan)
            return scan
        return None


def read_scans(stream, follow=False, idle_timeout=60.0):
    """Check schema, sequence, and explicit end marker. Never parse a partial line."""
    count = returns = 0
    header = None
    pending = ""
    deadline = time.monotonic() + idle_timeout
    while True:
        pending += stream.readline()
        if not pending.endswith("\n"):
            if not follow:
                raise ValueError("Incomplete scan log")
            if time.monotonic() > deadline:
                raise TimeoutError("Timed out waiting for the next scan or end marker")
            time.sleep(0.01)
            continue
        row = json.loads(pending)
        pending = ""
        if not isinstance(row, dict):
            raise ValueError("Expected a JSON record")
        if header is None:
            source = row.get("source")
            if source not in ("physx_raycast_all", "analytic_xy") or row != profile(source):
                raise ValueError("Unsupported scan profile")
            header = row
        elif "scans" in row:
            if not returns or row != dict(scans=count, valid_returns=returns):
                raise ValueError("Invalid scan summary")
            if stream.readline():
                raise ValueError("Trailing records")
            return
        else:
            if (set(row) != {"stamp_ns", "truth", "ranges_m"}
                    or not isinstance(row["truth"], list) or not isinstance(row["ranges_m"], list)):
                raise ValueError("Invalid scan record")
            scan = Scan(row["stamp_ns"], tuple(row["truth"]), tuple(row["ranges_m"]))
            scan.validate()
            count += 1
            if scan.stamp_ns != count*PERIOD_NS:
                raise ValueError("Non-contiguous scan timestamps")
            returns += sum(r is not None for r in scan.ranges_m)
            yield scan
        deadline = time.monotonic() + idle_timeout

"""Local LiDAR-to-map registration for the last few centimeters of an r01 approach."""

import math

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import least_squares


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, -s), (s, c)))


class ScanRefinement:
    def __init__(self, occupancy):
        info = occupancy.info
        self.resolution = info.resolution
        p, q = info.origin.position, info.origin.orientation
        if abs(q.z) > 1e-6 or abs(q.w-1) > 1e-6:
            raise ValueError("Scan refinement requires an axis-aligned occupancy grid")
        self.origin = np.array((p.x, p.y))
        cells = np.array(occupancy.data).reshape(info.height, info.width)
        occupied = cells >= 65
        self.field = self.resolution * (
            distance_transform_edt(~occupied) - distance_transform_edt(occupied)
        )

    def fit(self, scan, seed, mount):
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + scan.angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges > .35) & (ranges < scan.range_max-.15)
        angles, ranges = angles[valid][::2], ranges[valid][::2]
        if ranges.size < 25:
            raise RuntimeError("Too few mapped LiDAR returns for terminal registration")
        points = ranges[:, None] * np.stack((np.cos(angles), np.sin(angles)), axis=1)
        points = points @ rotation(mount[2]).T + mount[:2]

        def distances(delta, endpoints):
            world = endpoints @ rotation(seed[2]+delta[2]).T + seed[:2] + delta[:2]
            grid = (world-self.origin) / self.resolution - .5
            return map_coordinates(self.field, grid[:, ::-1].T, order=1, mode="constant", cval=.5)

        # Conservative collision projections include surfaces at other heights.
        # Keep near-map returns and require evidence from enough of the scan.
        mask = abs(distances(np.zeros(3), points)) < .14
        if np.count_nonzero(mask) < max(25, .35*len(points)):
            raise RuntimeError(f"Too few scan-to-map correspondences: {sum(mask)}/{len(mask)}")
        matched = points[mask]
        fitted = least_squares(lambda delta: distances(delta, matched), np.zeros(3),
                               bounds=([-.18, -.18, -.10], [.18, .18, .10]),
                               loss="soft_l1", f_scale=.045, max_nfev=45)
        scales = np.array((1., 1., 1./max(np.median(ranges[mask]), 1.)))
        spectrum = np.linalg.svd(fitted.jac * scales, compute_uv=False)
        condition = spectrum[-1] / max(spectrum[0], 1e-12)
        median = np.median(abs(fitted.fun))
        if not fitted.success or np.any(fitted.active_mask) or condition < .06 or median > .060:
            raise RuntimeError(f"LiDAR registration rejected: solver={fitted.status}, "
                               f"at_bound={bool(np.any(fitted.active_mask))}, "
                               f"conditioning={condition:.3f}, median_error={median:.3f} m")
        return seed + fitted.x

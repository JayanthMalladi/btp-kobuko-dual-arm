"""Shelf back-board detection from a 2D scan. Pure Python, no ROS imports, so
it can be unit tested offline against real logged scans.

The board is a free-standing 0.40 m wide panel. Two properties identify it:
  * its physical width, computed from angular span and range;
  * depth contrast - it stands proud of whatever is behind it.

Clusters MUST be split on range discontinuity. Splitting only on invalid or
out-of-window beams merges the board with the wall behind it into one blob
metres wide, which then fails the width test and throws the real board away.
"""
import math


def norm_ang(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def find_board(ranges, angle_min, angle_increment, range_min, range_max,
               max_range=2.5, half_fov=1.0, gap=0.15,
               width_lo=0.15, width_hi=0.70, contrast=0.4, min_beams=3):
    """Return ((bearing, range), rejects) - bearing/range of the nearest
    accepted board-like cluster, or (None, rejects) if nothing qualifies.
    `rejects` is a list of human-readable strings explaining each rejection.
    """
    n = len(ranges)
    rejects = []
    if n == 0:
        return None, rejects

    def rng(i):
        r = ranges[i % n]
        if r is None:
            return None
        try:
            if math.isnan(r) or math.isinf(r):
                return None
        except TypeError:
            return None
        return r if range_min < r < range_max else None

    clusters = []
    cur = []
    prev_r = None
    for i in range(n):
        ang = norm_ang(angle_min + i * angle_increment)
        r = rng(i)
        good = (abs(ang) <= half_fov and r is not None and r < max_range)
        if good:
            if prev_r is not None and abs(r - prev_r) > gap and cur:
                clusters.append(cur)
                cur = []
            cur.append((i, ang, r))
            prev_r = r
        else:
            if cur:
                clusters.append(cur)
                cur = []
            prev_r = None
    if cur:
        clusters.append(cur)

    valid = []
    for c in clusters:
        angs = [a for _, a, _ in c]
        rmin = min(r for _, _, r in c)
        bear = sum(angs) / len(angs)
        if len(c) < min_beams:
            rejects.append(f'bearing {bear:+.2f} rng {rmin:.2f}: only '
                           f'{len(c)} beams')
            continue
        span = max(angs) - min(angs)
        width = 2.0 * rmin * math.tan(span / 2.0)
        if not (width_lo < width < width_hi):
            rejects.append(f'bearing {bear:+.2f} rng {rmin:.2f}: width '
                           f'{width:.2f} m outside {width_lo}-{width_hi}')
            continue
        before = rng(c[0][0] - 1)
        after = rng(c[-1][0] + 1)
        edge_r = max(c[0][2], c[-1][2])

        def stands_out(nb):
            return nb is None or nb > edge_r + contrast
        if not (stands_out(before) and stands_out(after)):
            rejects.append(f'bearing {bear:+.2f} rng {rmin:.2f} width '
                           f'{width:.2f}: no depth contrast')
            continue
        valid.append((bear, rmin))
    if not valid:
        return None, rejects
    return min(valid, key=lambda br: br[1]), rejects

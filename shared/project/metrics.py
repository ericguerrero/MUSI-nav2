"""Numbers of one delivery lap, from the log of project_node.py.

    python3 metrics.py run.csv [--w-max 3.0]

The lap starts at the first logged pose and is complete when the robot has gone once round
LAP_CORNERS, less END_TOL (a node that stops at the start point stops just short of it). The numbers cover that lap only; a run that never completes it is reported as such.
Cross-track error: positive when the robot is on the right of the path (it must turn left).
Heading error: path direction minus robot heading. Measurement only: no controller here.
"""
import argparse
import csv
import math

from geometry import LAP_CORNERS

END_TOL = 0.25        # m: a fast robot cuts the last corner and stops short of the start
WINDOW_BACK = 0.3     # m
WINDOW_AHEAD = 1.0    # m


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def segments(points):
    """Closed path as (start, direction, length, arc length at start)."""
    out, s = [], 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]):
        length = math.hypot(x1 - x0, y1 - y0)
        out.append(((x0, y0), (x1 - x0, y1 - y0), length, s))
        s += length
    return out, s


def closest(x, y, segs, total, last_s=None):
    """Cross-track error, path heading and arc length of the closest point.

    After the first pose, only points from WINDOW_BACK behind to WINDOW_AHEAD ahead of the last
    closest point count: a robot that cuts the inner corner of the L is otherwise matched to the
    wrong leg of the lap."""
    best = None
    for (x0, y0), (dx, dy), length, s0 in segs:
        u = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / length ** 2))
        if last_s is not None:   # clip u to the window on this segment
            u_lo = ((last_s - WINDOW_BACK - s0 + total / 2) % total - total / 2) / length
            u_hi = ((last_s + WINDOW_AHEAD - s0 + total / 2) % total - total / 2) / length
            if u_hi < 0 or u_lo > 1:
                continue
            u = max(u_lo, 0.0, min(u, u_hi, 1.0))
        qx, qy = x0 + u * dx, y0 + u * dy
        d = math.hypot(qx - x, qy - y)
        if best is None or d < best[0]:
            th = math.atan2(dy, dx)
            e_ct = -math.sin(th) * (qx - x) + math.cos(th) * (qy - y)
            best = (d, e_ct, th, (s0 + u * length) % total)
    return best[1:] if best else closest(x, y, segs, total)


def lap(rows, segs, total):
    """Rows of the first lap, with their errors. Progress is unwrapped across the start point."""
    out, progress, last_s = [], 0.0, None
    for r in rows:
        e_ct, th_p, s = closest(r['x'], r['y'], segs, total, last_s)
        if last_s is not None:
            ds = s - last_s
            ds += total if ds < -total / 2 else -total if ds > total / 2 else 0.0
            progress += ds
        last_s = s
        out.append((r, e_ct, wrap(th_p - r['theta'])))
        if progress >= total - END_TOL:
            return out, True
    return out, False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--w-max', type=float, default=3.0, help='turn-rate limit of your node, rad/s')
    args = ap.parse_args()
    with open(args.log) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    segs, total = segments(list(LAP_CORNERS))
    data, done = lap(rows, segs, total)
    e = [d[1] for d in data]
    h = [d[2] for d in data]
    xy = [(d[0]['x'], d[0]['y']) for d in data]
    driven = sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))
    at_limit = sum(abs(d[0]['w_cmd']) >= 0.99 * args.w_max for d in data) / len(data)
    print(f"lap completed        {'yes' if done else 'NO: numbers cover the run so far'}")
    print(f"lap time             {data[-1][0]['t'] - data[0][0]['t']:.1f} s")
    print(f"max |e_ct|           {100 * max(map(abs, e)):.1f} cm")
    print(f"RMS e_ct             {100 * math.sqrt(sum(x * x for x in e) / len(e)):.1f} cm")
    print(f"RMS e_theta          {math.degrees(math.sqrt(sum(x * x for x in h) / len(h))):.1f} deg")
    print(f"driven / path length {driven:.2f} / {total:.2f} m")
    print(f"w at its limit       {100 * at_limit:.0f} % of the steps")
    print(f"solve time, max      {max(d[0]['solve_ms'] for d in data):.1f} ms")


if __name__ == '__main__':
    main()

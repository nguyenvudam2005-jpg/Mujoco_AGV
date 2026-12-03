"""Time-parameterized geometric references, SI units and fixed world yaw."""
import math


def make_path(shape, length, width, loops, origin):
    if not all(math.isfinite(x) and x > 0 for x in (length, width)):
        raise ValueError('dimensions must be finite and positive')
    if not isinstance(loops, int) or not 1 <= loops <= 50:
        raise ValueError('loops must be an integer from 1 to 50')
    paths = {
        'line': [(0, 0), (length, 0)],
        'square': [(0, 0), (length, 0), (length, length), (0, length), (0, 0)],
        'rectangle': [(0, 0), (length, 0), (length, width), (0, width), (0, 0)],
        'l': [(0, 0), (length, 0), (length, width)],
        'triangle': [(0, 0), (length, 0), (length / 2, length * math.sqrt(3) / 2), (0, 0)],
    }
    if shape not in paths: raise ValueError('unknown shape')
    path = paths[shape]
    # Open paths repeat in opposite directions so that no discontinuous jump is introduced.
    points = [path[0]]
    for index in range(loops):
        segment = path if shape not in ('line', 'l') or index % 2 == 0 else list(reversed(path))
        points.extend(segment[1:])
    ox, oy = origin
    if not math.isfinite(ox) or not math.isfinite(oy): raise ValueError('invalid origin')
    return [(ox + x, oy + y) for x, y in points]


def reference(points, speed, elapsed, max_accel=0.4):
    if not math.isfinite(speed) or speed <= 0 or not math.isfinite(elapsed) or elapsed < 0 or not math.isfinite(max_accel) or max_accel <= 0:
        raise ValueError('invalid speed or elapsed time')
    passed = 0.0
    for i, (a, b) in enumerate(zip(points[:-1], points[1:])):
        distance = math.hypot(b[0] - a[0], b[1] - a[1])
        duration = max(1.5 * distance / speed, math.sqrt(6 * distance / max_accel))
        if elapsed < passed + duration:
            u = (elapsed - passed) / duration
            smooth = u * u * (3 - 2 * u)
            return (a[0] + (b[0] - a[0]) * smooth, a[1] + (b[1] - a[1]) * smooth), i + 1, False
        passed += duration
    return points[-1], len(points) - 1, True


def path_duration(points, speed, max_accel=0.4):
    if not math.isfinite(speed) or speed <= 0 or not math.isfinite(max_accel) or max_accel <= 0:
        raise ValueError('invalid trajectory limits')
    return sum(max(1.5 * math.dist(a, b) / speed, math.sqrt(6 * math.dist(a, b) / max_accel))
               for a, b in zip(points[:-1], points[1:]))


def settling_ready(position_error, yaw_error, velocity, wheels, position_tolerance,
                   yaw_tolerance, linear_limit, yaw_rate_limit, wheel_limit):
    """Instantaneous settle predicate; caller must additionally enforce a dwell."""
    if velocity is None or wheels is None or len(wheels) != 4:
        return False
    values = (position_error, yaw_error, *velocity, *wheels)
    if not all(math.isfinite(x) for x in values): return False
    return (position_error <= position_tolerance and abs(yaw_error) <= yaw_tolerance and
            math.hypot(velocity[0], velocity[1]) <= linear_limit and
            abs(velocity[2]) <= yaw_rate_limit and max(abs(w) for w in wheels) <= wheel_limit)


def settling_window(since, ready, elapsed, dwell):
    if not ready: return None, False
    if since is None: since = elapsed
    return since, elapsed - since >= dwell


def slew(previous, desired, dt, max_linear_accel=0.4, max_yaw_accel=1.0):
    dx, dy = desired[0] - previous[0], desired[1] - previous[1]
    norm = math.hypot(dx, dy); bound = max_linear_accel * max(0.0, dt)
    if norm > bound and norm > 0: dx *= bound / norm; dy *= bound / norm
    dw = max(-max_yaw_accel*dt, min(max_yaw_accel*dt, desired[2]-previous[2]))
    return previous[0]+dx, previous[1]+dy, previous[2]+dw

"""Independent NumPy evaluation of cubic uniform B-splines and cuboid distances."""
import numpy as np


def cubic(q, h, t):
    """t can be any 1-D sample array. Use the right-hand jerk at internal knots."""
    q = np.asarray(q, dtype=float)
    t = np.asarray(t, dtype=float)
    n = q.shape[0] - 3
    if n < 1 or h <= 0 or q.shape[1] != 3 or not np.isfinite(q).all():
        raise ValueError("Malformed uniform spline")
    u = np.clip(t / h, 0, n)
    i = np.minimum(np.floor(u+1e-10).astype(int), n-1)
    w = (u - i)[:, None]
    p0, p1, p2, p3 = (q[i+k] for k in range(4))
    d = (p0 + 4*p1 + p2)/6
    c = (-p0 + p2)/2
    b = (p0 - 2*p1 + p2)/2
    a = (-p0 + 3*p1 - 3*p2 + p3)/6
    return (((a*w+b)*w+c)*w+d, ((3*a*w+2*b)*w+c)/h,
            (6*a*w+2*b)/h**2, 6*a/h**3)


def sample(q, h, max_dt=0.002):
    count = max(1, int(np.ceil(h / max_dt)))
    times = np.arange((len(q)-3)*count+1)/count*h
    return (times, *cubic(q, h, times))


def segment_jerk(q, h, stop=None):
    """Exact time integral over complete spans and any final partial span."""
    if stop is None:
        stop = (len(q)-3)*h
    lengths = np.clip(stop-np.arange(len(q)-3)*h, 0., h)
    j = np.diff(q, n=3, axis=0)/h**3
    return float(lengths @ np.einsum("ij,ij->i", j, j))


def distance(points, boxes):
    """Euclidean center-to-solid distance in m. Interior points have distance 0."""
    x = np.asarray(points)
    d2 = np.full(len(x), np.inf)
    for box in np.asarray(boxes):
        delta = np.maximum(0., np.maximum(box[:3]-x, x-box[3:]))
        d2 = np.minimum(d2, np.einsum("ij,ij->i", delta, delta))
    return np.sqrt(d2)


def path_length(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def controls(row):
    return np.fromstring(row["controls"], sep=" ", dtype=float).reshape(-1, 3)


def describe(row, scene):
    q, h = controls(row), float(row["h"])
    t, x, v, a, j = sample(q, h)
    dur = (len(q)-3)*h
    jc = segment_jerk(q, h)
    diff = abs(float(row["jerk"])-jc)
    assert diff <= 1e-7 * (1+jc)
    dv, da, dj = (np.linalg.norm(s, axis=1) for s in (v, a, j))
    assert abs(dj.max()-float(row["peak_jerk"])) < 1e-6
    clearance = distance(x, scene["boxes"]).min()
    err = float(np.linalg.norm(x[-1]-scene["goal"]))
    start_err = float(np.linalg.norm(x[0]-scene["start"]))
    gap = float(row["v_bound"])*np.max(np.diff(t))*0.5
    # Never use sample spacing as a continuous collision certificate. The stronger
    # full-grid test is made on the actual planner map by the C++ routine.
    valid = (float(row["band"]) >= 0 and err < .20 and start_err < .20)
    return dict(id=row["id"], family=scene["family"], mode=row["mode"],
                status=row["status"], valid=int(valid), band=float(row["band"]),
                weight=float(row["weight"]), alpha=float(row["alpha"]), shift=float(row["shift"]),
                trials=int(row["trials"]), n=len(q), h=h, time=dur, length=path_length(x),
                min_distance=clearance, distance_error_bound=gap, jerk=jc, peak_jerk=dj.max(),
                peak_speed=dv.max(), peak_acc=da.max(), start_error=start_err,
                goal_error=err, end_speed=dv[-1], start_speed=dv[0],
                v_bound=float(row["v_bound"]), a_bound=float(row["a_bound"]),
                v_axis=float(row["v_axis"]), a_axis=float(row["a_axis"]))


def paired_ci(x, seed=20261220, count=10000):
    """Percentile bootstrap for a mean; one independent task/scene per entry."""
    a = np.asarray(x, dtype=float)
    if not len(a):
        return [None, None]
    rnd = np.random.RandomState(seed)
    means = a[rnd.randint(0, len(a), (count, len(a)))].mean(axis=1)
    return np.percentile(means, [2.5, 97.5]).tolist()

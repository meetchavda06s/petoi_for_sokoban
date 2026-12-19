"""Shortest collision-free route for the robot centre: visibility graph + Dijkstra.

Obstacles are circles (x, y, R) or (x, y, R_pass, R_turn), already grown by cup radius + robot size +
clearance, so the route keeps exactly that gap and nothing more:
  R_pass: walking straight past (half the robot's width),
  R_turn: where the robot turns on the spot (the claw swings round: its reach).
Waypoints (where it turns) keep R_turn, straight legs keep R_pass. An optional rectangle is a keep-out
area (not used for the paper any more: the Petoi may cross it between the cups).
"""
import heapq
import math

EPS = 1.0   # mm: waypoints around the rectangle sit this far outside it


def seg_hits_circle(a, b, c):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy or 1e-9
    t = max(0.0, min(1.0, ((c[0] - a[0]) * dx + (c[1] - a[1]) * dy) / l2))
    return math.hypot(a[0] + t * dx - c[0], a[1] + t * dy - c[1]) < c[2] - 1e-6


def seg_hits_rect(a, b, r):
    """True if the segment goes through the inside of the rectangle (touching the edge is fine)."""
    x0, y0, x1, y1 = r
    dx, dy = b[0] - a[0], b[1] - a[1]
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
        if abs(p) < 1e-12:
            if q <= 1e-6:
                return False
        else:
            t = q / p
            if p < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
    return t1 - t0 > 1e-9


def inside_rect(p, r, tol=1e-6):
    return r[0] + tol < p[0] < r[2] - tol and r[1] + tol < p[1] < r[3] - tol


def clear(a, b, circles, rect):
    return not any(seg_hits_circle(a, b, c[:3]) for c in circles) and not (rect and seg_hits_rect(a, b, rect))


def turn_r(c):
    return c[3] if len(c) > 3 else c[2]


def route(start, goal, circles, rect=None, n=16, bounds=None):
    """Waypoints from start to goal (start not included), or None if there is no route.
    bounds = (x0, y0, x1, y1): the floor; waypoints outside it are never used (glass edge, wall).
    A start inside the rectangle first walks straight out through the nearest side."""
    start = tuple(start)
    # an obstacle the robot already stands in (it drifted, or another robot came close) is shrunk to just
    # outside the robot: otherwise every segment from the start hits it and the robot could never walk away
    d0 = lambda c: math.dist(start, c[:2]) - 1.0
    circles = [(c[0], c[1], min(c[2], d0(c)), min(turn_r(c), max(d0(c), c[2]))) for c in circles]
    circles = [c for c in circles if c[2] > 0]
    first = []
    if rect and inside_rect(start, rect):
        x, y = start
        sides = [(x - rect[0], (rect[0] - EPS, y)), (rect[2] - x, (rect[2] + EPS, y)),
                 (y - rect[1], (x, rect[1] - EPS)), (rect[3] - y, (x, rect[3] + EPS))]
        start = min(sides)[1]
        first = [start]
    if rect and inside_rect(goal, rect):
        return None
    k = 1.0 / math.cos(math.pi / n)      # polygon drawn around each circle, never inside it
    pts = [start, tuple(goal)]
    for c in circles:
        x, y, R = c[0], c[1], turn_r(c) + 1.0
        pts += [(x + R * k * math.cos(2 * math.pi * j / n), y + R * k * math.sin(2 * math.pi * j / n))
                for j in range(n)]
    if rect:
        x0, y0, x1, y1 = rect
        pts += [(x0 - EPS, y0 - EPS), (x1 + EPS, y0 - EPS), (x1 + EPS, y1 + EPS), (x0 - EPS, y1 + EPS)]
    pts = [p for i, p in enumerate(pts)
           if i < 2 or (all(math.dist(p, c[:2]) >= turn_r(c) - 1e-6 for c in circles)
                        and not (rect and inside_rect(p, rect))
                        and (bounds is None or (bounds[0] <= p[0] <= bounds[2] and bounds[1] <= p[1] <= bounds[3])))]
    dist, prev, pq = {0: 0.0}, {}, [(0.0, 0)]
    while pq:
        d, i = heapq.heappop(pq)
        if i == 1:
            break
        if d > dist[i]:
            continue
        for j, q in enumerate(pts):
            if j != i and clear(pts[i], q, circles, rect):
                nd = d + math.dist(pts[i], q)
                if nd < dist.get(j, math.inf):
                    dist[j], prev[j] = nd, i
                    heapq.heappush(pq, (nd, j))
    if 1 not in dist:
        return None
    path, i = [], 1
    while i != 0:
        path.append(pts[i])
        i = prev[i]
    return first + path[::-1]


def length(start, path):
    pts = [tuple(start)] + list(path)
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


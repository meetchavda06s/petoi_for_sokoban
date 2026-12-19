"""The printed A3 field: node positions, border nodes and the spots the Petoi stands on.

Field frame (mm): origin = paper corner 0, x along a row (towards corner 1), y along a column
(towards corner 3). Node (row, col) lies at first_node + pitch * (col, row); row 0 / col 0 is the
node next to corner 0.
"""
import math


class Field:
    def __init__(self, fc):
        self.cols, self.rows = int(fc.cols), int(fc.rows)
        self.pitch = float(fc.pitch_mm)
        self.w, self.h = map(float, fc.size_mm)
        self.x0, self.y0 = map(float, fc.first_node_mm)

    def corners(self):
        return {0: (0.0, 0.0), 1: (self.w, 0.0), 2: (self.w, self.h), 3: (0.0, self.h)}

    def calib_points(self):
        """The 4 outer grid crossings, in click order: nodes (0,0), (0,cols-1), (rows-1,cols-1), (rows-1,0).
        Their black crosses are sharper to click than the paper corners."""
        r, c = self.rows - 1, self.cols - 1
        return {i: self.xy(rc) for i, rc in enumerate([(0, 0), (0, c), (r, c), (r, 0)])}

    def valid(self, rc):
        return 0 <= rc[0] < self.rows and 0 <= rc[1] < self.cols

    def xy(self, rc):
        return (self.x0 + self.pitch * rc[1], self.y0 + self.pitch * rc[0])

    def nodes(self):
        return {(r, c): self.xy((r, c)) for r in range(self.rows) for c in range(self.cols)}

    def normals(self, rc):
        """Unit vectors pointing out of the paper from the sides this node touches (empty = inner node)."""
        r, c = rc
        out = []
        if c == 0:
            out.append((-1.0, 0.0))
        if c == self.cols - 1:
            out.append((1.0, 0.0))
        if r == 0:
            out.append((0.0, -1.0))
        if r == self.rows - 1:
            out.append((0.0, 1.0))
        return out

    def reachable(self, rc):
        return bool(self.normals(rc))

    def nearest(self, xy, max_mm):
        """Node (row, col) nearest to xy, or None if none is within max_mm."""
        best = min(self.nodes().items(), key=lambda kv: math.dist(kv[1], xy))
        return best[0] if math.dist(best[1], xy) <= max_mm else None

    def rect(self, margin=0.0):
        """Paper rectangle (x0, y0, x1, y1) grown by margin on every side."""
        return (-margin, -margin, self.w + margin, self.h + margin)

    def spot_xy(self, node, direction, reach, extra=0.0):
        d = reach + extra
        return (node[0] + direction[0] * d, node[1] + direction[1] * d)

    def spot(self, rc, normal, reach, extra=0.0):
        """Marker position that is `reach` (+ extra) from the node, straight out along `normal`."""
        x, y = self.xy(rc)
        d = reach + extra
        return (x + normal[0] * d, y + normal[1] * d)

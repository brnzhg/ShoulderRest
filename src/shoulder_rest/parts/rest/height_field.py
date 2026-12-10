"""Rest undersides as height fields: sample a shoulder from above, shape the samples, fit one surface.

A rest body hangs over the shoulder from its Z=0 mounting face, so its
underside is a height field over the body's XY footprint. Sampling the
shoulder cutter along vertical lines and fitting a single smooth B-spline
surface through the samples gives an underside that:

- follows only the shoulder's upper surface, so it never hooks under an
  overhang the rest could not be lifted off;
- never falls more steeply than ``MAX_SLOPE``, so it bridges where the
  shoulder drops away (or ends) instead of following it down;
- can be shaped numerically before fitting, for example levelled off with a
  floor and a smooth blend, instead of with Boolean cuts and fillets that
  depend on how the scan happens to meet them;
- is one face, so later fillets along its outline meet no seams;
- can carry its own rounded outline (``round_outline``), so the body needs
  no fillet where the underside meets its side walls.

Lengths are in millimeters. The fitted surface passes through every
sample; detail finer than the sample spacing is smoothed away.
"""

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from build123d import Face, Shape, Solid
from numpy.typing import NDArray
from OCP.BRep import BRep_Tool  # type: ignore[import-untyped]
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace  # type: ignore[import-untyped]
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism  # type: ignore[import-untyped]
from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface  # type: ignore[import-untyped]
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt, gp_Vec  # type: ignore[import-untyped]
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector  # type: ignore[import-untyped]

try:  # OCP 7.9 and later
    from OCP.collections import Array2_double  # type: ignore[import-untyped]
except ImportError:
    from OCP.TColStd import TColStd_Array2OfReal as Array2_double  # type: ignore[import-untyped]

Grid = NDArray[np.float64]

OVERSHOOT = 0.1
"""How far a fitted surface may stray beyond its samples' range, as a fraction of it."""
MAX_SLOPE = 2.0
"""Steepest underside, in mm of height per mm across; about 63 degrees."""


@dataclass(frozen=True)
class HeightField:
    """Heights ``z[i, j]`` at ``(xs[i], ys[j])`` on a regular grid of ``spacing`` mm."""

    xs: Grid
    ys: Grid
    z: Grid

    @property
    def spacing(self) -> float:
        return float(self.xs[1] - self.xs[0])

    @classmethod
    def grid(cls, bounds: tuple[float, float, float, float], spacing: float) -> "HeightField":
        """An empty (NaN) field covering ``(min_x, min_y, max_x, max_y)``."""
        min_x, min_y, max_x, max_y = bounds
        xs = np.arange(min_x, max_x + spacing, spacing)
        ys = np.arange(min_y, max_y + spacing, spacing)
        if len(xs) < 4 or len(ys) < 4:
            raise ValueError("Height field needs at least four samples along each axis")
        return cls(xs, ys, np.full((len(xs), len(ys)), np.nan))

    def points(self) -> tuple[Grid, Grid]:
        """X and Y of every sample, shaped like ``z``."""
        x, y = np.meshgrid(self.xs, self.ys, indexing="ij")
        return x, y

    def with_z(self, z: Grid) -> "HeightField":
        return HeightField(self.xs, self.ys, z)


def sample_top(shape: Shape, field: HeightField) -> HeightField:
    """Z of the highest point of ``shape`` on each vertical line; NaN where a line misses it."""
    top = shape.bounding_box().max.Z + 1
    span = top - shape.bounding_box().min.Z + 1
    intersector = IntCurvesFace_ShapeIntersector()
    intersector.Load(shape.wrapped, 1e-4)
    down = gp_Dir(0, 0, -1)
    z = np.full(field.z.shape, np.nan)
    for i, x in enumerate(field.xs):
        for j, y in enumerate(field.ys):
            intersector.Perform(gp_Lin(gp_Pnt(float(x), float(y), top), down), 0, span)
            if intersector.IsDone() and intersector.NbPnt():
                z[i, j] = max(intersector.Pnt(k).Z() for k in range(1, intersector.NbPnt() + 1))
    return field.with_z(z)


def limit_slope(field: HeightField, max_slope: float = MAX_SLOPE) -> HeightField:
    """Raise samples until no slope exceeds ``max_slope``; missed samples are filled the same way.

    Each sample becomes the highest point of the downward cones of slope
    ``max_slope`` hung from every hit. Heights only rise, so a rest built on
    the result never cuts into what was sampled.
    """
    z = field.z
    hit = ~np.isnan(z)
    if not hit.any():
        raise ValueError("The shoulder lies nowhere under the rest's footprint")
    hit_i, hit_j = np.nonzero(hit)
    hit_z = z[hit_i, hit_j]
    all_i, all_j = np.indices(z.shape).reshape(2, -1)
    limited = np.empty(all_i.shape)
    for start in range(0, len(all_i), 256):
        i, j = all_i[start:start + 256], all_j[start:start + 256]
        distance = np.hypot(i[:, None] - hit_i[None], j[:, None] - hit_j[None]) * field.spacing
        limited[start:start + 256] = np.max(hit_z[None] - max_slope * distance, axis=1)
    return field.with_z(limited.reshape(z.shape))


def smooth_max(a: Grid, b: Grid, blend: float | Grid) -> Grid:
    """max(a, b), rounded where they cross; ``blend`` (mm) sets the rounding's width.

    Matches the larger value wherever the two differ by ``blend`` or more,
    and exceeds both by ``blend / 6`` where they are equal (a cubic blend,
    continuous in slope and curvature).
    """
    blend = np.broadcast_to(np.asarray(blend, dtype=float), np.shape(a))
    width = np.where(blend > 0, blend, 1.0)
    h = np.where(blend > 0, np.clip(1 - np.abs(a - b) / width, 0, 1), 0.0)
    return np.maximum(a, b) + h**3 * blend / 6


def surface(field: HeightField) -> Face:
    """A cubic B-spline face through every sample of the field, over its whole grid.

    Interpolating keeps the surface within a little of the samples' range;
    a least-squares approximation can satisfy its tolerance at the samples
    and still swing far away between them.
    """
    if np.isnan(field.z).any():
        raise ValueError("Fill the height field before fitting a surface")
    rows, columns = field.z.shape
    heights = Array2_double(1, rows, 1, columns)
    for i in range(rows):
        for j in range(columns):
            heights.SetValue(i + 1, j + 1, float(field.z[i, j]))
    fit = GeomAPI_PointsToBSplineSurface()
    fit.Interpolate(heights, float(field.xs[0]), field.spacing, float(field.ys[0]), field.spacing)
    if not fit.IsDone():
        raise ValueError("Could not fit a surface to the height field")
    face = Face(BRepBuilderAPI_MakeFace(fit.Surface(), 1e-6).Face())
    box, low, high = face.bounding_box(), float(field.z.min()), float(field.z.max())
    if box.min.Z < low - OVERSHOOT * (high - low) or box.max.Z > high + OVERSHOOT * (high - low):
        raise ValueError("Height-field surface overshoots its samples; smooth the field")
    return face


def refine(field: HeightField, spacing: float) -> HeightField:
    """The field's fitted surface sampled every ``spacing`` mm over the same bounds."""
    fitted = BRep_Tool.Surface_s(surface(field).wrapped)
    finer = HeightField.grid(
        (float(field.xs[0]), float(field.ys[0]), float(field.xs[-1]), float(field.ys[-1])), spacing,
    )
    xs = np.clip(finer.xs, field.xs[0], field.xs[-1])
    ys = np.clip(finer.ys, field.ys[0], field.ys[-1])
    z = np.array([[fitted.Value(float(x), float(y)).Z() for y in ys] for x in xs])
    return finer.with_z(z)


def outline_distance(field: HeightField, outline: Sequence[tuple[float, float]]) -> Grid:
    """Each sample's distance to a closed outline in plan, positive inside it.

    ``outline`` lists the outline's points in order, densely enough that
    straight segments between them follow it.
    """
    ring = np.asarray(outline, dtype=float)
    start, end = ring, np.roll(ring, -1, axis=0)
    # Shoelace area: positive when the points run counterclockwise, inside on their left.
    turn = 1.0 if np.sum(start[:, 0] * end[:, 1] - end[:, 0] * start[:, 1]) > 0 else -1.0
    x, y = field.points()
    distance = np.empty(x.shape)
    block = 16
    for i in range(0, x.shape[0], block):
        for j in range(0, x.shape[1], block):
            bx, by = x[i:i + block, j:j + block], y[i:i + block, j:j + block]
            center = np.array([bx.mean(), by.mean()])
            reach = np.hypot(bx.max() - bx.min(), by.max() - by.min()) / 2
            # Only segments that could be nearest to some sample in the block.
            to_center = _segment_distances(center[None], start, end)[0]
            near = to_center <= to_center.min() + 2 * reach
            distance[i:i + block, j:j + block] = _signed_distances(
                np.stack([bx.ravel(), by.ravel()], axis=1), start[near], end[near], turn,
            ).reshape(bx.shape)
    return distance


def _segment_distances(points: Grid, start: Grid, end: Grid) -> Grid:
    """Distance from each point to each segment, shaped (points, segments)."""
    return np.sqrt((_segment_gaps(points, start, end)**2).sum(axis=2))


def _segment_gaps(points: Grid, start: Grid, end: Grid) -> Grid:
    """Vector from each segment's nearest point to each point, shaped (points, segments, 2)."""
    segment = end - start
    length_sq = np.maximum((segment**2).sum(axis=1), 1e-12)
    offset = points[:, None, :] - start
    t = np.clip((offset * segment).sum(axis=2) / length_sq, 0, 1)
    return offset - t[..., None] * segment


def _signed_distances(points: Grid, start: Grid, end: Grid, turn: float) -> Grid:
    """Distance to the nearest segment, positive on the side ``turn`` names (1 left, -1 right)."""
    gaps = _segment_gaps(points, start, end)
    squared = (gaps**2).sum(axis=2)
    segment = end - start
    # Sine of the angle between each segment and the point; the sign gives the side.
    side = (segment[:, 0] * gaps[..., 1] - segment[:, 1] * gaps[..., 0]) / np.maximum(
        np.hypot(segment[:, 0], segment[:, 1]) * np.sqrt(squared), 1e-12,
    )
    # Where segments tie at a shared end point, the one most across from the point decides.
    closest = squared.min(axis=1, keepdims=True)
    tied = squared <= closest * (1 + 1e-9) + 1e-18
    decider = np.argmax(np.where(tied, np.abs(side), -1.0), axis=1)
    rows = np.arange(len(points))
    sign = np.where(turn * side[rows, decider] >= 0, 1.0, -1.0)
    return np.sqrt(closest[:, 0]) * sign


def round_outline(
    field: HeightField, distance: Grid, radius: float, max_slope: float = MAX_SLOPE,
) -> HeightField:
    """Raise the field near an outline as if its edge with vertical side walls were rounded.

    ``distance`` is each sample's distance inside the outline (see
    ``outline_distance``). Across the outline the raised field follows a
    circle of ``radius`` tangent to the underside, as a fillet against a
    vertical wall would, but it meets the wall at ``max_slope`` rather than
    vertically, which a height field cannot represent; the wall keeps a slight
    obtuse corner there. Outside the outline it keeps rising at ``max_slope``
    before levelling off, so a surface fitted to the field stays smooth across
    the wall.

    Where the underside rises steeply away from the wall, the rounding climbs
    the wall far, as a fillet in a sharp corner does.
    """
    if radius <= 0:
        return field
    gx, gy = np.gradient(field.z, field.spacing)
    nx, ny = np.gradient(distance, field.spacing)
    norm = np.maximum(np.hypot(nx, ny), 1e-9)
    rise = (gx * nx + gy * ny) / norm  # Slope of the underside moving away from the outline.
    hyp = np.sqrt(1 + rise**2)
    # Start the circle where its slope is max_slope, at the wall.
    reach = radius * max_slope / np.sqrt(1 + max_slope**2)
    u = np.minimum(reach - distance, reach)
    tangent = -radius * rise / hyp
    arc = rise * u + radius * hyp - np.sqrt(np.maximum(radius**2 - u**2, 0))
    relief = np.where(u > tangent, arc, 0.0)
    # Beyond the wall, level off within a few radii so the fit has nothing steep to chase.
    outside = 2 * radius * np.tanh(np.maximum(-distance, 0) / (2 * radius))
    relief = relief + outside * np.maximum(max_slope + rise, 0)
    return field.with_z(field.z + relief)


def above(face: Face, top: float) -> Solid:
    """The solid swept up from a height-field face to beyond the plane Z=``top``."""
    lowest = face.bounding_box().min.Z
    prism = Solid(BRepPrimAPI_MakePrism(face.wrapped, gp_Vec(0, 0, top - lowest)).Shape())
    if not prism.is_valid or prism.volume <= 0:
        raise ValueError("Height-field surface did not make a valid solid")
    return prism


def path_coordinates(
    field: HeightField, points: Sequence[tuple[float, float]], normals: Sequence[tuple[float, float]],
) -> tuple[Grid, Grid]:
    """Each sample's arc-length fraction along a sampled path and signed offset from it.

    ``points`` sample the path evenly by length and ``normals`` are unit XY
    normals there; the offset is positive along the normal.
    """
    x, y = field.points()
    path = np.asarray(points, dtype=float)
    normal = np.asarray(normals, dtype=float)
    dx = x[..., None] - path[:, 0]
    dy = y[..., None] - path[:, 1]
    nearest = np.argmin(dx**2 + dy**2, axis=-1)
    fraction = nearest / (len(path) - 1)
    offset = (
        np.take_along_axis(dx, nearest[..., None], -1)[..., 0] * normal[nearest, 0]
        + np.take_along_axis(dy, nearest[..., None], -1)[..., 0] * normal[nearest, 1]
    )
    return fraction, offset

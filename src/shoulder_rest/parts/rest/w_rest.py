"""W-shaped rest: a deep head fitted to the shoulder, joined to a thin tail.

The centerline runs right to left in violin-local XY, from the right leg center
through the head strokes, then straight to the left leg center along the tail.
Front is the left side of that travel (usually -Y), back the right side.
"""

from itertools import pairwise
from dataclasses import dataclass
from math import cos, isfinite, radians, sin, sqrt, tan

from build123d import (
    Axis, Bezier, Box, BuildLine, BuildSketch, Compound, Edge, Face,
    FilletPolyline, GeomType, Location, Mode, Part, Plane, Polyline, Pos, PositionMode,
    Shape, Side, Sketch, Vector, Wire, extrude, fillet, make_face, offset,
)
import numpy as np
from numpy.typing import NDArray

from shoulder_rest.parts._validation import single_solid
from shoulder_rest.parts.engraving import Engraving, engrave
from shoulder_rest.parts.rest import RestGeometry, leg_mount
from shoulder_rest.parts.rest.height_field import (
    HeightField, above, limit_slope, outline_distance, path_coordinates, refine, round_outline,
    sample_top, smooth_max, surface,
)
from shoulder_rest.parts.shoulder import Shoulder
from shoulder_rest.parts.violin_outline import ViolinOutline


@dataclass(frozen=True)
class Stroke:
    """A straight centerline run: length in mm, angle in degrees from leftward (-X).

    Zero points left, positive slopes toward -Y, negative toward +Y.
    """

    length: float
    angle: float

    def __post_init__(self) -> None:
        if not (isfinite(self.length) and self.length > 0 and isfinite(self.angle)):
            raise ValueError("Stroke length must be finite and positive, and its angle finite")

    @property
    def vector(self) -> Vector:
        angle = radians(self.angle)
        return Vector(-cos(angle), -sin(angle)) * self.length


@dataclass(frozen=True)
class WPathParameters:
    """Head strokes from the right leg center, and how far the ends extend.

    ``bend_radii`` round the bends between consecutive head strokes (zero keeps
    a bend sharp); the bend into the tail is always sharp. ``right_extend`` and
    ``left_extend`` continue the first head stroke and the tail stroke past
    their leg centers.
    """

    strokes: tuple[Stroke, ...] = (Stroke(40, 10), Stroke(56, -20), Stroke(36, 10))
    bend_radii: tuple[float, ...] = (40, 10)
    right_extend: float = 20
    left_extend: float = 10

    def __post_init__(self) -> None:
        if not self.strokes or len(self.bend_radii) != len(self.strokes) - 1:
            raise ValueError("Give at least one stroke and one bend radius between each pair")
        if not all(isfinite(r) and r >= 0 for r in self.bend_radii):
            raise ValueError("Bend radii must be finite and nonnegative")
        if not all(isfinite(v) and v > 0 for v in (self.right_extend, self.left_extend)):
            raise ValueError("End extensions must be finite and positive")


@dataclass(frozen=True)
class WHeadCapParameters:
    """A floor that levels off one head end, in mm and degrees.

    Where the shoulder falls away toward a head end, its contour alone would
    hang the end down to the head's full ``depth``. The cap is a plane the
    underside never drops below: it crosses the end's centerline ``height``
    below Z=0, a positive ``angle`` lowers its front relative to its back, and
    a positive ``slope`` lowers it toward the head's middle. ``blend`` rounds
    the underside where the contour runs onto the cap (zero leaves a crease).
    Where the contour stays above the cap, the cap changes nothing.

    Each cap holds at its own end and hands over to the other end's floor
    across the middle of the head (``CAP_HANDOVER``), so the two caps never
    compete.
    """

    angle: float = 10
    height: float = 12
    slope: float = 0
    blend: float = 6

    def __post_init__(self) -> None:
        if not isfinite(self.angle) or not -90 < self.angle < 90:
            raise ValueError("Cap angle must be finite and between -90 and 90 degrees")
        if not isfinite(self.height) or self.height <= 0:
            raise ValueError("Cap height must be finite and positive")
        if not isfinite(self.slope) or not -90 < self.slope < 90:
            raise ValueError("Cap slope must be finite and between -90 and 90 degrees")
        if not isfinite(self.blend) or self.blend < 0:
            raise ValueError("Cap blend must be finite and nonnegative")


STRIPE_RADIUS_GAP = 0.2
"""How far, in mm, a stripe's depth must stay from the body's top radius."""
MIN_STRIPE_CORNER_DEPTH = 0.4
"""Shallowest groove allowed where the underside turns up into the sides, in mm."""

CAP_HANDOVER = (0.25, 0.75)
"""Fractions along the head path, from the right tip, over which the right
cap's floor hands over to the left cap's."""


@dataclass(frozen=True)
class WStripeParameters:
    """Transverse rubber-band grooves across the head, evenly spaced along its path.

    Each groove crosses the underside and runs up both sides, opening through
    the top edges as notches, so a band wrapped around the head sits below
    the surface all the way round.

    Placement is in mm along the head path. ``start_distance`` runs from the
    right leg center toward the head's other end, to the first groove's
    center. Keep it beyond the right leg's cavity, so bands do not cover the
    leg opening on the mounting face. ``end_distance`` runs back from the
    head's end at the tail junction to the last groove's center. The other
    grooves are spaced evenly between them.

    A groove's floor lies ``depth`` inside the head: the underside raised
    along its normal, and the side walls moved inward. Grooves are cut after
    the top fillet, so their lips stay sharp. Where the underside meets the
    sides along its rounded outline, the floor is a sharp inner corner and
    the groove is shallower; ``w_rest_geometry`` checks that some depth
    remains there.
    """

    count: int = 3
    width: float = 6
    depth: float = 1.5
    start_distance: float = 25
    end_distance: float = 15

    def __post_init__(self) -> None:
        if isinstance(self.count, bool) or not isinstance(self.count, int) or self.count < 1:
            raise ValueError("Stripe count must be a positive integer; use stripes=None to disable")
        if not all(isfinite(v) and v > 0 for v in (self.width, self.depth)):
            raise ValueError("Stripe width and depth must be finite and positive")
        if not all(isfinite(v) for v in (self.start_distance, self.end_distance)):
            raise ValueError("Stripe start and end distances must be finite")


@dataclass(frozen=True)
class WHeadParameters:
    """The head band around the head strokes, its underside fitted to the shoulder.

    Widths are measured from the centerline. The underside follows the
    shoulder's upper surface, sampled every ``sample_spacing`` mm (see
    ``height_field``), never drops below either end's cap, and never deeper
    than ``depth`` below Z=0. ``corner_radius`` rounds the band's end corners
    in plan. ``bottom_radius`` rounds the underside's outline as part of the
    fitted surface rather than as a fillet; see ``height_field.round_outline``.
    ``stripes`` cuts rubber-band grooves after every fillet; ``None`` omits
    them.
    """

    front_width: float = 18
    back_width: float = 16
    depth: float = 80
    corner_radius: float = 4
    bottom_radius: float = 2
    left_cap: WHeadCapParameters | None = None
    right_cap: WHeadCapParameters | None = None
    stripes: WStripeParameters | None = None
    sample_spacing: float = 1.5

    def __post_init__(self) -> None:
        sizes = (self.front_width, self.back_width, self.depth, self.sample_spacing)
        if not all(isfinite(v) and v > 0 for v in sizes):
            raise ValueError("Head widths, depth and sample spacing must be finite and positive")
        if not all(isfinite(v) and v >= 0 for v in (self.corner_radius, self.bottom_radius)):
            raise ValueError("Head radii must be finite and nonnegative")
        for cap in (self.left_cap, self.right_cap):
            if cap is not None:
                drop = tan(radians(cap.angle))  # Cap line's fall per mm toward the front.
                if cap.height <= max(-self.front_width * drop, self.back_width * drop):
                    raise ValueError("Cap line must stay below the Z=0 mounting face")


@dataclass(frozen=True)
class WTailParameters:
    """The straight tail band, ``width`` wide in total and ``thickness`` deep.

    Its sides leave the head's end corners along cubic Bézier curves for
    ``taper_length`` mm along the tail; ``taper_handle_ratio`` sets their
    tangent handles as a fraction of that length. ``corner_radius`` rounds the
    free end's corners and ``bottom_radius`` the underside outline.

    ``engraving`` is cut into the flat underside, which faces up when the rest
    prints, after every fillet. ``engraving_start`` places its origin in mm:
    x along the tail from the end of the taper toward the free end, y across
    it toward the back. Viewed from below, the design reads along x. The
    cavity of a leg mounted on the tail sits above part of this face, so keep
    the engraving shallow.
    """

    width: float = 24
    thickness: float = 12
    taper_length: float = 30
    taper_handle_ratio: float = 1 / 3
    corner_radius: float = 4
    bottom_radius: float = 1
    engraving: Engraving | None = None
    engraving_start: tuple[float, float] = (2, 0)

    def __post_init__(self) -> None:
        if not all(isfinite(v) and v > 0 for v in (self.width, self.thickness, self.taper_length)):
            raise ValueError("Tail width, thickness and taper length must be finite and positive")
        if not isfinite(self.taper_handle_ratio) or not 0 < self.taper_handle_ratio <= 1:
            raise ValueError("Tail taper handle ratio must be in (0, 1]")
        if not all(isfinite(v) and v >= 0 for v in (self.corner_radius, self.bottom_radius)):
            raise ValueError("Tail radii must be finite and nonnegative")
        if not all(isfinite(v) for v in self.engraving_start):
            raise ValueError("Tail engraving start must be finite")
        if self.engraving is not None and self.engraving.depth >= self.thickness:
            raise ValueError("Tail engraving must be shallower than the tail")


@dataclass(frozen=True)
class WRestParameters:
    """Leg-center fractions along the attachment curves, gaps and top fillet in mm."""

    path: WPathParameters = WPathParameters()
    head: WHeadParameters = WHeadParameters()
    tail: WTailParameters = WTailParameters()
    top_radius: float = 1
    left_fraction: float = 0.46
    right_fraction: float = 0.4
    violin_gap: float = 12

    def __post_init__(self) -> None:
        if self.head.depth <= self.tail.thickness:
            raise ValueError("Head depth must be greater than tail thickness")
        if not all(isfinite(v) and v >= 0 for v in (self.top_radius, self.violin_gap)):
            raise ValueError("Top radius and violin gap must be finite and nonnegative")
        stripes, bottom_radius = self.head.stripes, self.head.bottom_radius
        if stripes is not None:
            # A notch floor level with the top fillet's edge makes a tangent cut.
            if self.top_radius and abs(stripes.depth - self.top_radius) < STRIPE_RADIUS_GAP:
                raise ValueError(
                    f"Stripe depth must differ from top_radius by at least {STRIPE_RADIUS_GAP} mm"
                )
            if bottom_radius > stripes.depth and (
                bottom_radius - (bottom_radius - stripes.depth) * sqrt(2) < MIN_STRIPE_CORNER_DEPTH
            ):
                raise ValueError(
                    "Stripe depth leaves too little groove at the head's rounded bottom edge; "
                    "deepen the stripes or reduce bottom_radius"
                )


def w_rest_geometry(
    violin: ViolinOutline, shoulder: Shoulder, p: WRestParameters = WRestParameters(),
) -> RestGeometry:
    """Fit the head's underside to the shoulder and caps, join the tail, and round the body.

    The underside is one fitted surface with its outline already rounded, so
    the head needs no bottom fillet; the tail is rounded on its own before
    joining. Stripes are cut last, after the top fillet, by solids that cross
    the body's faces rather than follow them. Whether the remaining fillets
    succeed still depends on the fit; radii are never reduced automatically.
    """
    left = violin.attachment_point("left", p.left_fraction)
    right = violin.attachment_point("right", p.right_fraction)
    violin_mount = violin.mount_location * Pos(0, 0, p.violin_gap)
    centerline = _centerline(right, left, p.path)
    *head_edges, tail_edge = centerline.order_edges()
    head_path, tail_path = Wire(head_edges), Wire([tail_edge])

    footprint = _head_footprint(head_path, p.head)
    underside_field = _head_underside(footprint, shoulder.cutter(violin_mount), head_path, p.head)
    underside = surface(_rounded_underside(underside_field, footprint, p.head.bottom_radius))
    blank = extrude(footprint, amount=-(p.head.depth + 1))
    head = single_solid(blank & above(underside, 1), "Underside must leave one valid W head solid")

    tail = extrude(_tail_footprint(head_path, tail_path, p), amount=-p.tail.thickness)
    tail_bottom = _faces_on(tail, Plane.XY.offset(-p.tail.thickness))
    tail = _fillet_outline(tail, tail_bottom, p.tail.bottom_radius, "Tail bottom fillet")
    body = single_solid(head + tail, "Joining the tail must leave one valid W rest solid")

    body = _fillet_outline(body, _faces_on(body, Plane.XY), p.top_radius, "Top fillet")
    if p.head.stripes is not None:
        body = _stripe_head(body, head_path, footprint, underside_field, p)
    body = single_solid(body, "W rest body must be one valid solid")
    if p.tail.engraving is not None:
        body = _engrave_tail(body, head_path, tail_path, p.tail)
    body.label = "W rest body"

    # Each leg faces inward along its outer stroke.
    return RestGeometry(
        body,
        left_mount=leg_mount(left, facing=-(centerline % 1)),
        right_mount=leg_mount(right, facing=centerline % 0),
        violin_mount=violin_mount,
    )


def _engrave_tail(body: Part, head_path: Wire, tail_path: Wire, tail: WTailParameters) -> Part:
    """Cut the tail engraving into the flat underside, at its start in the tail frame."""
    underside = _faces_on(body, Plane.XY.offset(-tail.thickness))
    if len(underside) != 1:
        raise ValueError("Tail engraving needs a single flat tail underside")
    direction = tail_path % 0
    x, y = tail.engraving_start
    start = head_path @ 1 + direction * (tail.taper_length + x) - _front(direction) * y
    frame = Plane(origin=start - Vector(0, 0, tail.thickness), x_dir=direction, z_dir=(0, 0, -1))
    assert tail.engraving is not None
    try:
        return engrave(body, tail.engraving, underside[0], Location(frame))
    except ValueError as error:
        raise ValueError(f"Tail engraving: {error}") from error


def stripe_distances(head_length: float, right_extend: float, stripes: WStripeParameters) -> list[float]:
    """Each groove center's distance along the head path from its right tip, in mm."""
    first = right_extend + stripes.start_distance
    last = head_length - stripes.end_distance
    if stripes.count == 1:
        return [first]
    if last <= first:
        raise ValueError("Stripes need the last groove beyond the first; shorten start or end distance")
    step = (last - first) / (stripes.count - 1)
    return [first + step * index for index in range(stripes.count)]


def _stripe_head(
    body: Part, head_path: Wire, footprint: Sketch, underside: HeightField, p: WRestParameters,
) -> Part:
    """Cut every groove from the finished, filleted body in one subtraction.

    A groove's cutter is a slab across the head, less an inner head: the head
    shrunk by the groove depth, from the same height field as the underside.
    Its faces cross the body's faces instead of following them, so the cut
    does not depend on offsetting or filleting the fitted surfaces.
    """
    head = p.head
    stripes = head.stripes
    assert stripes is not None
    distances = stripe_distances(head_path.length, p.path.right_extend, stripes)
    half = stripes.width / 2
    for distance in (distances[0], distances[-1]):
        if not head.corner_radius + half <= distance <= head_path.length - head.corner_radius - half:
            raise ValueError("Stripes must stay on the head, clear of its rounded ends")
    if any(b - a < stripes.width + 1 for a, b in pairwise(distances)):
        raise ValueError("Stripes must be at least 1 mm apart; reduce their count or width")

    top, bottom = 2.0, -(head.depth + 3)
    inner = _inner_head(footprint, underside, stripes.depth, top, bottom)
    guard = Pos(0, 0, top) * extrude(offset(footprint, 2), amount=bottom - top)
    across = 2 * (max(head.front_width, head.back_width) + head.bottom_radius + 2)
    cutters = []
    for index, distance in enumerate(distances):
        center = head_path.position_at(distance, position_mode=PositionMode.LENGTH)
        tangent = head_path.tangent_at(distance, position_mode=PositionMode.LENGTH)
        frame = Plane(origin=(center.X, center.Y, (top + bottom) / 2), x_dir=_front(tangent), z_dir=(0, 0, 1))
        slab = Location(frame) * Box(across, stripes.width, top - bottom)
        where = f"Stripe {index + 1}, {distance - p.path.right_extend:.1f} mm past the right leg"
        crossing = body & slab
        if crossing is None or len(crossing.solids()) != 1:
            raise ValueError(f"{where}, must cross the head once; move it away from bends")
        cutter = slab & guard
        cutter = cutter - inner if cutter is not None else None
        if cutter is None or len(cutter.solids()) != 1 or not cutter.is_valid:
            raise ValueError(f"{where}, did not make one valid groove cutter")
        cutters.append(cutter.solids()[0])
    return single_solid(body - Compound(cutters), "Stripe grooves must leave one valid solid")


def _inner_head(footprint: Sketch, underside: HeightField, depth: float, top: float, bottom: float) -> Part:
    """The head shrunk by ``depth``: sides moved inward, underside raised along its normal.

    Raising each sample by ``depth * sqrt(1 + slope**2)`` offsets a smooth
    surface by ``depth`` along its normal, to within the surface fit.
    """
    gx, gy = np.gradient(underside.z, underside.spacing)
    raised = surface(underside.with_z(underside.z + depth * np.sqrt(1 + gx**2 + gy**2)))
    sides = Pos(0, 0, top) * extrude(offset(footprint, -depth), amount=bottom - top)
    return single_solid(sides & above(raised, top), "Stripe inner head must be one valid solid")


def _front(direction: Vector) -> Vector:
    """Unit normal to the left of a direction in XY."""
    return Vector(-direction.Y, direction.X, 0).normalized()


def _centerline(right: Vector, left: Vector, path: WPathParameters) -> Wire:
    """Head strokes from the right center, then the tail to the left center, extended past both."""
    if right.X <= left.X:
        raise ValueError("Right leg center must lie to the right of the left leg center")
    corners = []
    point = right
    for stroke in path.strokes:
        point = point + stroke.vector
        corners.append(point)
    tail = left - corners[-1]
    if tail.length < 1e-7:
        raise ValueError("Tail stroke must reach a distinct left leg center")
    right_tip = right - path.strokes[0].vector.normalized() * path.right_extend
    left_tip = left + tail.normalized() * path.left_extend
    return FilletPolyline(right_tip, *corners, left_tip, radius=(*path.bend_radii, 0))


def _head_footprint(head_path: Wire, head: WHeadParameters) -> Sketch:
    """Band from front_width left of the head path to back_width right of it, end corners rounded."""
    with BuildSketch(mode=Mode.PRIVATE) as footprint:
        make_face(head_path.offset_2d(head.front_width, side=Side.LEFT))
        make_face(head_path.offset_2d(head.back_width, side=Side.RIGHT))
        if head.corner_radius:
            corners = [point for t in (0, 1) for point in _end_corners(head_path, t, head)]
            fillet([
                vertex for vertex in footprint.vertices()
                if any((Vector(vertex) - point).length < 1e-6 for point in corners)
            ], head.corner_radius)
    return footprint.sketch


def _end_corners(head_path: Wire, t: float, head: WHeadParameters) -> list[Vector]:
    end, front = head_path @ t, _front(head_path % t)
    return [end + front * head.front_width, end - front * head.back_width]


MIN_THICKNESS = 1.0
"""How close to the mounting face the underside may come, in mm."""
MIN_ROUNDING_SPACING = 0.5
"""Finest sample spacing for the underside's rounded outline, in mm."""
OUTLINE_SPACING = 0.5
"""Spacing of the points that trace the head's outline for rounding, in mm."""


def _head_underside(
    footprint: Sketch, cutter: Shape, head_path: Wire, head: WHeadParameters,
) -> HeightField:
    """The shoulder's upper surface under the head, floored by the caps and the head depth."""
    box = footprint.bounding_box()
    margin = 3 * head.sample_spacing + head.bottom_radius
    field = HeightField.grid(
        (box.min.X - margin, box.min.Y - margin, box.max.X + margin, box.max.Y + margin),
        head.sample_spacing,
    )
    field = limit_slope(sample_top(cutter, field))
    fractions = [i / 200 for i in range(201)]
    fraction, offset = path_coordinates(
        field,
        [((head_path @ t).X, (head_path @ t).Y) for t in fractions],
        [(_front(head_path % t).X, _front(head_path % t).Y) for t in fractions],
    )

    # Hand the floor over from the right cap (fraction 0) to the left cap (1).
    start, stop = CAP_HANDOVER
    w = np.clip((fraction - start) / (stop - start), 0, 1)
    w = w * w * (3 - 2 * w)
    right = _cap_floor(field, head_path, "right", head.right_cap, head.depth)
    left = _cap_floor(field, head_path, "left", head.left_cap, head.depth)
    blends = [cap.blend if cap else 0.0 for cap in (head.right_cap, head.left_cap)]
    z = smooth_max(field.z, (1 - w) * right + w * left, (1 - w) * blends[0] + w * blends[1])
    z = smooth_max(z, np.full_like(z, -head.depth), 1.0)

    inside = (
        (fraction > 0) & (fraction < 1)
        & (offset <= head.front_width) & (offset >= -head.back_width)
    )
    if (z[inside] > -MIN_THICKNESS).any():
        raise ValueError(
            "The head's underside reaches the mounting face; lower the caps or raise violin_gap"
        )
    return field.with_z(z)


def _rounded_underside(underside: HeightField, footprint: Sketch, radius: float) -> HeightField:
    """The underside with its outline rounded by ``radius``, sampled finely enough to show it."""
    if not radius:
        return underside
    field = refine(underside, min(underside.spacing, max(radius / 4, MIN_ROUNDING_SPACING)))
    outline = footprint.faces()[0].outer_wire()
    count = max(int(outline.length / OUTLINE_SPACING), 64)
    points = outline.positions([i * outline.length / count for i in range(count)], PositionMode.LENGTH)
    return round_outline(field, outline_distance(field, [(v.X, v.Y) for v in points]), radius)


def _cap_floor(
    field: HeightField, head_path: Wire, end: str, cap: WHeadCapParameters | None, depth: float,
) -> NDArray[np.float64]:
    """Heights of one end's cap plane; far below the head depth when there is no cap."""
    x, y = field.points()
    if cap is None:
        return np.full_like(x, -2 * depth)
    t = 1 if end == "left" else 0
    tip, tangent = head_path @ t, head_path % t
    inward = -tangent if end == "left" else tangent
    front = _front(tangent)
    along = (x - tip.X) * inward.X + (y - tip.Y) * inward.Y
    across = (x - tip.X) * front.X + (y - tip.Y) * front.Y
    return -cap.height - tan(radians(cap.slope)) * along - tan(radians(cap.angle)) * across


def _tail_footprint(head_path: Wire, tail_path: Wire, p: WRestParameters) -> Sketch:
    """Tail band tapering from the head's end corners, with rounded free-end corners.

    It starts slightly inside the head, at the head's full width.
    """
    tail = p.tail
    if tail.taper_length >= tail_path.length:
        raise ValueError("Tail taper length must be shorter than the tail stroke")
    junction, head_direction = head_path @ 1, head_path % 1
    tip, tail_direction = tail_path @ 1, tail_path % 0
    head_front, tail_front = _front(head_direction), _front(tail_direction)
    taper_end = junction + tail_direction * tail.taper_length
    handle = tail.taper_length * tail.taper_handle_ratio
    half_width = tail.width / 2

    front_start = junction + head_front * p.head.front_width
    back_start = junction - head_front * p.head.back_width
    # Reach back into the head past its rounded end corners, so the tail fills
    # them down to its underside and the join needs no fillet.
    overlap = head_direction * (p.head.corner_radius + 1)
    front_end = taper_end + tail_front * half_width
    back_end = taper_end - tail_front * half_width
    with BuildSketch(mode=Mode.PRIVATE) as footprint:
        with BuildLine():
            for start, end in ((front_start, front_end), (back_start, back_end)):
                Bezier(start, start + head_direction * handle, end - tail_direction * handle, end)
            Polyline(front_end, tip + tail_front * half_width, tip - tail_front * half_width, back_end)
            Polyline(back_start, back_start - overlap, front_start - overlap, front_start)
        make_face()
        if tail.corner_radius:
            free_end = footprint.vertices().sort_by(Axis(tip, tail_direction))[-2:]
            fillet(free_end, tail.corner_radius)
    return footprint.sketch


def _fillet_outline(body: Part, faces: list[Face], radius: float, name: str) -> Part:
    """Round where a set of faces meets the rest of the body, excluding seams within it."""
    if not radius:
        return body
    selected = set(faces)
    others = [face for face in body.faces() if face not in selected]
    return _fillet(body, _edges_between(faces, others), radius, name)


def _fillet(body: Part, edges: list[Edge], radius: float, name: str) -> Part:
    """Fillet edges, requiring one valid solid; ``name`` identifies the feature in errors.

    Returns the fillet's own result, which keeps its history for selecting faces.
    """
    if not edges:
        raise ValueError(f"{name} has no edges to round")
    try:
        result = body.fillet(radius, edges)
    except ValueError as error:
        raise ValueError(f"{name} failed; reduce its radius or adjust the fit") from error
    single_solid(result, f"{name} must leave one valid solid")
    return result


def _faces_on(body: Part, plane: Plane) -> list[Face]:
    return [f for f in body.faces() if f.geom_type == GeomType.PLANE and f.is_coplanar(plane)]


def _edges_between(faces: list[Face], others: list[Face]) -> list[Edge]:
    """Edges shared by one of faces and one of others, in a stable order."""
    other_edges = {edge for face in others for edge in face.edges()}
    return list(dict.fromkeys(e for face in faces for e in face.edges() if e in other_edges))

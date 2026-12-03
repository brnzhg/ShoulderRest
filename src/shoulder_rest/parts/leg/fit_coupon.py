"""Fit coupons: one leg site in a small block, to tune clearances before printing a rest.

Leg fit depends on the filament and slicer settings as much as on the
nominal dimensions, so a new material is best tuned on a coupon. A coupon
prints in about a tenth of the time a rest takes. It holds the material a
leg site needs, from the leg's own housing guide, plus a margin.

The coupon's local frame is the site's mount frame: the mounting face is at
Z=0 and the block rises toward +Z, as a rest body does above its legs. Print
it as it stands, mounting face on the bed, the way a rest body prints, so
the cavity's overhangs and the rod channel come out as they will in the rest.
"""

from math import isfinite

from build123d import Align, Box, Location, Part, Pos

from shoulder_rest.parts._validation import single_solid
from shoulder_rest.parts.engraving import Engraving
from shoulder_rest.parts.engraving.engraving import engrave

from .leg import Leg, LegInstallation

_PROBE_SIZE = 500.0
"""Edge of the block used to find a site's housing; larger than any leg."""


def fit_coupon[InstallationT: LegInstallation](
    leg: Leg[InstallationT], *, wall: float = 1.0, label: Engraving | None = None,
) -> tuple[Part, InstallationT]:
    """A block around one leg site, with the leg's cavity cut at the origin, and the site.

    ``wall`` adds material beyond the leg's housing guide on every side but
    the mounting face. ``label`` is engraved centered on the top face (+Z),
    which faces up when printed.
    """
    if not isfinite(wall) or wall < 0:
        raise ValueError("Coupon wall must be finite and not negative")
    site = Location()
    probe = Box(_PROBE_SIZE, _PROBE_SIZE, _PROBE_SIZE, align=(Align.CENTER, Align.CENTER, Align.MIN))
    _, installation = leg.install(probe, at=site)
    box = installation.housing.bounding_box()

    size_x = box.size.X + 2 * wall
    size_y = box.size.Y + 2 * wall
    height = box.max.Z + wall
    block = Pos(box.center().X, box.center().Y, 0) * Box(
        size_x, size_y, height, align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    coupon, installation = leg.install(block, at=site)
    coupon = single_solid(coupon, "Coupon must be one valid solid")

    if label is not None:
        design = label.design.bounding_box()
        top = coupon.faces().sort_by()[-1]
        anchor = (
            box.center().X - (design.min.X + design.max.X) / 2,
            box.center().Y - (design.min.Y + design.max.Y) / 2,
            height,
        )
        coupon = engrave(coupon, label, top, Location(anchor))
    coupon.label = "Leg fit coupon"
    return coupon, installation


if __name__ == "__main__":
    from ocp_vscode import show

    from shoulder_rest.parts.engraving.text_engraving import text_engraving
    from shoulder_rest.parts.leg.hinge_leg import HingeLeg
    from shoulder_rest.parts.leg.rod_retention import RodRetentionParameters

    hinge = HingeLeg(rod_retention=RodRetentionParameters())
    coupon, site = fit_coupon(hinge, label=text_engraving("0.10", font_size=5))
    show(coupon, site.leg())

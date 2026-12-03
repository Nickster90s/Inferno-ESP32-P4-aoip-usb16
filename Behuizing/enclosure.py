#!/usr/bin/env python3
"""3D-printable enclosure for the Waveshare ESP32-P4-ETH + PoE Module (B).

    pip install build123d
    python3 enclosure.py [nh|hdr]   # writes out/*.stl and out/*.step (default nh)

Layout: RJ45 through the front wall, snap-in USB-C panel socket (audio, wired
to the board's 4-pin MX1.25 "USB" header) in the rear wall, the board's own
USB-C (console/flash) stays inside. The board is not screwed down: it rests
on four shelves, is located by ribs, and is clamped by the lid. The lid has no screws: a skirt
with a bead on each long side clicks into a groove in the side walls.

Coordinates are those of Waveshare's STEP model: X across the board (0..21),
Y along it (0 = RJ45 end, 78 = USB-C end), Z up, Z=0 = top face of the PCB.
All dimensions in mm.
"""
import sys
from pathlib import Path
from build123d import (Align, Axis, Box, Compound, Cylinder, Pos, Rot,
                       export_step, export_stl, fillet)

# ---------------------------------------------------------------- parameters
PCB_W, PCB_L, PCB_T = 21.0, 78.0, 1.6

WALL = 2.0            # side walls
FLOOR = 2.0
LID_T = 2.0
SIDE_GAP = 2.0        # PCB edge to side wall: room for the lid skirt
FIT = 0.25            # PCB edge to locating ribs / front wall
TOP_CLEAR = 18.0      # PCB top to underside of lid. PoE Module (B) is not in
                      # Waveshare's CAD; estimated top of module ~16 mm.
BOT_CLEAR = {"nh": 4.5,    # no pin headers soldered (deepest part: SPK jack 3.9)
             "hdr": 9.0}   # 2x20 pin headers soldered, pins 8.3 below the PCB

# RJ45 (HR911105A) as placed in the STEP model
RJ_X0, RJ_X1, RJ_TOP = 2.48, 18.52, 13.3
RJ_GAP = 0.3

# snap-in USB-C panel socket: cut-out 13.6 x 6.3, corner R1.3, flange 16.7x10.3
USB_W, USB_H, USB_R = 13.6, 6.3, 1.3
USB_FIT = 0.15        # added all round the cut-out for print tolerance
USB_Z = 12.0          # centre height above PCB top (clears console USB-C/FPC)
USB_PANEL_T = 1.6     # wall thickness left at the cut-out for the snap barbs

# snap-on lid
SKIRT_T, SKIRT_H = 1.2, 4.0
SKIRT_FIT = 0.15      # skirt to wall, per side
BEAD = 0.4            # how far the bead stands proud; lower it if the lid is too tight
BEAD_Y = (22.0, 58.0)
BEAD_Z = TOP_CLEAR - 2.4

BTN_Y, BTN_Z, BTN_D = 17.95, -3.0, 2.2   # BOOT (X=0 side) / RESET (X=21 side)

# ------------------------------------------------------------------ derived
X0, X1 = -SIDE_GAP, PCB_W + SIDE_GAP          # inner cavity
Y0, Y1 = -FIT, 80.0                           # console USB-C ends at 79.35
ZT = TOP_CLEAR
XC = PCB_W / 2
MIN = (Align.MIN, Align.MIN, Align.MIN)


def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=MIN)


def rbox(x0, x1, y0, y1, z0, z1, r):
    """Box with rounded vertical edges."""
    b = box(x0, x1, y0, y1, z0, z1)
    return fillet(b.edges().filter_by(Axis.Z), r)


def ycyl(x, z, r, y0, y1):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def make_tub(bot_clear):
    zf = -PCB_T - bot_clear                    # cavity floor
    zb = zf - FLOOR                            # outside bottom
    tub = rbox(X0 - WALL, X1 + WALL, Y0 - WALL, Y1 + WALL, zb, ZT, 3.0)
    tub -= rbox(X0, X1, Y0, Y1, zf, ZT + 1, 1.0)

    # board shelves (under the PCB) with side locating ribs
    zs = -PCB_T
    for xa, xb, xl in ((X0, 1.8, -FIT), (PCB_W - 1.8, X1, PCB_W + FIT)):
        # front pair, beside the RJ45 pins
        tub += box(xa, xb, 2.0, 12.0, zf, zs)
        tub += box(*((X0, xl) if xa == X0 else (xl, X1)), 2.0, 12.0, zf, 0.6)
    for xa, xb, xl in ((X0, 2.6, -FIT), (PCB_W - 2.6, X1, PCB_W + FIT)):
        # rear pair: shelf, side rib and end stop behind the PCB edge
        tub += box(xa, xb, 75.0, PCB_L, zf, zs)
        tub += box(*((X0, xl) if xa == X0 else (xl, X1)), 75.0, Y1, zf, 0.6)
        tub += box(xa, xb, PCB_L + FIT, Y1, zf, 0.6)

    # RJ45: U-notch open to the top (board drops straight in)
    tub -= box(RJ_X0 - RJ_GAP, RJ_X1 + RJ_GAP, Y0 - WALL - 1, Y0 + 0.01, -0.3, ZT + 1)

    # USB-C panel socket in the rear wall
    w, h = USB_W + 2 * USB_FIT, USB_H + 2 * USB_FIT
    cut = Pos(XC, Y1 + WALL / 2, USB_Z) * Rot(90, 0, 0) * rbox(-w / 2, w / 2, -h / 2, h / 2, -WALL, WALL, USB_R)
    tub -= cut
    tub -= box(XC - 9.3, XC + 9.3, Y1 - 0.01, Y1 + WALL - USB_PANEL_T, USB_Z - 4.6, USB_Z + 4.6)

    # paper-clip holes for BOOT / RESET
    tub -= Pos(XC, BTN_Y, BTN_Z) * Rot(0, 90, 0) * Cylinder(BTN_D / 2, 60)

    # side vents next to the PoE module
    for y in range(28, 53, 4):
        tub -= box(X0 - WALL - 1, X1 + WALL + 1, y - 0.8, y + 0.8, 3.0, 13.0)

    # grooves for the lid beads, and a slot to pry the lid off
    for x in (X0, X1):
        tub -= ycyl(x, BEAD_Z, BEAD + 0.25, BEAD_Y[0] - 1, BEAD_Y[1] + 1)
    tub -= box(X1 - 0.01, X1 + WALL + 1, 36.0, 44.0, ZT - 1.0, ZT + 1)
    return tub


def make_lid():
    lid = rbox(X0 - WALL, X1 + WALL, Y0 - WALL, Y1 + WALL, ZT, ZT + LID_T, 3.0)
    # skirt along the long sides and round the rear corners, bead on the outside
    f = SKIRT_FIT
    ring = rbox(X0 + f, X1 - f, 2.0, Y1 - f, ZT - SKIRT_H, ZT, 1.0 - f)
    ring -= box(X0 + f + SKIRT_T, X1 - f - SKIRT_T, 0, Y1 - f - SKIRT_T, ZT - SKIRT_H - 1, ZT + 1)
    ring -= box(2.3, PCB_W - 2.3, Y1 - 3, Y1 + 1, ZT - SKIRT_H - 1, ZT - 3.0)   # clear the USB socket barbs
    lid += ring
    for x, sgn in ((X0 + f, 1), (X1 - f, -1)):
        lid += ycyl(x + sgn * 0.5, BEAD_Z, BEAD + 0.5, *BEAD_Y) & box(x - 2, x + 2, 0, 90, BEAD_Z - 1.0, BEAD_Z + 1.0)
    # tongue that closes the RJ45 notch + block that holds the RJ45 down
    lid += box(RJ_X0 - RJ_GAP + 0.2, RJ_X1 + RJ_GAP - 0.2, Y0 - WALL, Y0, RJ_TOP + 0.3, ZT)
    lid += box(3.5, 17.5, Y0, 11.0, RJ_TOP + 0.15, ZT)
    # posts that hold the USB-C end of the PCB down
    for xa, xb in ((0.0, 2.2), (PCB_W - 2.2, PCB_W)):
        lid += box(xa, xb, 74.6, 77.8, 0.15, ZT)
    # vents above the PoE module
    for y in range(26, 55, 4):
        lid -= box(3.0, 18.0, y - 0.8, y + 0.8, ZT - 1, ZT + LID_T + 1)
    return lid


def mock_poe():
    """Stand-in for PoE Module (B): estimated envelope, for fit checks only."""
    return box(0, PCB_W, 20.5, 55.5, 2.5, 16.1)


def mock_usb_socket():
    body = box(XC - 6, XC + 6, Y1 + WALL - 14, Y1 + WALL, USB_Z - 2.65, USB_Z + 2.65)
    barbs = box(XC - 8.02, XC + 8.02, Y1 - 4.3, Y1, USB_Z - 2.65, USB_Z + 2.65)
    flange = rbox(XC - 8.35, XC + 8.35, Y1 + WALL, Y1 + WALL + 2, USB_Z - 5.15, USB_Z + 5.15, 0.5)
    return body + barbs + flange


if __name__ == "__main__":
    out = Path(__file__).parent / "out"
    out.mkdir(exist_ok=True)
    lid = make_lid()
    lid_print = Pos(0, 0, ZT + LID_T) * Rot(180, 0, 0) * lid     # outer face on the bed
    export_stl(lid_print, str(out / "lid.stl"), tolerance=0.02)
    for name in (sys.argv[1:] or ["nh"]):
        bc = BOT_CLEAR[name]
        tub = make_tub(bc)
        export_stl(tub, str(out / f"base_{name}.stl"), tolerance=0.02)
        tub.label, lid.label = f"base_{name}", "lid"
        export_step(Compound(children=[tub, lid], label=f"enclosure_{name}"), str(out / f"enclosure_{name}.step"))
        bb = (tub + lid).bounding_box()
        print(f"{name}: outside {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, "
              f"base {tub.volume / 1000:.1f} cm3, lid {lid.volume / 1000:.1f} cm3, "
              f"valid={tub.is_valid and lid.is_valid}")

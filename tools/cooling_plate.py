"""Cooling plate and insulating pad for the bridge FETs: writes mechanical/*.dxf and a dimensioned PDF (needs pymupdf for the PDF).
Board coordinates (mm, origin top-left of the PCB, y down), seen from the component side."""
import os

import pymupdf

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../mechanical/")
X0, Y0 = 30.0, 30.0
PLATE = [(30, 30), (73.4, 30), (73.4, 85.2), (63.4, 85.2), (63.4, 79.5), (30, 79.5)]
TAP = [(34.6, 35.1), (68.5, 80.5)]                  # H5, H6: M3 tapped
MOUNT = [(35.0, 74.5), (68.4, 35.1)]                # to the chassis: 3.4 through, countersunk 6.5 on the board side
PINS = [(48.42, 84.2), (53.5, 84.2), (58.58, 84.2)]  # J2 solder joints, live
FETS = [(x, y) for x in (41.5, 53.5, 65.5) for y in (47.7, 55.9)]


def dxf(name, poly, circles):
    e = []
    for layer, pts in (("OUTLINE", poly),):
        for a, b in zip(pts, pts[1:] + pts[:1]):
            e += ["0", "LINE", "8", layer, "10", f"{a[0]-X0:.3f}", "20", f"{-(a[1]-Y0):.3f}", "11", f"{b[0]-X0:.3f}", "21", f"{-(b[1]-Y0):.3f}"]
    for layer, d, pts in circles:
        for x, y in pts:
            e += ["0", "CIRCLE", "8", layer, "10", f"{x-X0:.3f}", "20", f"{-(y-Y0):.3f}", "40", f"{d/2:.3f}"]
    head = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "9", "$INSUNITS", "70", "4", "0", "ENDSEC"]
    open(OUT + name, "w", newline="\n").write("\n".join(head + ["0", "SECTION", "2", "ENTITIES"] + e + ["0", "ENDSEC", "0", "EOF"]) + "\n")


def pdf():
    d = pymupdf.open()
    p = d.new_page(width=842, height=595)
    k, ox, oy = 6.2, 120, 90                        # pt per mm
    q = lambda x, y: pymupdf.Point(ox + (x - X0) * k, oy + (y - Y0) * k)
    s = p.new_shape()
    s.draw_polyline([q(*a) for a in PLATE] + [q(*PLATE[0])])
    s.finish(width=1.4)
    for x, y in FETS:
        s.draw_rect(pymupdf.Rect(q(x - 2.6, y - 3.1), q(x + 2.6, y + 3.1)))
    s.finish(width=0.5, color=(.5, .5, .5), dashes="[3 2]")
    for x, y in PINS:
        s.draw_circle(q(x, y), 1.3 * k)
    s.finish(width=0.7, color=(.8, 0, 0))
    for pts, ds in ((TAP, (3.0,)), (MOUNT, (3.4, 6.5))):
        for x, y in pts:
            for dia in ds:
                s.draw_circle(q(x, y), dia / 2 * k)
            s.draw_line(q(x - 4, y), q(x + 4, y))
            s.draw_line(q(x, y - 4), q(x, y + 4))
    s.finish(width=0.6)

    def dim(a, b, txt, vertical=False):
        s.draw_line(a, b)
        for e in (a, b):
            s.draw_line(e + ((-3, 0) if vertical else (0, -3)), e + ((3, 0) if vertical else (0, 3)))
        m = (a + b) / 2
        p.insert_text(m + ((-30, 3) if vertical else (-10, -4)), txt, fontsize=9)
    T = lambda x, off: pymupdf.Point(q(x, Y0).x, oy - off)
    L = lambda y, off: pymupdf.Point(ox - off, q(X0, y).y)
    dim(T(30, 50), T(73.4, 50), "43.4")
    dim(T(30, 34), T(68.5, 34), "38.5 (H6)")
    dim(T(30, 18), T(34.6, 18), "4.6")
    dim(T(34.6, 18), T(68.4, 18), "33.8")
    dim(L(30, 78), L(85.2, 78), "55.2", True)
    dim(L(30, 48), L(79.5, 48), "49.5", True)
    dim(L(30, 18), L(35.1, 18), "5.1", True)
    dim(L(35.1, 18), L(74.5, 18), "39.4", True)
    rx = q(73.4, 0).x + 18
    dim(pymupdf.Point(rx + 30, q(0, 30).y), pymupdf.Point(rx + 30, q(0, 80.5).y), "50.5", True)
    b = q(0, 85.2).y + 16
    dim(pymupdf.Point(q(63.4, 0).x, b), pymupdf.Point(q(73.4, 0).x, b), "10.0")
    dim(pymupdf.Point(q(30, 0).x, b), pymupdf.Point(q(35, 0).x, b), "5.0")
    s.finish(width=0.5, color=(0, 0, .7))
    s.commit()
    for (x, y), t in list(zip(TAP, ("H5  M3", "H6  M3"))) + list(zip(MOUNT, ("3.4 / csk 6.5",) * 2)):
        p.insert_text(q(x, y) + (-26, -26), t, fontsize=8)
    p.insert_text(q(47, 84.2) + (-62, 3), "J2 pins (live)", fontsize=8, color=(.8, 0, 0))
    y = 130
    p.insert_text((475, 105), "JCB-1 cooling plate", fontsize=15)
    for t in ("Seen from the component side; this face is towards the PCB.", "Dimensions in mm. General tolerance +-0.2.",
              "", "PLATE: aluminium EN AW-6082 or 6061, 5 mm thick,", "face towards the PCB flat within 0.1, all edges deburred.",
              "H5, H6: M3 tapped through. Screws M3 x 8, head on the PCB,", "washer no larger than 6 mm (the copper-free ring is 6.8 mm).",
              "2 x 3.4 through, countersunk 90 deg to 6.5 on the PCB side,", "screws to the chassis. The heads must sit below the surface.",
              "", "PAD (cooling_pad.dxf): electrically INSULATING thermal pad,", "1.5 mm, 3 W/mK or better, breakdown 1 kV or better.",
              "It must cover the whole plate: the copper under the PCB is live", "(motor phases and up to 48 V). Put 1.2 mm spacers on H5 and H6",
              "so that the screws compress the pad by about 20 %.", "",
              "Grey: Q1-Q6 on the other side of the PCB. Red: J2 solder joints,", "3.4 mm or more from the plate edge.", "",
              "Before power-up: measure > 1 MOhm from the plate to every", "terminal of J1 and J2. Connect the plate to the chassis.", "",
              "Design only: not built and not thermally tested."):
        p.insert_text((475, y), t, fontsize=9)
        y += 14
    d.save(OUT + "cooling_plate.pdf")


if __name__ == "__main__":
    ring = [("SCREW_CLEARANCE_7", 7.0, TAP)]
    dxf("cooling_plate.dxf", PLATE, [("M3_TAP_DRILL_2.5", 2.5, TAP), ("THROUGH_3.4", 3.4, MOUNT), ("COUNTERSINK_6.5_NOT_THROUGH", 6.5, MOUNT)])
    dxf("cooling_pad.dxf", PLATE, ring)
    pdf()
    # nearest plate edge to a J2 joint (radius 1.3)
    gap = min(min(((max(0, min(1, ((x-a[0])*(b[0]-a[0])+(y-a[1])*(b[1]-a[1]))/((b[0]-a[0])**2+(b[1]-a[1])**2))) * (b[0]-a[0]) + a[0] - x) ** 2
                   + (max(0, min(1, ((x-a[0])*(b[0]-a[0])+(y-a[1])*(b[1]-a[1]))/((b[0]-a[0])**2+(b[1]-a[1])**2))) * (b[1]-a[1]) + a[1] - y) ** 2) ** .5
                  for a, b in zip(PLATE, PLATE[1:] + PLATE[:1])) for x, y in PINS)
    print(f"J2 joint centre to plate edge: {gap:.2f} mm, copper to plate {gap-1.3:.2f} mm")

"""The printed markers that the overhead camera looks for, and a sheet to print them from.

    python3 -m camera.markers        # writes docs/markers.pdf

All markers are 40 mm ArUco markers from the 4x4_50 set:
    40 to 43   on the board, above row 0 and below row 5, halfway between two columns
    0 to 5     on top of robots 0 to 5, centred above the wheel axle, "front" towards the front
    10 to 25   on top of the pods, because a pod hides the robot that carries it
"""
import argparse
from pathlib import Path

from hardware import config as H
from warehouse import config as C
from warehouse.layout import PODS

SIZE_MM = H.MARKER
BITS = 6                # a 4x4 marker and its black border
ROBOTS = {i: i for i in range(6)}                                   # marker id -> robot
POD_IDS = {10 + i: pod for i, pod in enumerate(sorted(PODS))}       # marker id -> pod
# marker id -> (name, centre in cells). In the order in which you'd walk round the board.
_OUT = H.CORNER_MARKERS_OUT / H.CELL
_LEFT, _RIGHT, _TOP, _BOTTOM = 0.5, C.GRID_COLS - 1.5, -_OUT, C.GRID_ROWS - 1 + _OUT
CORNERS = {40: ("top left", (_LEFT, _TOP)), 41: ("top right", (_RIGHT, _TOP)),
           42: ("bottom right", (_RIGHT, _BOTTOM)), 43: ("bottom left", (_LEFT, _BOTTOM))}


def dictionary():
    import cv2
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def picture(marker, pixels=BITS):
    """The marker as a black and white image, `pixels` wide."""
    import cv2
    return cv2.aruco.generateImageMarker(dictionary(), marker, pixels)


# ---------------------------------------------------------------- the sheet, as a PDF
# Written by hand because a PDF made of plain rectangles prints sharp and at the exact size.
PAGE_MM = (215.9, 279.4)        # US Letter
CUT_MM = 60                     # cut lines around each marker: 10 mm of white on every side
MM = 72 / 25.4                  # PDF units


class Page:
    def __init__(self):
        self.ops = []

    def add(self, text):
        self.ops.append(text)

    def rect(self, x, y, w, h, how="f"):
        """x, y: top left corner in mm from the top left of the page."""
        self.add(f"{x * MM:.3f} {(PAGE_MM[1] - y - h) * MM:.3f} {w * MM:.3f} {h * MM:.3f} re {how}")

    def text(self, x, y, text, size=8):
        text = text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
        self.add(f"BT /F {size} Tf {x * MM:.3f} {(PAGE_MM[1] - y) * MM:.3f} Td ({text}) Tj ET")

    def marker(self, x, y, marker, label):
        """Cut lines with the marker in the middle."""
        self.add("0.7 G 0.4 w")
        self.rect(x, y, CUT_MM, CUT_MM, "S")
        edge, bit = (CUT_MM - SIZE_MM) / 2, SIZE_MM / BITS
        self.rect(x + edge, y + edge, SIZE_MM, SIZE_MM)
        image = picture(marker)
        self.add("1 g")
        for row in range(BITS):
            for col in range(BITS):
                if image[row][col]:
                    self.rect(x + edge + col * bit, y + edge + row * bit, bit, bit)
        self.add("0 g")
        self.text(x + 2, y + 3.2, label, 6.5)


def sheet():
    """The marker sheet as a PDF file's bytes."""
    groups = [("Corners of the board, and robots",
               [(i, f"{name} corner") for i, (name, _) in CORNERS.items()]
               + [(i, f"robot {r}: FRONT is this side") for i, r in ROBOTS.items()])]
    pods = [(i, f"pod {pod}") for i, pod in POD_IDS.items()]
    groups += [("Pods", pods[k:k + 12]) for k in range(0, len(pods), 12)]
    pages = []
    for title, markers in groups:
        page = Page()
        page.text(18, 12, f"Mini Smart Warehouse markers: {title}", 11)
        for k, (marker, label) in enumerate(markers):
            page.marker(18 + k % 3 * CUT_MM, 16 + k // 3 * CUT_MM, marker, label)
        page.rect(18, 264, 100, 0.5)
        page.rect(18, 261.5, 0.5, 5)
        page.rect(117.5, 261.5, 0.5, 5)
        page.text(122, 265.5, "This line must be exactly 100 mm. Print at 100%, not \"fit to page\".")
        pages.append("\n".join(page.ops))
    return _pdf(pages)


def _pdf(pages):
    kids = " ".join(f"{4 + 2 * i} 0 R" for i in range(len(pages)))
    size = " ".join(f"{x * MM:.2f}" for x in PAGE_MM)
    objects = ["<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>",
               f"<< /Type /Pages /Kids [{kids}] /Count {len(pages)} >>",
               "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    for i, ops in enumerate(pages):
        objects.append(f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {size}] "
                       f"/Resources << /Font << /F 3 0 R >> >> /Contents {5 + 2 * i} 0 R >>")
        objects.append(f"<< /Length {len(ops)} >>\nstream\n{ops}\nendstream")
    out, starts = "%PDF-1.4\n", []
    for n, body in enumerate(objects, 1):
        starts.append(len(out))
        out += f"{n} 0 obj\n{body}\nendobj\n"
    table = "".join(f"{s:010d} 00000 n \n" for s in starts)
    out += (f"xref\n0 {len(objects) + 1}\n0000000000 65535 f \n{table}"
            f"trailer << /Size {len(objects) + 1} /Root 1 0 R >>\nstartxref\n{len(out)}\n%%EOF\n")
    return out.encode("ascii")


def main():
    ap = argparse.ArgumentParser(description="Write the marker sheet.")
    ap.add_argument("--out", default="docs/markers.pdf")
    out = Path(ap.parse_args().out)
    out.write_bytes(sheet())
    print(f"wrote {out}: print it at 100% (not \"fit to page\") and check the 100 mm line with a ruler")


if __name__ == "__main__":
    main()

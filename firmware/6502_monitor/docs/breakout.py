#!/usr/bin/env python3
"""Breadboard view (Fritzing style) of the Atari 130XE wiring made with the
two breakout boards of the RetroBit Lab tree instead of loose wires to the
slots:

    ATARI/CART-Breakout  (cartridge slot, 6 pin headers P1-P6, 1x5)
    ATARI/ECI-Breakout   (ECI slot, 2 pin headers P1-P2, 1x7)

J3 of the ESP32-BOBOARD-5V (data in wiring.py, from the board netlist) is
wired to their pin headers with female-female jumper wires.  The header pin
of every signal comes from the netlists of the two breakout boards
(CART-Breakout.net, ECI-Breakout.net); the board shapes, edge fingers and
header positions from their KiCad PCBs (mm, front view).

Writes breakout_atari.svg.  The order of the wires on the lanes is chosen
by a small search for the fewest crossings (fixed seed: same SVG every time).
"""
import math
import os
import random

import breadboard as B
import wiring as W

HERE = os.path.dirname(os.path.abspath(__file__))
S = 10.0                     # pixels per mm of the breakout boards
PIN = 2.54                   # header pitch (mm)

# ---------------------------------------------------------------------------
# The breakout boards (KiCad coordinates, mm, y down, as seen from the front)
# ---------------------------------------------------------------------------


def arc3(p0, pm, p1, n=8):
    """Points of the circular arc through three points (KiCad gr_arc)."""
    (x1, y1), (x2, y2), (x3, y3) = p0, pm, p1
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    ux = ((x1 ** 2 + y1 ** 2) * (y2 - y3) + (x2 ** 2 + y2 ** 2) * (y3 - y1) + (x3 ** 2 + y3 ** 2) * (y1 - y2)) / d
    uy = ((x1 ** 2 + y1 ** 2) * (x3 - x2) + (x2 ** 2 + y2 ** 2) * (x1 - x3) + (x3 ** 2 + y3 ** 2) * (x2 - x1)) / d
    a1, a2, a3 = (math.atan2(y - uy, x - ux) for x, y in (p0, pm, p1))
    r = math.hypot(x1 - ux, y1 - uy)
    # walk from a1 to a3 through a2
    def norm(a):
        return (a + 2 * math.pi) % (2 * math.pi)
    d13, d12 = norm(a3 - a1), norm(a2 - a1)
    sweep = d13 if d12 <= d13 else d13 - 2 * math.pi
    return [(ux + r * math.cos(a1 + sweep * k / n), uy + r * math.sin(a1 + sweep * k / n)) for k in range(n + 1)]


ECI = dict(
    name="ECI-Breakout", short="ECI", slot="Atari 130XE ECI slot (rear)", ox=905, color="#176b6b",
    box=(119.0, 68.0, 145.0, 118.33),
    outline=(arc3((119, 70), (119.585786, 68.585786), (121, 68)) +
             arc3((143, 68), (144.414214, 68.585786), (145, 70)) +
             [(145, 98), (142, 101), (142, 118.33), (122, 118.33), (122, 101), (119, 98)]),
    # header -> (y, [(x, signal), ...] in pin order 1..n) from the netlist ECI-Breakout.net
    headers={
        "P1": (73.23, list(zip([139.6, 137.06, 134.52, 131.98, 129.44, 126.9, 124.36],
                               ["RSRVD", "~IRQ", "~HALT", "A13", "A14", "A15", "GND"]))),
        "P2": (83.83, list(zip([139.6, 137.06, 134.52, 131.98, 129.44, 126.9, 124.36],
                               ["~EXSEL", "~RST", "~D1XX", "~MPD", "AUDIO", "~REF", "+5V"]))),
    },
    fingers=[(139.672 - 2.54 * k, c, s) for k, (c, s) in enumerate(
        [("A", "RSRVD"), ("B", "~IRQ"), ("C", "~HALT"), ("D", "A13"), ("E", "A14"), ("F", "A15"), ("H", "GND")])],
    finger_y=115.19, led=(134.45, 90.6, "#43c35a"), res=(127.89, 90.6),   # LD1/R1 drawn 1.4 mm lower than on the PCB: clear of the pin labels
    title="ATARI 130XE BREAKOUT ECI BUS", title_at=(132.0, 101.5),
)

CART = dict(
    name="CART-Breakout", short="CART", slot="Atari cartridge slot", ox=300, color="#176b6b",
    box=(127.5, 68.0, 174.5, 118.33),
    outline=(arc3((127.5, 71), (128.37868, 68.87868), (130.5, 68)) +
             arc3((171.5, 68), (173.62132, 68.87868), (174.5, 71)) +
             [(174.5, 94.5), (174, 95), (171, 98), (171, 118.33), (131, 118.33), (131, 98), (127.5, 94.5)]),
    # from the netlist CART-Breakout.net
    headers={
        "P3": (77.47, list(zip([130.81, 133.35, 135.89, 138.43, 140.97], ["~CCTL", "RD5", "+5V", "~S5", "D6"]))),
        "P2": (77.47, list(zip([146.05, 148.59, 151.13, 153.67, 156.21], ["D0", "D1", "D2", "D5", "D4"]))),
        "P1": (77.48, list(zip([161.29, 163.83, 166.37, 168.91, 171.45], ["A0", "A1", "A2", "A3", "~S4"]))),
        "P4": (88.90, list(zip([140.97, 138.43, 135.89, 133.35, 130.81], ["D7", "A11", "A10", "R/W", "PHI2"]))),
        "P5": (88.91, list(zip([156.21, 153.67, 151.13, 148.59, 146.05], ["A7", "A8", "A9", "A12", "D3"]))),
        "P6": (88.90, list(zip([171.45, 168.91, 166.37, 163.83, 161.29], ["RD4", "GND", "A4", "A5", "A6"]))),
    },
    fingers=[(168.83 - 2.54 * k, c, s) for k, (c, s) in enumerate(
        [("A", "RD4"), ("B", "GND"), ("C", "A4"), ("D", "A5"), ("E", "A6"), ("F", "A7"), ("H", "A8"),
         ("J", "A9"), ("K", "A12"), ("L", "D3"), ("M", "D7"), ("N", "A11"), ("P", "A10"), ("R", "R/W"),
         ("S", "PHI2")])],
    finger_y=115.152, led=(138.78, 71.09, "#e53935"), res=(131.65, 71.14),
    title="Atari XL/XE Cart Breakout", title_at=(151.0, 101.5),
)
BOARDS = [CART, ECI]

# Signals of J3 and the pin they go to: (board, header, pin).  Every signal
# of J3 is on the CART breakout except ~D1XX, which only the ECI has.
# GND: J3 29 to CART P6.2, J3 30 to ECI P1.7; +5V: J3 31 to CART P3.3 (the
# other +5V and GND pins of the two boards stay free: one connection is enough).
SPECIAL = {29: (CART, "P6", 2), 30: (ECI, "P1", 7), 31: (CART, "P3", 3)}


def destination(p):
    sig = W.J3[p]
    if p in SPECIAL:
        return SPECIAL[p]
    for b in (CART, ECI):
        for h, (_, pins) in b["headers"].items():
            for i, (_, s) in enumerate(pins):
                if s == sig:
                    return (b, h, i + 1)
    return None


LINKS = []
for p in range(1, 33):
    if p == 32:                      # second +5V pin of J3: not wired (31 is enough)
        continue
    d = destination(p)
    if d:
        sig = W.J3[p] if p not in SPECIAL else {29: "GND", 30: "GND", 31: "+5V"}[p]
        LINKS.append((p, sig) + d)
assert len(LINKS) == 23, len(LINKS)

# ---------------------------------------------------------------------------
# Layout
# ---------------------------------------------------------------------------
PJ = 36
X0 = 60
WIDTH = 1312
BOARD_Y, BOARD_H = 90, 240
HDR_Y = BOARD_Y + BOARD_H - 72
LANE_Y = BOARD_Y + BOARD_H + 36
LANE_DY = 12
BTOP = LANE_Y + len(LINKS) * LANE_DY + 40          # top edge of the breakout boards (px)


def pt(b, x, y):
    return b["ox"] + (x - b["box"][0]) * S, BTOP + (y - b["box"][1]) * S


def header_row(b, h):
    """0 for the upper header row of a board, 1 for the lower one."""
    ys = sorted({v[0] for v in b["headers"].values()})
    return 0 if abs(b["headers"][h][0] - ys[0]) < 1 else 1


# J3 pin positions (as breadboard.py: pins numbered as the PCB pads, odd pins
# on the lower row; an even pin's wire leaves sideways by half a column)
JX, JEXIT = {}, {}
for p in range(1, 33):
    cx = X0 + 8 + PJ / 2 + ((p - 1) // 2) * 2 * PJ
    cy = HDR_Y + (37 if p % 2 else 13)
    JX[p] = (cx, cy)
    JEXIT[p] = [] if p % 2 else [(cx + PJ, cy)]


def route(link, lane_y):
    p, sig, b, h, idx = link
    pins = b["headers"][h][1]
    x_mm, _ = pins[idx - 1]
    y_mm = b["headers"][h][0]
    px, py = pt(b, x_mm, y_mm)
    start = [JX[p]] + JEXIT[p]
    xs = start[-1][0]
    if header_row(b, h) == 0:
        return start + [(xs, lane_y), (px, lane_y), (px, py)]
    # lower header: come down half a pitch to the left of the pin, between the
    # pins of the upper header, then jog onto the pin
    xo = px - PIN * S / 2
    ys = [v[0] for v in b["headers"].values()]
    ymid = (pt(b, 0, min(ys))[1] + pt(b, 0, max(ys))[1]) / 2 + 24      # below the labels of the upper row
    return start + [(xs, lane_y), (xo, lane_y), (xo, ymid), (px, ymid), (px, py)]


# ---- lane order: fewest crossings -------------------------------------------
def seg_cross(a, b, c, d):
    """Proper crossing of segments ab and cd (touching and collinear: no)."""
    def o(p, q, r):
        v = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        return (v > 1e-9) - (v < -1e-9)
    o1, o2, o3, o4 = o(a, b, c), o(a, b, d), o(c, d, a), o(c, d, b)
    return o1 * o2 < 0 and o3 * o4 < 0


def overlap(a, b, c, d):
    """Collinear overlap of two axis-parallel segments (a very bad thing: one wire hides another)."""
    if a[0] == b[0] == c[0] == d[0]:
        lo, hi = sorted((a[1], b[1])), sorted((c[1], d[1]))
        return min(lo[1], hi[1]) - max(lo[0], hi[0]) > 2
    if a[1] == b[1] == c[1] == d[1]:
        lo, hi = sorted((a[0], b[0])), sorted((c[0], d[0]))
        return min(lo[1], hi[1]) - max(lo[0], hi[0]) > 2
    return False


def cost(order):
    routes = [route(LINKS[w], LANE_Y + k * LANE_DY) for k, w in enumerate(order)]
    n = 0
    length = 0
    for i, r in enumerate(routes):
        length += sum(abs(r[k + 1][0] - r[k][0]) + abs(r[k + 1][1] - r[k][1]) for k in range(len(r) - 1))
        for j in range(i + 1, len(routes)):
            for a in range(len(r) - 1):
                for c in range(len(routes[j]) - 1):
                    if seg_cross(r[a], r[a + 1], routes[j][c], routes[j][c + 1]):
                        n += 1
                    elif overlap(r[a], r[a + 1], routes[j][c], routes[j][c + 1]):
                        n += 1000
    return n + length / 1e5, n


def best_order():
    rnd = random.Random(130)
    order = sorted(range(len(LINKS)), key=lambda w: pt(LINKS[w][2], *[LINKS[w][2]["headers"][LINKS[w][3]][1][LINKS[w][4] - 1][0],
                                                                      LINKS[w][2]["headers"][LINKS[w][3]][0]])[0])
    best, _ = cost(order)
    cur = list(order)
    for it in range(1200):
        nxt = list(cur)
        i, j = rnd.sample(range(len(nxt)), 2)
        if rnd.random() < 0.5:
            nxt[i], nxt[j] = nxt[j], nxt[i]
        else:
            w = nxt.pop(i)
            nxt.insert(j, w)
        c, _ = cost(nxt)
        if c <= best:
            best, cur = c, nxt
    return cur, cost(cur)[1]


# ---------------------------------------------------------------------------
# Drawing
# ---------------------------------------------------------------------------
def esc(t):
    return W.esc(t)


def poly(pts):
    return " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)


def draw():
    order, crossings = best_order()
    used = {(b["name"], h, i) for _, _, b, h, i in LINKS}
    last_bottom = max(pt(b, 0, b["box"][3])[1] for b in BOARDS)
    SLOT_TOP = last_bottom - 22
    TABLE_Y = SLOT_TOP + 215
    notes = [
        "CART-Breakout in the cartridge slot, ECI-Breakout in the ECI slot (rear) of the 130XE; boards: ATARI/CART-Breakout and ATARI/ECI-Breakout.",
        "23 female-female jumper wires, J3 (2.54 mm male header) to the pin headers: 21 to the CART-Breakout, 2 to the ECI-Breakout (J3 11 ~D1XX, J3 30 GND).",
        "Pin 1 of every header is the square pad.  The other pins stay free (~S4, ~S5, RD4, RD5, A8-A12, ~IRQ, ~HALT, ...): the firmware does not use them.",
        "One +5V is enough (CART P3.3 to J3 31); the LEDs of the two breakouts light up when the slots supply the board.",
        "Never connect J3 26 (EN) and 27-28 (+3V3).  Program the ESP32 only with the board disconnected from the computer (USB feeds the 5 V net too).",
    ]
    H = TABLE_Y + 8 * 17 + 30 + 20 * len(notes) + 40
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{H}" viewBox="0 0 {WIDTH} {H}" '
         f'font-family="DejaVu Sans, Arial, sans-serif">',
         f'<rect width="{WIDTH}" height="{H}" fill="#ffffff"/>',
         f'<text x="{WIDTH/2}" y="36" font-size="21" font-weight="bold" text-anchor="middle">'
         f'6502_monitor - Atari 130XE through the CART-Breakout and ECI-Breakout, breadboard view (env atari)</text>',
         f'<text x="{WIDTH/2}" y="60" font-size="13" fill="#555" text-anchor="middle">'
         f'J3 of the ESP32-BOBOARD-5V to the pin headers of the two breakout boards plugged into the cartridge slot and the ECI</text>']

    # ---- the ESP32-BOBOARD-5V ---------------------------------------------
    bw = 32 * PJ + 40
    o.append(f'<rect x="{X0-4}" y="{BOARD_Y+4}" width="{bw}" height="{BOARD_H}" rx="10" fill="#000" opacity="0.18"/>')
    o.append(f'<rect x="{X0-8}" y="{BOARD_Y}" width="{bw}" height="{BOARD_H}" rx="10" fill="#1d6b3c" stroke="#0f4626" stroke-width="2"/>')
    for hx in (X0 + 4, X0 + bw - 20):
        for hy in (BOARD_Y + 12, BOARD_Y + BOARD_H - 12):
            o.append(f'<circle cx="{hx}" cy="{hy}" r="6" fill="#ffffff" stroke="#c9a24a" stroke-width="3"/>')
    mx, my = X0 + 330, BOARD_Y + 14
    o.append(f'<rect x="{mx}" y="{my}" width="300" height="78" rx="4" fill="#202020"/>')
    o.append(f'<rect x="{mx+150}" y="{my+8}" width="120" height="62" rx="3" fill="#b8bcc0" stroke="#8a8e92"/>')
    o.append(f'<text x="{mx+210}" y="{my+44}" font-size="11" text-anchor="middle" fill="#333">ESP32-WROOM-32</text>')
    o.append(f'<text x="{mx+70}" y="{my+44}" font-size="12" text-anchor="middle" fill="#ddd">NodeMCU-32S</text>')
    o.append(f'<text x="{X0+60}" y="{BOARD_Y+40}" font-size="15" font-weight="bold" fill="#ffffff">ESP32-BOBOARD-5V</text>')
    o.append(f'<text x="{X0+60}" y="{BOARD_Y+58}" font-size="11" fill="#d8f0d8">3 x TXS0108E  3.3 V / 5 V</text>')
    o.append(f'<rect x="{X0+14}" y="{HDR_Y}" width="{32*PJ-24}" height="50" rx="2" fill="#2b2b2b"/>')
    for k, line in enumerate(('<tspan font-weight="bold" fill="#ffffff">J3</tspan> 2x16 header',
                              'odd pins: lower row, pin 1 on the left',
                              'even pins: upper row')):
        o.append(f'<text x="{mx+330}" y="{BOARD_Y+36+16*k}" font-size="11" fill="#d8f0d8">{line}</text>')
    jused = {l[0] for l in LINKS}
    for p in range(1, 33):
        cx, cy = JX[p]
        o.append(f'<rect x="{cx-4}" y="{cy-4}" width="8" height="8" fill="#d4b04c" stroke="#8a6d1f"/>')
        col = "#ffffff" if p in jused else "#9fc7a9"
        lab = f"{p} {W.J3[p].split(' ')[0]}"
        tx = cx - 4 if p % 2 else cx + 12
        o.append(f'<text x="{tx}" y="{HDR_Y-6}" font-size="10" fill="{col}" '
                 f'transform="rotate(-90 {tx} {HDR_Y-6})">{esc(lab)}</text>')

    # ---- the computer and its two slots (behind the boards) ----------------
    ax0 = min(pt(b, b["box"][0], 0)[0] for b in BOARDS) - 50
    ax1 = max(pt(b, b["box"][2], 0)[0] for b in BOARDS) + 50
    o.append(f'<rect x="{ax0}" y="{SLOT_TOP+14}" width="{ax1-ax0}" height="170" rx="14" fill="#d9cfb8" stroke="#8d8268" stroke-width="2"/>')
    o.append(f'<text x="{(ax0+ax1)/2}" y="{SLOT_TOP+150}" font-size="22" font-weight="bold" text-anchor="middle" fill="#6d6450">ATARI 130XE</text>')

    # ---- the breakout boards -----------------------------------------------
    for b in BOARDS:
        outline = [pt(b, x, y) for x, y in b["outline"]]
        o.append(f'<polygon points="{poly([(x+4, y+4) for x, y in outline])}" fill="#000" opacity="0.18"/>')
        o.append(f'<polygon points="{poly(outline)}" fill="{b["color"]}" stroke="#0c3a3a" stroke-width="2"/>')
        x0, y0 = pt(b, b["box"][0], b["box"][1])
        x1, _ = pt(b, b["box"][2], 0)
        nx, ny = pt(b, (b["box"][0] + b["box"][2]) / 2, 97.5)
        o.append(f'<text x="{nx}" y="{ny}" font-size="17" font-weight="bold" text-anchor="middle" fill="#ffffff">{esc(b["name"])}</text>')
        tx, ty = pt(b, *b["title_at"])
        o.append(f'<text x="{tx}" y="{ty}" font-size="10" font-style="italic" text-anchor="middle" fill="#9fd0d0">{esc(b["title"])}</text>')
        # LED and resistor
        lx, ly = pt(b, *b["led"][:2])
        o.append(f'<rect x="{lx-9}" y="{ly-5}" width="18" height="10" rx="2" fill="{b["led"][2]}" stroke="#222"/>')
        o.append(f'<text x="{lx}" y="{ly-9}" font-size="8" text-anchor="middle" fill="#cfe9e9">LD1</text>')
        rx, ry = pt(b, *b["res"])
        o.append(f'<rect x="{rx-8}" y="{ry-5}" width="16" height="10" rx="1" fill="#222"/>')
        o.append(f'<text x="{rx}" y="{ry-9}" font-size="8" text-anchor="middle" fill="#cfe9e9">R1</text>')
        # headers
        for h, (hy, pins) in b["headers"].items():
            xs = [p[0] for p in pins]
            (px0, py0), (px1, _) = pt(b, min(xs) - 1.27, hy - 1.27), pt(b, max(xs) + 1.27, hy)
            o.append(f'<rect x="{px0}" y="{py0}" width="{px1-px0}" height="{PIN*S}" rx="1" fill="#1a1a1a" stroke="#000"/>')
            hx, hyy = pt(b, min(xs) - 1.27, hy)
            row = header_row(b, h)
            o.append(f'<text x="{hx-6}" y="{hyy+4}" font-size="12" font-weight="bold" text-anchor="end" fill="#ffffff">{h}</text>')
            for i, (x, sig) in enumerate(pins):
                cx, cy = pt(b, x, hy)
                on = (b["name"], h, i + 1) in used
                fill = "#f0cf5a" if on else "#a99a5e"
                if i == 0:
                    o.append(f'<rect x="{cx-6}" y="{cy-6}" width="12" height="12" fill="{fill}" stroke="#7a5e14"/>')
                else:
                    o.append(f'<circle cx="{cx}" cy="{cy}" r="6.5" fill="{fill}" stroke="#7a5e14"/>')
                o.append(f'<text x="{cx-4}" y="{cy+16}" font-size="9" font-weight="{"bold" if on else "normal"}" '
                         f'fill="{"#ffffff" if on else "#8fbcbc"}" transform="rotate(90 {cx-4} {cy+16})">{esc(sig)}</text>')
        # edge fingers
        fy0 = b["finger_y"]
        for x, c, sig in b["fingers"]:
            fx, fyt = pt(b, x - 0.965, fy0 - 2.794)
            o.append(f'<rect x="{fx}" y="{fyt}" width="{1.93*S}" height="{5.588*S}" fill="#e6c35c" stroke="#9a7a1c"/>')
            cx, cy = pt(b, x, fy0 - 2.794)
            o.append(f'<text x="{cx+4}" y="{cy-6}" font-size="10" fill="#e8f4f4" '
                     f'transform="rotate(-90 {cx+4} {cy-6})">{c}  {esc(sig)}</text>')
        # socket of the computer over the lower part of the fingers
        sx0, sy = pt(b, b["box"][0] + 2.5, fy0 + 0.2)
        sx1, _ = pt(b, b["box"][2] - 2.5, fy0)
        o.append(f'<rect x="{sx0}" y="{sy}" width="{sx1-sx0}" height="46" rx="6" fill="#2c2c2c" stroke="#111" stroke-width="2"/>')
        o.append(f'<text x="{(sx0+sx1)/2}" y="{sy+29}" font-size="12" font-weight="bold" text-anchor="middle" fill="#f0f0f0">{esc(b["slot"])}</text>')

    # ---- the wires -----------------------------------------------------------
    segs = []
    for k, w in enumerate(order):
        link = LINKS[w]
        segs.append((route(link, LANE_Y + k * LANE_DY), B.wire_col(link[1])))
    for pts, c in segs:
        d = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
        o.append(f'<polyline points="{d}" fill="none" stroke="{B.darker(c)}" stroke-width="7" stroke-linejoin="round" stroke-linecap="round"/>')
        o.append(f'<polyline points="{d}" fill="none" stroke="{c}" stroke-width="4.5" stroke-linejoin="round" stroke-linecap="round"/>')
    for pts, c in segs:
        for x, y in (pts[0], pts[-1]):
            o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4.5" fill="{c}" stroke="{B.darker(c)}" stroke-width="1.5"/>')

    # ---- wire list --------------------------------------------------------------
    o.append(f'<text x="{X0}" y="{TABLE_Y-12}" font-size="14" font-weight="bold">Wire list (J3 pin, signal, breakout header.pin)</text>')
    rows = sorted(LINKS, key=lambda l: l[0])
    for k, (p, sig, b, h, idx) in enumerate(rows):
        col, r = divmod(k, 8)
        x, y = X0 + col * 330, TABLE_Y + r * 17
        c = B.wire_col(sig)
        o.append(f'<rect x="{x}" y="{y-9}" width="16" height="8" rx="3" fill="{c}" stroke="{B.darker(c)}"/>')
        o.append(f'<text x="{x+24}" y="{y}" font-size="12" font-family="DejaVu Sans Mono, monospace">'
                 f'J3.{p:<2d} {esc(sig):<6s} -&gt; {b["short"]} {h}.{idx}</text>')

    # ---- legend and notes ----------------------------------------------------------
    ly = H - 24 - 20 * len(notes)
    lx = X0
    for key, lab in (("D", "D0-D7"), ("A", "A0-A7"), ("PHI2", "PHI2"), ("R/W", "R/W"),
                     ("SEL", "selects"), ("GND", "GND"), ("5V", "+5V")):
        c = B.WIRE[key]
        o.append(f'<line x1="{lx}" y1="{ly-6}" x2="{lx+30}" y2="{ly-6}" stroke="{B.darker(c)}" stroke-width="7" stroke-linecap="round"/>')
        o.append(f'<line x1="{lx}" y1="{ly-6}" x2="{lx+30}" y2="{ly-6}" stroke="{c}" stroke-width="4.5" stroke-linecap="round"/>')
        o.append(f'<text x="{lx+40}" y="{ly-1}" font-size="13">{lab}</text>')
        lx += 140
    for i, n in enumerate(notes):
        o.append(f'<text x="{X0}" y="{ly+24+20*i}" font-size="12" fill="#333">{esc(n)}</text>')
    o.append('</svg>')
    open(os.path.join(HERE, "breakout_atari.svg"), "w").write("\n".join(o))
    return crossings


if __name__ == "__main__":
    n = draw()
    print(f"breakout_atari.svg ({len(LINKS)} wires, {n} crossings)")

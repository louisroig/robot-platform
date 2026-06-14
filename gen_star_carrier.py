#!/usr/bin/env python3
"""Generate an SVG drawing: bare pin-disc -> ribbed 'star' carrier.

Shows web/rib material added between each peg root and the central hub,
while the pegs' cylindrical *contact faces* are left unchanged.
Pure stdlib, no deps -> writes star_vs_pinions.svg
"""
import math

# ---- palette -------------------------------------------------------------
DISC   = "#d98a5b"; DISC_E = "#8a4a28"
PEG    = "#c8784d"; PEG_E  = "#6f3a1f"
HUB    = "#b9683f"; HUB_E  = "#5e3019"
RIB    = "#5bb3a6"; RIB_E  = "#2f6f66"   # accent so 'added material' reads clearly
FACE   = "#1f6feb"                        # marker colour for unchanged contact faces
INK    = "#222"; MUTE = "#555"

NPEG = 6
R    = 190      # disc radius
Rp   = 138      # peg ring radius
rp   = 34       # peg radius
rh   = 50       # hub half-extent (square)

out = []
def e(s): out.append(s)

def disc(cx, cy):
    e(f'<circle cx="{cx}" cy="{cy}" r="{R}" fill="{DISC}" stroke="{DISC_E}" stroke-width="3"/>')

def hub(cx, cy):
    e(f'<rect x="{cx-rh}" y="{cy-rh}" width="{2*rh}" height="{2*rh}" rx="6" '
      f'fill="{HUB}" stroke="{HUB_E}" stroke-width="3"/>')

def peg(cx, cy, a, mark_face=False):
    px, py = cx + Rp*math.cos(a), cy + Rp*math.sin(a)
    e(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="{rp}" fill="{PEG}" stroke="{PEG_E}" stroke-width="3"/>')
    if mark_face:
        # highlight the outer ~200deg arc = cylindrical contact face left untouched
        a0, a1 = a - math.radians(110), a + math.radians(110)
        x0, y0 = px + rp*math.cos(a0), py + rp*math.sin(a0)
        x1, y1 = px + rp*math.cos(a1), py + rp*math.sin(a1)
        e(f'<path d="M {x0:.1f} {y0:.1f} A {rp} {rp} 0 1 1 {x1:.1f} {y1:.1f}" '
          f'fill="none" stroke="{FACE}" stroke-width="5" stroke-linecap="round"/>')
    return px, py

def rib(cx, cy, a):
    u  = (math.cos(a), math.sin(a))
    n  = (-math.sin(a), math.cos(a))
    wh, wp = 22, 16                       # half-widths at hub end / peg end
    r0 = rh - 4                           # start just inside hub edge
    r1 = Rp - rp + 10                     # blend into peg root
    def pt(r, w, s): return (cx + u[0]*r + s*n[0]*w, cy + u[1]*r + s*n[1]*w)
    p1 = pt(r0, wh, +1); p2 = pt(r1, wp, +1)
    p3 = pt(r1, wp, -1); p4 = pt(r0, wh, -1)
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in (p1, p2, p3, p4))
    e(f'<polygon points="{pts}" fill="{RIB}" stroke="{RIB_E}" stroke-width="2.5"/>')

def label(x, y, txt, anchor="middle", size=20, col=INK, weight="600"):
    e(f'<text x="{x}" y="{y}" font-family="Helvetica,Arial,sans-serif" font-size="{size}" '
      f'font-weight="{weight}" fill="{col}" text-anchor="{anchor}">{txt}</text>')

def leader(x1, y1, x2, y2, col=INK):
    e(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{col}" stroke-width="2"/>')
    e(f'<circle cx="{x2}" cy="{y2}" r="3.5" fill="{col}"/>')

# ---- canvas --------------------------------------------------------------
W, H = 1220, 880
e(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
e(f'<rect width="{W}" height="{H}" fill="#f7f4ef"/>')
label(W/2, 46, "Pin-disc → ribbed &#8220;star&#8221; carrier", size=30)
label(W/2, 74, "web / rib material added at peg roots — cylindrical contact faces unchanged",
      size=17, col=MUTE, weight="400")

angles = [math.radians(-90 + i*360/NPEG) for i in range(NPEG)]

# ---------- BEFORE ----------
cxA, cyA = 320, 360
label(cxA, 150, "BEFORE", size=22, col=MUTE)
label(cxA, 174, "bare pins on disc", size=15, col=MUTE, weight="400")
disc(cxA, cyA)
for a in angles: peg(cxA, cyA, a)
hub(cxA, cyA)

# ---------- AFTER ----------
cxB, cyB = 900, 360
label(cxB, 150, "AFTER", size=22, col=RIB_E)
label(cxB, 174, "ribs tie each peg root to the hub", size=15, col=MUTE, weight="400")
disc(cxB, cyB)
for a in angles: rib(cxB, cyB, a)          # ribs under pegs/hub
peg_pts = [peg(cxB, cyB, a, mark_face=True) for a in angles]
hub(cxB, cyB)

# callouts on AFTER
px, py = peg_pts[1]
leader(cxB+250, 250, px+rp*0.7, py-rp*0.6, FACE)
label(cxB+258, 246, "contact face", anchor="start", size=15, col=FACE)
label(cxB+258, 266, "UNCHANGED", anchor="start", size=15, col=FACE)

ra = angles[2]
rmx = cxB + (rh + (Rp-rp))/2*math.cos(ra)
rmy = cyB + (rh + (Rp-rp))/2*math.sin(ra)
leader(cxB-250, 250, rmx, rmy, RIB_E)
label(cxB-258, 246, "added web /", anchor="end", size=15, col=RIB_E)
label(cxB-258, 266, "rib material", anchor="end", size=15, col=RIB_E)

leader(cxB-235, 470, cxB-rh*0.4, cyB+rh*0.2, HUB_E)
label(cxB-243, 474, "hub", anchor="end", size=15, col=HUB_E)

# ---------- SECTION DETAIL (why faces stay clean) ----------
sy = 600
label(W/2, sy, "Section A–A  (root detail)", size=18)
gx0, gx1 = 250, 970
gtop, gbot = sy+150, sy+200
# base / disc slab
e(f'<rect x="{gx0}" y="{gbot}" width="{gx1-gx0}" height="34" fill="{DISC}" stroke="{DISC_E}" stroke-width="2.5"/>')
# hub block (left)
hx0, hx1 = 300, 360
e(f'<rect x="{hx0}" y="{sy+70}" width="{hx1-hx0}" height="{gbot-(sy+70)}" fill="{HUB}" stroke="{HUB_E}" stroke-width="2.5"/>')
# peg (right) full height, rounded top
pxs, pw = 760, 64
ptop = sy+40
e(f'<path d="M {pxs} {gbot} L {pxs} {ptop+pw/2} A {pw/2} {pw/2} 0 0 1 {pxs+pw} {ptop+pw/2} '
  f'L {pxs+pw} {gbot} Z" fill="{PEG}" stroke="{PEG_E}" stroke-width="2.5"/>')
# rib/web: triangular fillet joining hub side to peg root, low profile
e(f'<path d="M {hx1} {gbot-6} L {pxs} {gbot-6} L {pxs} {gbot-70} '
  f'Q {hx1+30} {gbot-30} {hx1} {gbot-70} Z" fill="{RIB}" stroke="{RIB_E}" stroke-width="2.5"/>')
# markers
e(f'<line x1="{pxs+pw}" y1="{ptop+pw/2}" x2="{pxs+pw}" y2="{gbot-78}" stroke="{FACE}" stroke-width="5" stroke-linecap="round"/>')
label(pxs+pw+14, ptop+pw+6, "contact face (cylindrical) — untouched", anchor="start", size=14, col=FACE)
leader(620, sy+70, (hx1+pxs)/2, gbot-40, RIB_E)
label(612, sy+66, "rib stays low at the root", anchor="end", size=14, col=RIB_E)
label(330, gbot+58, "hub", anchor="middle", size=13, col=HUB_E)
label(pxs+pw/2, gbot+58, "peg / pinion", anchor="middle", size=13, col=PEG_E)

e('</svg>')

with open("star_vs_pinions.svg", "w") as f:
    f.write("\n".join(out))
print("wrote star_vs_pinions.svg")

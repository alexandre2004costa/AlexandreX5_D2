"""Generate SVG figures (benchmark chart, architecture, tourism tour) and the thumbnail page."""
import os

OUT = os.path.dirname(os.path.abspath(__file__))  # writes the SVGs next to this script
os.makedirs(OUT, exist_ok=True)
FONT = "-apple-system,'SF Pro Text','Helvetica Neue',Helvetica,Arial,sans-serif"

# ---------------------------------------------------------------- benchmark chart
# Numbers from the 2024 project presentation (slides 10-11), fully connected graphs.
N = [25, 50, 75, 100, 200, 300, 400, 500, 600, 700, 800, 900]
DIST = {
    "tri": [361276, 532996, 624037, 666204, 892867, 1.15e6, 1.32e6, 1.46e6, 1.61e6, 1.78e6, 1.88e6, 2.06e6],
    "ann": [288108, 478524, 600221, 604397, 827130, 1.04e6, 1.28e6, 1.32e6, 1.48e6, 1.68e6, 1.72e6, 1.88e6],
    "nn":  [300952, 534149, 613487, 705267, 848895, 1.10e6, 1.41e6, 1.37e6, 1.60e6, 1.72e6, 1.84e6, 1.89e6],
}
TIME = {
    "tri": [0, 0, 0, 0, 0, 0, 0, .01, .02, .04, .05, .07],
    "ann": [.07, .07, .08, .09, .13, .19, .27, .38, .5, .7, .8, 1.1],
    "nn":  [0, 0, 0, 0, 0, 0, 0, 0, .01, .02, .02, .03],
}
SER = [  # fixed categorical order: slot1 blue, slot2 orange, slot3 aqua
    ("ann", "Simulated annealing", "#257de0"),
    ("tri", "Triangular approx. (MST)", "#f47230"),
    ("nn", "Nearest neighbour", "#00b894"),
]
TXT, TXT2, GRID, AX = "#191919", "#666666", "#ececec", "#bdbdbd"


def panel(x0, y0, w, h, title, sub, series, ymax, yticks, yfmt, label_y_override=None):
    pl, pr, pt, pb = 52, 185, 54, 40
    iw, ih = w - pl - pr, h - pt - pb
    sx = lambda n: x0 + pl + (n / 900) * iw
    sy = lambda v: y0 + pt + ih - (v / ymax) * ih
    s = [f'<text x="{x0+pl}" y="{y0+20}" font-size="15" font-weight="600" fill="{TXT}">{title}</text>',
         f'<text x="{x0+pl}" y="{y0+38}" font-size="12" fill="{TXT2}">{sub}</text>']
    for t in yticks:
        y = sy(t)
        s.append(f'<line x1="{x0+pl}" x2="{x0+pl+iw}" y1="{y:.1f}" y2="{y:.1f}" stroke="{GRID}" stroke-width="1"/>')
        s.append(f'<text x="{x0+pl-8}" y="{y+4:.1f}" font-size="11" fill="{TXT2}" text-anchor="end">{yfmt(t)}</text>')
    s.append(f'<line x1="{x0+pl}" x2="{x0+pl+iw}" y1="{sy(0):.1f}" y2="{sy(0):.1f}" stroke="{AX}" stroke-width="1"/>')
    for n in [25, 100, 200, 300, 400, 500, 600, 700, 800, 900]:
        s.append(f'<text x="{sx(n):.1f}" y="{y0+pt+ih+18}" font-size="11" fill="{TXT2}" text-anchor="middle">{n}</text>')
    s.append(f'<text x="{x0+pl+iw/2}" y="{y0+h-2}" font-size="11.5" fill="{TXT2}" text-anchor="middle">nodes in graph</text>')
    for key, name, col in series:
        vals = series_vals[key]
        pts = " ".join(f"{sx(n):.1f},{sy(v):.1f}" for n, v in zip(N, vals))
        s.append(f'<polyline points="{pts}" fill="none" stroke="{col}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>')
        for n, v in zip(N, vals):
            s.append(f'<circle cx="{sx(n):.1f}" cy="{sy(v):.1f}" r="3.2" fill="{col}" stroke="#fff" stroke-width="1.5"/>')
        ly = (label_y_override or {}).get(key, sy(vals[-1]))
        s.append(f'<circle cx="{sx(900)+14}" cy="{ly-4:.1f}" r="4" fill="{col}"/>')
        s.append(f'<text x="{sx(900)+22}" y="{ly:.1f}" font-size="12" fill="{TXT}">{name}</text>')
    return "\n".join(s)


W, H = 1080, 380
# Panel A: tour length relative to annealing (the best heuristic on every graph)
rel = {k: [100 * (v / a - 1) for v, a in zip(DIST[k], DIST["ann"])] for k in DIST}
series_vals = rel
# place end labels by hand so they don't collide
ih = H - 54 - 40
sy = lambda v: 54 + ih - (v / 30) * ih
pa = panel(0, 0, 540, H, "Tour length vs. simulated annealing",
           "% longer than the annealing tour (0 % = annealing)", SER, 30, [0, 10, 20, 30],
           lambda t: f"{t:.0f}%", label_y_override={"ann": sy(0) + 16, "tri": sy(rel['tri'][-1]) + 4,
                                                   "nn": sy(rel['nn'][-1]) - 6})
series_vals = TIME
ih = H - 54 - 40
sy2 = lambda v: 54 + ih - (v / 1.2) * ih
pb = panel(540, 0, 540, H, "Running time", "seconds per run", SER, 1.2, [0, 0.4, 0.8, 1.2],
           lambda t: f"{t:.1f} s", label_y_override={"ann": sy2(1.1) + 4, "tri": sy2(0.07) - 8,
                                                    "nn": sy2(0.03) + 14})
chart = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H+34}" viewBox="0 0 {W} {H+34}" font-family="{FONT}">
<rect width="100%" height="100%" fill="#ffffff"/>
<g transform="translate(10,10)">{pa}{pb}</g>
<text x="62" y="{H+26}" font-size="11" fill="{TXT2}">Fully connected graphs, 25–900 nodes. Numbers from the team's 2024 presentation; those datasets are not in the repo.</text>
</svg>'''
open(f"{OUT}/benchmark-fully-connected.svg", "w").write(chart)

# ---------------------------------------------------------------- architecture
def box(x, y, w, h, title, lines, fill="#f6f8fa", stroke="#d0d7de", accent="#6a4ce2"):
    s = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>',
         f'<text x="{x+16}" y="{y+26}" font-size="15" font-weight="600" fill="{TXT}">{title}</text>']
    for i, ln in enumerate(lines):
        s.append(f'<text x="{x+16}" y="{y+48+i*19}" font-size="12.5" fill="{TXT2}">{ln}</text>')
    return "\n".join(s)


def arrow(x1, y1, x2, y2, label=None, lx=0, ly=0):
    s = f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="#8c959f" stroke-width="1.6" marker-end="url(#ah)"/>'
    if label:
        s += f'<text x="{(x1+x2)/2+lx}" y="{(y1+y2)/2+ly}" font-size="11.5" fill="{TXT2}" text-anchor="middle">{label}</text>'
    return s


arch = f'''<svg xmlns="http://www.w3.org/2000/svg" width="940" height="520" viewBox="0 0 940 520" font-family="{FONT}">
<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
<path d="M0,0 L10,5 L0,10 z" fill="#8c959f"/></marker></defs>
<rect width="100%" height="100%" fill="#ffffff"/>
{box(330, 20, 280, 92, "main.cpp  →  DisplayMenu", ["Text menus: pick a graph, then an algorithm", "Times each run, prints path / distance"])}
{box(30, 180, 260, 130, "Data", ["loadGraph(): edges CSV → Graph", "loadNodesInfo(): lat / lon per node", "resolvePath(): finds files in data/"])}
{box(330, 180, 580, 150, "Menu  (TSP algorithms)", [
    "Backtracking: exact search with pruning, O(V!) worst case",
    "Triangular approximation: Prim MST + DFS preorder walk",
    "Simulated annealing: greedy tour, random swaps, T×0.999 per step",
    "Nearest neighbour from a chosen node, backtracks at dead ends",
    "Missing edge? Use Haversine distance between coordinates"])}
{box(30, 380, 260, 112, "data/  (CSV)", ["toy-graphs/ shipping, stadiums, tourism", "fully-connected/  edges_25 … 900", "real-world/  graph 1–3 (1k–10k nodes)"], fill="#fff8f0", stroke="#f0c9a6")}
{box(330, 390, 300, 102, "DataStructures/Graph.h", ["Graph&lt;T&gt; · Vertex&lt;T&gt; · Edge&lt;T&gt;", "unordered_map id → vertex, adjacency lists", "MutablePriorityQueue (for Prim)"])}
{box(660, 390, 250, 102, "Harvesine", ["Great-circle distance in metres", "between two (lat, lon) points"])}
{arrow(400, 112, 200, 178, "load graph", -30, -4)}
{arrow(470, 112, 520, 178, "run algorithm", 46, 0)}
{arrow(160, 378, 160, 312, "read", 22, 4)}
{arrow(480, 330, 480, 388)}
{arrow(780, 330, 785, 388)}
{arrow(250, 312, 360, 388, "builds", 6, -8)}
</svg>'''
open(f"{OUT}/architecture.svg", "w").write(arch)

# ---------------------------------------------------------------- tourism tour (Porto)
# Schematic positions roughly following the real map of Porto's old town.
P = {0: ("Carmo", 150, 90), 3: ("Clérigos", 215, 175), 4: ("Bolsa", 140, 330),
     2: ("Sé", 420, 215), 1: ("Ponte D. Luís I", 470, 360)}
E = [(0, 1, 1300), (0, 2, 1000), (0, 3, 450), (0, 4, 750), (1, 2, 450), (1, 3, 950), (1, 4, 450),
     (2, 3, 500), (2, 4, 600), (3, 4, 750)]
TOUR = [0, 3, 2, 1, 4, 0]
tour_edges = {frozenset(p) for p in zip(TOUR, TOUR[1:])}


def tour_svg(dark=False, scale=1.0, ox=0, oy=0, show_title=True):
    bg, fg, fg2 = ("#161b22", "#e6edf3", "#8b949e") if dark else ("#ffffff", TXT, TXT2)
    faint = "#30363d" if dark else "#e3e6ea"
    hi = "#ffa657" if dark else "#f47230"
    s = []
    X = lambda v: ox + v * scale
    Y = lambda v: oy + v * scale
    for a, b, d in E:
        if frozenset((a, b)) in tour_edges:
            continue
        s.append(f'<line x1="{X(P[a][1])}" y1="{Y(P[a][2])}" x2="{X(P[b][1])}" y2="{Y(P[b][2])}" stroke="{faint}" stroke-width="{1.5*scale}" stroke-dasharray="{5*scale} {5*scale}"/>')
    for a, b in zip(TOUR, TOUR[1:]):
        d = next(w for x, y, w in E if {x, y} == {a, b})
        x1, y1, x2, y2 = X(P[a][1]), Y(P[a][2]), X(P[b][1]), Y(P[b][2])
        s.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{hi}" stroke-width="{3.5*scale}" stroke-linecap="round"/>')
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        s.append(f'<rect x="{mx-24*scale}" y="{my-10*scale}" width="{48*scale}" height="{20*scale}" rx="{10*scale}" fill="{bg}" stroke="{hi}" stroke-width="{1*scale}"/>')
        s.append(f'<text x="{mx}" y="{my+4.2*scale}" font-size="{11.5*scale}" fill="{fg}" text-anchor="middle">{d} m</text>')
    for i, (name, x, y) in P.items():
        s.append(f'<circle cx="{X(x)}" cy="{Y(y)}" r="{9*scale}" fill="{fg}" stroke="{bg}" stroke-width="{3*scale}"/>')
        s.append(f'<text x="{X(x)}" y="{Y(y)+4*scale}" font-size="{10.5*scale}" font-weight="700" fill="{bg}" text-anchor="middle">{i}</text>')
        anchor, dx = ("start", 16) if x < 300 else ("end", -16)
        ty = y - 12
        if name.startswith("Ponte"):
            anchor, dx, ty = "middle", -30, y + 30
        s.append(f'<text x="{X(x+dx)}" y="{Y(ty)}" font-size="{13.5*scale}" font-weight="600" fill="{fg}" text-anchor="{anchor}">{name}</text>')
    if show_title:
        s.insert(0, f'<text x="{X(20)}" y="{Y(32)}" font-size="{16*scale}" font-weight="600" fill="{fg}">Tourism graph: optimal tour = 2600 m</text>'
                    f'<text x="{X(20)}" y="{Y(52)}" font-size="{12*scale}" fill="{fg2}">Found by backtracking. Dashed lines are the edges not used. Layout is schematic.</text>')
    return "\n".join(s)


tour = f'''<svg xmlns="http://www.w3.org/2000/svg" width="560" height="430" viewBox="0 0 560 430" font-family="{FONT}">
<rect width="100%" height="100%" fill="#ffffff"/>
<g transform="translate(0,20)">{tour_svg()}</g></svg>'''
open(f"{OUT}/tourism-optimal-tour.svg", "w").write(tour)

# ---------------------------------------------------------------- thumbnail 1280x720
thumb = f'''<!DOCTYPE html><html><head><meta charset="utf-8"><style>
*{{margin:0;padding:0}} html,body{{width:1280px;height:720px;overflow:hidden;background:#0d1117;font-family:{FONT}}}
.l{{position:absolute;left:80px;top:150px;width:560px;color:#e6edf3}}
.k{{font:600 18px Menlo,monospace;color:#d2a8ff;letter-spacing:.5px}}
h1{{font-size:68px;line-height:1.02;font-weight:700;margin:18px 0 22px;letter-spacing:-1.5px}}
p{{font-size:23px;line-height:1.4;color:#8b949e}}
.tags{{margin-top:34px;display:flex;gap:10px;flex-wrap:wrap}}
.tags span{{font:500 16px Menlo,monospace;color:#79c0ff;border:1px solid #30363d;border-radius:20px;padding:7px 14px}}
svg{{position:absolute;right:40px;top:110px}}
</style></head><body>
<div class="l"><div class="k">C++17 · TRAVELLING SALESMAN</div>
<h1>Shipping &amp; delivery route planner</h1>
<p>Backtracking, MST approximation, simulated annealing and nearest neighbour on graphs of up to 10,000 nodes.</p>
<div class="tags"><span>backtracking</span><span>Prim MST</span><span>annealing</span><span>Haversine</span></div></div>
<svg width="600" height="520" viewBox="0 0 600 520" font-family="{FONT}">{tour_svg(dark=True, scale=1.18, ox=-20, oy=-10, show_title=False)}</svg>
</body></html>'''
open(f"{OUT}/thumbnail.html", "w").write(thumb)
print("ok")

"""Figures of the paper that show results or a run, from data/ (no runs). Needs matplotlib and numpy.

    python scripts/figures.py            writes fig_time.pdf, fig_standing.pdf, fig_hard.pdf, fig_method.tex to figures/

fig_method.tex, fig_law.tex and fig_cases.tex (drawings) are compiled with pdflatex.
"""
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from evr import graphs  # noqa: E402
from evr.algorithm1 import Sim  # noqa: E402
from tables import GRIDS, LARGE, rows  # noqa: E402

OUT = os.path.join(ROOT, "figures")
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"], "font.size": 8,
                     "axes.titlesize": 8, "axes.labelsize": 8, "legend.fontsize": 7.5, "xtick.labelsize": 7,
                     "ytick.labelsize": 7, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#888888", "xtick.color": "#555555", "ytick.color": "#555555", "axes.grid": True,
                     "grid.color": "#e6e6e6", "grid.linewidth": 0.6, "pdf.fonttype": 42, "mathtext.fontset": "stix"})
STYLE = {"evr-pibt": ("#257de0", "-", "EVR-PIBT (ours)"), "pibt": ("#f47230", "--", "PIBT"),
         "lacam": ("#00b894", "-.", "LaCAM"), "rhcr": ("#f2a600", ":", "RHCR")}


def short(m):
    return m.replace("-10-2-1", "").replace("_1_256", "").replace("_0_256", "")


def curve(ax, series, method, x0):
    """Mean over runs, up to the shortest run."""
    n = min(map(len, series))
    color, dash, label = STYLE[method]
    ax.plot((np.arange(n) + x0) * 250, np.mean([s[:n] for s in series], axis=0), color=color, ls=dash, lw=1.2, label=label)


def fig_time():
    runs = defaultdict(list)
    for name in ("benchmark_grids.jsonl.gz", "large_maps.jsonl.gz"):
        for r in rows(name):
            if r["windows"]:
                w = r["windows"][:(r.get("steps_reached") or 10000) // 250]
                runs[r["map"], r["agents"], r["method"]].append(np.array(w) / 250)
    order = ("warehouse-10-20-10-2-1", "maze-32-32-4", "room-64-64-8", "maze-32-32-2", "den312d", "random-32-32-20",
             "maze-128-128-1")
    panels = [(m, GRIDS[m][1]) for m in order] + [(m, 10000) for m in LARGE]
    fig, axs = plt.subplots(3, 5, figsize=(7.0, 4.3))
    axs = axs.ravel()
    for ax, (m, k) in zip(axs, panels):
        for a in STYLE:
            if runs[m, k, a]:
                curve(ax, runs[m, k, a], a, 0.5)
        if m == "Paris_1_256":
            ax.axvline(2500, color="#555555", ls=(0, (3, 2)), lw=0.8, zorder=1)
        ax.set_title(f"{short(m)}, {k:,}", pad=3)
        ax.set_xlim(0, 10000)
        ax.set_ylim(bottom=0)
        ax.set_xticks([0, 5000, 10000], ["0", "5k", "10k"])
    for ax in axs[len(panels):]:
        ax.axis("off")
    for i in (0, 5, 10):
        axs[i].set_ylabel("goals per step")
    for i in range(8, 13):
        axs[i].set_xlabel("step")
    axs[13].legend([Line2D([], [], color=c, ls=d, lw=1.4) for c, d, _ in STYLE.values()], [x[2] for x in STYLE.values()],
                   loc="center left", frameon=False, bbox_to_anchor=(0.0, 0.5))
    fig.tight_layout(h_pad=0.6, w_pad=0.5)
    fig.savefig(os.path.join(OUT, "fig_time.pdf"), bbox_inches="tight")


def fig_standing():
    runs = defaultdict(list)
    for r in rows("large_maps.jsonl.gz"):
        runs[r["map"], r["method"]].append(r["standing"])
    fig, axs = plt.subplots(2, 3, figsize=(3.4, 2.2))
    for ax, m in zip(axs.ravel(), LARGE[:5]):
        for a in ("evr-pibt", "pibt"):
            curve(ax, runs[m, a], a, 1)
        ax.set_title(short(m), pad=2)
        ax.set_xlim(0, 10000)
        ax.set_ylim(bottom=0)
        ax.set_xticks([0, 5000, 10000], ["0", "5k", "10k"])
    for ax in (*axs[1], axs[0, 2]):
        ax.set_xlabel("step")
    for ax in axs[:, 0]:
        ax.set_ylabel("agents")
    axs[1, 2].axis("off")
    axs[1, 2].legend(*axs[0, 0].get_legend_handles_labels(), loc="center", frameon=False)
    fig.tight_layout(h_pad=0.4, w_pad=0.3)
    fig.savefig(os.path.join(OUT, "fig_standing.pdf"), bbox_inches="tight")


def fig_hard():
    with plt.rc_context({"font.size": 7}):
        fig, axes = plt.subplots(3, 2, figsize=(3.3, 1.75))
        for ax in axes.flat:
            ax.axis("off")
        for ax, g, tag in zip(axes.flat, graphs.hand_built(), "abcde"):
            for v, (y, x) in enumerate(g["cells"]):
                ax.add_patch(Rectangle((x, y), 1, 1, fc="#7fb2e5" if v in g["passage"] else "white", ec="#444444", lw=0.5))
            ax.set_xlim(-0.2, 21.2)
            ax.set_ylim(max(c[0] for c in g["cells"]) + 1.2, -0.2)
            ax.set_aspect("equal", anchor="NW")
            ax.set_title(f"({tag}) $|V|={g['n']}$, $L(G)={g['L']}$, $n={g['n'] - g['L']}$", fontsize=7, loc="left", pad=2)
        fig.subplots_adjust(0.01, 0.0, 1, 0.92, wspace=0.05, hspace=0.35)
        fig.savefig(os.path.join(OUT, "fig_hard.pdf"))


# ---- one whole round of EVR-PIBT, drawn from a run of evr/algorithm1.py
HEAD = r"""% Generated by scripts/figures.py from a run of evr/algorithm1.py.
\RequirePackage{fix-cm}
\documentclass[tikz,border=2pt]{standalone}
\usepackage{times}
\usepackage{amsmath,amssymb}
\DeclareMathSizes{7}{7}{5}{4}
\usetikzlibrary{shapes.geometric,decorations.pathreplacing,patterns,arrows.meta}
\definecolor{blueag}{RGB}{31,94,184}
\colorlet{colP}{red!22}
\colorlet{colO}{yellow!45}
\colorlet{colA}{blueag!20}
\newcommand{\labfont}{\fontsize{7}{8}\selectfont}
\tikzset{lab/.style={font=\labfont, inner sep=0.5pt},
  note/.style={font=\labfont, inner sep=0pt, anchor=north west, align=left},
  mv/.style={-{Stealth[length=3.6pt,width=3.4pt]}, line width=0.8pt, shorten <=0pt, shorten >=0pt},
  ev/.style={-{Stealth[length=3.6pt,width=3.4pt]}, line width=0.7pt, densely dashed, orange!85!black}}
\newcommand{\cell}[3][white]{\draw[fill=#1, draw=black!55, line width=0.4pt] ({#2-0.45},{#3-0.45}) rectangle ({#2+0.45},{#3+0.45});}
\newcommand{\hatch}[2]{\fill[pattern=north east lines, pattern color=black!45] ({#1-0.45},{#2-0.45}) rectangle ({#1+0.45},{#2+0.45});}
\newcommand{\junction}[2]{\draw[black, line width=1.1pt] ({#1-0.45},{#2-0.45}) rectangle ({#1+0.45},{#2+0.45});}
\newcommand{\train}[2]{\fill[black] (#1,#2) circle (0.26);}
\newcommand{\other}[2]{\fill[black!45] (#1,#2) circle (0.26);}
\newcommand{\blue}[2]{\fill[blueag] (#1,#2) circle (0.29); \node[font=\labfont, text=white, inner sep=0pt] at (#1,#2) {$a$};}
\newcommand{\goal}[2]{\node[star, star points=5, star point ratio=2.2, fill=orange!90!black, inner sep=0pt, minimum size=5pt] at (#1,#2) {};}
\begin{document}
\begin{tikzpicture}[x=0.44cm, y=0.44cm]
"""
CELLS = [(0, 0), (1, 0), (2, 0), (3, 0), (0, 1), (0, -1), (0, -2)]      # J = (0, 0), b = (1, 0), y = (0, 1)
AGENTS, GOALS = [(1, 0), (2, 0), (3, 0)], [(3, 0), (0, -2), (0, -1)]    # the first one is the top agent
P, O, A = [(0, 1)], [(0, -1), (0, -2)], [(2, 0), (3, 0)]


def arrow(p, q, style):
    dx, dy = q[0] - p[0], q[1] - p[1]
    return rf"\draw[{style}] ({p[0] + .3 * dx:.2f},{p[1] + .3 * dy:.2f}) -- ({q[0] - .2 * dx:.2f},{q[1] - .2 * dy:.2f});"


def fig_method():
    ix = {c: i for i, c in enumerate(CELLS)}
    adj = [[ix[q] for q in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)) if q in ix] for x, y in CELLS]
    goals = [ix[g] for g in GOALS]
    s = Sim(adj, [ix[c] for c in AGENTS], lambda a, v: goals[a], seed=1)
    s.new_goal = lambda a, v: v                                         # an agent on its goal stays unless pushed
    frames = [AGENTS]
    while frames[-1][0] != GOALS[0]:
        s.priority = [1000, 49, 48]
        s.step()
        frames.append([CELLS[v] for v in s.pos])
    assert len(frames) == 9
    names = ["start", "go", "wait", "wait", "back", "back", "done", "PIBT"]
    out = []
    for t in range(8):
        out.append(rf"\begin{{scope}}[shift={{({t % 4 * 4.75:.2f},{-(t // 4) * 5.0:.2f})}}]")
        for c in CELLS:
            fill = "colP" if c in P else "colO" if c in O else "colA" if c in A else "white"
            out.append(rf"\cell[{fill}]{{{c[0]}}}{{{c[1]}}}")
        out.append(r"\junction{0}{0}")
        for i, (x, y) in enumerate(frames[t]):
            out.append(rf"\{'blue' if i == 0 else 'train'}{{{x}}}{{{y}}}")
        for i, (p, q) in enumerate(zip(frames[t], frames[t + 1])):
            if p != q:
                out.append(arrow(p, q, "mv, blueag" if i == 0 else "mv"))
        out.append(r"\goal{3.24}{0.24}")
        if t == 0:
            out += [rf"\node[lab] at ({x},{y}) {{{n}}};" for x, y, n in
                    ((0, 1, "$y$"), (0, 0, "$J$"), (1, -0.75, "$b$"), (2, -0.75, "$n_0$"))]
        out.append(rf"\node[lab, anchor=west] at (0.75,-1.75) {{$t={t}$: {names[t]}}};")
        out.append(r"\end{scope}")
    with open(os.path.join(OUT, "fig_method.tex"), "w", encoding="utf-8", newline="\n") as f:
        f.write(HEAD + "\n".join(out) + "\n" + LEGEND + "\\end{tikzpicture}\n\\end{document}\n")


LEGEND = r"""\begin{scope}[shift={(-0.1,-8.35)}]
  \newcommand{\key}[3][white]{\draw[fill=#1, draw=black!55, line width=0.4pt] ({#2-0.3},-0.3) rectangle ({#2+0.3},0.3); \node[lab, anchor=west] at ({#2+0.45},0) {#3};}
  \key[colP]{0}{$P$} \key[colO]{2.0}{$O$} \key[colA]{4.0}{$A$}
  \blue{6.2}{0} \node[lab, anchor=west] at (6.6,0) {\strut top agent};
  \train{10.3}{0} \node[lab, anchor=west] at (10.7,0) {\strut blocking agent};
  \goal{16.0}{0} \node[lab, anchor=west] at (16.3,0) {\strut goal};
\end{scope}
"""


if __name__ == "__main__":
    for draw in (fig_time, fig_standing, fig_hard, fig_method):
        draw()
        print(draw.__name__)

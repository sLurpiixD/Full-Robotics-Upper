"""2-D cross tables for the placeholder verification rows.

One module, used by `placeholder_sweep_check.py --slices` and by
`placeholder_diagnose.py`, so the table is defined once.

A table pins any coordinates (``r=-90, ep=45``), sweeps two axes taken from the
seven arm angles or the three neck angles, and prints one matrix per combination
of whatever is left. Nothing is hard-coded to a particular recorded grid: the
same call scales from a single pinned cell to the whole dataset, and the
resolution is whatever the sweep file recorded.

A cell is the largest |C# - oracle| over that part's own channels and both arms,
in degrees, with a marker when the row behind it is not a scored solve.
"""
from __future__ import annotations

POSE_INDEX = {"p": 0, "y": 1, "r": 2, "ep": 3, "er": 4, "wp": 5, "wy": 6}
NECK_INDEX = {"yaw": 0, "pitch": 1, "roll": 2}

# name: (kind, channels the cell reports, default column axis, default row axis)
SLICE_PARTS = {
    "shoulder": ("pose", ("p", "y", "r"), "p", "y"),
    "elbow": ("pose", ("ep", "er"), "ep", "er"),
    "wrist": ("pose", ("wp", "wy"), "wp", "wy"),
    "neck": ("neck", ("ch0", "ch1", "ch2", "ch3", "ch4"), "yaw", "pitch"),
    "arm": ("pose", ("p", "y", "r", "ep", "er", "wp", "wy"), "p", "y"),
}

MARK_KIND = {"band": "*", "guard": "**", "held": "!"}

LEGEND = (
    "    *   banded: a wrist channel is inside its blend band or limit",
    "    **  guard: a documented gate",
    "    !   held: the solver kept a channel instead of solving the pose",
    "    ?   no row at that node",
)


def parse_holds(argv):
    """Every --slice-hold k=v, k=v collected into one dict."""
    holds = {}
    for i, arg in enumerate(argv):
        value = None
        if arg == "--slice-hold" and i + 1 < len(argv):
            value = argv[i + 1]
        elif arg.startswith("--slice-hold="):
            value = arg.split("=", 1)[1]
        if not value:
            continue
        for item in value.split(","):
            if "=" not in item:
                continue
            key, raw = item.split("=", 1)
            try:
                holds[key.strip()] = float(raw)
            except ValueError:
                pass
    return holds


def option(argv, name):
    for i, arg in enumerate(argv):
        if arg == name and i + 1 < len(argv):
            return argv[i + 1]
        if arg.startswith(name + "="):
            return arg.split("=", 1)[1]
    return None


def _cell_value(cell, channels):
    values = [cell["d"][ch] for ch in channels if ch in cell["d"]]
    return max(values) if values else None


def slice_tables(cells, part=None, cols=None, rows=None, holds=None,
                 max_tables=8):
    """Print the tables for `part` (or every part) under the given pins."""
    holds = holds or {}
    wanted = part or "all"
    names = list(SLICE_PARTS) if wanted == "all" else [wanted]

    for name in names:
        if name not in SLICE_PARTS:
            print("unknown slice part '%s' - one of %s"
                  % (name, ", ".join(SLICE_PARTS)))
            return
        kind, channels, dcol, drow = SLICE_PARTS[name]
        index = POSE_INDEX if kind == "pose" else NECK_INDEX
        col = cols or dcol
        row = rows or drow
        if col not in index or row not in index:
            print("%s: axis must be one of %s" % (name, ", ".join(index)))
            continue
        pinned = {k: v for k, v in holds.items() if k in index}

        own = [c for c in cells
               if all(abs(c[kind][index[k]] - v) < 1e-6
                      for k, v in pinned.items())]
        if not own:
            print("\n%s: no row matches %s" % (
                name, ", ".join("%s=%g" % (k, v) for k, v in pinned.items())))
            continue

        rest_names = [n for n in index if n not in (col, row) and n not in pinned]
        families = {}
        for cell in own:
            fam = tuple(cell[kind][index[n]] for n in rest_names)
            families.setdefault(fam, []).append(cell)

        tables = []
        for fam, group in families.items():
            cs = sorted({c[kind][index[col]] for c in group})
            rs = sorted({c[kind][index[row]] for c in group})
            if len(cs) < 2 or len(rs) < 2:
                continue
            tables.append((len(cs) * len(rs), -len(fam), fam, cs, rs, group))
        tables.sort(reverse=True)

        print("\n%s: C# - oracle (deg), worst over %s and both arms"
              % (name, ", ".join(channels)))
        if pinned:
            print("  pinned " + ", ".join("%s=%g" % (k, v) for k, v in pinned.items()))
        if not tables:
            print("  no complete %s x %s grid at this pin" % (col, row))
            continue

        for n, (_size, _depth, fam, cs, rs, group) in enumerate(tables[:max_tables]):
            table = {}
            marks = {}
            for cell in group:
                value = _cell_value(cell, channels)
                if value is None:
                    continue
                at = (cell[kind][index[col]], cell[kind][index[row]])
                if at not in table or value > table[at]:
                    table[at] = value
                mark = MARK_KIND.get(cell["kind"], "")
                if mark:
                    marks[at] = mark

            label = ", ".join("%s=%g" % (n2, v) for n2, v in zip(rest_names, fam))
            print("  [%d/%d] %s" % (n + 1, min(len(tables), max_tables),
                                    label if label else "the whole grid"))
            print("    " + " " * 14 + "".join("%12g" % c for c in cs))
            for r in rs:
                line = "    " + ("%s=%g" % (row, r)).ljust(14)
                for c in cs:
                    v = table.get((c, r))
                    if v is None:
                        line += "%10s?" % "--"
                    else:
                        line += "%10.2e%s" % (v, marks.get((c, r), ""))
                print(line)

        if len(tables) > max_tables:
            print("  ... %d more tables; pin another axis (--slice-hold) or "
                  "raise --max-tables" % (len(tables) - max_tables))
        for line in LEGEND:
            print(line)

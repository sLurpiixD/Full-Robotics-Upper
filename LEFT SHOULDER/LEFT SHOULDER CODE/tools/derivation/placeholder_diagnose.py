"""Diagnostic report over the placeholder verification CSVs.

`verify poses`, `verify sweep`, `verify all` and `sweep record` write one CSV per
run. This script reads them, recomputes the oracle with `placeholder_sweep_check`
(the same code the gate uses, so there is one implementation), and prints the
analysis a person needs to tell a real defect from a documented gate:

    inventory      what was recorded, by kind, and what is missing
    legs           P1/P2/P3/P4 and the neck, scored only, with percentiles
    per part       mean / median / p95 / max per joint and per point
    slices         the 2-D cross tables, one per part, with the gate marks
    outliers       the worst rows per channel, with the pose that produced them
    sensitivity    which joint the error tracks (rank correlation)
    determinism    identical poses must give identical angles
    scale          resized bodies must give the same angles
    gates          held and banded rows, and the poses the solver refuses

    uv run --project tools/math python tools/derivation/placeholder_diagnose.py \
        tools/test/derivation/temp/full-20261206b/*.csv

Exit code 0 means the report was produced; it is a reading, not a gate.
"""
from __future__ import annotations

import contextlib
import csv
import io
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import placeholder_sweep_check as chk  # noqa: E402
from placeholder_slices import option, parse_holds, slice_tables  # noqa: E402

KEYS = chk.KEYS
NECK = ("yaw", "pitch", "roll")
SCORED = chk.SCORED


def number(text):
    """A CSV cell as a float, or None when the cell is empty.

    A captured frame writes an empty expectation on purpose: there was no intended
    pose, and zero would read as one.
    """
    return float(text) if text else None


def rows_of(path):
    with Path(path).open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def percentile(values, p):
    if not values:
        return 0.0
    ordered = sorted(values)
    at = int(round(p * (len(ordered) - 1)))
    return ordered[min(max(at, 0), len(ordered) - 1)]


def mean(values):
    return sum(values) / len(values) if values else 0.0


def ranks(values):
    order = sorted(range(len(values)), key=lambda i: values[i])
    out = [0.0] * len(values)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and values[order[j + 1]] == values[order[i]]:
            j += 1
        shared = (i + j) / 2.0
        for k in range(i, j + 1):
            out[order[k]] = shared
        i = j + 1
    return out


def spearman(xs, ys):
    if len(xs) < 8:
        return 0.0
    rx, ry = ranks(xs), ranks(ys)
    mx, my = mean(rx), mean(ry)
    num = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    dx = math.sqrt(sum((a - mx) ** 2 for a in rx))
    dy = math.sqrt(sum((b - my) ** 2 for b in ry))
    return num / (dx * dy) if dx > 0 and dy > 0 else 0.0


def bar(value, top, width=28):
    if top <= 0:
        return ""
    n = int(round(value / top * width))
    return "#" * max(n, 1 if value > 0 else 0)


class Report:
    def __init__(self):
        self.files = 0
        self.counts = {"rows": 0, "scored": 0, "band": 0, "guard": 0}
        self.kind = {}
        self.legs = {k: [] for k in ("P1", "P2", "P3", "P4", "neck")}
        self.channel = {k: [] for k in ("P1", "P2")}
        self.point = {k: [] for k in ("P3", "P4")}
        self.worst = {}
        self.rows = []
        self.held = []
        self.band_axes = {}
        self.all_angles = {}

    def add(self, row, path):
        kind = row["kind"]
        scored = kind in SCORED
        self.counts["rows"] += 1
        self.kind[kind] = self.kind.get(kind, 0) + 1
        if scored:
            self.counts["scored"] += 1
        elif kind in ("band", "guard"):
            self.counts[kind] += 1

        pose = tuple(number(row["exp_l_" + k]) for k in KEYS)
        if all(v is None for v in pose):
            pose = None
        self.all_angles.setdefault((path, pose), []).append(row)

        def at(name):
            return (float(row[name + "_x"]), float(row[name + "_y"]),
                    float(row[name + "_z"]))

        record = {"case": row["case"], "kind": kind, "pose": pose,
                  "neck": tuple(number(row["exp_neck_" + k]) for k in NECK),
                  "elbow": at("elbow_l"), "wrist": at("wrist_l"),
                  "hand": at("hand_l"), "head": at("head"),
                  "d": {}, "p3": {}, "p4": {}}

        for side in ("left", "right"):
            prefix = chk.SIDE[side]["prefix"]
            frame, oracle = chk.solve_row(row, side)
            for key in KEYS:
                py = oracle.get(key)
                if py is None:
                    continue
                d1 = abs(chk.delta(float(row[prefix + "_" + key]), py))
                want = number(row["exp_" + prefix + "_" + key])
                if scored and want is not None:
                    d2 = abs(chk.delta(py, want))
                    self.legs["P1"].append(d1)
                    self.legs["P2"].append(d2)
                    self.channel["P1"].append((key, d1, row["case"], side))
                    self.channel["P2"].append((key, d2, row["case"], side))
                record["d"][key] = max(record["d"].get(key, 0.0), d1)

            angles = {k: oracle.get(k) for k in KEYS}
            if all(v is not None for v in angles.values()):
                e, w, h = chk.forward_row(row, side, angles,
                                          chk.point(row, chk.SIDE[side]["shoulder"]))
                straight = chk.wrist_straight(row)
                for i, (got, label) in enumerate(((e, "elbow"), (w, "wrist"),
                                                  (h, "hand"))):
                    d = float(np.linalg.norm(got - chk.point(row, chk.SIDE[side][label])))
                    if scored and not (i == 2 and not straight):
                        self.legs["P4"].append(d)
                        self.point["P4"].append((label, d, row["case"]))
                    record["p4"][label] = max(record["p4"].get(label, 0.0), d)

            tags = ("le", "lw", "lh") if side == "left" else ("re", "rw", "rh")
            for i, label in enumerate(("elbow", "wrist", "hand")):
                tag = tags[i]
                got = np.array((float(row["fw_" + tag + "_x"]),
                                float(row["fw_" + tag + "_y"]),
                                float(row["fw_" + tag + "_z"])))
                d = float(np.linalg.norm(got - chk.point(row, chk.SIDE[side][label])))
                if scored and not (i == 2 and not chk.wrist_straight(row)):
                    self.legs["P3"].append(d)
                    self.point["P3"].append((label, d, row["case"]))
                record["p3"][label] = max(record["p3"].get(label, 0.0), d)

        frame = chk.ik.torso_frame(chk.point(row, "spine_shoulder"),
                                   chk.point(row, "spine_mid"),
                                   chk.point(row, "shoulder_l"),
                                   chk.point(row, "shoulder_r"))
        nframe = chk.torso(frame)
        got = chk.neckmod.bone_angles(chk.neutral_head(nframe),
                                      chk.point(row, "head") - chk.point(row, "neck"),
                                      nframe)
        if got is not None:
            chans = chk.neckmod.solve(got[0], got[1], got[2])["channels"]
            order = ["yaw", "lower_right", "lower_left", "upper_right", "upper_left"]
            for i, key in enumerate(order):
                d = abs(float(row["neck_" + str(i)]) - chans[key])
                record["d"]["ch" + str(i)] = d
                if scored:
                    self.legs["neck"].append(d)

        if any(row.get(p + "_pitch_held") == "1" for p in ("l", "r")):
            self.held.append((row["case"], pose, kind))

        if kind == "band":
            for axis, key in (("wrist pitch", "wp"), ("wrist yaw", "wy")):
                if abs(pose[KEYS.index(key)]) >= 80.0:
                    self.band_axes[axis] = self.band_axes.get(axis, 0) + 1

        self.rows.append(record)

    def leg_line(self, name, values, unit):
        if not values:
            return f"  {name:<6} (none scored)"
        return (f"  {name:<6} mean {mean(values):>10.2e}  median "
                f"{percentile(values, 0.5):>10.2e}  p95 {percentile(values, 0.95):>10.2e}  "
                f"max {max(values):>10.2e}  {unit}")

    def inventory(self):
        print("== inventory ==")
        print(f"  files {self.files}   rows {self.counts['rows']}   "
              f"scored {self.counts['scored']}   band {self.counts['band']}   "
              f"guard {self.counts['guard']}")
        parts = ", ".join(f"{k} {v}" for k, v in sorted(self.kind.items()))
        print(f"  kinds {parts}")
        if self.counts["scored"] == 0 and not self.kind.get("live"):
            print("  WARNING: nothing scored - a dataset of gates proves nothing")

    def legs_report(self):
        print()
        print("== legs, scored rows only ==")
        print(self.leg_line("P1", self.legs["P1"], "deg  (C# - oracle)"))
        print(self.leg_line("P2", self.legs["P2"], "deg  (oracle - pose)"))
        print(self.leg_line("P3", self.legs["P3"], "m    (C# rebuild)"))
        print(self.leg_line("P4", self.legs["P4"], "m    (oracle forward)"))
        print(self.leg_line("neck", self.legs["neck"], "deg  (map, C# - oracle)"))
        print()
        print("  distribution of P1 (log10 deg), one # per 2% of rows")
        bins = {}
        for v in self.legs["P1"]:
            e = int(math.floor(math.log10(v))) if v > 0 else -12
            e = max(min(e, 1), -8)
            bins[e] = bins.get(e, 0) + 1
        top = max(bins.values()) if bins else 1
        for e in sorted(bins):
            print(f"    1e{e:<3d} {bins[e]:>6} {bar(bins[e], top)}")

    def live_report(self):
        rows = [r for r in self.rows if r["kind"] == "live"]
        if not rows:
            return
        print()
        print("== live capture, measured not scored ==")
        print(f"  {len(rows)} captured frame(s); a captured frame has no intended pose,")
        print("  so the only comparison left is the C# solver against the oracle")
        print(f"  {'channel':<16}{'mean':>10}{'median':>10}{'p95':>10}{'max':>10}")
        for key, label in (("p", "shoulder pitch"), ("y", "shoulder yaw"),
                           ("r", "shoulder roll"), ("ep", "elbow pitch"),
                           ("er", "elbow roll"), ("wp", "wrist pitch"),
                           ("wy", "wrist yaw")):
            values = [r["d"][key] for r in rows if key in r["d"]]
            if not values:
                continue
            print(f"  {label:<16}{mean(values):>10.2e}{percentile(values, 0.5):>10.2e}"
                  f"{percentile(values, 0.95):>10.2e}{max(values):>10.2e}")
        for label in ("elbow", "wrist", "hand"):
            values = [r["p3"][label] for r in rows if label in r["p3"]]
            if not values:
                continue
            print(f"  {label + ' (m)':<16}{mean(values):>10.2e}"
                  f"{percentile(values, 0.5):>10.2e}{percentile(values, 0.95):>10.2e}"
                  f"{max(values):>10.2e}")

    def parts_report(self):
        print()
        print("== per part, scored rows ==")
        print(f"  {'joint':<16}{'mean':>10}{'median':>10}{'p95':>10}{'max':>10}  at")
        for key, label in (("p", "shoulder pitch"), ("y", "shoulder yaw"),
                           ("r", "shoulder roll"), ("ep", "elbow pitch"),
                           ("er", "elbow roll"), ("wp", "wrist pitch"),
                           ("wy", "wrist yaw")):
            values = [d for (k, d, case, side) in self.channel["P1"] if k == key]
            worst = max((x for x in self.channel["P1"] if x[0] == key),
                        key=lambda x: x[1], default=None)
            print(f"  {label:<16}{mean(values):>10.2e}{percentile(values, 0.5):>10.2e}"
                  f"{percentile(values, 0.95):>10.2e}"
                  f"{(max(values) if values else 0.0):>10.2e}  "
                  f"{'' if worst is None else worst[2] + ' ' + worst[3][0]}")
        print()
        print(f"  {'point':<16}{'mean':>10}{'median':>10}{'p95':>10}{'max':>10}  at")
        for label in ("elbow", "wrist", "hand"):
            values = [d for (k, d, case) in self.point["P3"] if k == label]
            worst = max((x for x in self.point["P3"] if x[0] == label),
                        key=lambda x: x[1], default=None)
            print(f"  {label:<16}{mean(values):>10.2e}{percentile(values, 0.5):>10.2e}"
                  f"{percentile(values, 0.95):>10.2e}"
                  f"{(max(values) if values else 0.0):>10.2e}  "
                  f"{'' if worst is None else worst[2]}")

    def outliers(self, per_key=3):
        print()
        print("== outliers: the worst scored rows per channel ==")
        for key in KEYS:
            hits = sorted((x for x in self.channel["P1"] if x[0] == key),
                          key=lambda x: x[1], reverse=True)[:per_key]
            if not hits:
                continue
            text = ", ".join(f"{case}/{side[0]} {d:.2e}" for (_, d, case, side) in hits)
            print(f"  {key:<3} {text}")

    def sensitivity(self):
        print()
        print("== sensitivity: does the error track a joint? (rank correlation) ==")
        axes = {}
        for record in self.rows:
            if record["kind"] not in SCORED:
                continue
            for key in KEYS:
                if key not in record["d"]:
                    continue
                axes.setdefault(key, []).append((record["pose"], record["d"][key]))

        for key in KEYS:
            data = axes.get(key)
            if not data or len(data) < 8:
                continue
            best = ("", 0.0)
            for i, axis in enumerate(KEYS):
                rho = spearman([p[i] for p, _ in data], [d for _, d in data])
                if abs(rho) > abs(best[1]):
                    best = (axis, rho)
            print(f"  {key:<3} strongest driver {best[0]:<3} rho {best[1]:+.2f}")

    def determinism(self):
        print()
        print("== determinism: one pose, one answer ==")
        bad = 0
        checked = 0
        for (path, pose), group in self.all_angles.items():
            scored = [r for r in group if r["kind"] in ("ideal", "pose")]
            if len(scored) < 2:
                continue
            checked += 1
            for key in KEYS:
                values = {r["l_" + key] for r in scored}
                if len(values) > 1:
                    bad += 1
                    break
        print(f"  duplicate scored poses {checked}, disagreeing {bad}")

    def scale(self):
        print()
        print("== scale: a resized body must return the same angles ==")
        groups = {}
        for record in self.rows:
            if record["pose"] is None:
                continue        # a captured frame has no pose to group under
            key = (record["case"].split("#")[0], record["pose"])
            groups.setdefault(key, []).append(record)
        tested = 0
        worst = 0.0
        for key, group in groups.items():
            if len(group) < 2:
                continue
            tested += 1
            for key_name in KEYS:
                values = [r["d"].get(key_name, 0.0) for r in group]
                spread = max(values) - min(values)
                worst = max(worst, spread)
        print(f"  pose families with more than one body {tested}; "
              f"worst spread of the worst error {worst:.2e} deg")

    def gates_report(self):
        print()
        print("== gates ==")
        print(f"  held rows {len(self.held)}")
        for case, pose, kind in self.held[:6]:
            if pose is None:
                print(f"    {case}  captured frame  [{kind}]")
                continue
            print(f"    {case}  p/y/r {pose[0]:g}/{pose[1]:g}/{pose[2]:g}  "
                  f"ep/er {pose[3]:g}/{pose[4]:g}  wp/wy {pose[5]:g}/{pose[6]:g}  [{kind}]")
        if len(self.held) > 6:
            print(f"    ... {len(self.held) - 6} more")
        if self.band_axes:
            parts = ", ".join(f"{k} {v}" for k, v in self.band_axes.items())
            print(f"  banded rows by channel: {parts}")

    def report(self):
        self.cells = list(self.rows)
        self.inventory()
        self.legs_report()
        self.live_report()
        self.parts_report()
        print()
        print("== slices ==")
        print("  (a separate pass: --slices on the checker prints the 2-D tables)")
        self.outliers()
        self.sensitivity()
        self.determinism()
        self.scale()
        self.gates_report()


def row_json(report):
    """One flat array per row, the layout diagnostics_template.html reads.

    0 case, 1 kind, 2..8 pose, 9..11 neck, 12..18 arm errors (null if the
    oracle had none), 19..21 spare, 22..24 left elbow, 25..27 left wrist,
    28..30 left hand, 31..33 head, 34..38 the five neck channel errors.
    """
    out = []
    for r in report.rows:
        err = [r["d"].get(k) for k in KEYS]
        neck = [r["d"].get("ch" + str(i)) for i in range(5)]
        pose = list(r["pose"]) if r["pose"] is not None else [None] * len(KEYS)
        neck = list(r["neck"]) if r["neck"] is not None else [None] * len(NECK)
        out.append([r["case"], r["kind"]] + pose + neck +
                   err + [0.0, 0.0, 0.0] + list(r["elbow"]) + list(r["wrist"]) +
                   list(r["hand"]) + list(r["head"]) + neck)
    return out


def write_page(path, report, text, title, scope=None, build="placeholder"):
    """The interactive page and the JSON it fetches.

    The page is one file for every run; the numbers are the sidecar, so the app
    can rewrite the JSON after an in-app test without touching the page.
    """
    import json
    template = HERE / "diagnostics_template.html"
    rows = row_json(report)
    document = {
        "version": 1,
        "meta": {"build": build, "rows": len(rows), "canRun": False,
                 "scope": scope or ["neck", "shoulder", "elbow", "wrist"]},
        "text": text,
        "rows": rows,
    }
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    sidecar = Path(Path(path).parent, "diagnostics.json")
    sidecar.write_text(json.dumps(document, separators=(",", ":")), encoding="utf-8")

    # The JSON is the report; the page is a viewer for it. The app's diagnostics tab
    # has its own renderer and reads the sidecar only, so a deploy that carries the
    # analysers without the template still produces a complete report.
    if not template.exists():
        return str(sidecar)

    page = template.read_text(encoding="utf-8")
    data = json.dumps(document, separators=(",", ":"))
    data = data.replace("</", "<\\/")
    page = (page.replace("__TITLE__", title)
                .replace("__DATA__", data)
                .replace("__TEXT__", json.dumps(text)))
    Path(path).write_text(page, encoding="utf-8")
    return path


def write_html(path, text, title):
    """A self-contained page in the editor's palette: the same report, in the app.

    Inline CSS and a <pre> block: this is a reading surface for the analysis the
    script already prints, not a second implementation of it. The WebView2 host
    that the IK and FK tabs share loads it from the build's own test folder.
    """
    page = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>%TITLE%</title>
<style>
  :root { color-scheme: dark; }
  body { margin: 0; background: #1e1e1e; color: #f1f1f1;
         font-family: Consolas, "Cascadia Mono", monospace; font-size: 12px; }
  header { padding: 10px 16px; background: #2d2d30; color: #f5a623;
           font-family: "Segoe UI", sans-serif; font-size: 14px; font-weight: 600; }
  main { padding: 12px 16px 24px; }
  pre { margin: 0; white-space: pre; line-height: 1.35; }
</style></head><body>
<header>%TITLE%</header>
<main><pre>%BODY%</pre></main>
</body></html>
"""
    import html as htmllib
    page = (page.replace("%TITLE%", htmllib.escape(title))
                .replace("%BODY%", htmllib.escape(text)))
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(page, encoding="utf-8")
    return path


def main(argv):
    value_flags = ("--html", "--slice-part", "--slice-cols", "--slice-rows",
                   "--slice-hold", "--max-tables", "--scope", "--build")
    paths = []
    skip = False
    for arg in argv[1:]:
        if skip:
            skip = False
            continue
        if arg in value_flags:
            skip = True
            continue
        if arg.startswith("--"):
            continue
        paths.append(arg)
    if not paths:
        print("usage: placeholder_diagnose.py [--html <path>] <csv> [<csv> ...]")
        return 2

    report = Report()
    for name in paths:
        path = Path(name)
        if not path.exists():
            print(f"missing CSV: {path}")
            return 2
        rows = rows_of(path)
        if not rows:
            continue
        report.files += 1
        for row in rows:
            report.add(row, path.name)

    if report.counts["rows"] == 0:
        print("no rows read")
        return 2

    wants_slices = "--slices" in argv or option(argv, "--slice-part")
    buffer = io.StringIO()
    with contextlib.redirect_stdout(buffer):
        report.report()
        if wants_slices:
            slice_tables(report.cells,
                         part=option(argv, "--slice-part"),
                         cols=option(argv, "--slice-cols"),
                         rows=option(argv, "--slice-rows"),
                         holds=parse_holds(argv),
                         max_tables=int(option(argv, "--max-tables") or 8))
    text = buffer.getvalue()
    sys.stdout.write(text)

    html_path = option(argv, "--html")
    if html_path:
        scope = option(argv, "--scope")
        write_page(html_path, report, text, "Placeholder verification diagnostics",
                   scope.split(",") if scope else None,
                   option(argv, "--build") or "placeholder")
        print("html -> " + str(Path(html_path).resolve()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))

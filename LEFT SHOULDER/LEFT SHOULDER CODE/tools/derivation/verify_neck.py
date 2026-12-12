"""Verification gate for the neck model in neck.py.

Six sweeps, each one a property the C# and the equation model must keep:

  A  layer 1 round trip      compose() -> decompose() returns the same angles
  B  bone inverse            a measured head direction returns the angles that
                             reproduce it, past 90 deg of yaw
  C  stage round trip        split -> mix -> unmix returns the same request
  D  saturation order        the upper pair saturates first, overflow reported
  E  face cone               weight is 1 inside, 0 outside, continuous between
  F  series residual         additive model vs the real series mechanism

Run from the repository root:

    uv run --project tools/math python tools/derivation/verify_neck.py

Exit code 0 means every sweep passed. Nothing here touches the C# build; the
C# module is held to this file, not the other way round.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import neck as N  # noqa: E402

FAILURES = []


def check(name, ok, detail=""):
    if not ok:
        FAILURES.append(name + ((" - " + detail) if detail else ""))
    return ok


def sweep(values, step):
    out = []
    v = values[0]
    while v <= values[1] + 1e-9:
        out.append(v)
        v += step
    if not out:
        raise ValueError("empty sweep over %r" % (values,))
    return out


def make_frame():
    # A plausible Kinect body, in metres: spine mid below the shoulder centre,
    # shoulders 0.4 m apart, front toward the sensor (-Z).
    spine_mid = (0.0, 1.00, 0.0)
    spine_shoulder = (0.0, 1.45, 0.0)
    shoulder_left = (0.20, 1.45, 0.02)      # the person's left (+X in this body)
    shoulder_right = (-0.20, 1.45, 0.02)    # the person's right
    return N.torso_frame(spine_mid, spine_shoulder, shoulder_left, shoulder_right)


def a_round_trip(frame):
    worst = 0.0
    for yaw in sweep((-170.0, 170.0), 17.0):
        for pitch in sweep((-60.0, 60.0), 7.5):
            for roll in sweep((-60.0, 60.0), 7.5):
                q = N.compose(yaw, pitch, roll, frame)
                y2, p2, r2 = N.decompose(q, frame)
                err = max(abs(y2 - yaw), abs(p2 - pitch), abs(r2 - roll))
                if err > worst:
                    worst = err
    check("A layer-1 round trip", worst < 1e-7, "max %.3e deg" % worst)
    return worst


def b_bone(frame):
    up = frame[1]
    front = frame[2]
    worst_dir = 0.0
    worst_step = 0.0
    held = 0
    total = 0

    for beta in (5.0, 10.0, 15.0, 20.0, 30.0):
        d0 = N.unit(N.add(N.scale(up, N.cos(N.radians(beta))),
                          N.scale(front, N.sin(N.radians(beta)))))

        # Static: whatever branch the inverse picks, the direction must come
        # back exactly. Roll in the observation is allowed to change the answer,
        # because a direction cannot report a twist.
        for yaw in sweep((-120.0, 120.0), 10.0):
            for pitch in sweep((-40.0, 40.0), 10.0):
                for roll in (0.0, 25.0):
                    total += 1
                    d = N.head_direction(yaw, pitch, roll, d0, frame)
                    b = N.bone_angles(d0, d, frame)
                    if b is None:
                        held += 1
                        continue
                    d2 = N.head_direction(b[0], b[1], b[2], d0, frame)
                    worst_dir = max(worst_dir, N.norm(N.sub(d2, d)))

        # Continuous: with the previous yaw supplied, the branch must follow the
        # head rather than flipping at the pole, and the direction must still be
        # reproduced exactly even where the branch did flip.
        walks = [
            [(0.0, p) for p in sweep((0.0, 30.0), 1.0)],
            [(0.0, p) for p in sweep((-30.0, 0.0), 1.0)],
            [(y, 0.0) for y in sweep((0.0, 120.0), 2.0)],
            [(y, 25.0) for y in sweep((0.0, 120.0), 2.0)],
            [(y, -25.0) for y in sweep((-120.0, 0.0), 2.0)],
        ]
        for walk in walks:
            previous_yaw = walk[0][0]
            last_yaw = previous_yaw
            for yaw, pitch in walk:
                d = N.head_direction(yaw, pitch, 0.0, d0, frame)
                b = N.bone_angles(d0, d, frame, previous_yaw)
                if b is None:
                    previous_yaw = yaw
                    last_yaw = yaw
                    continue
                d2 = N.head_direction(b[0], b[1], b[2], d0, frame)
                worst_dir = max(worst_dir, N.norm(N.sub(d2, d)))
                worst_step = max(worst_step, abs(N.normalize_yaw(b[0] - last_yaw)))
                last_yaw = b[0]
                previous_yaw = b[0]

    check("B bone direction", worst_dir < 1e-9, "max %.3e" % worst_dir)
    check("B bone yaw is continuous", worst_step < 90.0, "max step %.3f deg" % worst_step)
    check("B holds only near the sky", held * 4 <= total, "%d of %d" % (held, total))

    # A near-vertical neutral sets a noisy zero but must not kill the channel,
    # which is what a shared gate used to do.
    d0c = N.unit(N.add(N.scale(up, N.cos(N.radians(2.0))),
                       N.scale(front, N.sin(N.radians(2.0)))))
    d_flat = N.head_direction(0.0, -88.0, 0.0, d0c, frame)
    check("B leaned neutral still solves", N.bone_angles(d0c, d_flat, frame) is not None,
          "a 2 deg neutral latched the whole channel off")
    print("  bone: %d of %d static poses held (axis within %.0f deg of vertical)"
          % (held, total, N.YAW_HORIZON_MIN_DEG))
    return max(worst_dir, worst_step)


def c_stage(frame):
    worst = 0.0
    for pitch in sweep((-30.0, 30.0), 2.5):
        for roll in sweep((-30.0, 30.0), 2.5):
            out = N.solve(0.0, pitch, roll)
            back = N.unmix(out["channels"])
            err = max(abs(back["pitch"] - pitch), abs(back["roll"] - roll))
            err = max(err, abs(back["upper_pitch"] - out["split"]["upper_pitch"]))
            err = max(err, abs(back["lower_roll"] - out["split"]["lower_roll"]))
            worst = max(worst, err)
    for yaw in sweep((-45.0, 45.0), 5.0):
        out = N.solve(yaw, 0.0, 0.0)
        back = N.unmix(out["channels"])
        worst = max(worst, abs(back["yaw"] - yaw))
    check("C stage round trip", worst < 1e-9, "max %.3e deg" % worst)
    return worst


def d_saturation():
    cases = [
        # (pitch, roll, upper pitch, lower pitch, upper roll, lower roll)
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        (10.0, 0.0, 23.3333, 0.0, 0.0, 0.0),
        (20.0, 0.0, 46.6667, 0.0, 0.0, 0.0),
        (25.0, 0.0, 49.0, 9.3333, 0.0, 0.0),
        (30.0, 0.0, 49.0, 21.0, 0.0, 0.0),
        (0.0, 10.0, 0.0, 0.0, 18.3333, 0.0),
        (0.0, 15.0, 0.0, 0.0, 22.0, 5.5),
        (0.0, 30.0, 0.0, 0.0, 22.0, 33.0),
        (-30.0, 0.0, -49.0, -21.0, 0.0, 0.0),
    ]
    worst = 0.0
    for pitch, roll, up_p, lo_p, up_r, lo_r in cases:
        s = N.stage_split(pitch, roll)
        worst = max(worst, abs(s["upper_pitch"] - up_p), abs(s["lower_pitch"] - lo_p),
                    abs(s["upper_roll"] - up_r), abs(s["lower_roll"] - lo_r))
        check("D no overflow inside the ranges",
              abs(s["overflow_pitch"]) < 1e-9 and abs(s["overflow_roll"]) < 1e-9)
        check("D upper saturates first", abs(s["upper_pitch"]) <= N.UPPER_PITCH_LIMIT + 1e-9)
    # Inside the mechanism's travel there is nothing to report: the limits add up
    # to the gain times the head range exactly.
    at_limit = N.stage_split(30.0, 30.0)
    check("D no overflow at the travel limit",
          at_limit["overflow_pitch"] == 0.0 and at_limit["overflow_roll"] == 0.0)

    # Past the head range the measured angle is reported but the command is
    # clamped; the stages cannot be asked for more than the mechanism covers.
    wide = N.stage_split(60.0, 60.0)
    check("D head is clamped for the command", abs(wide["head"][0] - 30.0) < 1e-9
          and abs(wide["head"][1] - 30.0) < 1e-9)
    check("D measured head survives", abs(wide["measured"][0] - 60.0) < 1e-9)

    # A limit measured below its share of the travel is the case overflow exists
    # for: the stage cannot take the angle and the excess must be reported.
    tight = N.stage_split(20.0, 25.0, upper_pitch_limit=40.0, lower_pitch_limit=3.0,
                          upper_roll_limit=15.0, lower_roll_limit=20.0)
    check("D overflow when a limit is narrowed",
          abs(tight["upper_pitch"] - 40.0) < 1e-9
          and abs(tight["lower_pitch"] - 3.0) < 1e-9
          and abs(tight["overflow_pitch"] - (20.0 * N.PITCH_GAIN - 43.0)) < 1e-6,
          "pitch %.3f" % tight["overflow_pitch"])
    check("D overflow roll when narrowed",
          abs(tight["upper_roll"] - 15.0) < 1e-9
          and abs(tight["lower_roll"] - 20.0) < 1e-9
          and abs(tight["overflow_roll"] - (25.0 * N.ROLL_GAIN - 35.0)) < 1e-6,
          "roll %.3f" % tight["overflow_roll"])
    check("D saturation table", worst < 1e-3, "max %.4f" % worst)
    return worst


def e_face_cone():
    w_in = N.face_weight(1.0, 0.0, 0.0)
    w_edge = N.face_weight(1.0, 44.9, 0.0)
    w_out = N.face_weight(1.0, 46.0, 0.0)
    w_deep = N.face_weight(1.0, 0.0, 40.0)
    w_low = N.face_weight(0.05, 0.0, 0.0)
    check("E full weight inside", abs(w_in - 1.0) < 1e-9, "%.4f" % w_in)
    check("E zero outside the cone", w_out == 0.0 and w_deep == 0.0,
          "%.4f %.4f" % (w_out, w_deep))
    check("E continuous at the cone edge", abs(w_edge) < 0.01, "%.4f" % w_edge)
    check("E confidence gate", w_low == 0.0, "%.4f" % w_low)

    ahead = (0.0, 0.0)
    prev = 1.0
    for i in range(0, 101):
        yaw = i * 1.0
        w = N.face_weight(1.0, yaw, 0.0)
        check("E monotone", w <= prev + 1e-12, "yaw %.1f" % yaw)
        prev = w

    bone = (30.0, 10.0, 0.0)
    face = (32.0, 12.0, 20.0)
    held = (N.fuse(bone, face, 0.0, 7.0))
    check("E zero weight is the bone exactly",
          abs(held[0] - bone[0]) < 1e-12 and abs(held[1] - bone[1]) < 1e-12)
    check("E zero weight holds the roll", abs(held[2] - 7.0) < 1e-12)
    return ahead[0]


def f_series(frame):
    """The stages tilt the same plate one after the other, so their tilts do not
    commute. The model adds them. Measure the gap in plate (head) degrees, which
    is where the gain already lives: servo offset / gain."""
    worst = 0.0
    worst_at = None
    for yaw in sweep((-45.0, 45.0), 5.0):
        for pitch in sweep((-30.0, 30.0), 2.5):
            for roll in sweep((-30.0, 30.0), 2.5):
                s = N.stage_split(pitch, roll)
                additive = N.compose(yaw, s["head"][0], s["head"][1], frame)
                series = N.plate_series(yaw,
                                        s["lower_pitch"] / N.PITCH_GAIN,
                                        s["lower_roll"] / N.ROLL_GAIN,
                                        s["upper_pitch"] / N.PITCH_GAIN,
                                        s["upper_roll"] / N.ROLL_GAIN, frame)
                err = N.qangle_between(additive, series)
                if err > worst:
                    worst = err
                    worst_at = (yaw, pitch, roll)
    check("F series residual below 6 deg", worst < 6.0,
          "max %.3f deg at %s" % (worst, worst_at))
    return worst


def h_spherical(frame):
    """The Desmos picture: a sphere of radius a with polar angle lean off up and
    azimuth alpha, both read from the same head vector the quaternion path uses.
    Yaw must be that azimuth, and the vector must rebuild from (a, lean, azimuth)
    exactly - otherwise the two parametrisations are not describing one object.
    """
    right, up, front = frame
    d0 = N.unit(N.add(N.scale(up, N.cos(N.radians(15.0))),
                      N.scale(front, N.sin(N.radians(15.0)))))
    worst_yaw = 0.0
    worst_rebuild = 0.0
    for yaw in sweep((-120.0, 120.0), 10.0):
        for pitch in sweep((-40.0, 40.0), 10.0):
            d = N.head_direction(yaw, pitch, 0.0, d0, frame)
            radius, lean, azimuth = N.spherical(d, frame)
            b = N.bone_angles(d0, d, frame)
            if b is not None:
                worst_yaw = max(worst_yaw, abs(N.normalize_yaw(b[0] - azimuth)))
            rebuilt = N.add(
                N.add(N.scale(right, N.sin(N.radians(lean)) * N.sin(N.radians(azimuth))),
                      N.scale(front, N.sin(N.radians(lean)) * N.cos(N.radians(azimuth)))),
                N.scale(up, N.cos(N.radians(lean))))
            rebuilt = N.scale(rebuilt, radius)
            worst_rebuild = max(worst_rebuild, N.norm(N.sub(rebuilt, d)))
    # The radius (base -> ball -> head joint) is a function of the lean alone, so
    # it is a second measurement of beta, not a third channel: pitch and roll of
    # the same angle give different radii only because they move the lean
    # differently.
    p, h = 0.08, 0.10
    worst_radius = 0.0
    for yaw in sweep((-45.0, 45.0), 15.0):
        for pitch in sweep((-30.0, 30.0), 5.0):
            for roll in sweep((-30.0, 30.0), 5.0):
                d = N.head_direction(yaw, pitch, roll, d0, frame)
                _radius, lean, _azimuth = N.spherical(d, frame)
                radius = N.norm(N.add(N.scale(up, p), N.scale(d, h)))
                lean_only = N.add(N.scale(up, N.cos(N.radians(lean))),
                                  N.scale(front, N.sin(N.radians(lean))))
                from_lean = N.norm(N.add(N.scale(up, p), N.scale(lean_only, h)))
                worst_radius = max(worst_radius, abs(radius - from_lean))

    check("H yaw is the azimuth", worst_yaw < 1e-9, "max %.3e deg" % worst_yaw)
    check("H sphere rebuilds the head", worst_rebuild < 1e-12, "max %.3e" % worst_rebuild)
    check("H radius is the lean alone", worst_radius < 1e-12,
          "max %.3e m" % worst_radius)
    return worst_yaw


def g_guards(frame):
    up = frame[1]
    check("G degenerate neutral holds", N.bone_angles(up, up, frame) is None)
    q = N.compose(180.0, 0.0, 0.0, frame)
    y, p, r = N.decompose(q, frame)
    check("G 180 yaw survives", abs(abs(y) - 180.0) < 1e-6, "%.4f" % y)
    return y


def print_card(frame):
    print("\nCard preview (line 2 measured, line 3 commanded):")
    print("  %6s %6s %6s | %7s %7s %7s | %7s %7s %7s %7s"
          % ("yaw", "pitch", "roll", "UpP", "LoP", "UpR", "LoR", "Yaw", "LowR", "LowL"))
    for yaw, pitch, roll in ((0, 0, 0), (20, 15, 0), (45, -20, 10), (90, 0, 0)):
        out = N.solve(yaw, pitch, roll)
        s = out["split"]
        c = out["channels"]
        print("  %6.1f %6.1f %6.1f | %7.2f %7.2f %7.2f %7.2f | %7.2f %7.2f %7.2f"
              % (yaw, pitch, roll, s["upper_pitch"], s["lower_pitch"],
                 s["upper_roll"], s["lower_roll"], c["yaw"], c["lower_right"],
                 c["lower_left"]))


def main():
    frame = N.torso_frame((0.0, 1.00, 0.0), (0.0, 1.45, 0.0),
                          (0.20, 1.45, 0.02), (-0.20, 1.45, 0.02))
    a = a_round_trip(frame)
    b = b_bone(frame)
    c = c_stage(frame)
    d = d_saturation()
    e_face_cone()
    f = f_series(frame)
    h = h_spherical(frame)
    g_guards(frame)
    print_card(frame)

    print("\nA round trip      %9.3e deg" % a)
    print("B bone inverse    %9.3e" % b)
    print("C stage round trip%9.3e deg" % c)
    print("D saturation      %9.3e deg" % d)
    print("F series residual %9.3f deg" % f)
    print("H spherical yaw   %9.3e deg" % h)

    if FAILURES:
        print("\nFAILED (%d)" % len(FAILURES))
        for f in FAILURES:
            print("  - " + f)
        return 1
    print("\nok - neck model verified")
    return 0


if __name__ == "__main__":
    sys.exit(main())

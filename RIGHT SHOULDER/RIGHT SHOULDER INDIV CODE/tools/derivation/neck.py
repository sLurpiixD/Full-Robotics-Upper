"""Neck inverse kinematics: the two-layer head model.

This is the independent oracle for MATH DOCS/Finalized MathDocs/11 - Neck IK.md
and for individual-parts/Neck/20_Neck-inverse-kinematics.cs. It owns no arm
maths and imports nothing from tools/math on purpose: the neck is a 5-servo
differential mechanism, not a serial arm chain, so it is derived here.

The model has three layers, in this order.

  Layer 1  head orientation  q = R_yaw(up, yaw) . R_tilt(w)
           The head is a yaw gimbal followed by a single tilt. The tilt is ONE
           rotation about ONE horizontal axis, so pitch and roll have no
           rotation order between them: w = -pitch*right - roll*front is a
           rotation vector, and (pitch, roll) are its two components. That is
           what makes the pair exact and reversible, unlike a ZYX Euler triple.

  Layer 2  stage split      (pitch, roll) -> (upper pitch, lower pitch,
                                              upper roll,  lower roll)
           The upper pair is the precision stage: it takes the request up to its
           own limit first, the lower pair takes the residual. Anything left
           after both limits is overflow and is reported, never absorbed.

  Layer 3  servo mix        the five channel offsets about the mechanism centre.

Sign conventions (neck spec sheet, section 3): upward pitch is positive,
rightward roll is positive, rightward yaw is positive. Every stage offset is
multiplied by its direction constant (all -1 after testing) before the mix.

Frame: right-handed (right, up, front), front pointing out of the chest. With
r x u = f, a rotation about +u turns the head to the person's right, so yaw is
positive. A rotation about +r tips the head DOWN and a rotation about +f tips
it to the person's LEFT, which is why both components carry the minus sign in
the tilt vector. The frame comes from the torso Gram-Schmidt, so 0/0/0 is "head
forward and level in the torso frame", never "in camera space".

Angles are degrees. Vectors are 3-tuples. Quaternions are (w, x, y, z).
"""

from math import acos, asin, atan2, cos, degrees, hypot, pi, radians, sin, sqrt

DEG = 180.0 / pi

# ---------------------------------------------------------------------------
# Mechanism constants. Every number is the neck spec sheet, section 6.
# ---------------------------------------------------------------------------

YAW_GAIN = 80.0 / 45.0            # 1.7778 servo deg per head deg
PITCH_GAIN = 70.0 / 30.0          # 2.3333
ROLL_GAIN = 55.0 / 30.0           # 1.8333

YAW_LIMIT = 80.0                  # servo deg from centre
UPPER_PITCH_LIMIT = 49.0
LOWER_PITCH_LIMIT = 21.0
UPPER_ROLL_LIMIT = 22.0
LOWER_ROLL_LIMIT = 33.0

YAW_DIRECTION = -1.0
PITCH_DIRECTION = -1.0
ROLL_DIRECTION = -1.0

HEAD_YAW_RANGE = 45.0             # head degrees that map to full travel
HEAD_PITCH_RANGE = 30.0
HEAD_ROLL_RANGE = 30.0

# How far the head axis must lean off vertical before its compass heading means
# anything. A vector pointing at the sky has no azimuth, and near it the reading
# is amplified by 1/sin(lean), so a lean under this gate holds instead of
# inventing a yaw. This is a singularity guard, not an accuracy guard: at 3 deg
# of lean, 5 mm of Kinect noise at the head lever is already 32 deg of yaw. The
# lever for accuracy is the filter and the face trim, never this gate.
YAW_HORIZON_MIN_DEG = 3.0

# The neutral only supplies the yaw zero, so it is gated far more loosely. A
# neutral inside YAW_HORIZON_MIN_DEG would otherwise hold every frame forever,
# which is a calibration-latched kill switch; a slightly leaned neutral costs a
# constant zero offset the operator can see, not a dead channel.
NEUTRAL_HORIZON_MIN_DEG = 0.5

# Face tracking trust cone: full weight inside, zero outside. The Face API loses
# the eyes beyond about 45 deg of yaw or 35 deg of pitch; the head bone does not.
FACE_TRUST_YAW = 35.0
FACE_TRUST_PITCH = 25.0
FACE_FADE_YAW = 45.0
FACE_FADE_PITCH = 35.0
FACE_CONFIDENCE_FLOOR = 0.15
FACE_CONFIDENCE_FULL = 0.65

EPS = 1e-9

# ---------------------------------------------------------------------------
# Small vector helpers. Kept local so the neck reads in one place.
# ---------------------------------------------------------------------------


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def norm(a):
    return sqrt(dot(a, a))


def unit(a, fallback=(1.0, 0.0, 0.0)):
    n = norm(a)
    if n < EPS:
        return fallback
    return (a[0] / n, a[1] / n, a[2] / n)


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def signed_angle(a, b, axis):
    """Signed angle from a to b about axis, both projected onto the axis plane."""
    k = unit(axis, (0.0, 1.0, 0.0))
    pa = sub(a, scale(k, dot(a, k)))
    pb = sub(b, scale(k, dot(b, k)))
    if norm(pa) < EPS or norm(pb) < EPS:
        return 0.0
    pa, pb = unit(pa), unit(pb)
    return atan2(dot(k, cross(pa, pb)), dot(pa, pb)) * DEG


def rotate(v, axis, deg):
    """Rodrigues rotation of a vector about a unit axis."""
    k = unit(axis, (0.0, 1.0, 0.0))
    t = radians(deg)
    c, s = cos(t), sin(t)
    return add(add(scale(v, c), scale(cross(k, v), s)),
               scale(k, dot(k, v) * (1.0 - c)))


# ---------------------------------------------------------------------------
# Torso frame: the reference every neck angle is measured in.
# ---------------------------------------------------------------------------


def torso_frame(spine_mid, spine_shoulder, shoulder_left, shoulder_right,
                camera_forward=(0.0, 0.0, -1.0)):
    """Right-handed (right, up, front) about SpineShoulder.

    up    = SpineShoulder - SpineMid, normalised.
    right = ShoulderR - ShoulderL, Gram-Schmidt against up.
    front = right x up, flipped as a pair (front and right together, so the
            frame stays right-handed) when the sensor reported a mirrored body.
    """
    up = unit(sub(spine_shoulder, spine_mid), (0.0, 1.0, 0.0))
    line = sub(shoulder_right, shoulder_left)
    right = sub(line, scale(up, dot(line, up)))
    if norm(right) < EPS:
        raise ValueError("shoulder line is parallel to the torso; no frame")
    right = unit(right)

    front = unit(cross(right, up), (0.0, 0.0, -1.0))
    if dot(front, camera_forward) < 0.0:
        right = scale(right, -1.0)
        front = scale(front, -1.0)
    return (right, up, front)


# ---------------------------------------------------------------------------
# Quaternions.
# ---------------------------------------------------------------------------


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def qconj(q):
    return (q[0], -q[1], -q[2], -q[3])


def qaxis(axis, deg):
    k = unit(axis, (0.0, 1.0, 0.0))
    half = radians(deg) * 0.5
    s = sin(half)
    return (cos(half), k[0] * s, k[1] * s, k[2] * s)


def qrotvec(v):
    """(angle in degrees, unit axis) of a quaternion, shortest branch."""
    n = norm((v[1], v[2], v[3]))
    if n < EPS:
        return (0.0, (0.0, 1.0, 0.0))
    angle = atan2(n, v[0]) * 2.0 * DEG
    if angle > 180.0:
        angle -= 360.0
    return (angle, unit((v[1], v[2], v[3])))


def qexp(rot_vector):
    """Quaternion of a rotation vector in radians."""
    angle = norm(rot_vector)
    if angle < EPS:
        return (1.0, 0.0, 0.0, 0.0)
    axis = unit(rot_vector)
    half = angle * 0.5
    s = sin(half)
    return (cos(half), axis[0] * s, axis[1] * s, axis[2] * s)


def qrotate(q, v):
    w, x, y, z = q
    qv = (x, y, z)
    t = scale(cross(qv, v), 2.0)
    return add(add(v, scale(t, w)), cross(qv, t))


def qangle_between(a, b):
    """Angle in degrees between two orientation quaternions."""
    rel = qmul(qconj(a), b)
    if rel[0] < 0.0:
        rel = (-rel[0], -rel[1], -rel[2], -rel[3])
    return qrotvec(rel)[0]


# ---------------------------------------------------------------------------
# Layer 1: yaw, then ONE tilt (pitch <-> roll, no rotation order).
# ---------------------------------------------------------------------------


def tilt_vector(pitch, roll, frame):
    """Rotation vector of the tilt, in radians, in the torso frame.

    +u is the yaw axis and is not part of the tilt. +r pitches the head down and
    +f rolls it to the person's left, so both components are negated to get the
    spec's positive-up / positive-right.
    """
    right, _up, front = frame
    return add(scale(right, -radians(pitch)), scale(front, -radians(roll)))


def compose(yaw, pitch, roll, frame):
    """Head orientation quaternion: yaw about up, then the single tilt."""
    _right, up, _front = frame
    return qmul(qaxis(up, yaw), qexp(tilt_vector(pitch, roll, frame)))


def decompose(q, frame):
    """Inverse of compose(): peel the twist, then project the tilt."""
    right, up, front = frame
    if q[0] < 0.0:
        q = (-q[0], -q[1], -q[2], -q[3])

    yaw = 2.0 * atan2(dot((q[1], q[2], q[3]), up), q[0]) * DEG
    tilt = qmul(qconj(qaxis(up, yaw)), q)
    angle, axis = qrotvec(tilt)
    w = scale(axis, radians(angle))

    pitch = -dot(w, right) * DEG
    roll = -dot(w, front) * DEG
    return (yaw, pitch, roll)


def normalize_yaw(yaw):
    while yaw > 180.0:
        yaw -= 360.0
    while yaw <= -180.0:
        yaw += 360.0
    return yaw


def spherical(d, frame):
    """The head point in spherical form about the torso frame.

    With +up as the polar axis this is the Desmos picture:

        d = a * ( sin(lean) * (cos(azimuth) * front + sin(azimuth) * right)
                  + cos(lean) * up )

    a is the head lever (|Head - Neck|), lean is the polar angle off the up
    axis, and azimuth is measured from front, positive to the person's right.
    A head yaw moves azimuth, a head nod moves lean, and the head's roll is not
    in the vector at all. At lean -> 0 the constant-lean circle collapses and
    the azimuth stops meaning anything: that is the pole, and the reason for
    YAW_HORIZON_MIN_DEG.

    The azimuth is the absolute one; bone_angles() reports yaw relative to the
    neutral's own azimuth, which is the same number when the neutral is
    sagittal.
    """
    _right, up, _front = frame
    radius = norm(d)
    if radius < EPS:
        return (0.0, 0.0, 0.0)
    height = clamp(dot(d, up) / radius, -1.0, 1.0)
    lean = degrees(acos(height))
    flat = sub(d, scale(up, dot(d, up)))
    if norm(flat) < EPS:
        return (radius, lean, 0.0)
    azimuth = signed_angle(frame[2], flat, up)
    return (radius, lean, azimuth)


def bone_angles(d_neutral, d_current, frame, previous_yaw=None):
    """Head angles from the head-bone direction alone.

    yaw is the compass angle between the horizontal projections. The residual
    tilt is the single rotation taking the neutral direction to the yaw-removed
    one, so its two components are the equivalent pitch and roll of the
    direction that was measured. A direction carries no twist, so roll here is
    the roll the direction implies, not the head's own roll.

    Returns None when the head axis is within YAW_HORIZON_MIN_DEG of vertical:
    there is no azimuth to read and the reading is amplified by 1/sin(lean).

    Branch. A direction names a whole family of rotations and the compass picks
    one; when the head tilts back through the vertical its azimuth reads 180 deg
    away in one frame. Passing previous_yaw takes the classical branch instead:
    a compass step over 90 deg becomes yaw + 180 with the tilt recomputed, which
    reproduces the same direction exactly and keeps the yaw continuous. A step
    that large cannot be a real head turn inside one frame, so the branch cannot
    be mistaken for motion.
    """
    right, up, front = frame
    # The two horizon gates are sines of an angle, so they only mean anything on a
    # unit vector: a 0.14 m head bone would otherwise have to lean 22 deg before it
    # passed a 3 deg gate. The runtime normalizes both directions first and so does
    # this.
    d_neutral = unit(d_neutral)
    d_current = unit(d_current)
    n_h = sub(d_neutral, scale(up, dot(d_neutral, up)))
    c_h = sub(d_current, scale(up, dot(d_current, up)))
    if norm(n_h) < sin(radians(NEUTRAL_HORIZON_MIN_DEG)):
        return None
    if norm(c_h) < sin(radians(YAW_HORIZON_MIN_DEG)):
        return None

    yaw = signed_angle(n_h, c_h, up)

    if previous_yaw is not None:
        if abs(normalize_yaw(yaw - previous_yaw)) > 90.0:
            yaw = normalize_yaw(yaw + 180.0)

    d1 = rotate(d_current, up, -yaw)

    axis = cross(d_neutral, d1)
    if norm(axis) < EPS:
        pitch = roll = 0.0
    else:
        angle = atan2(norm(axis), clamp(dot(d_neutral, d1), -1.0, 1.0)) * DEG
        w = scale(unit(axis), radians(angle))
        pitch = -dot(w, right) * DEG
        roll = -dot(w, front) * DEG

    return (yaw, pitch, roll)


def head_direction(yaw, pitch, roll, d_neutral, frame):
    """Forward kinematics of the head direction (the observed quantity)."""
    return qrotate(compose(yaw, pitch, roll, frame), d_neutral)


# ---------------------------------------------------------------------------
# Face fusion: low weight, inside its cone only.
# ---------------------------------------------------------------------------


def smoothstep(x, lo, hi):
    if hi <= lo:
        return 1.0 if x >= hi else 0.0
    t = clamp((x - lo) / (hi - lo), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def face_weight(confidence, yaw, pitch):
    """Weight of the face angles against the bone angles, 0..1.

    Two independent gates multiplied: the face must be confident, and the head
    must be inside the cone where the Face API still holds the eyes. Outside it
    the weight is exactly zero, so the held roll is what the neck follows.
    """
    by_confidence = smoothstep(confidence, FACE_CONFIDENCE_FLOOR, FACE_CONFIDENCE_FULL)
    by_yaw = 1.0 - smoothstep(abs(yaw), FACE_TRUST_YAW, FACE_FADE_YAW)
    by_pitch = 1.0 - smoothstep(abs(pitch), FACE_TRUST_PITCH, FACE_FADE_PITCH)
    return clamp(by_confidence * min(by_yaw, by_pitch), 0.0, 1.0)


def fuse(bone, face, weight, held_roll):
    """Per-axis blend of the bone angles and the face angles.

    roll has no bone source, so at weight 0 it holds the last filtered value
    instead of snapping to the bone's implied roll.
    """
    w = clamp(weight, 0.0, 1.0)
    b_yaw, b_pitch, _b_roll = bone
    f_yaw, f_pitch, f_roll = face

    yaw = b_yaw + (f_yaw - b_yaw) * w
    pitch = b_pitch + (f_pitch - b_pitch) * w
    roll = held_roll + (f_roll - held_roll) * w
    return (yaw, pitch, roll)


# ---------------------------------------------------------------------------
# Layer 2: the saturated split, upper first.
# ---------------------------------------------------------------------------


def stage_split(pitch, roll,
                upper_pitch_limit=UPPER_PITCH_LIMIT,
                lower_pitch_limit=LOWER_PITCH_LIMIT,
                upper_roll_limit=UPPER_ROLL_LIMIT,
                lower_roll_limit=LOWER_ROLL_LIMIT):
    """Head degrees -> the four stage offsets in servo degrees.

    The request is the head angle clamped to the range the mechanism covers,
    times the gain. The stages then clamp it: UPPER takes what it can first,
    LOWER takes the residual, and whatever neither can take is reported as
    overflow rather than absorbed.

    With the shipped limits the four add up to the gain times the head range
    exactly, so overflow is zero for every head angle. It becomes non-zero the
    moment a limit is measured below its share - which is the case it exists for,
    and the reason it is not silently dropped.

    "measured" is the head angle as it arrived; "head" is the part of it the
    mechanism can represent.
    """
    head_pitch = clamp(pitch, -HEAD_PITCH_RANGE, HEAD_PITCH_RANGE)
    head_roll = clamp(roll, -HEAD_ROLL_RANGE, HEAD_ROLL_RANGE)

    request_pitch = head_pitch * PITCH_GAIN
    request_roll = head_roll * ROLL_GAIN

    upper_pitch = clamp(request_pitch, -upper_pitch_limit, upper_pitch_limit)
    lower_pitch = clamp(request_pitch - upper_pitch, -lower_pitch_limit, lower_pitch_limit)

    upper_roll = clamp(request_roll, -upper_roll_limit, upper_roll_limit)
    lower_roll = clamp(request_roll - upper_roll, -lower_roll_limit, lower_roll_limit)

    return {
        "measured": (pitch, roll),
        "head": (head_pitch, head_roll),
        "request": (request_pitch, request_roll),
        "upper_pitch": upper_pitch,
        "lower_pitch": lower_pitch,
        "upper_roll": upper_roll,
        "lower_roll": lower_roll,
        "overflow_pitch": request_pitch - upper_pitch - lower_pitch,
        "overflow_roll": request_roll - upper_roll - lower_roll,
    }


# ---------------------------------------------------------------------------
# Layer 3: the five channel offsets at centre, and their inverse.
# ---------------------------------------------------------------------------


def mix(yaw, upper_pitch, lower_pitch, upper_roll, lower_roll):
    """The spec's five mixing formulas, as offsets from the 90 deg centre.

    Returns keys in the codebase's channel order: Yaw, LowerRight, LowerLeft,
    UpperRight, UpperLeft. Values are servo degrees from centre, which is what
    the -90..+90 neck remap turns into the mechanism's 90 deg middle.
    """
    yaw_offset = clamp(yaw * YAW_GAIN, -YAW_LIMIT, YAW_LIMIT) * YAW_DIRECTION

    p_up = upper_pitch * PITCH_DIRECTION
    p_lo = lower_pitch * PITCH_DIRECTION
    r_up = upper_roll * ROLL_DIRECTION
    r_lo = lower_roll * ROLL_DIRECTION

    # The spec clamps every one of the five to the 0..180 travel after mixing,
    # which in offset form is +/-90 about the centre.
    return {
        "yaw": clamp(yaw_offset, -90.0, 90.0),
        "lower_right": clamp(-p_lo - r_lo, -90.0, 90.0),
        "lower_left": clamp(p_lo - r_lo, -90.0, 90.0),
        "upper_right": clamp(-p_up + r_up, -90.0, 90.0),
        "upper_left": clamp(p_up + r_up, -90.0, 90.0),
    }


def unmix(channels):
    """Inverse of mix(): five offsets -> head yaw and the four stage offsets."""
    p_lo = (channels["lower_left"] - channels["lower_right"]) * 0.5 / PITCH_DIRECTION
    r_lo = -(channels["lower_right"] + channels["lower_left"]) * 0.5 / ROLL_DIRECTION
    p_up = (channels["upper_left"] - channels["upper_right"]) * 0.5 / PITCH_DIRECTION
    r_up = (channels["upper_right"] + channels["upper_left"]) * 0.5 / ROLL_DIRECTION

    return {
        "yaw": channels["yaw"] / YAW_DIRECTION / YAW_GAIN,
        "upper_pitch": p_up,
        "lower_pitch": p_lo,
        "upper_roll": r_up,
        "lower_roll": r_lo,
        "pitch": (p_up + p_lo) / PITCH_GAIN,
        "roll": (r_up + r_lo) / ROLL_GAIN,
    }


def solve(yaw, pitch, roll):
    """Full forward pass: head angles -> split -> five channel offsets."""
    split = stage_split(pitch, roll)
    channels = mix(yaw, split["upper_pitch"], split["lower_pitch"],
                   split["upper_roll"], split["lower_roll"])
    return {"split": split, "channels": channels}


# ---------------------------------------------------------------------------
# Mechanism check: is the additive equivalence the mechanism's own series?
# ---------------------------------------------------------------------------


def plate_series(yaw, lower_pitch, lower_roll, upper_pitch, upper_roll, frame):
    """The plate orientation if the stages act in series, which they do.

    The upper pair is mounted on the plate the lower pair tilts, so its tilt is
    intrinsic: right-multiplied. Layer 1's model adds the two tilts instead,
    which is the saturated-angle equivalence. The difference is second order and
    is measured by verify_neck.py, never assumed away.
    """
    _right, up, _front = frame
    q = qaxis(up, yaw)
    q = qmul(q, qexp(tilt_vector(lower_pitch, lower_roll, frame)))
    q = qmul(q, qexp(tilt_vector(upper_pitch, upper_roll, frame)))
    return q


def plate_additive(yaw, split, frame):
    """The plate orientation the two-layer model claims: the tilts add."""
    return compose(yaw,
                   split["upper_pitch"] + split["lower_pitch"],
                   split["upper_roll"] + split["lower_roll"], frame)


def series_error(yaw, split, frame):
    """Degrees between the additive model and the series mechanism.

    Both sides use servo degrees, because the spec's 1:1 assumption is what
    makes an offset degree a plate degree. The head range is not involved: this
    measures the modelling choice, not the commanded head angle.
    """
    additive = plate_additive(yaw, split, frame)
    series = plate_series(yaw, split["lower_pitch"], split["lower_roll"],
                          split["upper_pitch"], split["upper_roll"], frame)
    return qangle_between(additive, series)

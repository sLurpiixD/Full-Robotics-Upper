using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Numerics;
using System.Windows.Forms;

namespace robotics_control
{
    /// <summary>
    /// Lightweight GDI+ 3D viewport. It projects world-space joint points with a
    /// simple orbit camera and draws the Kinect skeleton, the IK-solved model,
    /// and an optional depth point cloud. Drag to orbit, wheel to zoom,
    /// double-click to reset.
    /// </summary>
    public sealed partial class Skeleton3DView : UserControl
    {
        private static readonly int[,] Bones = new int[,]
        {
            { 0, 1 }, { 1, 2 }, { 0, 3 }, { 0, 7 },
            { 3, 4 }, { 4, 5 }, { 5, 6 },
            { 6, 12 }, { 6, 13 },
            { 7, 8 }, { 8, 9 }, { 9, 10 },
            { 10, 14 }, { 10, 15 },
            { 0, 11 }
        };

        // Only the 12 solved joints carry a label. The hand-end points are
        // drawn as bones and dots; their names would collide with the hand and
        // wrist labels in the compact hand region.
        private static readonly string[] Labels = new string[]
        {
            "Spine shoulder", "Neck", "Head",
            "L Shoulder", "L Elbow", "L Wrist", "L Hand",
            "R Shoulder", "R Elbow", "R Wrist", "R Hand",
            "Spine mid"
        };

        private Vector3[] _tracked;
        private bool[] _trackedValid;
        private bool[] _trackedComputed;
        private Vector3[] _trackedSource;
        private bool[] _trackedSourceValid;
        private Vector3 _fixedCenter;
        private bool _fixedCenterValid;
        private bool[] _drawVisible = new bool[16];
        private Color[] _drawColors = new Color[16];
        private List<RectangleF>[] _depthCells;
        private Vector3[] _solved;
        private Vector3[] _solvedSource;
        private bool[] _solvedValid;
        private Vector3[] _handSideSource;
        private Vector3[] _handNormalSource;
        private Vector3[] _handSide;
        private Vector3[] _handNormal;
        private bool[] _handAxesValid;
        private bool[] _jointSolved;
        private int[] _visibleJoints;
        private string _debugText;
        private SkeletonDisplayConfig _config;
        private ReferenceConfig _reference;
        private DepthPointCloud _depth;
        private bool _alignValid;
        private Vector3 _alignPivot;
        private Quaternion _alignRotation = Quaternion.Identity;
        private static readonly Font DebugFont =
            new Font("Consolas", 8f, FontStyle.Regular, GraphicsUnit.Point);
        private static readonly Font LabelFont =
            new Font("Segoe UI", 8f, FontStyle.Regular, GraphicsUnit.Point);
        private static readonly Font AxisFont =
            new Font("Segoe UI", 8f, FontStyle.Bold, GraphicsUnit.Point);
        private static readonly Font HudTitleFont =
            new Font("Segoe UI Semibold", 11f, FontStyle.Regular, GraphicsUnit.Point);
        private static readonly Font HudFont =
            new Font("Segoe UI", 8.5f, FontStyle.Regular, GraphicsUnit.Point);
        private static readonly Font CenteredFont =
            new Font("Segoe UI", 11f, FontStyle.Regular, GraphicsUnit.Point);
        private const float ZoomUnit = 580f;

        // The viewport fits this envelope of body travel at Zoom 1.00, so the
        // displayed zoom is relative to the control size instead of a fixed
        // pixels-per-meter value that clips at small sizes.
        private const float FitEnvelopeWidth = 2.1f;
        private const float FitEnvelopeHeight = 1.3f;
        private const float FitCoverage = 0.92f;

        private float _yaw = 25f;
        private float _pitch = -12f;
        private float _zoom = 1f;
        private float _homeZoom = 1f;
        private float _pixelsPerMeter = ZoomUnit;
        private bool _showHud = true;
        private Point _last;
        private bool _dragging;
        private float[] _jointAngles;
        private Vector3 _eyeL;
        private Vector3 _eyeR;
        private Vector3 _nose;
        private Vector3 _eyeLRaw;
        private Vector3 _eyeRRaw;
        private Vector3 _noseRaw;
        private bool _eyeLValid;
        private bool _eyeRValid;
        private bool _noseValid;

        // Measured head tilt for the neck roll ring. The neck's servo channels are
        // rod offsets, so the ring reads the face angle instead of a channel.
        private float _headRollDeg;
        private bool _headRollValid;
        private Color _textColor = Color.WhiteSmoke;
        private Color _mutedColor = Color.Silver;
        private Color _overlayColor = Color.FromArgb(170, 5, 10, 12);
        private readonly Dictionary<long, Pen> _paintPens = new Dictionary<long, Pen>();
        private readonly Dictionary<int, SolidBrush> _paintBrushes =
            new Dictionary<int, SolidBrush>();

        public Skeleton3DView()
        {
            InitializeComponent();
            DoubleBuffered = true;
            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.UserPaint |
                     ControlStyles.ResizeRedraw, true);
            BackColor = UiTheme.Current.Canvas;
            TabStop = true;
        }

        /// <summary>
        /// Display-only left/right mirror for every 3D viewport. It changes the
        /// projection, never the joint data, reference frame or IK output.
        /// </summary>
        public static bool MirrorX { get; set; }

        /// <summary>Applies the active light/dark palette to custom painting.</summary>
        public void SetPalette(UiPalette palette)
        {
            if (palette == null)
                return;
            BackColor = palette.Canvas;
            _textColor = palette.Text;
            _mutedColor = palette.TextMuted;
            _overlayColor = palette.Overlay;
            Invalidate();
        }

        public void SetDisplayConfig(SkeletonDisplayConfig config)
        {
            if (_config != null)
                _config.Changed -= ConfigChanged;
            _config = config;
            if (_config != null)
                _config.Changed += ConfigChanged;
            Invalidate();
        }

        /// <summary>
        /// Shared position/tilt reference selection. It levels the tracked
        /// skeleton and the depth cloud against the same tilt line and keeps both
        /// around the same position anchor.
        /// </summary>
        public void SetReferenceConfig(ReferenceConfig config)
        {
            if (_reference != null)
                _reference.Changed -= ConfigChanged;
            _reference = config;
            if (_reference != null)
                _reference.Changed += ConfigChanged;
            Invalidate();
        }

        /// <summary>
        /// True when the view should centre and level on the reference selection.
        /// The metrics and the IK solver read the selection directly, so turning
        /// this off only stops the visual alignment.
        /// </summary>
        private bool FollowReference
        {
            get { return _reference == null || _reference.FollowReference; }
        }

        public void SetPose(Vector3[] tracked, bool[] valid, Vector3[] solved)
        {
            SetPose(tracked, valid, null, solved);
        }

        /// <summary>
        /// Pose with a draw mask and a computed mask. A computed joint is drawn
        /// dimmed and dashed (or as a hollow ring) so a completed partial body is
        /// never mistaken for measured tracking.
        /// </summary>
        public void SetPose(Vector3[] tracked, bool[] valid, bool[] computed)
        {
            SetPose(tracked, valid, computed, null);
        }

        public void SetPose(Vector3[] tracked, bool[] valid, bool[] computed, Vector3[] solved)
        {
            SetPose(tracked, valid, computed, solved, null);
        }

        /// <summary>
        /// Pose plus the IK-reconstructed arm. <paramref name="solvedValid"/> marks
        /// the joints of that arm the solver could place this frame; the rest are
        /// not drawn, so a channel that held its previous value never appears as a
        /// measurement.
        /// </summary>
        public void SetPose(Vector3[] tracked, bool[] valid, bool[] computed,
                            Vector3[] solved, bool[] solvedValid)
        {
            // Keep the raw joints so a reference change can re-derive the
            // aligned copy without waiting for the next sensor frame.
            _trackedSource = tracked;
            _trackedSourceValid = valid;
            _trackedComputed = computed;
            _tracked = AlignToReference(tracked, valid);
            _trackedValid = valid;

            _solvedSource = solved;
            _solvedValid = solvedValid;
            _solved = AlignRaw(solved);
            _handSide = AlignRaw(_handSideSource);
            _handNormal = AlignRaw(_handNormalSource);
            Invalidate();
        }

        /// <summary>
        /// The solved 2-DOF hand axes: a palm-side tick and a palm-normal tick at
        /// each solved hand. Measured hand/tip/thumb bones stay in the tracked
        /// skeleton; these are the solved model's hand frame.
        /// </summary>
        public void SetHandAxes(Vector3[] side, Vector3[] normal, bool[] valid)
        {
            _handSideSource = side;
            _handNormalSource = normal;
            _handAxesValid = valid;
            _handSide = AlignRaw(side);
            _handNormal = AlignRaw(normal);
            Invalidate();
        }

        /// <summary>
        /// Applies the current reference transform to a raw point set. Used for the
        /// solved arm, which arrives in camera space like the tracked joints but is
        /// not the array the alignment is resolved from.
        /// </summary>
        private Vector3[] AlignRaw(Vector3[] points)
        {
            if (points == null || !_alignValid)
                return points;

            Vector3[] aligned = new Vector3[points.Length];
            for (int i = 0; i < points.Length; i++)
                aligned[i] = AlignPoint(points[i]);
            return aligned;
        }

        /// <summary>
        /// Rotation that maps the tilt line (lower joint to upper joint) onto
        /// +Y about the position anchor. Falls back to SpineShoulder/SpineMid
        /// when no reference config is attached, which is the isolated-build
        /// behavior.
        /// </summary>
        private void ResolveAlignment(Vector3[] points, bool[] valid)
        {
            if (!FollowReference)
            {
                // Raw camera space: the points stay where the sensor put them.
                _alignValid = false;
                return;
            }

            ReferenceJoint position = _reference == null
                ? ReferenceJoint.SpineShoulder : _reference.PositionJoint;
            ReferenceJoint upper = _reference == null
                ? ReferenceJoint.SpineShoulder : _reference.TiltUpperJoint;
            ReferenceJoint lower = _reference == null
                ? ReferenceJoint.SpineMid : _reference.TiltLowerJoint;

            int positionIndex = ReferenceConfig.BodyArrayIndex(position);
            int upperIndex = ReferenceConfig.BodyArrayIndex(upper);
            int lowerIndex = ReferenceConfig.BodyArrayIndex(lower);
            if (positionIndex >= points.Length ||
                upperIndex >= points.Length ||
                lowerIndex >= points.Length)
            {
                return;
            }

            // A missing reference joint holds the last valid frame so the view
            // does not snap to a different orientation for one frame. A
            // completed reference joint counts as missing: the alignment must
            // come from measured geometry only.
            if (valid != null &&
                (!valid[positionIndex] || !valid[upperIndex] || !valid[lowerIndex] ||
                 IsComputed(_trackedComputed, positionIndex) ||
                 IsComputed(_trackedComputed, upperIndex) ||
                 IsComputed(_trackedComputed, lowerIndex)))
            {
                return;
            }

            Quaternion rotation;
            if (!ReferenceFrames.TryRotation(points[upperIndex], points[lowerIndex], out rotation))
                return;

            _alignValid = true;
            _alignPivot = points[positionIndex];
            _alignRotation = rotation;
        }

        private Vector3[] AlignToReference(Vector3[] points, bool[] valid)
        {
            if (points == null || points.Length < 12)
                return points;

            ResolveAlignment(points, valid);
            if (!_alignValid)
                return points;

            Vector3[] aligned = new Vector3[points.Length];
            for (int i = 0; i < points.Length; i++)
                aligned[i] = _alignPivot + Vector3.Transform(points[i] - _alignPivot, _alignRotation);
            return aligned;
        }

        /// <summary>
        /// Applies the same reference transform to a camera-space point. The
        /// depth cloud is raw camera data, so it has to be shifted around the
        /// anchor and tilted with the skeleton to stay aligned with it.
        /// </summary>
        private Vector3 AlignPoint(Vector3 point)
        {
            if (!_alignValid || !FollowReference)
                return point;
            return _alignPivot + Vector3.Transform(point - _alignPivot, _alignRotation);
        }

        public void SetPose(Vector3[] tracked, Vector3[] solved)
        {
            SetPose(tracked, null, null, solved);
        }

        public void SetPose(Vector3[] tracked, bool[] valid)
        {
            SetPose(tracked, valid, null, null);
        }

        public void SetDepthCloud(DepthPointCloud cloud)
        {
            _depth = cloud;
            Invalidate();
        }

        public void SetVisibleJoints(int[] indices)
        {
            _visibleJoints = indices;
            Invalidate();
        }

        /// <summary>
        /// Solved servo angles, with the per-channel mask that says which of them
        /// came from this frame's geometry. Used only to draw the small roll rings
        /// at the neck, shoulder and elbow joints: a ring appears once its channel
        /// has been solved, and never before. It drives no output.
        /// </summary>
        public void SetJointAngles(float[] angles, bool[] solved)
        {
            _jointAngles = angles;
            _jointSolved = solved;
            Invalidate();
        }

        /// <summary>
        /// Optional face landmarks in camera space. They extend the skeleton
        /// with the eyes and nose and are drawn only when the neck part is in
        /// scope and visible.
        /// </summary>
        public void SetFacePoints(Vector3 eyeLeft, bool eyeLeftValid,
                                  Vector3 eyeRight, bool eyeRightValid,
                                  Vector3 nose, bool noseValid)
        {
            SetFacePoints(eyeLeft, eyeLeftValid, eyeRight, eyeRightValid, nose, noseValid, 0f, false);
        }

        /// <summary>
        /// Face landmarks plus the measured head tilt. The tilt drives the neck roll
        /// ring, which reads a rotation rather than a servo channel: the neck's five
        /// channels are rod offsets, so no channel holds an angle.
        /// </summary>
        public void SetFacePoints(Vector3 eyeLeft, bool eyeLeftValid,
                                  Vector3 eyeRight, bool eyeRightValid,
                                  Vector3 nose, bool noseValid,
                                  float headRollDeg, bool headRollValid)
        {
            // Face landmarks arrive in raw camera space like the joints, so they
            // must carry the same reference transform as the tracked skeleton.
            // Otherwise the eye/nose markers stay behind when the view is
            // levelled against the selected position anchor and tilt axis.
            _eyeLRaw = eyeLeft;
            _eyeRRaw = eyeRight;
            _noseRaw = nose;
            ApplyFaceAlignment();
            _eyeLValid = eyeLeftValid;
            _eyeRValid = eyeRightValid;
            _noseValid = noseValid;
            _headRollDeg = headRollDeg;
            _headRollValid = headRollValid;
            Invalidate();
        }

        /// <summary>
        /// Re-applies the current reference transform to the cached raw face
        /// landmarks, so they follow a reference change like the skeleton does.
        /// </summary>
        private void ApplyFaceAlignment()
        {
            _eyeL = AlignPoint(_eyeLRaw);
            _eyeR = AlignPoint(_eyeRRaw);
            _nose = AlignPoint(_noseRaw);
        }

        public void SetDebugText(string text)
        {
            _debugText = text;
            Invalidate();
        }

        private void ConfigChanged(object sender, EventArgs e)
        {
            // Following the reference can be toggled without a new frame, so
            // rebuild the aligned copy from the last raw pose.
            _tracked = AlignToReference(_trackedSource, _trackedSourceValid);
            _solved = AlignRaw(_solvedSource);
            _handSide = AlignRaw(_handSideSource);
            _handNormal = AlignRaw(_handNormalSource);
            ApplyFaceAlignment();
            Invalidate();
        }

        private bool IsScopeVisible(int index)
        {
            // null means no filter (all parts in scope). An empty list means
            // every part is excluded; only reference joints survive that.
            return _visibleJoints == null ||
                   Array.IndexOf(_visibleJoints, index) >= 0;
        }

        private bool IsPartVisible(SkeletonPart part)
        {
            return _config == null || _config.IsPartVisible(part);
        }

        /// <summary>
        /// Joint visibility for the skeleton. A reference joint always shows;
        /// any other joint shows when a linked part is in scope (OR) and a
        /// linked part is visible in the skeleton grid (OR).
        /// </summary>
        private bool IsJointVisible(int index)
        {
            if (_config != null && !_config.ShowSkeleton)
                return false;
            if (_reference != null && _reference.IncludesBodyIndex(index))
                return true;
            if (!IsScopeVisible(index))
                return false;
            return _config == null || _config.IsJointVisible(index);
        }

        private bool IsBoneVisible(int a, int b)
        {
            return IsJointVisible(a) && IsJointVisible(b);
        }

        /// <summary>
        /// Zoom that double-click and Reset view return to. The value is relative
        /// to the control size, not an absolute pixels-per-meter scale, so the
        /// same zoom keeps the whole body inside the viewport at any size.
        /// </summary>
        public void SetHomeZoom(float scale)
        {
            if (scale <= 0f)
                scale = 1f;
            _homeZoom = scale;
            _zoom = _homeZoom;
            Invalidate();
        }

        /// <summary>
        /// The HUD guide is only drawn on the 3D Visualization tab; the Joint
        /// Tracking viewport keeps the bare viewport and its footer caption.
        /// </summary>
        public void SetHudVisible(bool visible)
        {
            _showHud = visible;
            Invalidate();
        }

        public void ResetView()
        {
            _yaw = 25f;
            _pitch = -12f;
            _zoom = _homeZoom;
            Invalidate();
        }

        /// <summary>
        /// The home zoom is authoritative when the viewport is first realized,
        /// so a launch always starts at the configured zoom no matter what ran
        /// during construction or before the handle existed.
        /// </summary>
        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            _zoom = _homeZoom;
        }

        protected override void OnMouseDown(MouseEventArgs e)
        {
            if (e.Button == MouseButtons.Left)
            {
                _dragging = true;
                _last = e.Location;
                Focus();
            }
            base.OnMouseDown(e);
        }

        protected override void OnMouseUp(MouseEventArgs e)
        {
            _dragging = false;
            base.OnMouseUp(e);
        }

        protected override void OnMouseMove(MouseEventArgs e)
        {
            if (_dragging)
            {
                _yaw -= (e.X - _last.X) * 0.5f; // mirrored X keeps drag direction natural
                _pitch += (e.Y - _last.Y) * 0.5f;
                _pitch = Math.Max(-89f, Math.Min(89f, _pitch));
                _last = e.Location;
                Invalidate();
            }
            base.OnMouseMove(e);
        }

        protected override void OnMouseWheel(MouseEventArgs e)
        {
            _zoom *= e.Delta > 0 ? 1.1f : 0.9f;
            _zoom = Math.Max(0.1f, Math.Min(8f, _zoom));
            Invalidate();
            base.OnMouseWheel(e);
        }

        protected override void OnMouseDoubleClick(MouseEventArgs e)
        {
            ResetView();
            base.OnMouseDoubleClick(e);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.Clear(BackColor);

            UpdateRenderScale();

            // Following the reference keeps the body in the middle of the view,
            // so the depth field slides around it. With the toggle off the view
            // freezes on that framing: the depth field stays put and the
            // skeleton moves through it instead.
            Vector3 center = Vector3.Zero;
            bool hasBody = _tracked != null;
            Vector3 bodyCenter = hasBody ? Centroid(_trackedSource, _visibleJoints) : Vector3.Zero;
            if (FollowReference)
            {
                if (hasBody)
                {
                    center = _visibleJoints == null
                        ? Centroid(_tracked)
                        : Centroid(_tracked, _visibleJoints);
                    _fixedCenter = bodyCenter;
                    _fixedCenterValid = true;
                }
            }
            else if (_fixedCenterValid)
            {
                center = _fixedCenter;
            }
            else if (hasBody)
            {
                // First pose seen with the toggle off: freeze the view here so
                // the depth field can stay fixed from now on.
                center = bodyCenter;
                _fixedCenter = bodyCenter;
                _fixedCenterValid = true;
            }

            DrawDepthCloud(g, center);

            if (!hasBody)
            {
                DrawCentered(g, "Waiting for a tracked body...");
                DrawHud(g);
                return;
            }

            DrawGrid(g, center);
            DrawAxes(g);

            bool drawSkeleton = _config == null ||
                                _config.ContentMode != VizContentMode.Depth;
            if (!drawSkeleton)
            {
                DrawHud(g);
                return;
            }

            DrawSkeleton(g, _tracked, _trackedValid, _trackedComputed, center, false, 3.2f, true);
            DrawSolvedArm(g, center);
            DrawFace(g, center);
            DrawRollIndicators(g, center);
            DrawHud(g);
        }

        private void DrawDepthCloud(Graphics g, Vector3 center)
        {
            if (_depth == null || _depth.Count == 0)
                return;
            if (_config != null && _config.ContentMode == VizContentMode.Skeleton)
                return;

            const int binCount = 32;
            bool darkCanvas = UiTheme.IsDark;
            int alpha = darkCanvas ? 190 : 235;
            SolidBrush[] brushes = new SolidBrush[binCount];

            // The bin lists are reused and cleared: a fresh array of 32 lists per
            // paint was three thousand RectangleF allocations a frame.
            if (_depthCells == null || _depthCells.Length != binCount)
            {
                _depthCells = new List<RectangleF>[binCount];
                for (int i = 0; i < binCount; i++)
                    _depthCells[i] = new List<RectangleF>();
            }
            List<RectangleF>[] cells = _depthCells;
            for (int i = 0; i < binCount; i++)
                cells[i].Clear();

            for (int i = 0; i < binCount; i++)
            {
                float t = (i + 0.5f) / binCount;
                float depth = _depth.MinDepth + (_depth.MaxDepth - _depth.MinDepth) * t;
                Color color = _config == null
                    ? (darkCanvas ? Color.FromArgb(160, 160, 160)
                                  : Color.FromArgb(70, 70, 70))
                    : _config.GetDepthColor(depth, _depth.MinDepth,
                                            _depth.MaxDepth, darkCanvas);
                brushes[i] = CachedBrush(Color.FromArgb(alpha, color));
            }

            for (int i = 0; i < _depth.Count; i++)
            {
                // Depth arrives in raw camera space. Shift and tilt it around
                // the reference anchor so it lines up with the skeleton, which
                // carries the same transform.
                PointF p = Project(AlignPoint(_depth.Points[i]), center);
                if (p.X < -2f || p.Y < -2f || p.X > Width + 2f || p.Y > Height + 2f)
                    continue;
                int bin = _depth.DepthBins[i];
                if (bin < 0) bin = 0;
                if (bin >= binCount) bin = binCount - 1;
                cells[bin].Add(new RectangleF(p.X, p.Y, 2f, 2f));
            }

            // One FillRectangles call per depth bin instead of one GDI+ call per
            // dot; the cloud is about 3.4k points per frame.
            for (int i = 0; i < binCount; i++)
            {
                if (cells[i].Count > 0)
                    g.FillRectangles(brushes[i], cells[i].ToArray());
            }
        }

        private void DrawSkeleton(Graphics g, Vector3[] points, bool[] valid, bool[] computed,
                                  Vector3 center, bool solved, float width, bool labels)
        {
            // Two scratch arrays reused across draws instead of two allocations per
            // paint. Every touchable index is cleared, because a stale "visible"
            // flag from the previous draw would colour a standalone dot wrongly.
            if (_drawVisible.Length < points.Length)
            {
                _drawVisible = new bool[points.Length];
                _drawColors = new Color[points.Length];
            }

            bool[] jointVisible = _drawVisible;
            Color[] jointColor = _drawColors;
            for (int i = 0; i < points.Length; i++)
            {
                jointVisible[i] = false;
                jointColor[i] = default(Color);
            }

            for (int i = 0; i < Bones.GetLength(0); i++)
            {
                int a = Bones[i, 0];
                int b = Bones[i, 1];
                if (a >= points.Length || b >= points.Length)
                    continue;
                if (!IsBoneVisible(a, b) || !IsValid(valid, a) || !IsValid(valid, b))
                    continue;

                SkeletonPart part;
                if (!SkeletonDisplayConfig.TryGetBonePart(a, b, out part))
                    part = SkeletonPart.Neck;

                Color color = _config == null
                    ? (solved ? Color.FromArgb(90, 230, 140) : Color.FromArgb(255, 152, 40))
                    : (solved ? _config.GetSolvedColor(part) : _config.GetPartColor(part));

                bool completed = IsComputed(computed, a) || IsComputed(computed, b);
                Pen bonePen = CachedPen(completed ? Dim(color, 0.65f) : color,
                                        completed ? Math.Max(1.5f, width * 0.55f) : width,
                                        completed);
                g.DrawLine(bonePen, Project(points[a], center), Project(points[b], center));

                jointVisible[a] = true;
                jointVisible[b] = true;
                jointColor[a] = color;
                jointColor[b] = color;
            }

            for (int i = 0; i < points.Length; i++)
            {
                if (!IsJointVisible(i) || !IsValid(valid, i))
                    continue;

                // A joint reached by a drawn bone uses that bone's colour. A
                // standalone dot (a reference joint whose part is excluded)
                // keeps the colour of the part that owns it.
                Color color = jointVisible[i]
                    ? jointColor[i]
                    : (_config == null
                        ? (solved ? Color.FromArgb(90, 230, 140) : Color.FromArgb(255, 152, 40))
                        : (solved
                            ? _config.GetSolvedColor(SkeletonDisplayConfig.GetJointOwner(i))
                            : _config.GetPartColor(SkeletonDisplayConfig.GetJointOwner(i))));

                PointF p = Project(points[i], center);
                float radius = solved ? 3f : 4f;
                if (IsComputed(computed, i))
                {
                    // Completed joint: hollow ring, not a filled dot.
                    Pen ring = CachedPen(Dim(color, 0.75f), 1.2f, false);
                    g.DrawEllipse(ring, p.X - radius, p.Y - radius,
                                  radius * 2f, radius * 2f);
                }
                else
                {
                    g.FillEllipse(CachedBrush(color), p.X - radius, p.Y - radius,
                                  radius * 2f, radius * 2f);
                }

                if (labels && i < Labels.Length)
                {
                    g.DrawString(Labels[i], LabelFont, CachedBrush(Color.Gainsboro),
                                 p.X + 7f, p.Y - 8f);
                }
            }
        }

        /// <summary>
        /// The IK-reconstructed arm drawn over the tracked skeleton. It is the roll
        /// visualisation: the elbow plane and the hand only appear once the twist
        /// channels behind them have been solved, so the drawing waits rather than
        /// showing a stale twist. Joints the solver could not place are absent.
        /// </summary>
        private void DrawSolvedArm(Graphics g, Vector3 center)
        {
            if (_solved == null || _solvedValid == null)
                return;
            if (_config != null && _config.ContentMode == VizContentMode.Depth)
                return;

            DrawSkeleton(g, _solved, _solvedValid, null, center, true, 2f, false);

            // The solved hand frame: palm side (wrist colour) and palm normal
            // (orange). The measured hand/tip/thumb bones remain in the tracked
            // skeleton; these are the model's 2-DOF hand axes.
            if (_handSide != null && _handNormal != null && _handAxesValid != null)
            {
                for (int arm = 0; arm < 2; arm++)
                {
                    int handIndex = arm == 0 ? 6 : 10;
                    if (handIndex >= _solved.Length || !_solvedValid[handIndex] ||
                        arm >= _handAxesValid.Length || !_handAxesValid[arm] ||
                        arm >= _handSide.Length || arm >= _handNormal.Length)
                        continue;

                    Color sideColor = _config != null
                        ? _config.GetSolvedColor(arm == 0 ? SkeletonPart.LeftWrist
                                                           : SkeletonPart.RightWrist)
                        : Color.FromArgb(90, 230, 140);
                    PointF hand = Project(_solved[handIndex], center);
                    PointF side = Project(_handSide[arm], center);
                    PointF normal = Project(_handNormal[arm], center);
                    g.DrawLine(CachedPen(sideColor, 2.2f, false), hand, side);
                    g.DrawLine(CachedPen(Color.FromArgb(250, 126, 25), 2.2f, false),
                               hand, normal);
                    g.FillEllipse(CachedBrush(sideColor), side.X - 2.5f, side.Y - 2.5f, 5f, 5f);
                    g.FillEllipse(CachedBrush(Color.FromArgb(250, 126, 25)),
                                  normal.X - 2.5f, normal.Y - 2.5f, 5f, 5f);
                }
            }
        }

        /// <summary>
        /// Paint-time pen cache. The skeleton has a small repeated colour set, so
        /// reusing pens avoids allocating a GDI+ object for every bone and joint
        /// on every repaint.
        /// </summary>
        private Pen CachedPen(Color color, float width, bool dashed)
        {
            long key = ((long)color.ToArgb() << 20) ^
                       (long)Math.Round(width * 100f) ^
                       (dashed ? 1L << 56 : 0L);
            Pen pen;
            if (!_paintPens.TryGetValue(key, out pen))
            {
                pen = new Pen(color, width);
                pen.StartCap = LineCap.Round;
                pen.EndCap = LineCap.Round;
                if (dashed)
                    pen.DashStyle = DashStyle.Dash;
                _paintPens.Add(key, pen);
            }
            return pen;
        }

        private SolidBrush CachedBrush(Color color)
        {
            int key = color.ToArgb();
            SolidBrush brush;
            if (!_paintBrushes.TryGetValue(key, out brush))
            {
                brush = new SolidBrush(color);
                _paintBrushes.Add(key, brush);
            }
            return brush;
        }

        private static bool IsComputed(bool[] computed, int index)
        {
            return computed != null && index >= 0 && index < computed.Length && computed[index];
        }


        /// <summary>Reported by the sensor this frame, not completed here.</summary>
        private bool IsReal(int index)
        {
            return IsValid(_trackedValid, index) && !IsComputed(_trackedComputed, index);
        }

        private static Color Dim(Color color, float scale)
        {
            return Color.FromArgb(
                (int)(color.R * scale),
                (int)(color.G * scale),
                (int)(color.B * scale));
        }

        private static bool IsValid(bool[] valid, int index)
        {
            return valid == null || index < 0 || index >= valid.Length || valid[index];
        }

        // Roll rings. Each ring is drawn in the plane perpendicular to the bone
        // so the pointer reads the twist of that segment. The neck ring shows the
        // measured head tilt, because the neck's five channels are rod offsets and
        // none of them is a roll angle; -1 marks that entry. The arms use the
        // bone-fixed hinge (or world up when the arm is straight).
        private static readonly int[] RollOrigin = { 1, 3, 4, 7, 8 };
        private static readonly int[] RollTip = { 2, 4, 5, 8, 9 };
        private static readonly int[] RollServo = { -1, 5, 7, 12, 14 };
        private static readonly SkeletonPart[] RollPart =
        {
            SkeletonPart.Neck,
            SkeletonPart.LeftShoulder, SkeletonPart.LeftElbow,
            SkeletonPart.RightShoulder, SkeletonPart.RightElbow
        };

        private void DrawRollIndicators(Graphics g, Vector3 center)
        {
            if (_jointAngles == null || _tracked == null)
                return;
            if (_config != null && _config.ContentMode == VizContentMode.Depth)
                return;

            for (int i = 0; i < RollOrigin.Length; i++)
            {
                int originIndex = RollOrigin[i];
                int tipIndex = RollTip[i];
                if (!IsBoneVisible(originIndex, tipIndex))
                    continue;
                if (!IsPartVisible(RollPart[i]))
                    continue;
                if (!IsReal(originIndex) || !IsReal(tipIndex))
                    continue;
                // Wait for the measurement: an arm ring is only drawn once the roll
                // channel behind it came from this frame's geometry; the neck ring
                // waits for the face to report a head tilt.
                bool measured = RollServo[i] < 0 ? _headRollValid : IsChannelSolved(RollServo[i]);
                if (!measured)
                    continue;

                Vector3 origin = _tracked[originIndex];
                Vector3 bone = _tracked[tipIndex] - origin;
                if (bone.LengthSquared() < 1e-6f)
                    continue;
                Vector3 axis = Vector3.Normalize(bone);

                Vector3 preferred = PreferredRollReference(i, axis);
                Vector3 reference = Perpendicular(axis, preferred);

                float physical = RollServo[i] < 0 ? _headRollDeg : PhysicalRoll(RollServo[i]);
                Color color = _config == null
                    ? Color.FromArgb(255, 152, 40)
                    : _config.GetPartColor(RollPart[i]);

                DrawRollRing(g, center, origin, axis, reference, physical, color);
            }
        }

        // Face landmarks extend the tracked skeleton with both eyes and the
        // nose. The Head joint remains the body-model point; the eye line and
        // nose are face-only points and never drive the IK angles.
        private void DrawFace(Graphics g, Vector3 center)
        {
            if (_config != null && _config.ContentMode == VizContentMode.Depth)
                return;
            if (_tracked == null)
                return;
            if (!IsPartVisible(SkeletonPart.Neck) || !IsScopeVisible(2))
                return;
            if (!_eyeLValid && !_eyeRValid && !_noseValid)
                return;

            Color color = _config == null
                ? Color.FromArgb(255, 152, 40)
                : _config.GetPartColor(SkeletonPart.Neck);

            bool headOk = IsReal(2);
            PointF head = headOk ? Project(_tracked[2], center) : PointF.Empty;

            using (Pen link = new Pen(Color.FromArgb(210, color), 1.8f))
            {
                link.StartCap = LineCap.Round;
                link.EndCap = LineCap.Round;

                if (headOk && _eyeLValid)
                    g.DrawLine(link, head, Project(_eyeL, center));
                if (headOk && _eyeRValid)
                    g.DrawLine(link, head, Project(_eyeR, center));

                if (_eyeLValid && _eyeRValid)
                {
                    g.DrawLine(link, Project(_eyeL, center), Project(_eyeR, center));
                    if (_noseValid)
                    {
                        PointF eyeMid = Project((_eyeL + _eyeR) * 0.5f, center);
                        g.DrawLine(link, eyeMid, Project(_nose, center));
                    }
                }
                else if (headOk && _noseValid)
                {
                    g.DrawLine(link, head, Project(_nose, center));
                }
            }

            using (SolidBrush dot = new SolidBrush(color))
            {
                if (_eyeLValid)
                {
                    PointF p = Project(_eyeL, center);
                    g.FillEllipse(dot, p.X - 3.2f, p.Y - 3.2f, 6.4f, 6.4f);
                }
                if (_eyeRValid)
                {
                    PointF p = Project(_eyeR, center);
                    g.FillEllipse(dot, p.X - 3.2f, p.Y - 3.2f, 6.4f, 6.4f);
                }
                if (_noseValid)
                {
                    PointF p = Project(_nose, center);
                    g.FillEllipse(dot, p.X - 2.8f, p.Y - 2.8f, 5.6f, 5.6f);
                }
            }
        }

        private Vector3 PreferredRollReference(int indicator, Vector3 axis)
        {
            // Neck: the shoulder line is the body-fixed reference.
            if (indicator == 0 &&
                IsReal(3) && IsReal(7))
            {
                Vector3 line = _tracked[7] - _tracked[3];
                if (line.LengthSquared() > 1e-6f)
                    return line;
            }

            // Elbows: the elbow hinge shows forearm twist relative to the upper arm.
            if (indicator == 2 || indicator == 4)
            {
                int shoulderIndex = indicator == 2 ? 3 : 7;
                int elbowIndex = indicator == 2 ? 4 : 8;
                int wristIndex = indicator == 2 ? 5 : 9;
                if (IsReal(shoulderIndex) &&
                    IsReal(elbowIndex) &&
                    IsReal(wristIndex))
                {
                    Vector3 upper = _tracked[elbowIndex] - _tracked[shoulderIndex];
                    Vector3 fore = _tracked[wristIndex] - _tracked[elbowIndex];
                    Vector3 hinge = Vector3.Cross(upper, fore);
                    if (hinge.LengthSquared() > 1e-6f)
                        return hinge;
                }
            }

            return Vector3.UnitY;
        }

        private bool IsChannelSolved(int servoIndex)
        {
            return _jointSolved != null &&
                   servoIndex >= 0 && servoIndex < _jointSolved.Length &&
                   _jointSolved[servoIndex];
        }

        private float PhysicalRoll(int servoIndex)
        {
            return _jointAngles[servoIndex];
        }

        private void DrawRollRing(Graphics g, Vector3 center, Vector3 origin, Vector3 axis,
                                  Vector3 reference, float degrees, Color color)
        {
            const int segments = 24;
            const float radius = 0.045f;

            PointF[] ring = new PointF[segments];
            for (int i = 0; i < segments; i++)
            {
                float angle = i * 360f / segments;
                Vector3 direction = RotateVector(reference, axis, angle);
                ring[i] = Project(origin + direction * radius, center);
            }

            Color ringColor = Color.FromArgb(150, color);
            using (Pen ringPen = new Pen(ringColor, 1.2f))
            {
                ringPen.LineJoin = LineJoin.Round;
                g.DrawPolygon(ringPen, ring);
            }

            float pointerAngle = degrees % 360f;
            Vector3 pointerDir = RotateVector(reference, axis, pointerAngle);
            PointF originPoint = Project(origin, center);
            PointF tipPoint = Project(origin + pointerDir * (radius * 1.6f), center);

            using (Pen pointer = new Pen(color, 2.4f))
            {
                pointer.StartCap = LineCap.Round;
                pointer.EndCap = LineCap.Round;
                g.DrawLine(pointer, originPoint, tipPoint);
            }
            using (SolidBrush dot = new SolidBrush(color))
                g.FillEllipse(dot, originPoint.X - 2.5f, originPoint.Y - 2.5f, 5f, 5f);
        }

        private static Vector3 Perpendicular(Vector3 axis, Vector3 preferred)
        {
            Vector3 perpendicular = preferred - axis * Vector3.Dot(preferred, axis);
            if (perpendicular.LengthSquared() < 1e-6f)
            {
                perpendicular = Vector3.Cross(axis, Vector3.UnitZ);
                if (perpendicular.LengthSquared() < 1e-6f)
                    perpendicular = Vector3.Cross(axis, Vector3.UnitX);
            }
            return Vector3.Normalize(perpendicular);
        }

        private static Vector3 RotateVector(Vector3 v, Vector3 axis, float degrees)
        {
            float radians = degrees * (float)Math.PI / 180f;
            Vector3 k = Vector3.Normalize(axis);
            float cos = (float)Math.Cos(radians);
            float sin = (float)Math.Sin(radians);
            return v * cos + Vector3.Cross(k, v) * sin + k * Vector3.Dot(k, v) * (1f - cos);
        }

        private void DrawGrid(Graphics g, Vector3 center)
        {
            float floor = float.MaxValue;
            for (int i = 0; i < _tracked.Length; i++)
                floor = Math.Min(floor, _tracked[i].Y);
            floor -= 0.12f;

            using (Pen pen = new Pen(Color.FromArgb(42, 48, 60)))
            {
                for (int i = -3; i <= 3; i++)
                {
                    float offset = i * 0.18f;
                    g.DrawLine(pen,
                        Project(new Vector3(center.X + offset, floor, center.Z - 0.55f), center),
                        Project(new Vector3(center.X + offset, floor, center.Z + 0.55f), center));
                    g.DrawLine(pen,
                        Project(new Vector3(center.X - 0.55f, floor, center.Z + offset), center),
                        Project(new Vector3(center.X + 0.55f, floor, center.Z + offset), center));
                }
            }
        }

        private void DrawAxes(Graphics g)
        {
            // Camera axes, as the sensor reports them: X is horizontal, Y is up
            // and Z is depth. The colour follows the name - X red, Y green, Z
            // blue.
            PointF origin = new PointF(96f, Height - 78f);
            DrawAxis(g, origin, Rotate(new Vector3(1f, 0f, 0f)), Color.IndianRed, "X");
            DrawAxis(g, origin, Rotate(new Vector3(0f, 1f, 0f)), Color.LightGreen, "Y");
            DrawAxis(g, origin, Rotate(new Vector3(0f, 0f, 1f)), Color.LightSkyBlue, "Z");
        }

        private static void DrawAxis(Graphics g, PointF origin, Vector3 direction, Color color, string label)
        {
            // The whole compass mirrors with the view. Y is vertical so it stays
            // put; X and Z both reverse along the screen's horizontal, which is
            // what a mirror does. Flipping X alone rotated it against Z instead
            // of mirroring the pair, and the compass stopped describing the view.
            float screenX = MirrorX ? -direction.X : direction.X;
            PointF end = new PointF(origin.X - screenX * 42f, origin.Y - direction.Y * 42f);
            using (Pen pen = new Pen(color, 2f))
            using (SolidBrush brush = new SolidBrush(color))
            {
                g.DrawLine(pen, origin, end);
                g.DrawString(label, AxisFont, brush, end.X + 2f, end.Y - 8f);
            }
        }

        private void DrawHud(Graphics g)
        {
            using (SolidBrush white = new SolidBrush(_textColor))
            using (SolidBrush dim = new SolidBrush(_mutedColor))
            {
                // The orbit/zoom guide belongs to the 3D Visualization tab only;
                // the Joint Tracking viewport keeps the bare footer caption.
                if (_showHud)
                {
                    using (SolidBrush panel = new SolidBrush(_overlayColor))
                        g.FillRectangle(panel, 0f, 0f, Math.Min(Width, 370f), 94f);

                    g.DrawString("3D Visualization", HudTitleFont, white, 14f, 12f);
                    g.DrawString(
                        string.Format("Yaw {0:0}°   Pitch {1:0}°   Zoom {2:0.00}", _yaw, _pitch, _zoom),
                        HudFont, dim, 14f, 38f);
                    g.DrawString("Drag = orbit    Wheel = zoom    Double-click = reset", HudFont, dim, 14f, 56f);

                    if (_config != null)
                    {
                        string mode = _config.ContentMode == VizContentMode.Skeleton
                            ? "Skeleton"
                            : _config.ContentMode == VizContentMode.Depth
                                ? "Depth"
                                : "Skeleton + depth";
                        g.DrawString("View: " + mode, HudFont, dim, 14f, 74f);
                    }
                }

                g.DrawString("Kinect tracked skeleton",
                    HudFont, dim, 14f, Height - 30f);
            }
        }

        private void DrawCentered(Graphics g, string text)
        {
            using (StringFormat format = new StringFormat())
            {
                format.Alignment = StringAlignment.Center;
                format.LineAlignment = StringAlignment.Center;
                using (SolidBrush brush = new SolidBrush(_mutedColor))
                    g.DrawString(text, CenteredFont, brush, ClientRectangle, format);
            }
        }

        private static Vector3 Centroid(Vector3[] points)
        {
            if (points == null || points.Length == 0)
                return Vector3.Zero;
            Vector3 sum = Vector3.Zero;
            for (int i = 0; i < points.Length; i++)
                sum += points[i];
            return sum / points.Length;
        }

        private static Vector3 Centroid(Vector3[] points, int[] indices)
        {
            if (points == null || indices == null || indices.Length == 0)
                return Centroid(points);

            Vector3 sum = Vector3.Zero;
            int count = 0;
            for (int i = 0; i < indices.Length; i++)
            {
                int index = indices[i];
                if (index >= 0 && index < points.Length)
                {
                    sum += points[index];
                    count++;
                }
            }
            return count > 0 ? sum / count : Centroid(points);
        }

        private Vector3 Rotate(Vector3 v)
        {
            float yaw = _yaw * (float)Math.PI / 180f;
            float pitch = _pitch * (float)Math.PI / 180f;
            float cy = (float)Math.Cos(yaw);
            float sy = (float)Math.Sin(yaw);
            float cp = (float)Math.Cos(pitch);
            float sp = (float)Math.Sin(pitch);

            float x1 = v.X * cy + v.Z * sy;
            float z1 = -v.X * sy + v.Z * cy;
            float y2 = v.Y * cp - z1 * sp;
            float z2 = v.Y * sp + z1 * cp;
            return new Vector3(x1, y2, z2);
        }

        private PointF Project(Vector3 point, Vector3 center)
        {
            Vector3 rotated = Rotate(point - center);
            // The default mirrors X so the 3D view agrees with the unmirrored
            // 2D camera view. MirrorX reverses that left/right agreement.
            float x = rotated.X * _pixelsPerMeter;
            return new PointF(
                MirrorX ? Width * 0.5f + x : Width * 0.5f - x,
                Height * 0.5f - rotated.Y * _pixelsPerMeter);
        }

        /// <summary>
        /// Pixels per meter for the current control size. Zoom 1.00 fills the
        /// viewport with the body envelope; 0.50 shows it at half that size, so
        /// the whole skeleton stays visible whatever the window size is.
        /// </summary>
        private void UpdateRenderScale()
        {
            float fit = Math.Min(Width / FitEnvelopeWidth, Height / FitEnvelopeHeight);
            _pixelsPerMeter = Math.Max(8f, fit * FitCoverage * Math.Max(0.01f, _zoom));
        }
    }
}

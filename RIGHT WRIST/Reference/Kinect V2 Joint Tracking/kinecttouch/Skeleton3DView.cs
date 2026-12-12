using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Numerics;
using System.Windows.Forms;

namespace head_control
{
    /// <summary>
    /// Lightweight GDI+ 3D viewport. It projects world-space joint points with a
    /// simple orbit camera and draws the Kinect skeleton and the IK-solved model
    /// side by side. Drag to orbit, wheel to zoom, double-click to reset.
    /// </summary>
    public sealed class Skeleton3DView : Control
    {
        private static readonly int[,] Bones = new int[,]
        {
            { 0, 1 }, { 1, 2 }, { 1, 3 }, { 1, 4 }
        };

        private static readonly string[] Labels = new string[]
        {
            "R Elbow", "R Wrist", "R Hand", "R Hand Tip", "R Thumb"
        };

        private Vector3[] _tracked;
        private bool[] _trackedValid;
        private Vector3[] _solved;
        private int[] _visibleJoints;
        private string _debugText;
        private static readonly Font DebugFont =
            new Font("Cascadia Mono", 8f, FontStyle.Regular, GraphicsUnit.Point);
        private float _yaw = 25f;
        private float _pitch = -12f;
        private float _zoom = 950f;
        private Point _last;
        private bool _dragging;

        public Skeleton3DView()
        {
            DoubleBuffered = true;
            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.UserPaint |
                     ControlStyles.ResizeRedraw, true);
            BackColor = Color.FromArgb(16, 18, 24);
            TabStop = true;
        }

        public void SetPose(Vector3[] tracked, bool[] valid, Vector3[] solved)
        {
            _tracked = tracked;
            _trackedValid = valid;
            _solved = solved;
            Invalidate();
        }

        public void SetPose(Vector3[] tracked, Vector3[] solved)
        {
            SetPose(tracked, null, solved);
        }

        public void SetVisibleJoints(int[] indices)
        {
            _visibleJoints = indices;
            Invalidate();
        }

        public void SetDebugText(string text)
        {
            _debugText = text;
            Invalidate();
        }

        private bool IsVisible(int index)
        {
            return _visibleJoints == null ||
                   _visibleJoints.Length == 0 ||
                   Array.IndexOf(_visibleJoints, index) >= 0;
        }

        public void ResetView()
        {
            _yaw = 25f;
            _pitch = -12f;
            _zoom = 950f;
            Invalidate();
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
                _yaw += (e.X - _last.X) * 0.5f;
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
            _zoom = Math.Max(120f, Math.Min(6000f, _zoom));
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

            if (_tracked == null)
            {
                DrawCentered(g, "Waiting for a tracked body...");
                DrawHud(g);
                return;
            }

            Vector3 center = Centroid(_tracked, _trackedValid, _visibleJoints);
            DrawGrid(g, center);
            DrawAxes(g);

            if (_solved != null)
                DrawSkeleton(g, _solved, null, center, Color.FromArgb(90, 230, 140), 2.5f, false);

            DrawSkeleton(g, _tracked, _trackedValid, center, Color.FromArgb(255, 152, 40), 3.5f, true);
            DrawIkDebug(g);
            DrawHud(g);
        }

        private void DrawIkDebug(Graphics g)
        {
            if (string.IsNullOrEmpty(_debugText))
                return;

            int lines = 1;
            for (int i = 0; i < _debugText.Length; i++)
            {
                if (_debugText[i] == '\n')
                    lines++;
            }

            int width = Math.Min(Width - 28, 760);
            int height = 16 + lines * 14;
            Rectangle box = new Rectangle(14, 80, width, height);
            using (SolidBrush background = new SolidBrush(Color.FromArgb(205, 5, 10, 12)))
                g.FillRectangle(background, box);
            using (Pen border = new Pen(Color.FromArgb(110, 92, 225, 185)))
                g.DrawRectangle(border, box);

            Rectangle textBounds = new Rectangle(box.X + 8, box.Y + 6,
                                                 box.Width - 16, box.Height - 12);
            TextRenderer.DrawText(
                g,
                _debugText,
                DebugFont,
                textBounds,
                Color.FromArgb(210, 230, 235),
                TextFormatFlags.Left | TextFormatFlags.Top |
                TextFormatFlags.NoPrefix | TextFormatFlags.NoPadding);
        }

        private void DrawSkeleton(Graphics g, Vector3[] points, bool[] valid, Vector3 center,
                                  Color color, float width, bool labels)
        {
            using (Pen bonePen = new Pen(color, width))
            using (SolidBrush jointBrush = new SolidBrush(color))
            using (SolidBrush labelBrush = new SolidBrush(Color.Gainsboro))
            using (Font labelFont = new Font("Segoe UI", 8f))
            {
                bonePen.StartCap = LineCap.Round;
                bonePen.EndCap = LineCap.Round;

                for (int i = 0; i < Bones.GetLength(0); i++)
                {
                    int a = Bones[i, 0];
                    int b = Bones[i, 1];
                    if (a >= points.Length || b >= points.Length || !IsVisible(a) || !IsVisible(b) || !IsValid(valid, a) || !IsValid(valid, b))
                        continue;
                    g.DrawLine(bonePen, Project(points[a], center), Project(points[b], center));
                }

                for (int i = 0; i < points.Length; i++)
                {
                    if (!IsVisible(i) || !IsValid(valid, i))
                        continue;
                    PointF p = Project(points[i], center);
                    g.FillEllipse(jointBrush, p.X - 4f, p.Y - 4f, 8f, 8f);
                    if (labels && i < Labels.Length)
                        g.DrawString(Labels[i], labelFont, labelBrush, p.X + 7f, p.Y - 8f);
                }
            }
        }

        private static bool IsValid(bool[] valid, int index)
        {
            return valid == null || index < 0 || index >= valid.Length || valid[index];
        }

        private void DrawGrid(Graphics g, Vector3 center)
        {
            float floor = float.MaxValue;
            for (int i = 0; i < _tracked.Length; i++)
                if (IsValid(_trackedValid, i)) floor = Math.Min(floor, _tracked[i].Y);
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
            PointF origin = new PointF(96f, Height - 78f);
            DrawAxis(g, origin, Rotate(new Vector3(1f, 0f, 0f)), Color.IndianRed, "X");
            DrawAxis(g, origin, Rotate(new Vector3(0f, 1f, 0f)), Color.LightGreen, "Y");
            DrawAxis(g, origin, Rotate(new Vector3(0f, 0f, 1f)), Color.LightSkyBlue, "Z");
        }

        private static void DrawAxis(Graphics g, PointF origin, Vector3 direction, Color color, string label)
        {
            PointF end = new PointF(origin.X + direction.X * 42f, origin.Y - direction.Y * 42f);
            using (Pen pen = new Pen(color, 2f))
            using (Font font = new Font("Segoe UI", 8f, FontStyle.Bold))
            using (SolidBrush brush = new SolidBrush(color))
            {
                g.DrawLine(pen, origin, end);
                g.DrawString(label, font, brush, end.X + 2f, end.Y - 8f);
            }
        }

        private void DrawHud(Graphics g)
        {
            using (Font title = new Font("Segoe UI Semibold", 11f))
            using (Font small = new Font("Segoe UI", 8.5f))
            using (SolidBrush white = new SolidBrush(Color.WhiteSmoke))
            using (SolidBrush dim = new SolidBrush(Color.Silver))
            using (SolidBrush tracked = new SolidBrush(Color.FromArgb(255, 152, 40)))
            using (SolidBrush solved = new SolidBrush(Color.FromArgb(90, 230, 140)))
            {
                g.DrawString("3D IK Visualization", title, white, 14f, 12f);
                g.DrawString(
                    string.Format("Yaw {0:0}°   Pitch {1:0}°   Zoom {2:0}", _yaw, _pitch, _zoom / 950f),
                    small, dim, 14f, 38f);
                g.DrawString("Drag = orbit    Wheel = zoom    Double-click = reset", small, dim, 14f, 56f);

                g.FillRectangle(tracked, 14f, Height - 28f, 12f, 12f);
                g.DrawString("Kinect tracked", small, white, 32f, Height - 30f);
                g.FillRectangle(solved, 150f, Height - 28f, 12f, 12f);
                g.DrawString("IK solved model", small, white, 168f, Height - 30f);
            }
        }

        private void DrawCentered(Graphics g, string text)
        {
            using (Font font = new Font("Segoe UI", 11f))
            using (StringFormat format = new StringFormat())
            {
                format.Alignment = StringAlignment.Center;
                format.LineAlignment = StringAlignment.Center;
                g.DrawString(text, font, Brushes.Silver, ClientRectangle, format);
            }
        }

        private static Vector3 Centroid(Vector3[] points, bool[] valid, int[] indices)
        {
            bool useIndices = indices != null && indices.Length > 0;
            int length = useIndices ? indices.Length : points.Length;
            Vector3 sum = Vector3.Zero;
            int count = 0;
            for (int i = 0; i < length; i++)
            {
                int index = useIndices ? indices[i] : i;
                if (index < 0 || index >= points.Length || !IsValid(valid, index)) continue;
                sum += points[index];
                count++;
            }
            return count > 0 ? sum / count : Vector3.Zero;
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
            return new PointF(
                Width * 0.5f + rotated.X * _zoom,
                Height * 0.5f - rotated.Y * _zoom);
        }
    }
}

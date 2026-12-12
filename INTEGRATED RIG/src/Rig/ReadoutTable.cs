// Joint Tracking readout: a small drawn table with grid lines and colours.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.Windows.Forms;

namespace robotics_control
{
    internal enum ReadoutRowKind
    {
        Title,
        PartHeader,
        Joint,
        Servo,
        Section,
        Text,
        BodyHeader,
        Body
    }

    internal sealed class ReadoutRow
    {
        public ReadoutRowKind Kind;
        public string Label = string.Empty;
        public string Text = string.Empty;
        public string[] Values = new string[0];

        public static ReadoutRow Title(string text)
        {
            return new ReadoutRow { Kind = ReadoutRowKind.Title, Text = text };
        }

        public static ReadoutRow Section(string text)
        {
            return new ReadoutRow { Kind = ReadoutRowKind.Section, Text = text };
        }

        public static ReadoutRow Note(string text)
        {
            return new ReadoutRow { Kind = ReadoutRowKind.Text, Text = text };
        }

        public static ReadoutRow PartHeader(string label, string[] dofs)
        {
            return new ReadoutRow
            {
                Kind = ReadoutRowKind.PartHeader,
                Label = label,
                Values = dofs != null ? (string[])dofs.Clone() : new string[0]
            };
        }

        public static ReadoutRow PartValues(ReadoutRowKind kind, string[] values)
        {
            return new ReadoutRow
            {
                Kind = kind,
                Values = values ?? new string[0]
            };
        }

        public static ReadoutRow BodyHeader()
        {
            return new ReadoutRow
            {
                Kind = ReadoutRowKind.BodyHeader,
                Values = new string[] { "X", "Y", "Z" }
            };
        }

        public static ReadoutRow Body(string label, string x, string y, string z)
        {
            return new ReadoutRow
            {
                Kind = ReadoutRowKind.Body,
                Label = label,
                Values = new string[] { x, y, z }
            };
        }
    }

    /// <summary>
    /// A compact table for the Joint Tracking tab. It replaces the plain
    /// monospaced label with grid lines, alternating row bands and coloured
    /// values so the channel rows are easy to scan.
    /// </summary>
    internal sealed class ReadoutTable : ScrollableControl
    {
        private const int RowHeight = 16;
        private const int PartLabelWidth = 140;
        private const int PartValueWidth = 64;
        private const int BodyLabelWidth = 150;
        private const int BodyValueWidth = 88;

        private readonly List<ReadoutRow> _rows = new List<ReadoutRow>();
        private string _message = "Waiting for the Kinect...";

        private readonly Font _titleFont = new Font("Segoe UI", 12f, FontStyle.Bold);
        private readonly Font _bodyFont = new Font("Consolas", 10.5f);
        private readonly Font _boldFont = new Font("Consolas", 10.5f, FontStyle.Bold);
        private readonly Font _smallFont = new Font("Consolas", 10f);

        private readonly SolidBrush _titleBrush = new SolidBrush(Color.FromArgb(230, 237, 246));
        private readonly SolidBrush _partBrush = new SolidBrush(Color.FromArgb(128, 215, 255));
        private readonly SolidBrush _dofBrush = new SolidBrush(Color.FromArgb(145, 156, 172));
        private readonly SolidBrush _labelBrush = new SolidBrush(Color.FromArgb(200, 208, 219));
        private readonly SolidBrush _mutedBrush = new SolidBrush(Color.FromArgb(125, 135, 150));
        private readonly SolidBrush _jointBrush = new SolidBrush(Color.FromArgb(143, 227, 161));
        private readonly SolidBrush _servoBrush = new SolidBrush(Color.FromArgb(242, 179, 92));
        private readonly SolidBrush _textBrush = new SolidBrush(Color.FromArgb(200, 208, 219));
        private readonly SolidBrush _xBrush = new SolidBrush(Color.FromArgb(255, 154, 138));
        private readonly SolidBrush _yBrush = new SolidBrush(Color.FromArgb(155, 227, 143));
        private readonly SolidBrush _zBrush = new SolidBrush(Color.FromArgb(138, 180, 255));

        private readonly SolidBrush _headerFill = new SolidBrush(Color.FromArgb(32, 37, 46));
        private readonly SolidBrush _blockFillA = new SolidBrush(Color.FromArgb(23, 27, 34));
        private readonly SolidBrush _blockFillB = new SolidBrush(Color.FromArgb(27, 32, 40));
        private readonly SolidBrush _rowFillA = new SolidBrush(Color.FromArgb(25, 29, 37));
        private readonly SolidBrush _rowFillB = new SolidBrush(Color.FromArgb(30, 35, 44));

        private readonly Pen _gridPen = new Pen(Color.FromArgb(47, 53, 65));
        private readonly Pen _borderPen = new Pen(Color.FromArgb(62, 71, 86));
        private readonly Pen _sectionPen = new Pen(Color.FromArgb(42, 49, 64));

        private readonly StringFormat _left;
        private readonly StringFormat _right;
        private readonly StringFormat _center;

        public ReadoutTable()
        {
            DoubleBuffered = true;
            ResizeRedraw = true;
            AutoScroll = true;
            BackColor = Color.FromArgb(22, 25, 31);
            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.UserPaint, true);

            _left = new StringFormat();
            _left.Alignment = StringAlignment.Near;
            _left.LineAlignment = StringAlignment.Center;
            _left.FormatFlags = StringFormatFlags.NoWrap;

            _right = new StringFormat();
            _right.Alignment = StringAlignment.Far;
            _right.LineAlignment = StringAlignment.Center;
            _right.FormatFlags = StringFormatFlags.NoWrap;

            _center = new StringFormat();
            _center.Alignment = StringAlignment.Center;
            _center.LineAlignment = StringAlignment.Center;
            _center.FormatFlags = StringFormatFlags.NoWrap;
        }

        public void SetRows(IList<ReadoutRow> rows)
        {
            _rows.Clear();
            if (rows != null)
                _rows.AddRange(rows);
            _message = null;
            UpdateScrollSize();
            Invalidate();
        }

        public void SetMessage(string text)
        {
            _rows.Clear();
            _message = text ?? string.Empty;
            AutoScrollMinSize = Size.Empty;
            Invalidate();
        }

        protected override void OnResize(EventArgs e)
        {
            base.OnResize(e);
            UpdateScrollSize();
        }

        private void UpdateScrollSize()
        {
            int height = 16;
            int i = 0;
            while (i < _rows.Count)
            {
                ReadoutRow row = _rows[i];
                switch (row.Kind)
                {
                    case ReadoutRowKind.Title:
                        height += 24;
                        i++;
                        break;
                    case ReadoutRowKind.PartHeader:
                        height += RowHeight * 3;
                        i += Math.Min(3, _rows.Count - i);
                        break;
                    case ReadoutRowKind.Section:
                        height += 20;
                        i++;
                        break;
                    case ReadoutRowKind.Text:
                        height += RowHeight;
                        i++;
                        break;
                    case ReadoutRowKind.BodyHeader:
                    case ReadoutRowKind.Body:
                        int start = i;
                        while (i < _rows.Count &&
                               (_rows[i].Kind == ReadoutRowKind.BodyHeader ||
                                _rows[i].Kind == ReadoutRowKind.Body))
                            i++;
                        height += (i - start) * RowHeight;
                        break;
                    default:
                        i++;
                        break;
                }
            }

            AutoScrollMinSize = new Size(0, Math.Max(height, ClientSize.Height));
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.Clear(BackColor);
            g.TextRenderingHint = TextRenderingHint.ClearTypeGridFit;
            g.SmoothingMode = SmoothingMode.None;

            if (_rows.Count == 0)
            {
                g.DrawString(string.IsNullOrEmpty(_message) ? "Waiting for the Kinect..." : _message,
                             _bodyFont, _mutedBrush, 10f, 10f);
                return;
            }

            g.TranslateTransform(AutoScrollPosition.X, AutoScrollPosition.Y);

            int x = 8;
            int y = 8;
            int width = ClientSize.Width - 16;
            if (VerticalScroll.Visible)
                width -= SystemInformation.VerticalScrollBarWidth;

            int i = 0;
            int blockIndex = 0;
            while (i < _rows.Count)
            {
                ReadoutRow row = _rows[i];
                switch (row.Kind)
                {
                    case ReadoutRowKind.Title:
                        DrawTitle(g, x, y, width, row.Text);
                        y += 24;
                        i++;
                        break;

                    case ReadoutRowKind.PartHeader:
                    {
                        ReadoutRow joint = i + 1 < _rows.Count &&
                                           _rows[i + 1].Kind == ReadoutRowKind.Joint
                            ? _rows[i + 1] : null;
                        ReadoutRow servo = i + 2 < _rows.Count &&
                                           _rows[i + 2].Kind == ReadoutRowKind.Servo
                            ? _rows[i + 2] : null;
                        DrawPartBlock(g, x, y, width, row, joint, servo, blockIndex);
                        y += RowHeight * 3;
                        i += 3;
                        blockIndex++;
                        break;
                    }

                    case ReadoutRowKind.Section:
                        DrawSection(g, x, y, width, row.Text);
                        y += 20;
                        i++;
                        break;

                    case ReadoutRowKind.Text:
                        g.DrawString(row.Text, _bodyFont, _textBrush,
                                     new RectangleF(x + 8, y, width - 12, RowHeight), _left);
                        y += RowHeight;
                        i++;
                        break;

                    case ReadoutRowKind.BodyHeader:
                    case ReadoutRowKind.Body:
                    {
                        int start = i;
                        while (i < _rows.Count &&
                               (_rows[i].Kind == ReadoutRowKind.BodyHeader ||
                                _rows[i].Kind == ReadoutRowKind.Body))
                            i++;
                        DrawBodyBlock(g, x, y, width, start, i);
                        y += (i - start) * RowHeight;
                        break;
                    }

                    default:
                        i++;
                        break;
                }
            }
        }

        private void DrawTitle(Graphics g, int x, int y, int width, string text)
        {
            g.DrawString(text, _titleFont, _titleBrush,
                         new RectangleF(x + 4, y, width - 8, 22), _left);
            g.DrawLine(_sectionPen, x + 4, y + 22, x + width - 4, y + 22);
        }

        private void DrawSection(Graphics g, int x, int y, int width, string text)
        {
            g.DrawLine(_sectionPen, x + 4, y + 2, x + width - 4, y + 2);
            g.DrawString(text, _boldFont, _partBrush,
                         new RectangleF(x + 6, y + 3, width - 12, RowHeight), _left);
        }

        private void DrawPartBlock(Graphics g, int x, int y, int width,
                                   ReadoutRow header, ReadoutRow joint, ReadoutRow servo,
                                   int blockIndex)
        {
            int columns = header.Values != null ? header.Values.Length : 0;
            if (columns == 0)
                return;

            int valueWidth = PartValueWidth;
            int blockWidth = PartLabelWidth + columns * valueWidth;
            if (blockWidth > width)
            {
                valueWidth = Math.Max(44, (width - PartLabelWidth) / columns);
                blockWidth = PartLabelWidth + columns * valueWidth;
            }

            SolidBrush blockFill = (blockIndex & 1) == 0 ? _blockFillA : _blockFillB;
            g.FillRectangle(blockFill, x, y, blockWidth, RowHeight * 3);
            g.FillRectangle(_headerFill, x, y, blockWidth, RowHeight);

            g.DrawString(header.Label, _boldFont, _partBrush,
                         new RectangleF(x + 7, y, PartLabelWidth - 10, RowHeight), _left);
            for (int c = 0; c < columns; c++)
            {
                g.DrawString(header.Values[c], _smallFont, _dofBrush,
                             new RectangleF(x + PartLabelWidth + c * valueWidth + 4,
                                            y, valueWidth - 8, RowHeight), _right);
            }

            g.FillRectangle(_rowFillA, x, y + RowHeight, blockWidth, RowHeight);
            g.FillRectangle(_rowFillB, x, y + RowHeight * 2, blockWidth, RowHeight);

            g.DrawString("joint", _bodyFont, _mutedBrush,
                         new RectangleF(x + 10, y + RowHeight, PartLabelWidth - 12, RowHeight), _left);
            g.DrawString("servo", _bodyFont, _mutedBrush,
                         new RectangleF(x + 10, y + RowHeight * 2, PartLabelWidth - 12, RowHeight), _left);

            if (joint != null)
            {
                for (int c = 0; c < columns && c < joint.Values.Length; c++)
                {
                    g.DrawString(joint.Values[c], _bodyFont, _jointBrush,
                                 new RectangleF(x + PartLabelWidth + c * valueWidth + 4,
                                                y + RowHeight, valueWidth - 8, RowHeight), _right);
                }
            }

            if (servo != null)
            {
                for (int c = 0; c < columns && c < servo.Values.Length; c++)
                {
                    g.DrawString(servo.Values[c], _bodyFont, _servoBrush,
                                 new RectangleF(x + PartLabelWidth + c * valueWidth + 4,
                                                y + RowHeight * 2, valueWidth - 8, RowHeight), _right);
                }
            }

            g.DrawRectangle(_borderPen, x, y, blockWidth, RowHeight * 3);
            g.DrawLine(_gridPen, x, y + RowHeight, x + blockWidth, y + RowHeight);
            g.DrawLine(_gridPen, x, y + RowHeight * 2, x + blockWidth, y + RowHeight * 2);
            g.DrawLine(_gridPen, x + PartLabelWidth, y, x + PartLabelWidth, y + RowHeight * 3);
            for (int c = 1; c < columns; c++)
            {
                int cx = x + PartLabelWidth + c * valueWidth;
                g.DrawLine(_gridPen, cx, y, cx, y + RowHeight * 3);
            }
        }

        private void DrawBodyBlock(Graphics g, int x, int y, int width, int start, int end)
        {
            int columns = 3;
            int blockWidth = BodyLabelWidth + columns * BodyValueWidth;
            if (blockWidth > width)
            {
                int valueWidth = Math.Max(60, (width - BodyLabelWidth) / columns);
                blockWidth = BodyLabelWidth + valueWidth * columns;
            }
            int valueWidthActual = (blockWidth - BodyLabelWidth) / columns;
            int rows = end - start;

            g.FillRectangle(_headerFill, x, y, blockWidth, RowHeight);
            for (int r = 1; r < rows; r++)
                g.FillRectangle((r & 1) == 0 ? _rowFillA : _rowFillB,
                                x, y + r * RowHeight, blockWidth, RowHeight);

            for (int r = 0; r < rows; r++)
            {
                ReadoutRow row = _rows[start + r];
                int ry = y + r * RowHeight;

                if (row.Kind == ReadoutRowKind.BodyHeader)
                {
                    for (int c = 0; c < columns && c < row.Values.Length; c++)
                    {
                        g.DrawString(row.Values[c], _smallFont, _dofBrush,
                                     new RectangleF(x + BodyLabelWidth + c * valueWidthActual + 4,
                                                    ry, valueWidthActual - 8, RowHeight), _right);
                    }
                    continue;
                }

                g.DrawString(row.Label, _bodyFont, _labelBrush,
                             new RectangleF(x + 8, ry, BodyLabelWidth - 12, RowHeight), _left);

                SolidBrush[] brushes = { _xBrush, _yBrush, _zBrush };
                for (int c = 0; c < columns && c < row.Values.Length; c++)
                {
                    SolidBrush brush = row.Values[c] == "--" ? _mutedBrush : brushes[c];
                    g.DrawString(row.Values[c], _bodyFont, brush,
                                 new RectangleF(x + BodyLabelWidth + c * valueWidthActual + 4,
                                                ry, valueWidthActual - 8, RowHeight), _right);
                }
            }

            g.DrawRectangle(_borderPen, x, y, blockWidth, rows * RowHeight);
            for (int r = 1; r < rows; r++)
                g.DrawLine(_gridPen, x, y + r * RowHeight, x + blockWidth, y + r * RowHeight);
            g.DrawLine(_gridPen, x + BodyLabelWidth, y, x + BodyLabelWidth, y + rows * RowHeight);
            for (int c = 1; c < columns; c++)
            {
                int cx = x + BodyLabelWidth + c * valueWidthActual;
                g.DrawLine(_gridPen, cx, y, cx, y + rows * RowHeight);
            }
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing)
            {
                _titleFont.Dispose();
                _bodyFont.Dispose();
                _boldFont.Dispose();
                _smallFont.Dispose();
                _titleBrush.Dispose();
                _partBrush.Dispose();
                _dofBrush.Dispose();
                _labelBrush.Dispose();
                _mutedBrush.Dispose();
                _jointBrush.Dispose();
                _servoBrush.Dispose();
                _textBrush.Dispose();
                _xBrush.Dispose();
                _yBrush.Dispose();
                _zBrush.Dispose();
                _headerFill.Dispose();
                _blockFillA.Dispose();
                _blockFillB.Dispose();
                _rowFillA.Dispose();
                _rowFillB.Dispose();
                _gridPen.Dispose();
                _borderPen.Dispose();
                _sectionPen.Dispose();
                _left.Dispose();
                _right.Dispose();
                _center.Dispose();
            }

            base.Dispose(disposing);
        }
    }
}

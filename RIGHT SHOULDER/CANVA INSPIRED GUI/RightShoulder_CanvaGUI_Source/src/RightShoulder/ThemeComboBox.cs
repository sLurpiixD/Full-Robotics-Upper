using System;
using System.Drawing;
using System.Windows.Forms;

namespace robotics_control
{
    /// <summary>
    /// ComboBox with a palette-painted drop button. The Win32 combo box draws
    /// its arrow with the system theme, which stays light in dark mode, so the
    /// button is repainted after the native paint for both screen and print.
    /// </summary>
    public class ThemeComboBox : ComboBox
    {
        private const int WM_PAINT = 0x000F;
        private const int WM_ERASEBKGND = 0x0014;
        private const int WM_MOUSEMOVE = 0x0200;
        private const int WM_PRINTCLIENT = 0x0318;
        private const int MK_LBUTTON = 0x0001;

        public ThemeComboBox()
        {
            // The field text is painted by the OS. Buffering the managed pass
            // and suppressing the background erase stops the light flash the
            // flat style otherwise shows on hover and on a palette change.
            SetStyle(ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.ResizeRedraw, true);
            DoubleBuffered = true;
        }

        /// <summary>
        /// True when a derived combo paints its own field content. The native
        /// field text stays underneath, so the derived paint fills the field
        /// first and then draws the replacement.
        /// </summary>
        protected virtual bool PaintsField
        {
            get { return false; }
        }

        protected override void WndProc(ref Message m)
        {
            if (m.Msg == WM_ERASEBKGND)
            {
                // WM_PAINT restores the whole client area; the erase only
                // flashes the native light background before the palette paint.
                m.Result = new IntPtr(1);
                return;
            }

            if (m.Msg == WM_MOUSEMOVE && !Capture &&
                (m.WParam.ToInt64() & MK_LBUTTON) == 0)
            {
                // The native combo repaints its whole field with a system
                // highlight when the pointer moves over it, which is the white
                // pulse seen while hovering. The palette has no hover state,
                // so ignore plain movement. Dragging still forwards.
                m.Result = IntPtr.Zero;
                return;
            }

            base.WndProc(ref m);

            if (DropDownStyle == ComboBoxStyle.Simple)
                return;

            if (m.Msg == WM_PAINT)
            {
                if (IsHandleCreated && Visible)
                {
                    if (PaintsField)
                        PaintFieldBuffered();
                    PaintButtonBuffered();
                }
            }
            else if (m.Msg == WM_PRINTCLIENT && m.WParam != IntPtr.Zero)
            {
                using (Graphics graphics = Graphics.FromHdc(m.WParam))
                {
                    if (PaintsField)
                        PaintField(graphics, FieldRect());
                    PaintButton(graphics);
                }
            }
        }

        /// <summary>Draws the part of the control left of the drop button.</summary>
        protected virtual void PaintField(Graphics graphics, Rectangle bounds)
        {
        }

        private void PaintFieldBuffered()
        {
            Rectangle field = FieldRect();
            if (field.Width <= 0 || field.Height <= 0)
                return;

            using (Bitmap buffer = new Bitmap(field.Width, field.Height))
            {
                using (Graphics graphics = Graphics.FromImage(buffer))
                    PaintField(graphics, new Rectangle(0, 0, field.Width, field.Height));

                using (Graphics graphics = Graphics.FromHwnd(Handle))
                    graphics.DrawImageUnscaled(buffer, field.Left, field.Top);
            }
        }

        private void PaintButtonBuffered()
        {
            Rectangle button = ButtonRect();
            if (button.Width <= 0 || button.Height <= 0)
                return;

            // Render the whole button off-screen and blit it once; painting
            // the face, border and arrow straight to the window shows each step.
            using (Bitmap buffer = new Bitmap(button.Width, button.Height))
            {
                using (Graphics graphics = Graphics.FromImage(buffer))
                    PaintButton(graphics, new Rectangle(0, 0, button.Width, button.Height));

                using (Graphics graphics = Graphics.FromHwnd(Handle))
                    graphics.DrawImageUnscaled(buffer, button.Left, button.Top);
            }
        }

        private Rectangle FieldRect()
        {
            int width = Math.Max(12, Height - 2);
            Rectangle client = ClientRectangle;
            // Overlap the button's left border by a pixel; the button repaints
            // that edge, and the field no longer leaves a strip of the native
            // background between the two halves of the control.
            return new Rectangle(client.Left + 1, client.Top + 1,
                                 Math.Max(0, client.Width - width + 1),
                                 Math.Max(0, client.Height - 2));
        }

        private Rectangle ButtonRect()
        {
            int width = Math.Max(12, Height - 2);
            Rectangle client = ClientRectangle;
            return new Rectangle(client.Right - width, client.Top,
                                 width, client.Height);
        }

        private void PaintButton(Graphics graphics)
        {
            PaintButton(graphics, ButtonRect());
        }

        private void PaintButton(Graphics graphics, Rectangle button)
        {
            UiPalette p = UiTheme.Current;

            using (SolidBrush face = new SolidBrush(Enabled ? p.SurfaceAlt : p.Canvas))
                graphics.FillRectangle(face, button);

            using (Pen border = new Pen(p.Divider))
                graphics.DrawRectangle(border, button.Left, button.Top,
                                       Math.Max(1, button.Width - 1),
                                       Math.Max(1, button.Height - 1));

            int cx = button.Left + button.Width / 2;
            int cy = button.Top + button.Height / 2;
            Point[] arrow =
            {
                new Point(cx - 4, cy - 2),
                new Point(cx + 4, cy - 2),
                new Point(cx, cy + 2)
            };
            using (SolidBrush ink = new SolidBrush(Enabled ? p.Text : p.TextMuted))
                graphics.FillPolygon(ink, arrow);
        }
    }

    /// <summary>
    /// Serial port picker that names the board above its COM port, like the
    /// operator sees it in Device Manager. Items stay the port strings the
    /// serial code already uses - Text is still "COM3" - and the scan result
    /// behind them supplies the advertised name for drawing.
    /// </summary>
    public class McuPortComboBox : ThemeComboBox
    {
        private McuPort[] _ports = new McuPort[0];

        public McuPortComboBox()
        {
            // A port is chosen from the scan, never typed: the connect path
            // passes Text straight to SerialPort, so a typo there would open
            // nothing and look like a dead board.
            DropDownStyle = ComboBoxStyle.DropDownList;
            DrawMode = System.Windows.Forms.DrawMode.OwnerDrawFixed;
            ItemHeight = 40;
            DropDownWidth = 360;
            IntegralHeight = false;
        }

        /// <summary>The scan result behind the current items.</summary>
        public McuPort[] Ports
        {
            get { return _ports; }
            set
            {
                _ports = value ?? new McuPort[0];
                Invalidate();
            }
        }

        protected override bool PaintsField
        {
            get { return true; }
        }

        protected override void PaintField(Graphics graphics, Rectangle bounds)
        {
            UiPalette p = UiTheme.Current;
            using (SolidBrush back = new SolidBrush(Enabled ? p.SurfaceAlt : p.Canvas))
                graphics.FillRectangle(back, bounds);

            string portName = SelectedItem as string;
            if (string.IsNullOrEmpty(portName))
                portName = Text;
            McuPort port = Find(portName);
            if (port == null)
            {
                // The design surface and a scan with no friendly name still
                // need the port itself, never a blank control.
                TextRenderer.DrawText(graphics, portName ?? string.Empty, Font,
                    Inset(bounds, 8, 4), Enabled ? p.Text : p.TextMuted, LineFlags());
                return;
            }

            DrawPort(graphics, bounds, port, p, false);
        }

        protected override void OnDrawItem(DrawItemEventArgs e)
        {
            if (e.Index < 0 || e.Index >= Items.Count)
                return;

            UiPalette p = UiTheme.Current;
            bool selected = (e.State & DrawItemState.Selected) != 0;
            using (SolidBrush back = new SolidBrush(
                       selected ? p.Selection : (Enabled ? p.SurfaceAlt : p.Canvas)))
                e.Graphics.FillRectangle(back, e.Bounds);

            McuPort port = Find(Items[e.Index] as string);
            if (port != null)
                DrawPort(e.Graphics, e.Bounds, port, p, selected);
        }

        private McuPort Find(string portName)
        {
            if (string.IsNullOrEmpty(portName))
                return null;

            for (int i = 0; i < _ports.Length; i++)
            {
                if (_ports[i] != null &&
                    string.Equals(_ports[i].Port, portName, StringComparison.OrdinalIgnoreCase))
                    return _ports[i];
            }
            return null;
        }

        private void DrawPort(Graphics graphics, Rectangle bounds, McuPort port,
                              UiPalette p, bool selected)
        {
            Color nameColor = selected ? p.SelectionText : p.Text;
            Color portColor = selected ? p.SelectionText : p.TextMuted;

            // A generic USB bridge may publish no model name. Drawing its port on
            // both lines would look like a duplicate, so it gets one line.
            if (string.IsNullOrEmpty(port.Description) ||
                string.Equals(port.ModelName, port.Port, StringComparison.OrdinalIgnoreCase))
            {
                TextRenderer.DrawText(graphics, port.Port, Font, Inset(bounds, 8, 4),
                                      nameColor, LineFlags());
                return;
            }

            int line = Math.Max(16, bounds.Height / 2);
            Rectangle nameRect = new Rectangle(bounds.Left + 8, bounds.Top + 3,
                                               Math.Max(0, bounds.Width - 12), line - 2);
            Rectangle portRect = new Rectangle(bounds.Left + 8, bounds.Top + line,
                                               Math.Max(0, bounds.Width - 12),
                                               Math.Max(0, bounds.Height - line - 3));

            TextRenderer.DrawText(graphics, port.ModelName, Font,
                nameRect, nameColor, LineFlags());
            using (Font detail = new Font(Font.FontFamily, Math.Max(7F, Font.Size - 1.5F)))
                TextRenderer.DrawText(graphics, port.Port, detail, portRect,
                                      portColor, LineFlags());
        }

        private static Rectangle Inset(Rectangle bounds, int x, int y)
        {
            return new Rectangle(bounds.Left + x, bounds.Top + y,
                                 Math.Max(0, bounds.Width - x * 2),
                                 Math.Max(0, bounds.Height - y * 2));
        }

        private static TextFormatFlags LineFlags()
        {
            return TextFormatFlags.Left | TextFormatFlags.SingleLine |
                   TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix |
                   TextFormatFlags.VerticalCenter;
        }
    }
}

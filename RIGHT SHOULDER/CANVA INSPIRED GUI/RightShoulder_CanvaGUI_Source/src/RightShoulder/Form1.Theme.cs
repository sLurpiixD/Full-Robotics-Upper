using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;

namespace robotics_control
{
    /// <summary>
    /// Applies the compact OS colour set to the designer controls and keeps the
    /// custom surfaces (3D view, body values, skeleton settings) on the same
    /// palette. Layout lives in Form1.Designer.cs; this file only styles and
    /// handles the few runtime behaviours that cannot be expressed there.
    /// </summary>
    public partial class Form1
    {
        private static readonly Dictionary<string, Font> SharedFonts =
            new Dictionary<string, Font>();

        private static Color Bone { get { return UiTheme.Current.Text; } }
        private static Color Muted { get { return UiTheme.Current.TextMuted; } }
        private static Color Amber { get { return UiTheme.Current.Warning; } }
        private static Color Mint { get { return UiTheme.Current.Success; } }
        private static Color Cyan { get { return UiTheme.Current.Info; } }
        private static Color Coral { get { return UiTheme.Current.Danger; } }

        private static Font GetFont(string family, float size, FontStyle style)
        {
            string key = family + "|" + size + "|" + style;
            Font font;
            if (!SharedFonts.TryGetValue(key, out font))
            {
                font = new Font(family, size, style);
                SharedFonts[key] = font;
            }
            return font;
        }

        internal static Font Display(float size)
        {
            return GetFont(SystemFonts.MessageBoxFont.FontFamily.Name, size, FontStyle.Bold);
        }

        internal static Font Body(float size)
        {
            return GetFont(SystemFonts.MessageBoxFont.FontFamily.Name, size, FontStyle.Regular);
        }

        internal static Font BodySemi(float size)
        {
            return GetFont(SystemFonts.MessageBoxFont.FontFamily.Name, size, FontStyle.Bold);
        }

        internal static Font Telemetry(float size)
        {
            return GetFont("Consolas", size, FontStyle.Regular);
        }

        private bool _themeHooked;
        private bool _themeUpdatePending;
        private Panel _jointActionCard;
        private bool _inspoHooked;
        private TableLayoutPanel _shoulderTablesHost;
        private Label _shoulderHeaderLabel;
        private DataGridView _dgvShoulderAngles;
        private Label _bodyValuesHeaderLabel;
        private DataGridView _dgvBodyValues;
        private Label _shoulderRefLabel;
        private bool _shoulderTablesReady;

        private void ApplyTheme()
        {
            if (!_themeHooked)
            {
                UiTheme.Changed += UiThemeChanged;
                _themeHooked = true;
            }

            UiPalette p = UiTheme.Current;

            SuspendLayout();
            BackColor = p.Canvas;
            ForeColor = p.Text;
            Font = SystemFonts.MessageBoxFont;
            DoubleBuffered = true;
            StartPosition = FormStartPosition.Manual;
            Text = _profile.WindowTitle;

            StylePages(p);
            StyleStandardControls(p);
            StyleDataGrid(p);
            // A DataGridView resolves each row's style when the row is created, so a
            // runtime palette change has to rewrite the row styles as well: setting
            // DefaultCellStyle alone leaves every existing row on the old theme until
            // the grid is rebuilt by a relaunch.
            ApplyScopeToServoGrid();
            StyleMathParameterGrid(p);
            StyleMcuGrid(p);
            StyleFpsBadge(lblCameraFps, p);
            StyleFpsBadge(lblKinectFps, p);
            StyleStatusRail(p);
            StyleHeader(p);
            StyleButtons(p);
            if (imageBox2 != null)
            {
                imageBox2.FunctionalMode = Emgu.CV.UI.ImageBox.FunctionalModeOption.Minimum;
                imageBox2.BackColor = p.Canvas;
                UiPaint.EnableDoubleBuffer(imageBox2);
            }
            if (imageBoxConfig != null)
            {
                imageBoxConfig.BackColor = p.Canvas;
                UiPaint.EnableDoubleBuffer(imageBoxConfig);
            }
            ApplyPaletteToRuntimeControls();
            LayoutKinectColumns();
            ApplyWindowChrome();

            ResumeLayout(true);
            if (tabControl1 != null)
            {
                tabControl1.Invalidate();
                tabControl1.Update();
            }
            Invalidate(true);

        }

        private void StyleHeader(UiPalette p)
        {
            EnsureInspoShell();

            _appHeader.BackColor = p.Chrome;
            headerTitle.BackColor = Color.Transparent;
            headerTitle.ForeColor = p.Text;
            headerTitle.Text = "KINECT MOVEMENT INTERFACE";
            headerSubtitle.BackColor = Color.Transparent;
            headerSubtitle.ForeColor = p.TextMuted;
            _headerProfile.BackColor = Color.Transparent;
            _headerProfile.ForeColor = p.Text;
            _headerSensor.BackColor = Color.Transparent;
            _headerSensor.ForeColor = p.Info;
            if (_headerMcu != null)
            {
                _headerMcu.BackColor = Color.Transparent;
                _headerMcu.ForeColor = p.TextMuted;
                _headerMcu.Font = Body(9f);
            }
            headerTitle.Font = Display(22f);
            headerSubtitle.Font = Body(9f);
            _headerProfile.Font = BodySemi(9.5f);
            _headerSensor.Font = Telemetry(8.5f);
            SyncActionButtonsForTab();
        }

        private void EnsureInspoShell()
        {
            if (_inspoHooked)
                return;
            _inspoHooked = true;

            _appHeader.Paint += delegate(object sender, PaintEventArgs e)
            {
                UiPalette pal = UiTheme.Current;
                Rectangle rect = _appHeader.ClientRectangle;
                if (rect.Width > 0 && rect.Height > 0)
                {
                    using (LinearGradientBrush brush = new LinearGradientBrush(
                        rect, pal.Chrome, pal.SurfaceAlt, LinearGradientMode.Horizontal))
                        e.Graphics.FillRectangle(brush, rect);
                }
            };

            if (tabControl1 != null)
            {
                tabControl1.SelectedIndexChanged += delegate
                {
                    SyncActionButtonsForTab();
                };
            }
            _appHeader.Resize += delegate
            {
                SyncActionButtonsForTab();
            };
            if (_jointActionCard != null)
            {
                _jointActionCard.Resize += delegate
                {
                    SyncActionButtonsForTab();
                };
            }
        }

        private void SyncActionButtonsForTab()
        {
            if (tabControl1 == null || btnMcuConnect == null || btnFreeze == null || btnShot == null)
                return;

            bool isJoint = tabControl1.SelectedTab == tabPage1 && _jointActionCard != null;
            Control targetParent = isJoint ? (Control)_jointActionCard : _appHeader;
            Button[] actions = new[] { btnMcuConnect, btnFreeze, btnShot };

            targetParent.SuspendLayout();
            try
            {
                foreach (Button btn in actions)
                {
                    if (btn.Parent != targetParent)
                    {
                        if (btn.Parent != null)
                            btn.Parent.Controls.Remove(btn);
                        targetParent.Controls.Add(btn);
                    }
                    btn.Anchor = AnchorStyles.Top | AnchorStyles.Left;
                }

                if (isJoint)
                {
                    int w = Math.Max(160, _jointActionCard.ClientSize.Width - 48);
                    int x = (_jointActionCard.ClientSize.Width - w) / 2;
                    int startY = Math.Max(28, (_jointActionCard.ClientSize.Height - 176) / 2);
                    for (int i = 0; i < actions.Length; i++)
                    {
                        actions[i].SetBounds(x, startY + i * 60, w, 46);
                        actions[i].Font = BodySemi(10.5f);
                    }
                }
                else
                {
                    int startX = Math.Max(480, _appHeader.ClientSize.Width - 850);
                    for (int i = 0; i < actions.Length; i++)
                    {
                        actions[i].SetBounds(startX + i * 150, 24, 136, 42);
                        actions[i].Font = BodySemi(9.5f);
                        actions[i].BringToFront();
                    }
                }
            }
            finally
            {
                targetParent.ResumeLayout(true);
                targetParent.Invalidate(true);
            }
        }

        /// <summary>FPS badge over the camera feed; solid so it stays legible on video.</summary>
        private static void StyleFpsBadge(Label label, UiPalette p)
        {
            if (label == null)
                return;
            label.BackColor = p.Surface;
            label.ForeColor = p.Text;
            label.Font = Telemetry(8.5f);
        }

        private void StylePages(UiPalette p)
        {
            tabControl1.BackColor = p.Chrome;
            tabControl1.ForeColor = p.Text;
            tabControl1.Font = BodySemi(9.5f);
            tabControl1.DrawMode = TabDrawMode.OwnerDrawFixed;
            tabControl1.SizeMode = TabSizeMode.Fixed;
            tabControl1.DrawItem -= TabControlDrawItem;
            tabControl1.DrawItem += TabControlDrawItem;
            tabControl1.Paint -= TabPageStripPaint;
            tabControl1.Paint += TabPageStripPaint;
            UiPaint.EnableDoubleBuffer(tabControl1);

            // Drop the native tab-strip theme and composite the control. Both
            // the system erase and the native background show as a white pulse
            // on tab switches and focus changes; compositing presents one
            // finished frame instead.
            WindowsCompat.ClearWindowTheme(tabControl1.Handle);
            WindowsCompat.EnableComposited(tabControl1.Handle);
            tabControl1.Invalidate();

            foreach (TabPage page in tabControl1.TabPages)
            {
                page.BackColor = p.Canvas;
                page.ForeColor = p.Text;
                page.UseVisualStyleBackColor = false;
                page.AutoScroll = false;
                UiPaint.EnableDoubleBuffer(page);
            }
            if (_jointActionCard != null)
            {
                _jointActionCard.BackColor = p.Surface;
                _jointActionCard.ForeColor = p.Text;
            }
        }

        private void StyleStandardControls(UiPalette p)
        {
            ApplyStandardColors(Controls, p);
        }

        private void ApplyStandardColors(Control.ControlCollection controls, UiPalette p)
        {
            foreach (Control control in controls)
            {
                TabPage page = control as TabPage;
                GroupBox group = control as GroupBox;
                Panel panel = control as Panel;
                TableLayoutPanel table = control as TableLayoutPanel;
                Label label = control as Label;
                CheckBox check = control as CheckBox;
                ComboBox combo = control as ComboBox;
                ListBox list = control as ListBox;
                TextBox text = control as TextBox;
                RichTextBox rich = control as RichTextBox;
                NumericUpDown number = control as NumericUpDown;
                Button button = control as Button;

                if (page != null)
                {
                    page.BackColor = p.Canvas;
                    page.ForeColor = p.Text;
                }
                else if (group != null)
                {
                    group.BackColor = p.Surface;
                    group.ForeColor = p.TextMuted;
                    group.Font = BodySemi(9f);
                }
                else if (table != null || panel != null)
                {
                    control.BackColor = p.Canvas;
                    control.ForeColor = p.Text;
                }
                else if (label != null)
                {
                    // Transparent labels ask the parent to repaint on every
                    // text change, which is the main source of label flicker.
                    // Paint the surface they sit on; the header and the status
                    // rail restore their own chrome below.
                    label.BackColor = ParentSurface(label, p.Canvas);
                    label.ForeColor = p.Text;
                }
                else if (check != null)
                {
                    // FlatStyle.System hands the caption to the OS theme, which
                    // ignores ForeColor and leaves black text on the dark
                    // surface. Standard style keeps the native glyph and paints
                    // the caption with the palette colour.
                    check.BackColor = ParentSurface(check, p.Surface);
                    check.ForeColor = p.Text;
                    check.FlatStyle = FlatStyle.Standard;
                }
                else if (combo != null)
                {
                    StyleComboBox(combo, p);
                }
                else if (rich != null)
                {
                    rich.BackColor = p.SurfaceAlt;
                    rich.ForeColor = p.Text;
                }
                else if (list != null)
                {
                    list.BackColor = p.SurfaceAlt;
                    list.ForeColor = p.Text;
                    list.BorderStyle = BorderStyle.FixedSingle;
                }
                else if (text != null)
                {
                    text.BackColor = p.SurfaceAlt;
                    text.ForeColor = p.Text;
                    text.BorderStyle = BorderStyle.FixedSingle;
                }
                else if (number != null)
                {
                    number.BackColor = p.SurfaceAlt;
                    number.ForeColor = p.Text;
                }
                else if (button != null)
                {
                    StyleFlatButton(button, p);
                }

                if (control.Controls.Count > 0)
                    ApplyStandardColors(control.Controls, p);
            }
        }

        /// <summary>
        /// ComboBox is painted by WinForms only in its flat style. The default
        /// standard style is drawn by the OS theme, so its light box survives a
        /// runtime palette switch until the tab is reopened. Flat style makes
        /// the palette colours apply immediately on every tab.
        /// </summary>
        internal static void StyleComboBox(ComboBox combo, UiPalette p)
        {
            if (combo == null || p == null)
                return;
            combo.FlatStyle = FlatStyle.Flat;
            combo.BackColor = p.SurfaceAlt;
            combo.ForeColor = p.Text;
        }

        /// <summary>Keeps a checkbox flush with the surface it sits on.</summary>
        private static Color ParentSurface(Control control, Color fallback)
        {
            Control parent = control == null ? null : control.Parent;
            if (parent == null || parent.BackColor == Color.Transparent)
                return fallback;
            return parent.BackColor;
        }


        /// <summary>
        /// Tab headers are drawn by the OS theme in normal draw mode, which
        /// leaves a light tab band in dark mode. Owner drawing keeps the strip
        /// on the palette. This runs at runtime only; the design surface keeps
        /// the native strip, because the designer does not execute these
        /// handlers and an owner-drawn subclass makes VS blank the surface.
        /// </summary>
        private void TabControlDrawItem(object sender, DrawItemEventArgs e)
        {
            TabControl tabs = sender as TabControl;
            if (tabs == null || e.Index < 0 || e.Index >= tabs.TabCount)
                return;

            if (e.Index == 0)
            {
                // The strip area outside the tabs is OS-painted, so fill it
                // while the first tab is drawn, then paint the tab rects.
                UiPalette palette = UiTheme.Current;
                int height = TabStripHeight(tabs);
                Rectangle first = tabs.GetTabRect(0);
                Rectangle last = tabs.GetTabRect(tabs.TabCount - 1);
                using (SolidBrush fill = new SolidBrush(palette.Chrome))
                {
                    if (first.Left > 0)
                        e.Graphics.FillRectangle(fill, 0, 0, first.Left, height);
                    if (last.Right < tabs.ClientSize.Width)
                        e.Graphics.FillRectangle(fill, last.Right, 0,
                            tabs.ClientSize.Width - last.Right, height);
                }
            }

            DrawTab(e.Graphics, tabs, e.Index);
        }

        private static int TabStripHeight(TabControl tabs)
        {
            int top = tabs.DisplayRectangle.Top;
            if (top > 0)
                return top;
            if (tabs.TabCount > 0)
                return Math.Max(1, tabs.GetTabRect(0).Bottom);
            return Math.Max(1, tabs.ItemSize.Height);
        }

        private void TabPageStripPaint(object sender, PaintEventArgs e)
        {
            TabControl tabs = sender as TabControl;
            if (tabs == null || tabs.TabCount == 0)
                return;

            UiPalette p = UiTheme.Current;
            int height = TabStripHeight(tabs);
            Rectangle strip = new Rectangle(0, 0, tabs.ClientSize.Width, height);

            // Fill only the strip outside the headers. DrawItem owns the
            // headers, so repainting them here would flash the strip and the
            // selected tab on every paint.
            GraphicsState state = e.Graphics.Save();
            e.Graphics.SetClip(strip);
            for (int i = 0; i < tabs.TabCount; i++)
                e.Graphics.ExcludeClip(tabs.GetTabRect(i));
            using (SolidBrush fill = new SolidBrush(p.Chrome))
                e.Graphics.FillRectangle(fill, strip);
            e.Graphics.Restore(state);

            Rectangle page = tabs.DisplayRectangle;
            if (page.Top > 0 && page.Width > 0 && page.Height > 0)
            {
                // Cover the native client with the page colour before the
                // TabPage child paints, so a tab switch never exposes the OS
                // window background.
                using (SolidBrush fill = new SolidBrush(p.Canvas))
                    e.Graphics.FillRectangle(fill, page);
                using (Pen frame = new Pen(p.Divider))
                    e.Graphics.DrawRectangle(frame, page.Left, page.Top - 1,
                                             Math.Max(1, page.Width - 1),
                                             Math.Max(1, page.Height));
            }
        }

        private void DrawTab(Graphics graphics, TabControl tabs, int index)
        {
            UiPalette p = UiTheme.Current;
            bool selected = tabs.SelectedIndex == index;
            Rectangle bounds = tabs.GetTabRect(index);

            Color fillTop = selected ? p.Accent : (index == 2 ? Color.FromArgb(10, 16, 26) : p.Surface);
            Color fillBot = selected ? p.SurfaceAlt : (index == 2 ? Color.FromArgb(14, 24, 38) : p.Chrome);
            using (LinearGradientBrush fill = new LinearGradientBrush(
                bounds, fillTop, fillBot, LinearGradientMode.Vertical))
                graphics.FillRectangle(fill, bounds);

            using (Pen hairline = new Pen(selected ? Color.White : p.Divider, selected ? 2f : 1f))
                graphics.DrawRectangle(hairline, bounds.Left, bounds.Top,
                    Math.Max(1, bounds.Width - 2), Math.Max(1, bounds.Height - 2));

            Rectangle textBounds = new Rectangle(bounds.X + 8, bounds.Y,
                                                 Math.Max(1, bounds.Width - 16),
                                                 bounds.Height);
            TextFormatFlags flags = TextFormatFlags.HorizontalCenter |
                                    TextFormatFlags.VerticalCenter |
                                    TextFormatFlags.EndEllipsis |
                                    TextFormatFlags.NoPrefix;
            TextRenderer.DrawText(graphics, tabs.TabPages[index].Text,
                                  tabs.Font, textBounds,
                                  p.Text, flags);

            if (selected && tabs.Focused)
                ControlPaint.DrawFocusRectangle(graphics, textBounds,
                                                p.Text, p.Canvas);
        }

        /// <summary>
        /// Flat buttons keep the palette in both themes. The system flat style
        /// is drawn by the OS and stays light in dark mode.
        /// </summary>
        internal static void StyleFlatButton(Button button, UiPalette p)
        {
            if (button == null || p == null)
                return;
            button.FlatStyle = FlatStyle.Flat;
            button.UseVisualStyleBackColor = false;
            button.BackColor = p.Surface;
            button.ForeColor = p.Text;
            button.FlatAppearance.BorderColor = p.Divider;
            button.FlatAppearance.BorderSize = 1;
            button.FlatAppearance.MouseOverBackColor = p.SurfaceAlt;
            button.FlatAppearance.MouseDownBackColor = p.SurfaceAlt;
        }

        private void StyleButtons(UiPalette p)
        {
            StylePrimaryButton(btnJointConnect);
            StylePrimaryButton(btnConnect);
            StylePrimaryButton(btnApplyConfig);
            StylePrimaryButton(btnApplyKinect);
            StylePrimaryButton(btnKinectConnect);
            StyleDangerButton(btnEstop);
            StyleFlatButton(btnShot, p);
            btnShot.BackColor = Color.FromArgb(37, 84, 126);
            btnShot.FlatAppearance.BorderColor = p.Divider;
            StyleFlatButton(btnFreeze, p);
            btnFreeze.BackColor = Color.FromArgb(10, 22, 36);
            btnFreeze.FlatAppearance.BorderColor = p.Divider;
            // The one arm button keeps the plain flat surface: Connect MCU, Ready and
            // Pause are the same control, and its text is the state. Giving a face its
            // own fill would mean repainting it on every transition.
            StyleFlatButton(btnMcuConnect, p);
            btnMcuConnect.BackColor = Color.FromArgb(30, 78, 121);
            btnMcuConnect.FlatAppearance.BorderColor = p.Info;
            StyleFlatButton(btnMcuAdd, p);
            StyleFlatButton(btnMcuRemove, p);
            StyleFlatButton(btnMcuUp, p);
            StyleFlatButton(btnMcuDown, p);
            StyleFlatButton(btnMcuReset, p);
        }

        internal static void StylePrimaryButton(Button button)
        {
            StyleFlatButton(button, UiTheme.Current);
        }

        internal static void StyleOutlineButton(Button button)
        {
            StyleFlatButton(button, UiTheme.Current);
        }

        internal static void StyleAccentButton(Button button, Color accent)
        {
            if (button == null)
                return;
            button.FlatStyle = FlatStyle.Flat;
            button.BackColor = accent;
            button.ForeColor = UiTheme.ContrastText(accent);
            button.FlatAppearance.BorderColor = accent;
            button.FlatAppearance.MouseOverBackColor = accent;
            button.FlatAppearance.MouseDownBackColor = accent;
        }

        internal static void StyleDangerButton(Button button)
        {
            if (button == null)
                return;
            UiPalette p = UiTheme.Current;
            button.FlatStyle = FlatStyle.Flat;
            button.BackColor = p.Danger;
            button.ForeColor = UiTheme.ContrastText(p.Danger);
            button.FlatAppearance.BorderColor = p.Danger;
            button.FlatAppearance.MouseOverBackColor = p.Danger;
            button.FlatAppearance.MouseDownBackColor = p.Danger;
        }

        private void StyleDataGrid(UiPalette p)
        {
            dgvServoConfig.BackgroundColor = p.Surface;
            dgvServoConfig.BorderStyle = BorderStyle.FixedSingle;
            dgvServoConfig.GridColor = p.Divider;
            dgvServoConfig.EnableHeadersVisualStyles = false;
            dgvServoConfig.CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal;
            dgvServoConfig.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.None;
            dgvServoConfig.ColumnHeadersHeight = 36;
            dgvServoConfig.RowTemplate.Height = 30;
            dgvServoConfig.AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.None;
            dgvServoConfig.ScrollBars = ScrollBars.Both;
            dgvServoConfig.SelectionMode = DataGridViewSelectionMode.CellSelect;

            dgvServoConfig.ColumnHeadersDefaultCellStyle.BackColor = p.GridHeader;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.ForeColor = p.Text;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.SelectionBackColor = p.GridHeader;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.SelectionForeColor = p.Text;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.Font = BodySemi(9f);
            dgvServoConfig.ColumnHeadersDefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvServoConfig.DefaultCellStyle.BackColor = p.Surface;
            dgvServoConfig.DefaultCellStyle.ForeColor = p.Text;
            dgvServoConfig.DefaultCellStyle.SelectionBackColor = p.Selection;
            dgvServoConfig.DefaultCellStyle.SelectionForeColor = p.SelectionText;
            dgvServoConfig.DefaultCellStyle.Font = Telemetry(9f);
            dgvServoConfig.DefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvServoConfig.AlternatingRowsDefaultCellStyle.BackColor = p.GridAlternate;
            dgvServoConfig.AlternatingRowsDefaultCellStyle.ForeColor = p.Text;
            dgvServoConfig.AlternatingRowsDefaultCellStyle.SelectionBackColor = p.Selection;
            dgvServoConfig.AlternatingRowsDefaultCellStyle.SelectionForeColor = p.SelectionText;

            // Headers and the empty area are painted from these on the next paint,
            // which does not happen by itself after a style assignment.
            dgvServoConfig.Invalidate(true);

            UiPaint.EnableDoubleBuffer(dgvServoConfig);
            FitServoGridColumns();
        }

        private void StyleDataGridColumns()
        {
            FitServoGridColumns();
        }

        /// <summary>Palette for the Additional parameters table.</summary>
        private void StyleMathParameterGrid(UiPalette p)
        {
            if (dgvMathParameters == null)
                return;

            dgvMathParameters.BackgroundColor = p.Surface;
            dgvMathParameters.BorderStyle = BorderStyle.FixedSingle;
            dgvMathParameters.GridColor = p.Divider;
            dgvMathParameters.EnableHeadersVisualStyles = false;
            dgvMathParameters.CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal;
            dgvMathParameters.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.None;
            dgvMathParameters.ColumnHeadersHeight = 34;
            dgvMathParameters.RowTemplate.Height = 26;
            dgvMathParameters.AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.None;
            dgvMathParameters.ScrollBars = ScrollBars.Both;

            dgvMathParameters.ColumnHeadersDefaultCellStyle.BackColor = p.GridHeader;
            dgvMathParameters.ColumnHeadersDefaultCellStyle.ForeColor = p.Text;
            dgvMathParameters.ColumnHeadersDefaultCellStyle.SelectionBackColor = p.GridHeader;
            dgvMathParameters.ColumnHeadersDefaultCellStyle.SelectionForeColor = p.Text;
            dgvMathParameters.ColumnHeadersDefaultCellStyle.Font = BodySemi(9f);
            dgvMathParameters.ColumnHeadersDefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvMathParameters.DefaultCellStyle.BackColor = p.Surface;
            dgvMathParameters.DefaultCellStyle.ForeColor = p.Text;
            dgvMathParameters.DefaultCellStyle.SelectionBackColor = p.Selection;
            dgvMathParameters.DefaultCellStyle.SelectionForeColor = p.SelectionText;
            dgvMathParameters.DefaultCellStyle.Font = Telemetry(9f);
            dgvMathParameters.DefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvMathParameters.AlternatingRowsDefaultCellStyle.BackColor = p.GridAlternate;
            dgvMathParameters.AlternatingRowsDefaultCellStyle.ForeColor = p.Text;
            dgvMathParameters.AlternatingRowsDefaultCellStyle.SelectionBackColor = p.Selection;
            dgvMathParameters.AlternatingRowsDefaultCellStyle.SelectionForeColor = p.SelectionText;
            dgvMathParameters.Invalidate(true);
            UiPaint.EnableDoubleBuffer(dgvMathParameters);
        }

        /// <summary>Palette for the Advanced Microcontrollers table.</summary>
        private void StyleMcuGrid(UiPalette p)
        {
            if (dgvMcus == null)
                return;

            dgvMcus.BackgroundColor = p.Surface;
            dgvMcus.BorderStyle = BorderStyle.FixedSingle;
            dgvMcus.GridColor = p.Divider;
            dgvMcus.EnableHeadersVisualStyles = false;
            dgvMcus.CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal;
            dgvMcus.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.None;
            dgvMcus.ColumnHeadersHeight = 34;
            dgvMcus.RowTemplate.Height = 26;
            dgvMcus.AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.None;
            dgvMcus.ScrollBars = ScrollBars.Both;

            dgvMcus.ColumnHeadersDefaultCellStyle.BackColor = p.GridHeader;
            dgvMcus.ColumnHeadersDefaultCellStyle.ForeColor = p.Text;
            dgvMcus.ColumnHeadersDefaultCellStyle.SelectionBackColor = p.GridHeader;
            dgvMcus.ColumnHeadersDefaultCellStyle.SelectionForeColor = p.Text;
            dgvMcus.ColumnHeadersDefaultCellStyle.Font = BodySemi(9f);
            dgvMcus.ColumnHeadersDefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvMcus.DefaultCellStyle.BackColor = p.Surface;
            dgvMcus.DefaultCellStyle.ForeColor = p.Text;
            dgvMcus.DefaultCellStyle.SelectionBackColor = p.Selection;
            dgvMcus.DefaultCellStyle.SelectionForeColor = p.SelectionText;
            dgvMcus.DefaultCellStyle.Font = Telemetry(9f);
            dgvMcus.DefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvMcus.AlternatingRowsDefaultCellStyle.BackColor = p.GridAlternate;
            dgvMcus.AlternatingRowsDefaultCellStyle.ForeColor = p.Text;
            dgvMcus.AlternatingRowsDefaultCellStyle.SelectionBackColor = p.Selection;
            dgvMcus.AlternatingRowsDefaultCellStyle.SelectionForeColor = p.SelectionText;
            dgvMcus.Invalidate(true);
            UiPaint.EnableDoubleBuffer(dgvMcus);
        }

        private void LayoutJointTab()
        {
            // Layout is declared in Form1.Designer.cs.
        }

        private void StyleStatusRail(UiPalette p)
        {
            _statusRail.BackColor = p.Chrome;
            statusRailTitle.BackColor = p.Chrome;
            statusRailTitle.ForeColor = p.Text;
            statusRailTitle.Font = BodySemi(10f);
            lblCalibrationStatus.BackColor = p.Chrome;
            lblCalibrationStatus.ForeColor = p.Text;
            lblTrackingStatus.BackColor = p.Chrome;
            lblTrackingStatus.ForeColor = p.Text;
            lblReachStatus.BackColor = p.Chrome;
            lblReachStatus.ForeColor = p.Text;
            lblCalibrationStatus.Font = Body(9f);
            lblTrackingStatus.Font = Body(9f);
            lblReachStatus.Font = Body(9f);
        }

        private void SetHeaderSensorStatus(string text, Color color)
        {
            if (_headerSensor == null)
                return;
            _headerSensor.Text = text;
            _headerSensor.ForeColor = color;
        }

        private void ApplyPaletteToRuntimeControls()
        {
            UiPalette p = UiTheme.Current;
            if (vizViewJoint != null) vizViewJoint.SetPalette(p);
            if (skeletonSettingsConfig != null) skeletonSettingsConfig.SetPalette(p);
            if (imageBoxSkeleton != null) imageBoxSkeleton.BackColor = p.Canvas;
            if (groupBoxShoulderReadout != null) groupBoxShoulderReadout.ForeColor = p.TextMuted;
            if (lblShoulderReadout != null)
            {
                lblShoulderReadout.BackColor = p.Canvas;
                lblShoulderReadout.ForeColor = p.Text;
                EnsureShoulderTables();
                StyleShoulderTables(p);
                SyncShoulderTablesFromText();
            }
        }

        private void EnsureShoulderTables()
        {
            if (_shoulderTablesReady || groupBoxShoulderReadout == null || lblShoulderReadout == null)
                return;
            _shoulderTablesReady = true;

            _shoulderTablesHost = new TableLayoutPanel();
            _shoulderTablesHost.Dock = DockStyle.Fill;
            _shoulderTablesHost.ColumnCount = 1;
            _shoulderTablesHost.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
            _shoulderTablesHost.RowCount = 5;
            _shoulderTablesHost.RowStyles.Add(new RowStyle(SizeType.Absolute, 28f));
            _shoulderTablesHost.RowStyles.Add(new RowStyle(SizeType.Absolute, 134f));
            _shoulderTablesHost.RowStyles.Add(new RowStyle(SizeType.Absolute, 28f));
            _shoulderTablesHost.RowStyles.Add(new RowStyle(SizeType.Absolute, 194f));
            _shoulderTablesHost.RowStyles.Add(new RowStyle(SizeType.Percent, 100f));
            _shoulderTablesHost.Padding = new Padding(4, 6, 4, 4);
            _shoulderTablesHost.Visible = false;

            _shoulderHeaderLabel = new Label();
            _shoulderHeaderLabel.Dock = DockStyle.Fill;
            _shoulderHeaderLabel.Text = "RIGHT SHOULDER   ·   CHANNELS 5 / 6 / 7";
            _shoulderHeaderLabel.TextAlign = ContentAlignment.MiddleLeft;

            _dgvShoulderAngles = CreateReadoutGrid();
            _dgvShoulderAngles.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Ch", FillWeight = 14f });
            _dgvShoulderAngles.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Axis", FillWeight = 20f });
            _dgvShoulderAngles.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Joint (°)", FillWeight = 22f });
            _dgvShoulderAngles.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Servo (°)", FillWeight = 22f });
            _dgvShoulderAngles.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "State", FillWeight = 22f });
            _dgvShoulderAngles.Columns[2].DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleRight;
            _dgvShoulderAngles.Columns[3].DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleRight;
            _dgvShoulderAngles.Rows.Add("5", "Pitch", "--", "--", "Waiting");
            _dgvShoulderAngles.Rows.Add("6", "Yaw", "--", "--", "Waiting");
            _dgvShoulderAngles.Rows.Add("7", "Roll", "--", "--", "Waiting");

            _bodyValuesHeaderLabel = new Label();
            _bodyValuesHeaderLabel.Dock = DockStyle.Fill;
            _bodyValuesHeaderLabel.Text = "BODY VALUES (CAMERA SPACE, METRES)";
            _bodyValuesHeaderLabel.TextAlign = ContentAlignment.BottomLeft;
            _bodyValuesHeaderLabel.Padding = new Padding(0, 4, 0, 2);

            _dgvBodyValues = CreateReadoutGrid();
            _dgvBodyValues.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Joint", FillWeight = 34f });
            _dgvBodyValues.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "X (m)", FillWeight = 22f });
            _dgvBodyValues.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Y (m)", FillWeight = 22f });
            _dgvBodyValues.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Z (m)", FillWeight = 22f });
            for (int c = 1; c <= 3; c++)
                _dgvBodyValues.Columns[c].DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleRight;
            string[] bodyJoints = { "SpineShoulder", "SpineMid", "ShoulderR", "ElbowR", "WristR" };
            foreach (string j in bodyJoints)
                _dgvBodyValues.Rows.Add(j, "--", "--", "--");

            _shoulderRefLabel = new Label();
            _shoulderRefLabel.Dock = DockStyle.Top;
            _shoulderRefLabel.Height = 28;
            _shoulderRefLabel.Text = "Reference: default (arms forward) - Calibrate to refine";
            _shoulderRefLabel.TextAlign = ContentAlignment.MiddleLeft;
            _shoulderRefLabel.Padding = new Padding(2, 6, 0, 0);

            _shoulderTablesHost.Controls.Add(_shoulderHeaderLabel, 0, 0);
            _shoulderTablesHost.Controls.Add(_dgvShoulderAngles, 0, 1);
            _shoulderTablesHost.Controls.Add(_bodyValuesHeaderLabel, 0, 2);
            _shoulderTablesHost.Controls.Add(_dgvBodyValues, 0, 3);
            _shoulderTablesHost.Controls.Add(_shoulderRefLabel, 0, 4);

            groupBoxShoulderReadout.Controls.Add(_shoulderTablesHost);
            _shoulderTablesHost.BringToFront();

            lblShoulderReadout.TextChanged += delegate
            {
                SyncShoulderTablesFromText();
            };
        }

        private static DataGridView CreateReadoutGrid()
        {
            DataGridView grid = new DataGridView();
            grid.Dock = DockStyle.Fill;
            grid.AllowUserToAddRows = false;
            grid.AllowUserToDeleteRows = false;
            grid.AllowUserToResizeRows = false;
            grid.ReadOnly = true;
            grid.RowHeadersVisible = false;
            grid.MultiSelect = false;
            grid.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            grid.AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill;
            grid.ScrollBars = ScrollBars.None;
            grid.EnableHeadersVisualStyles = false;
            grid.ColumnHeadersHeightSizeMode = DataGridViewColumnHeadersHeightSizeMode.DisableResizing;
            grid.ColumnHeadersHeight = 30;
            grid.RowTemplate.Height = 30;
            grid.Margin = new Padding(0, 2, 0, 6);
            UiPaint.EnableDoubleBuffer(grid);
            return grid;
        }

        private void StyleShoulderTables(UiPalette p)
        {
            if (!_shoulderTablesReady)
                return;

            _shoulderTablesHost.BackColor = p.Surface;
            _shoulderHeaderLabel.BackColor = p.Surface;
            _shoulderHeaderLabel.ForeColor = p.Info;
            _shoulderHeaderLabel.Font = BodySemi(9.5f);

            _bodyValuesHeaderLabel.BackColor = p.Surface;
            _bodyValuesHeaderLabel.ForeColor = p.Info;
            _bodyValuesHeaderLabel.Font = BodySemi(9f);

            _shoulderRefLabel.BackColor = p.Surface;
            _shoulderRefLabel.ForeColor = p.TextMuted;
            _shoulderRefLabel.Font = Body(9f);

            DataGridView[] grids = new[] { _dgvShoulderAngles, _dgvBodyValues };
            foreach (DataGridView g in grids)
            {
                g.BackgroundColor = p.Canvas;
                g.BorderStyle = BorderStyle.FixedSingle;
                g.GridColor = p.Divider;
                g.CellBorderStyle = DataGridViewCellBorderStyle.Single;
                g.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.Single;
                g.ColumnHeadersDefaultCellStyle.BackColor = p.GridHeader;
                g.ColumnHeadersDefaultCellStyle.ForeColor = p.Text;
                g.ColumnHeadersDefaultCellStyle.SelectionBackColor = p.GridHeader;
                g.ColumnHeadersDefaultCellStyle.SelectionForeColor = p.Text;
                g.ColumnHeadersDefaultCellStyle.Font = BodySemi(9f);
                g.ColumnHeadersDefaultCellStyle.Padding = new Padding(6, 0, 6, 0);
                g.DefaultCellStyle.BackColor = p.Canvas;
                g.DefaultCellStyle.ForeColor = p.Text;
                g.DefaultCellStyle.SelectionBackColor = p.SurfaceAlt;
                g.DefaultCellStyle.SelectionForeColor = p.Text;
                g.DefaultCellStyle.Font = Telemetry(9.5f);
                g.DefaultCellStyle.Padding = new Padding(6, 0, 6, 0);
                g.AlternatingRowsDefaultCellStyle.BackColor = p.GridAlternate;
                g.AlternatingRowsDefaultCellStyle.ForeColor = p.Text;
                g.AlternatingRowsDefaultCellStyle.SelectionBackColor = p.SurfaceAlt;
                g.AlternatingRowsDefaultCellStyle.SelectionForeColor = p.Text;
                g.Invalidate(true);
            }
        }

        private void SyncShoulderTablesFromText()
        {
            if (!_shoulderTablesReady || lblShoulderReadout == null)
                return;

            string raw = lblShoulderReadout.Text ?? string.Empty;
            if (string.IsNullOrWhiteSpace(raw) || raw.StartsWith("Waiting", StringComparison.OrdinalIgnoreCase))
            {
                _shoulderTablesHost.Visible = false;
                lblShoulderReadout.Visible = true;
                return;
            }

            _shoulderTablesHost.Visible = true;
            lblShoulderReadout.Visible = false;

            string[] lines = raw.Split(new[] { "\r\n", "\n" }, StringSplitOptions.None);
            string[] axisNames = { "Pitch", "Yaw", "Roll" };
            string[] bodyNames = { "SpineShoulder", "SpineMid", "ShoulderR", "ElbowR", "WristR" };

            for (int i = 0; i < lines.Length; i++)
            {
                string line = lines[i].Trim();
                if (line.Length == 0)
                    continue;

                if (line.StartsWith("Reference:", StringComparison.OrdinalIgnoreCase))
                {
                    _shoulderRefLabel.Text = line;
                    continue;
                }

                string[] parts = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length >= 3)
                {
                    int axisIdx = Array.IndexOf(axisNames, parts[0]);
                    if (axisIdx >= 0 && axisIdx < _dgvShoulderAngles.Rows.Count)
                    {
                        string jointVal = parts[1];
                        string servoVal = parts[2];
                        string stateText = jointVal == "--" ? "Held" : "Solved";
                        if (i + 1 < lines.Length && lines[i + 1].TrimStart().StartsWith("held", StringComparison.OrdinalIgnoreCase))
                            stateText = lines[i + 1].Trim();
                        DataGridViewRow row = _dgvShoulderAngles.Rows[axisIdx];
                        row.Cells[2].Value = jointVal;
                        row.Cells[3].Value = servoVal;
                        row.Cells[4].Value = stateText;
                        continue;
                    }
                }

                int bodyIdx = Array.IndexOf(bodyNames, parts[0]);
                if (bodyIdx >= 0 && bodyIdx < _dgvBodyValues.Rows.Count)
                {
                    DataGridViewRow row = _dgvBodyValues.Rows[bodyIdx];
                    if (parts.Length >= 4)
                    {
                        row.Cells[1].Value = parts[1];
                        row.Cells[2].Value = parts[2];
                        row.Cells[3].Value = parts[3];
                    }
                    else
                    {
                        row.Cells[1].Value = "--";
                        row.Cells[2].Value = "--";
                        row.Cells[3].Value = "--";
                    }
                }
            }
        }

        private void UiThemeChanged(object sender, EventArgs e)
        {
            if (!IsHandleCreated || IsDisposed || _themeUpdatePending)
                return;

            // Coalesce a burst of theme notifications into one full restyle.
            _themeUpdatePending = true;
            BeginInvoke((Action)delegate
            {
                _themeUpdatePending = false;
                if (IsDisposed)
                    return;
                ApplyTheme();
            });
        }

        private void CenterCameraImage()
        {
            if (imageBox2 == null || groupBoxCamera == null)
                return;

            Rectangle client = groupBoxCamera.ClientRectangle;
            Rectangle area = new Rectangle(client.X + 8, client.Y + 24,
                                           Math.Max(1, client.Width - 16),
                                           Math.Max(1, client.Height - 32));
            Rectangle fit = FitCentered(area.Size, 16f / 9f);
            Rectangle bounds = new Rectangle(area.X + fit.X, area.Y + fit.Y,
                                             fit.Width, fit.Height);
            if (imageBox2.Bounds != bounds)
                imageBox2.Bounds = bounds;
            CenterConnectButton();
            BringInFrontOf(lblCameraFps, imageBox2);
        }

        private void CenterConfigImage()
        {
            if (imageBoxConfig == null || groupBoxKinectLive == null)
                return;

            Rectangle client = groupBoxKinectLive.ClientRectangle;
            Rectangle area = new Rectangle(client.X + 8, client.Y + 24,
                                           Math.Max(1, client.Width - 16),
                                           Math.Max(1, client.Height - 32));
            Rectangle fit = FitCentered(area.Size, 16f / 9f);
            Rectangle bounds = new Rectangle(area.X + fit.X, area.Y + fit.Y,
                                             fit.Width, fit.Height);
            if (imageBoxConfig.Bounds != bounds)
                imageBoxConfig.Bounds = bounds;
            BringInFrontOf(lblKinectFps, imageBoxConfig);
        }

        private void CenterConnectButton()
        {
            if (btnJointConnect == null || imageBox2 == null)
                return;
            Point location = new Point(
                imageBox2.Left + (imageBox2.Width - btnJointConnect.Width) / 2,
                imageBox2.Top + (imageBox2.Height - btnJointConnect.Height) / 2);
            if (btnJointConnect.Location != location)
                btnJointConnect.Location = location;
            BringInFrontOf(btnJointConnect, imageBox2);
        }

        /// <summary>
        /// Keeps a runtime overlay above the camera image without re-indexing the
        /// child list on every resize step. BringToFront forces a layout pass, and
        /// the order only has to be right once.
        /// </summary>
        private static void BringInFrontOf(Control control, Control reference)
        {
            if (control == null || reference == null || control.Parent == null ||
                control.Parent != reference.Parent)
                return;
            if (control.Parent.Controls.GetChildIndex(control) <
                control.Parent.Controls.GetChildIndex(reference))
                return;
            control.BringToFront();
        }

        private bool _kinectColumnsBusy;

        /// <summary>
        /// Shrinks the live/sensor column from 62% down to 50% as the window
        /// narrows, keeping the Kinect Config left column at its 600 px readable
        /// width. Below that the left column scrolls horizontally by design.
        /// </summary>
        private void LayoutKinectColumns()
        {
            if (_kinectColumnsBusy || configTable == null ||
                configTable.ColumnStyles.Count < 2)
                return;

            _kinectColumnsBusy = true;
            try
            {
                int content = Math.Max(320,
                    configTable.ClientSize.Width - configTable.Padding.Horizontal);
                int left = Math.Max(550, (int)Math.Round(content * 0.38f));
                if (left > content / 2)
                    left = content / 2;

                bool leftChanged =
                    configTable.ColumnStyles[0].SizeType != SizeType.Absolute ||
                    (int)configTable.ColumnStyles[0].Width != left;
                bool rightChanged =
                    configTable.ColumnStyles[1].SizeType != SizeType.Percent ||
                    configTable.ColumnStyles[1].Width != 100f;
                if (!leftChanged && !rightChanged)
                    return;

                // Both column styles in one layout pass: each assignment would
                // otherwise re-flow the whole Kinect Config page on its own.
                configTable.SuspendLayout();
                try
                {
                    configTable.ColumnStyles[0].SizeType = SizeType.Absolute;
                    configTable.ColumnStyles[0].Width = left;
                    configTable.ColumnStyles[1].SizeType = SizeType.Percent;
                    configTable.ColumnStyles[1].Width = 100f;
                }
                finally
                {
                    configTable.ResumeLayout(true);
                }
            }
            finally
            {
                _kinectColumnsBusy = false;
            }
        }

        private void ConfigTableResize(object sender, EventArgs e)
        {
            if (!_kinectColumnsBusy)
                LayoutKinectColumns();
        }

        private void CameraResize(object sender, EventArgs e)
        {
            CenterCameraImage();
        }

        private void KinectLiveResize(object sender, EventArgs e)
        {
            CenterConfigImage();
        }

        private static Rectangle FitCentered(Size area, float aspect)
        {
            int width = Math.Max(1, area.Width);
            int height = Math.Max(1, area.Height);
            int fitWidth;
            int fitHeight;
            if (width / (float)height > aspect)
            {
                fitHeight = height;
                fitWidth = (int)Math.Round(height * aspect);
            }
            else
            {
                fitWidth = width;
                fitHeight = (int)Math.Round(width / aspect);
            }
            return new Rectangle((width - fitWidth) / 2, (height - fitHeight) / 2,
                                 fitWidth, fitHeight);
        }

        private void ServoGridResize(object sender, EventArgs e)
        {
            if (_servoGridFitting)
                return;

            // A drag raises this dozens of times a second and each fit measures
            // every cell, so refit only when the width really changed, and at most
            // a few times a second. The drag always ends on a width that differs
            // from the last one fitted, so the final layout still gets its fit.
            int width = dgvServoConfig == null ? -1 : dgvServoConfig.ClientSize.Width;
            int now = Environment.TickCount;
            if (width == _servoGridFitWidth && now - _servoGridFitTick < 400)
                return;

            _servoGridFitWidth = width;
            _servoGridFitTick = now;
            FitServoGridColumns();
        }

        private bool _servoGridFitting;
        private int _servoGridFitWidth = -1;
        private int _servoGridFitTick;

        /// <summary>
        /// Sizes every servo column to its content and header words. Extra width
        /// is shared across the row; when the content no longer fits, the grid
        /// keeps the readable widths and shows its horizontal scrollbar instead
        /// of truncating cell text.
        /// </summary>
        private void FitServoGridColumns()
        {
            if (_servoGridFitting || dgvServoConfig == null ||
                dgvServoConfig.Columns.Count < 20)
                return;

            _servoGridFitting = true;
            try
            {
                DataGridView grid = dgvServoConfig;
                Font headerFont = grid.ColumnHeadersDefaultCellStyle.Font ?? grid.Font;
                Font cellFont = grid.DefaultCellStyle.Font ?? grid.Font;

                int count = grid.Columns.Count;
                int[] widths = new int[count];
                int total = 0;

                for (int i = 0; i < count; i++)
                {
                    DataGridViewColumn column = grid.Columns[i];
                    int minimum = ServoColumnMinimumWidth(i);

                    int header = 0;
                    string headerText = column.HeaderText ?? string.Empty;
                    foreach (string word in headerText.Split(new[] { ' ' },
                                 StringSplitOptions.RemoveEmptyEntries))
                    {
                        header = Math.Max(header,
                            TextRenderer.MeasureText(word, headerFont).Width);
                    }

                    int cells = 0;
                    foreach (DataGridViewRow row in grid.Rows)
                    {
                        string text = Convert.ToString(row.Cells[i].Value) ?? string.Empty;
                        cells = Math.Max(cells,
                            TextRenderer.MeasureText(text, cellFont).Width);
                    }

                    int preferred = Math.Max(minimum,
                                             Math.Max(header + 20, cells + 20));
                    widths[i] = preferred;
                    total += preferred;
                }

                int available = Math.Max(200, grid.ClientSize.Width - 2);
                if (total > 0 && total < available)
                {
                    int extra = available - total;
                    int given = 0;
                    for (int i = 0; i < count; i++)
                    {
                        int add = i == count - 1
                            ? extra - given
                            : extra * widths[i] / total;
                        widths[i] += add;
                        given += add;
                    }
                }

                for (int i = 0; i < count; i++)
                    grid.Columns[i].Width = widths[i];
            }
            finally
            {
                _servoGridFitting = false;
            }
        }

        private static int ServoColumnMinimumWidth(int index)
        {
            switch (index)
            {
                case 0: return 46;
                case 1: return 128;
                case 2: return 52;          // pin
                case 3:
                case 4: return 74;          // min remap / max remap
                case 5:
                case 6: return 74;          // servo min / servo max
                case 7: return 122;         // servo neutral angle
                case 8: return 64;          // speed
                case 9: return 64;          // accel
                case 10: return 58;         // tau
                case 11: return 60;         // dead
                case 12: return 50;         // sat on
                case 13:
                case 14: return 68;         // sat min / max
                case 15: return 110;        // overflow target
                case 16:
                case 17:
                case 18:
                case 19: return 100;        // source/target tail/head
                default: return 100;
            }
        }


        private void ApplyWindowChrome()
        {
            UiPalette p = UiTheme.Current;
            WindowsCompat.ApplyWindowChrome(Handle, UiTheme.IsDark, p.Chrome, p.Divider, p.Text);
        }

        protected override void OnLoad(EventArgs e)
        {
            base.OnLoad(e);
            FitWindowToWorkingArea();
            ApplyTheme();
            CenterCameraImage();
            CenterConfigImage();
        }

        private void FitWindowToWorkingArea()
        {
            Screen screen = Screen.FromControl(this);
            if (screen == null)
                screen = Screen.PrimaryScreen;
            if (screen == null)
                return;

            Rectangle work = screen.WorkingArea;
            if (work.Width <= 0 || work.Height <= 0)
                return;

            // Launch at the designer size and centre it, instead of filling a
            // 4K working area. The window stays freely resizable afterwards.
            const int margin = 8;
            float scale = DeviceDpi / 96f;
            int preferredWidth = (int)Math.Round(1920 * scale);
            int preferredHeight = (int)Math.Round(1040 * scale);
            int width = Math.Max(640, Math.Min(work.Width - margin * 2, preferredWidth));
            int height = Math.Max(480, Math.Min(work.Height - margin * 2, preferredHeight));

            MinimumSize = new Size(Math.Min(1024, width), Math.Min(700, height));
            WindowState = FormWindowState.Normal;
            Bounds = new Rectangle(
                work.Left + (work.Width - width) / 2,
                work.Top + (work.Height - height) / 2,
                width,
                height);
        }

        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            ApplyWindowChrome();
            groupBoxCamera.Resize -= CameraResize;
            groupBoxCamera.Resize += CameraResize;
            groupBoxKinectLive.Resize -= KinectLiveResize;
            groupBoxKinectLive.Resize += KinectLiveResize;
            dgvServoConfig.Resize -= ServoGridResize;
            dgvServoConfig.Resize += ServoGridResize;
            configTable.Resize -= ConfigTableResize;
            configTable.Resize += ConfigTableResize;

            // CenterCameraImage positions the live image, so a designer Dock on
            // that control would fight the assignment on every layout pass.
            imageBox2.Dock = DockStyle.None;

            LayoutKinectColumns();
            CenterCameraImage();
            CenterConfigImage();
        }

        private const int WM_SETTINGCHANGE = 0x001A;

        protected override void WndProc(ref Message m)
        {
            base.WndProc(ref m);
            if (m.Msg == WM_SETTINGCHANGE)
                UiTheme.Refresh();
        }
    }
}

using System;
using System.Drawing;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace head_control
{
    partial class Form1
    {
        private const int HeaderHeight = 72;

        private static readonly Color Ink = Color.FromArgb(11, 20, 23);
        private static readonly Color Header = Color.FromArgb(14, 26, 30);
        private static readonly Color Panel = Color.FromArgb(19, 33, 38);
        private static readonly Color PanelAlt = Color.FromArgb(24, 42, 48);
        private static readonly Color Rule = Color.FromArgb(42, 61, 66);
        private static readonly Color Bone = Color.FromArgb(231, 226, 214);
        private static readonly Color Muted = Color.FromArgb(145, 164, 164);
        private static readonly Color Amber = Color.FromArgb(245, 166, 35);
        private static readonly Color Mint = Color.FromArgb(92, 225, 185);
        private static readonly Color Cyan = Color.FromArgb(86, 200, 232);
        private static readonly Color Coral = Color.FromArgb(255, 107, 90);

        private Panel _appHeader;
        private Label _headerProfile;
        private Label _headerSensor;
        private Panel _statusRail;
        private Panel _benchNotes;
        private CheckBox _manualMode;
        private TextBox _manualPitch;
        private TextBox _manualYaw;
        private Button _manualMove;
        private Button _setStraight;
        private float[] _manualTarget;
        private Panel _tabStripFiller;
        private Panel _bottomEdge;
        private ComboBox _uiRateCombo;
        private ComboBox _ikRateCombo;
        private ComboBox _smoothingCombo;
        private CheckBox _chkReleaseLimits;
        private CheckBox _chkRecordRange;
        private Button _btnSetZero;
        private Button _btnResetRange;

        private static Font Display(float size)
        {
            return new Font("Bahnschrift SemiCondensed", size, FontStyle.Bold, GraphicsUnit.Point);
        }

        private static Font Body(float size)
        {
            return new Font("Segoe UI Variable Text", size, FontStyle.Regular, GraphicsUnit.Point);
        }

        private static Font BodySemi(float size)
        {
            return new Font("Segoe UI Variable Text", size, FontStyle.Bold, GraphicsUnit.Point);
        }

        private static Font Telemetry(float size)
        {
            return new Font("Cascadia Mono", size, FontStyle.Regular, GraphicsUnit.Point);
        }

        private void ApplyTheme()
        {
            SuspendLayout();

            BackColor = Ink;
            ForeColor = Bone;
            Font = Body(9.5f);
            DoubleBuffered = true;
            MinimumSize = new Size(1700, 1000);
            StartPosition = FormStartPosition.CenterScreen;
            Text = "Kinect Motion Lab - " + _profile.WindowTitle;

            BuildHeader();
            StyleTabs();
            StylePages();
            StyleGroupBoxes();
            StyleTelemetry();
            StyleButtons();
            CreateServoDebugControls();
            StyleInputs();
            StyleStatusRail();
            StyleDataGrid();
            StyleMisc();
            LayoutJointTab();
            LayoutServoTab();
            LayoutVisualizationTab();
            ApplyStatusColors();

            Resize -= ThemeResize;
            Resize += ThemeResize;
            Shown -= ThemeShown;
            Shown += ThemeShown;

            ResumeLayout(true);
        }

        private void ThemeShown(object sender, EventArgs e)
        {
            ApplyWindowChrome();
            LayoutAllTabs();
        }

        private void ThemeResize(object sender, EventArgs e)
        {
            if (_appHeader == null)
                return;
            LayoutAllTabs();
        }

        private void LayoutAllTabs()
        {
            LayoutJointTab();
            LayoutServoTab();
            LayoutVisualizationTab();
        }

        private void BuildHeader()
        {
            if (_appHeader != null)
                return;

            _appHeader = new Panel();
            _appHeader.Name = "appHeader";
            _appHeader.BackColor = Header;
            _appHeader.Location = new Point(0, 0);
            _appHeader.Size = new Size(ClientSize.Width, HeaderHeight);
            _appHeader.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            _appHeader.Paint += HeaderPaint;

            Label title = new Label();
            title.AutoSize = true;
            title.BackColor = Color.Transparent;
            title.Font = Display(22f);
            title.ForeColor = Bone;
            title.Location = new Point(30, 8);
            title.Text = "Kinect Motion Lab";

            Label subtitle = new Label();
            subtitle.AutoSize = true;
            subtitle.BackColor = Color.Transparent;
            subtitle.Font = Body(9.5f);
            subtitle.ForeColor = Muted;
            subtitle.Location = new Point(32, 42);
            subtitle.Text = "Live joint tracking and servo control for the Kinect v2 rig.";

            _headerProfile = new Label();
            _headerProfile.AutoSize = false;
            _headerProfile.BackColor = Color.Transparent;
            _headerProfile.Font = BodySemi(10f);
            _headerProfile.ForeColor = Bone;
            _headerProfile.Location = new Point(ClientSize.Width - 490, 16);
            _headerProfile.Size = new Size(450, 22);
            _headerProfile.TextAlign = ContentAlignment.MiddleRight;
            _headerProfile.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            _headerProfile.Text = _profile.WindowTitle;

            _headerSensor = new Label();
            _headerSensor.AutoSize = false;
            _headerSensor.BackColor = Color.Transparent;
            _headerSensor.Font = Telemetry(9f);
            _headerSensor.ForeColor = Muted;
            _headerSensor.Location = new Point(ClientSize.Width - 490, 40);
            _headerSensor.Size = new Size(450, 20);
            _headerSensor.TextAlign = ContentAlignment.MiddleRight;
            _headerSensor.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            _headerSensor.Text = "Kinect v2 / starting";

            _appHeader.Controls.Add(title);
            _appHeader.Controls.Add(subtitle);
            _appHeader.Controls.Add(_headerProfile);
            _appHeader.Controls.Add(_headerSensor);

            Controls.Add(_appHeader);
            _appHeader.BringToFront();

            tabControl1.Location = new Point(0, HeaderHeight);
            tabControl1.Size = new Size(ClientSize.Width, ClientSize.Height - HeaderHeight);
            tabControl1.Anchor = AnchorStyles.Top | AnchorStyles.Bottom |
                                AnchorStyles.Left | AnchorStyles.Right;

            _bottomEdge = new Panel();
            _bottomEdge.Name = "bottomEdge";
            _bottomEdge.BackColor = Ink;
            _bottomEdge.Location = new Point(0, tabControl1.Bottom - 6);
            _bottomEdge.Size = new Size(ClientSize.Width, 6);
            _bottomEdge.Anchor = AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right;
            Controls.Add(_bottomEdge);
            _bottomEdge.BringToFront();
        }

        private void HeaderPaint(object sender, PaintEventArgs e)
        {
            using (SolidBrush accent = new SolidBrush(Amber))
                e.Graphics.FillRectangle(accent, 18, 16, 3, HeaderHeight - 32);

            using (Pen line = new Pen(Rule, 1))
            {
                e.Graphics.DrawLine(line, 0, HeaderHeight - 1, _appHeader.Width, HeaderHeight - 1);
                e.Graphics.DrawLine(line, _appHeader.Width - 520, 18, _appHeader.Width - 520, HeaderHeight - 20);
            }
        }

        private void SetHeaderSensorStatus(string text, Color color)
        {
            if (_headerSensor == null)
                return;
            _headerSensor.Text = text;
            _headerSensor.ForeColor = color;
        }

        private void StyleTabs()
        {
            tabControl1.Appearance = TabAppearance.Normal;
            tabControl1.DrawMode = TabDrawMode.OwnerDrawFixed;
            tabControl1.SizeMode = TabSizeMode.Fixed;
            tabControl1.ItemSize = new Size(190, 44);
            tabControl1.Padding = new Point(0, 0);
            tabControl1.BackColor = Ink;
            tabControl1.Font = BodySemi(10f);
            tabControl1.DrawItem -= TabControlDrawItem;
            tabControl1.DrawItem += TabControlDrawItem;
            tabControl1.HandleCreated -= TabControlHandleCreated;
            tabControl1.HandleCreated += TabControlHandleCreated;
            if (tabControl1.IsHandleCreated)
                TabControlHandleCreated(tabControl1, EventArgs.Empty);

            CreateTabFiller();
        }

        private void CreateTabFiller()
        {
            if (_tabStripFiller != null)
                return;

            int stripX = tabControl1.Left + 4 + tabControl1.ItemSize.Width * tabControl1.TabCount;
            _tabStripFiller = new Panel();
            _tabStripFiller.Name = "tabStripFiller";
            _tabStripFiller.BackColor = Ink;
            _tabStripFiller.Location = new Point(stripX, HeaderHeight);
            _tabStripFiller.Size = new Size(
                Math.Max(1, ClientSize.Width - stripX), tabControl1.ItemSize.Height);
            _tabStripFiller.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            Controls.Add(_tabStripFiller);
            _tabStripFiller.BringToFront();
        }

        private void TabControlHandleCreated(object sender, EventArgs e)
        {
            // Disable the native tab-strip theme so the unused strip area uses
            // the dark BackColor instead of the Windows control grey.
            SetWindowTheme(tabControl1.Handle, string.Empty, string.Empty);
            tabControl1.Invalidate();
        }

        private void TabControlDrawItem(object sender, DrawItemEventArgs e)
        {
            Rectangle bounds = e.Bounds;
            bool selected = (e.State & DrawItemState.Selected) == DrawItemState.Selected;

            using (SolidBrush background = new SolidBrush(selected ? Panel : Header))
                e.Graphics.FillRectangle(background, bounds);

            if (selected)
            {
                using (Pen accent = new Pen(Amber, 2f))
                    e.Graphics.DrawLine(accent, bounds.Left + 14, bounds.Bottom - 2,
                                        bounds.Right - 14, bounds.Bottom - 2);
            }
            else
            {
                using (Pen divider = new Pen(Rule, 1f))
                    e.Graphics.DrawLine(divider, bounds.Right - 1, bounds.Top + 11,
                                        bounds.Right - 1, bounds.Bottom - 11);
            }

            TextRenderer.DrawText(
                e.Graphics,
                tabControl1.TabPages[e.Index].Text,
                tabControl1.Font,
                bounds,
                selected ? Bone : Muted,
                TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter |
                TextFormatFlags.NoPrefix);
        }

        private void StylePages()
        {
            foreach (TabPage page in tabControl1.TabPages)
            {
                page.BackColor = Ink;
                page.ForeColor = Bone;
                page.Padding = new Padding(18);
                page.AutoScroll = false;
            }
        }

        private void StyleGroupBoxes()
        {
            GroupBox[] groups = new GroupBox[]
            {
                groupBoxCamera, groupBoxSerial, groupBoxOutput,
                groupBoxKinectDisplay, groupBoxKinectTracking, groupBoxKinectInfo,
                groupBoxVizInfo
            };

            foreach (GroupBox group in groups)
            {
                group.BackColor = Panel;
                group.ForeColor = Muted;
                group.Font = BodySemi(9.5f);
                group.FlatStyle = FlatStyle.Flat;
                group.Paint -= GroupBoxPaint;
                group.Paint += GroupBoxPaint;
            }

            groupBoxCamera.Text = "Kinect camera and skeleton";
            groupBoxSerial.Text = "Serial connection";
            groupBoxOutput.Text = "Output and conditioning";
            groupBoxKinectDisplay.Text = "Display and processing";
            groupBoxKinectTracking.Text = "Tracking";
            groupBoxKinectInfo.Text = "Sensor information";
            groupBoxVizInfo.Text = "IK model";
        }

        private void GroupBoxPaint(object sender, PaintEventArgs e)
        {
            GroupBox group = (GroupBox)sender;
            using (Pen line = new Pen(Rule, 1f))
                e.Graphics.DrawRectangle(line, 0, 5, group.ClientSize.Width - 1,
                                         group.ClientSize.Height - 6);
        }

        private TextBox posThumbR, posHandTipR, posElbowR;

        private TextBox AddPositionBox(string name, int column, int row)
        {
            TextBox box = new TextBox
            {
                Name = name, Multiline = true, ReadOnly = true,
                Dock = DockStyle.Fill, Margin = posWristR.Margin
            };
            tblPositions.Controls.Add(box, column, row);
            return box;
        }

        private void StyleTelemetry()
        {
            tblPositions.ColumnCount = tblPositions.RowCount = 2;
            tblPositions.ColumnStyles[0].Width = 50f;
            tblPositions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50f));
            tblPositions.RowStyles[0] = new RowStyle(SizeType.Percent, 50f);
            tblPositions.RowStyles.Add(new RowStyle(SizeType.Percent, 50f));
            posThumbR = AddPositionBox("posThumbR", 1, 0);
            posHandTipR = AddPositionBox("posHandTipR", 0, 1);
            posElbowR = AddPositionBox("posElbowR", 1, 1);
            UpdateJointPositions(null);

            TextBox[] readouts = new TextBox[]
            {
                posWristR, posThumbR, posHandTipR, posElbowR,
                angWristR
            };

            foreach (TextBox box in readouts)
            {
                box.BackColor = PanelAlt;
                box.BorderStyle = BorderStyle.FixedSingle;
                box.ForeColor = Bone;
                box.Font = Telemetry(10f);
                box.WordWrap = false;
                box.ShortcutsEnabled = false;
            }

            tblPositions.BackColor = Panel;
            tblAngles.BackColor = Panel;

            labelPositionsTitle.Text = "Joint positions (m)  ·  Kinect camera space";
            labelPositionsTitle.Font = Display(15f);
            labelPositionsTitle.ForeColor = Amber;

            labelAnglesTitle.Text = "Wrist angles (deg)";
            labelAnglesTitle.Font = Display(15f);
            labelAnglesTitle.ForeColor = Mint;

            lblKinectInfo.Font = Telemetry(10f);
            lblKinectInfo.ForeColor = Bone;
            lblKinectInfo.BackColor = Panel;

            lblVizAngles.Font = Telemetry(10f);
            lblVizAngles.ForeColor = Bone;

            lblSerialStatus.Font = Telemetry(9f);
            lblSerialStatus.ForeColor = Muted;
        }

        private void CreateServoDebugControls()
        {
            if (_chkReleaseLimits == null)
            {
                _chkReleaseLimits = new CheckBox();
                _chkReleaseLimits.AutoSize = true;
                _chkReleaseLimits.BackColor = Panel;
                _chkReleaseLimits.ForeColor = Bone;
                _chkReleaseLimits.FlatStyle = FlatStyle.Flat;
                _chkReleaseLimits.Font = Body(9.5f);
                _chkReleaseLimits.Location = new Point(24, 260);
                _chkReleaseLimits.Text = "Release angle limits (debug)";
                _chkReleaseLimits.CheckedChanged += delegate
                {
                    RobotConfig.UseServoLimits = !_chkReleaseLimits.Checked;
                };
                groupBoxKinectDisplay.Controls.Add(_chkReleaseLimits);
            }

            _chkReleaseLimits.Checked = !RobotConfig.UseServoLimits;

            if (_chkRecordRange == null)
            {
                _chkRecordRange = new CheckBox();
                _chkRecordRange.AutoSize = true;
                _chkRecordRange.BackColor = Panel;
                _chkRecordRange.ForeColor = Bone;
                _chkRecordRange.FlatStyle = FlatStyle.Flat;
                _chkRecordRange.Font = Body(9.5f);
                _chkRecordRange.Location = new Point(20, 112);
                _chkRecordRange.Text = "Record IK range";
                _chkRecordRange.CheckedChanged += delegate
                {
                    _recordIkRange = _chkRecordRange.Checked;
                };
                groupBoxOutput.Controls.Add(_chkRecordRange);
            }

            if (_btnResetRange == null)
            {
                _btnResetRange = new Button();
                _btnResetRange.Location = new Point(185, 110);
                _btnResetRange.Size = new Size(150, 30);
                _btnResetRange.Text = "Reset range";
                _btnResetRange.Click += btnResetRange_Click;
                groupBoxOutput.Controls.Add(_btnResetRange);
                StyleOutlineButton(_btnResetRange);
            }

            if (_btnSetZero == null)
            {
                _btnSetZero = new Button();
                _btnSetZero.Location = new Point(370, 110);
                _btnSetZero.Size = new Size(150, 30);
                _btnSetZero.Text = "Set zero from IK";
                _btnSetZero.Click += btnSetZero_Click;
                groupBoxOutput.Controls.Add(_btnSetZero);
                StyleAccentButton(_btnSetZero, Amber);
            }

            lblCalibrationStatus2.Location = new Point(20, 150);
            lblTrackingStatus2.Location = new Point(20, 178);
            lblReachStatus2.Location = new Point(20, 206);
        }

        private Label _neutralHint;

        private void StyleButtons()
        {
            StyleOutlineButton(btnRefreshPorts);
            StyleOutlineButton(btnDisconnect);
            StyleOutlineButton(btnResetKinect);
            StyleOutlineButton(btnResetView);

            StylePrimaryButton(btnConnect);
            StylePrimaryButton(btnApplyConfig);
            StylePrimaryButton(btnApplyKinect);

            StyleAccentButton(btnCalibrate, Mint);
            Button neutral = new Button
            {
                Name = "btnSetNeutral", Text = "Set neutral 90\u00B0",
                Location = new Point(22, 652), Size = new Size(178, 40)
            };
            StyleAccentButton(neutral, Mint);
            neutral.Click += SetNeutral_Click;
            tabPage1.Controls.Add(neutral);
            _neutralHint = new Label
            {
                Text = "Hold your reference pose with elbow, wrist, hand tip and thumb visible.",
                AutoSize = true, Location = new Point(216, 663), Font = Body(10f), ForeColor = Bone
            };
            tabPage1.Controls.Add(_neutralHint);
            StyleDangerButton(btnEstop);
        }

        private static void BaseButton(Button button)
        {
            button.FlatStyle = FlatStyle.Flat;
            button.UseVisualStyleBackColor = false;
            button.Cursor = Cursors.Hand;
            button.Font = BodySemi(9.5f);
            button.FlatAppearance.BorderSize = 1;
        }

        private static void StyleOutlineButton(Button button)
        {
            BaseButton(button);
            button.BackColor = PanelAlt;
            button.ForeColor = Bone;
            button.FlatAppearance.BorderColor = Rule;
            button.FlatAppearance.MouseOverBackColor = Color.FromArgb(31, 53, 59);
            button.FlatAppearance.MouseDownBackColor = Color.FromArgb(36, 63, 70);
        }

        private static void StylePrimaryButton(Button button)
        {
            BaseButton(button);
            button.BackColor = Color.FromArgb(27, 92, 108);
            button.ForeColor = Bone;
            button.FlatAppearance.BorderColor = Cyan;
            button.FlatAppearance.MouseOverBackColor = Color.FromArgb(33, 112, 131);
            button.FlatAppearance.MouseDownBackColor = Color.FromArgb(22, 78, 92);
        }

        private static void StyleAccentButton(Button button, Color accent)
        {
            BaseButton(button);
            button.BackColor = PanelAlt;
            button.ForeColor = accent;
            button.FlatAppearance.BorderColor = accent;
            button.FlatAppearance.MouseOverBackColor = Color.FromArgb(31, 53, 59);
            button.FlatAppearance.MouseDownBackColor = Color.FromArgb(36, 63, 70);
        }

        private static void StyleDangerButton(Button button)
        {
            BaseButton(button);
            button.BackColor = Coral;
            button.ForeColor = Ink;
            button.FlatAppearance.BorderSize = 0;
            button.FlatAppearance.MouseOverBackColor = Color.FromArgb(255, 128, 112);
            button.FlatAppearance.MouseDownBackColor = Color.FromArgb(224, 82, 68);
        }

        private void StyleInputs()
        {
            cmbPort = ReplaceCombo(cmbPort);
            cmbBaud = ReplaceCombo(cmbBaud);
            cmbDisplayScale = ReplaceCombo(cmbDisplayScale);
            cmbBodyMode = ReplaceCombo(cmbBodyMode);

            ComboBox[] combos = new ComboBox[] { cmbPort, cmbBaud, cmbDisplayScale, cmbBodyMode };
            foreach (ComboBox combo in combos)
            {
                combo.BackColor = PanelAlt;
                combo.ForeColor = Bone;
                combo.FlatStyle = FlatStyle.Flat;
                combo.Font = Body(9.5f);
                combo.IntegralHeight = false;
                combo.DropDownStyle = ComboBoxStyle.DropDownList;
                combo.DrawMode = DrawMode.OwnerDrawFixed;
                combo.ItemHeight = 22;
            }

            NumericUpDown[] numbers = new NumericUpDown[] { numUiRate, numIkRate, numSmoothing };
            foreach (NumericUpDown number in numbers)
            {
                number.BackColor = PanelAlt;
                number.ForeColor = Bone;
                number.BorderStyle = BorderStyle.FixedSingle;
                number.Font = Body(9.5f);

                // NumericUpDown hosts an inner edit control. Style that child
                // directly; the native spin buttons ignore dark colors, so hide
                // them and keep keyboard up/down editing.
                if (number.Controls.Count > 0)
                {
                    number.Controls[0].BackColor = PanelAlt;
                    number.Controls[0].ForeColor = Bone;
                    number.Controls[0].Font = Body(9.5f);
                }
                if (number.Controls.Count > 1)
                    number.Controls[1].Visible = false;
            }

            _uiRateCombo = CreateRateCombo(numUiRate, new int[] { 5, 10, 15, 20, 25, 30 }, _uiRateCombo);
            _ikRateCombo = CreateRateCombo(numIkRate, new int[] { 5, 10, 15, 20, 25, 30 }, _ikRateCombo);
            _smoothingCombo = CreateRateCombo(numSmoothing, new int[] { 0, 20, 40, 60, 80 }, _smoothingCombo);
            SyncRateCombos();

            CheckBox[] checks = new CheckBox[] { chkOutput, chkShowCamera, chkSkeletonOverlay };
            foreach (CheckBox check in checks)
            {
                check.BackColor = Panel;
                check.ForeColor = Bone;
                check.FlatStyle = FlatStyle.Flat;
                check.Font = Body(9.5f);
            }

            Label[] labels = new Label[]
            {
                lblCameraHint, lblDisplayScale, lblUiRate, lblIkRate, lblSmoothing,
                lblBodyMode, lblKinectNote, lblVizInstructions, lblVizLegend
            };
            foreach (Label label in labels)
            {
                label.ForeColor = Muted;
                label.BackColor = Color.Transparent;
            }

            lblVizLegend.ForeColor = Bone;
            lblVizLegend.Text =
                "Amber marks the Kinect tracked skeleton.\r\n" +
                "Mint marks the IK solved model.\r\n\r\n" +
                "The solved model follows the live body pose.";
            lblVizInstructions.Text =
                "Drag inside the viewport to orbit. Scroll to zoom. Double-click to reset.";
            lblCameraHint.Text = "Camera scale and skeleton overlay are set in Kinect Config.";
        }

        private ComboBox CreateRateCombo(NumericUpDown host, int[] values, ComboBox existing)
        {
            if (existing != null)
                return existing;

            DarkComboBox combo = new DarkComboBox();
            combo.Bounds = host.Bounds;
            combo.Anchor = host.Anchor;
            combo.Font = Body(9.5f);

            for (int i = 0; i < values.Length; i++)
                combo.Items.Add(values[i].ToString());

            host.Parent.Controls.Add(combo);
            combo.BringToFront();
            host.Visible = false;
            return combo;
        }

        private void SyncRateCombos()
        {
            SelectComboValue(_uiRateCombo, numUiRate == null ? 15 : (int)numUiRate.Value);
            SelectComboValue(_ikRateCombo, numIkRate == null ? 30 : (int)numIkRate.Value);
            SelectComboValue(_smoothingCombo, numSmoothing == null ? 40 : (int)numSmoothing.Value);
        }

        private static void SelectComboValue(ComboBox combo, int value)
        {
            if (combo == null)
                return;

            int index = combo.Items.IndexOf(value.ToString());
            if (index >= 0)
                combo.SelectedIndex = index;
            else if (combo.Items.Count > 0)
                combo.SelectedIndex = 0;
        }

        private static int ReadComboValue(ComboBox combo, int fallback)
        {
            if (combo == null || combo.SelectedIndex < 0)
                return fallback;

            int value;
            return int.TryParse(combo.Text, out value) ? value : fallback;
        }

        private ComboBox ReplaceCombo(ComboBox old)
        {
            if (old == null || old is DarkComboBox)
                return old;

            Control parent = old.Parent;
            if (parent == null)
                return old;

            DarkComboBox replacement = new DarkComboBox();
            replacement.Name = old.Name;
            replacement.Bounds = old.Bounds;
            replacement.Anchor = old.Anchor;
            replacement.TabIndex = old.TabIndex;
            replacement.Enabled = old.Enabled;
            // The old combo may live on a tab that is not selected during theme
            // setup, so its effective Visible value is false. Keep it visible.
            replacement.Visible = true;
            replacement.DropDownWidth = old.DropDownWidth;

            for (int i = 0; i < old.Items.Count; i++)
                replacement.Items.Add(old.Items[i]);
            replacement.SelectedIndex = old.SelectedIndex;

            int childIndex = parent.Controls.GetChildIndex(old);
            parent.Controls.Remove(old);
            old.Dispose();
            parent.Controls.Add(replacement);
            parent.Controls.SetChildIndex(replacement, childIndex);
            replacement.BringToFront();
            return replacement;
        }

        private sealed class DarkComboBox : ComboBox
        {
            private const int WmPaint = 0x000F;

            public DarkComboBox()
            {
                SetStyle(ControlStyles.UserPaint |
                         ControlStyles.AllPaintingInWmPaint |
                         ControlStyles.OptimizedDoubleBuffer, true);
                DropDownStyle = ComboBoxStyle.DropDownList;
                DrawMode = DrawMode.OwnerDrawFixed;
                FlatStyle = FlatStyle.Flat;
                ItemHeight = 22;
            }

            protected override void WndProc(ref Message m)
            {
                base.WndProc(ref m);
                if (m.Msg == WmPaint && IsHandleCreated && Width > 0 && Height > 0)
                {
                    using (Graphics graphics = Graphics.FromHwnd(Handle))
                        PaintClosedBox(graphics);
                }
            }

            protected override void OnDrawItem(DrawItemEventArgs e)
            {
                bool selected = (e.State & DrawItemState.Selected) == DrawItemState.Selected;
                Color background = selected ? Color.FromArgb(31, 62, 70) : PanelAlt;

                using (SolidBrush fill = new SolidBrush(background))
                    e.Graphics.FillRectangle(fill, e.Bounds);

                if (e.Index < 0)
                    return;

                string text = GetItemText(Items[e.Index]);
                Rectangle bounds = new Rectangle(e.Bounds.X + 7, e.Bounds.Y,
                                                 Math.Max(1, e.Bounds.Width - 10), e.Bounds.Height);
                TextRenderer.DrawText(e.Graphics, text, e.Font, bounds, Bone,
                    TextFormatFlags.Left | TextFormatFlags.VerticalCenter |
                    TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
            }

            private void PaintClosedBox(Graphics graphics)
            {
                using (SolidBrush fill = new SolidBrush(PanelAlt))
                    graphics.FillRectangle(fill, ClientRectangle);

                using (Pen border = new Pen(Rule, 1f))
                    graphics.DrawRectangle(border, 0, 0, Width - 1, Height - 1);

                string text = SelectedIndex >= 0 ? GetItemText(SelectedItem) : Text;
                Rectangle textBounds = new Rectangle(7, 0, Math.Max(1, Width - 30), Height);
                TextRenderer.DrawText(graphics, text, Font, textBounds, Bone,
                    TextFormatFlags.Left | TextFormatFlags.VerticalCenter |
                    TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);

                int centerX = Width - 14;
                int centerY = Height / 2;
                Point[] arrow = new Point[]
                {
                    new Point(centerX - 4, centerY - 2),
                    new Point(centerX + 4, centerY - 2),
                    new Point(centerX, centerY + 3)
                };
                using (SolidBrush arrowBrush = new SolidBrush(Muted))
                    graphics.FillPolygon(arrowBrush, arrow);
            }
        }

        private void StyleStatusRail()
        {
            if (_statusRail == null)
            {
                _statusRail = new Panel();
                _statusRail.Name = "statusRail";
                _statusRail.BackColor = Panel;
                _statusRail.Location = new Point(982, 760);
                _statusRail.Size = new Size(880, 114);
                _statusRail.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
                _statusRail.Paint += StatusRailPaint;
                tabPage1.Controls.Add(_statusRail);
                _statusRail.BringToFront();

                Label title = new Label();
                title.AutoSize = true;
                title.BackColor = Color.Transparent;
                title.Font = Display(12f);
                title.ForeColor = Muted;
                title.Location = new Point(18, 10);
                title.Text = "System state";
                _statusRail.Controls.Add(title);

                ReparentStatus(lblCalibrationStatus, 18, 36);
                ReparentStatus(lblTrackingStatus, 18, 58);
                ReparentStatus(lblReachStatus, 18, 80);
            }

            Label[] labels = new Label[]
            {
                lblCalibrationStatus, lblTrackingStatus, lblReachStatus,
                lblCalibrationStatus2, lblTrackingStatus2, lblReachStatus2,
                lblSerialStatus
            };
            foreach (Label label in labels)
            {
                label.AutoSize = false;
                label.Font = Telemetry(9f);
                if (label.Parent == groupBoxOutput || label == lblSerialStatus)
                    label.Size = new Size(500, 20);
                else if (label.Parent == _statusRail)
                    label.Size = new Size(840, 20);
            }
        }

        private void ReparentStatus(Label label, int x, int y)
        {
            label.Parent = _statusRail;
            label.Location = new Point(x, y);
            label.Size = new Size(840, 20);
            label.AutoSize = false;
        }

        private void StatusRailPaint(object sender, PaintEventArgs e)
        {
            using (Pen line = new Pen(Rule, 1f))
                e.Graphics.DrawLine(line, 0, 0, _statusRail.Width, 0);
        }

        private void StyleDataGrid()
        {
            dgvServoConfig.BackgroundColor = Ink;
            dgvServoConfig.BorderStyle = BorderStyle.None;
            dgvServoConfig.GridColor = Rule;
            dgvServoConfig.EnableHeadersVisualStyles = false;
            dgvServoConfig.CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal;
            dgvServoConfig.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.None;
            dgvServoConfig.ColumnHeadersHeight = 36;
            dgvServoConfig.RowTemplate.Height = 30;
            dgvServoConfig.AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill;
            dgvServoConfig.SelectionMode = DataGridViewSelectionMode.CellSelect;

            if (dgvServoConfig.Columns.Count >= 17)
            {
                dgvServoConfig.Columns[0].FillWeight = 50;
                dgvServoConfig.Columns[1].FillWeight = 205;
                dgvServoConfig.Columns[2].FillWeight = 80;
                dgvServoConfig.Columns[3].FillWeight = 42;
                dgvServoConfig.Columns[4].FillWeight = 48;
                dgvServoConfig.Columns[5].FillWeight = 48;
                dgvServoConfig.Columns[6].FillWeight = 68;
                dgvServoConfig.Columns[7].FillWeight = 78;
                dgvServoConfig.Columns[8].FillWeight = 58;
                dgvServoConfig.Columns[9].FillWeight = 70;
                dgvServoConfig.Columns[10].FillWeight = 70;
                dgvServoConfig.Columns[11].FillWeight = 54;
                dgvServoConfig.Columns[12].FillWeight = 78;
                dgvServoConfig.Columns[13].FillWeight = 65;
                dgvServoConfig.Columns[14].FillWeight = 62;
                dgvServoConfig.Columns[15].FillWeight = 62;
                dgvServoConfig.Columns[16].FillWeight = 62;
                dgvServoConfig.Columns[7].ToolTipText =
                    "Servo mechanical angle at the Kinect/IK T-pose";
                dgvServoConfig.Columns[13].ToolTipText =
                    "Fine zero trim after the Tpose layer";
            }

            dgvServoConfig.ColumnHeadersDefaultCellStyle.BackColor = PanelAlt;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.ForeColor = Bone;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.Font = BodySemi(9.5f);
            dgvServoConfig.ColumnHeadersDefaultCellStyle.SelectionBackColor = PanelAlt;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.SelectionForeColor = Bone;
            dgvServoConfig.ColumnHeadersDefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvServoConfig.DefaultCellStyle.BackColor = Panel;
            dgvServoConfig.DefaultCellStyle.ForeColor = Bone;
            dgvServoConfig.DefaultCellStyle.Font = Telemetry(9f);
            dgvServoConfig.DefaultCellStyle.SelectionBackColor = Color.FromArgb(31, 62, 70);
            dgvServoConfig.DefaultCellStyle.SelectionForeColor = Bone;
            dgvServoConfig.DefaultCellStyle.Padding = new Padding(7, 0, 7, 0);

            dgvServoConfig.AlternatingRowsDefaultCellStyle.BackColor = Color.FromArgb(22, 39, 44);
            dgvServoConfig.AlternatingRowsDefaultCellStyle.ForeColor = Bone;
            dgvServoConfig.AlternatingRowsDefaultCellStyle.SelectionBackColor = Color.FromArgb(31, 62, 70);
            dgvServoConfig.AlternatingRowsDefaultCellStyle.SelectionForeColor = Bone;
        }

        private void StyleMisc()
        {
            if (imageBox2 != null)
            {
                imageBox2.BackColor = Ink;
            }

            foreach (Control control in tabPage1.Controls)
            {
                if (control is PictureBox && control.Name == "pictureBox1")
                    control.Visible = false;
            }
        }

        private void LayoutJointTab()
        {
            groupBoxCamera.Location = new Point(20, 20);
            groupBoxCamera.Size = new Size(920, 600);
            imageBox2.Location = new Point(12, 30);
            imageBox2.Size = new Size(896, 504);
            imageBox2.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            lblCameraHint.Location = new Point(22, 620);

            int pageWidth = Math.Max(1200, tabControl1.ClientSize.Width - 8);
            int left = groupBoxCamera.Right + 42;
            int tableWidth = Math.Max(540, pageWidth - left - 22);

            labelPositionsTitle.Location = new Point(left - 2, 14);
            tblPositions.Location = new Point(left, 48);
            tblPositions.Size = new Size(tableWidth, 328);
            tblPositions.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;

            labelAnglesTitle.Location = new Point(left - 2, 390);
            tblAngles.Location = new Point(left, 424);
            tblAngles.Size = new Size(tableWidth, 328);
            tblAngles.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            SetVisibleRowHeights(tblAngles, 82f);

            if (_statusRail != null)
            {
                _statusRail.Location = new Point(left, 760);
                _statusRail.Size = new Size(tableWidth, 114);
                lblCalibrationStatus.Width = tableWidth - 40;
                lblTrackingStatus.Width = tableWidth - 40;
                lblReachStatus.Width = tableWidth - 40;
            }
        }

        private static void SetVisibleRowHeights(TableLayoutPanel table, float height)
        {
            for (int i = 0; i < table.RowStyles.Count; i++)
            {
                if (table.RowStyles[i].Height > 0f)
                    table.RowStyles[i].Height = height;
            }
        }

        private void LayoutServoTab()
        {
            int pageWidth = Math.Max(1200, tabControl1.ClientSize.Width - 8);
            int pageHeight = Math.Max(700, tabControl1.ClientSize.Height - 48);

            groupBoxSerial.Size = new Size(540, 160);
            groupBoxOutput.Size = new Size(540, 260);

            dgvServoConfig.Location = new Point(590, 20);
            dgvServoConfig.Size = new Size(Math.Max(600, pageWidth - 610), pageHeight - 40);
            dgvServoConfig.Anchor = AnchorStyles.Top | AnchorStyles.Bottom |
                                    AnchorStyles.Left | AnchorStyles.Right;

            if (_benchNotes == null)
                CreateBenchNotes(pageHeight);
            else
                _benchNotes.Size = new Size(540, Math.Max(220, pageHeight - 490));
        }

        private void CreateBenchNotes(int pageHeight)
        {
            _benchNotes = new Panel();
            _benchNotes.Name = "benchNotes";
            _benchNotes.BackColor = Panel;
            _benchNotes.Location = new Point(20, 470);
            _benchNotes.Size = new Size(540, Math.Max(220, pageHeight - 490));
            _benchNotes.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Bottom;
            _benchNotes.Paint += BenchNotesPaint;
            tabPage2.Controls.Add(_benchNotes);

            _manualMode = new CheckBox { Text = "Manual servo calibration", AutoSize = true,
                Location = new Point(18, 12), ForeColor = Bone, Font = BodySemi(10f) };
            _benchNotes.Controls.Add(_manualMode);
            _manualPitch = CreateAngleInput("Pitch (deg)", 18);
            _manualYaw = CreateAngleInput("Yaw (deg)", 160);
            _manualMove = new Button { Text = "Move and hold", Location = new Point(310, 62),
                Size = new Size(195, 32), Enabled = false };
            StyleAccentButton(_manualMove, Mint);
            _benchNotes.Controls.Add(_manualMove);
            _setStraight = new Button { Text = "Use held angles as straight", Location = new Point(18, 108),
                Size = new Size(300, 34), Enabled = false };
            StyleOutlineButton(_setStraight);
            _setStraight.Click += SetStraightFromManual;
            _benchNotes.Controls.Add(_setStraight);
            var savePose = new Button { Text = "Save pose CSV", Location = new Point(326, 108),
                Size = new Size(179, 34) };
            StyleOutlineButton(savePose);
            savePose.Click += SaveWristPose;
            _benchNotes.Controls.Add(savePose);
            _manualMode.CheckedChanged += delegate
            {
                _manualTarget = null;
                _setStraight.Enabled = false;
                chkOutput.Checked = false;
                chkOutput.Enabled = !_manualMode.Checked;
                _manualPitch.Enabled = _manualYaw.Enabled = _manualMove.Enabled = _manualMode.Checked;
            };
            _manualMove.Click += ApplyManualPosition;

            AddBenchNote("Use external servo power and a common ground. Ending manual output starts the controller watchdog.", 158);
        }

        private TextBox CreateAngleInput(string caption, int x)
        {
            _benchNotes.Controls.Add(new Label { Text = caption, AutoSize = true,
                ForeColor = Bone, Font = Body(9f), Location = new Point(x, 44) });
            TextBox box = new TextBox { Location = new Point(x, 69), Width = 115,
                Enabled = false, BackColor = Ink, ForeColor = Bone, Font = Telemetry(10f) };
            _benchNotes.Controls.Add(box);
            return box;
        }
        private void AddBenchNote(string text, int y)
        {
            Label label = new Label();
            label.AutoSize = false;
            label.BackColor = Color.Transparent;
            label.Font = Body(9.5f);
            label.ForeColor = Muted;
            label.Location = new Point(18, y);
            label.Size = new Size(500, 44);
            label.Text = text;
            _benchNotes.Controls.Add(label);
        }

        private void BenchNotesPaint(object sender, PaintEventArgs e)
        {
            using (Pen line = new Pen(Rule, 1f))
                e.Graphics.DrawLine(line, 0, 0, _benchNotes.Width, 0);
        }

        private void LayoutVisualizationTab()
        {
            int pageWidth = Math.Max(1200, tabControl1.ClientSize.Width - 8);
            int pageHeight = Math.Max(700, tabControl1.ClientSize.Height - 48);
            int infoWidth = Math.Max(480, Math.Min(620, pageWidth / 3));
            int infoX = pageWidth - infoWidth - 18;
            int viewportWidth = Math.Max(640, infoX - 28);

            groupBoxVizInfo.Location = new Point(infoX, 12);
            groupBoxVizInfo.Size = new Size(infoWidth, pageHeight - 24);
            groupBoxVizInfo.Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Right;

            lblVizLegend.Size = new Size(infoWidth - 40, 120);
            lblVizInstructions.Size = new Size(infoWidth - 40, 120);
            lblVizAngles.Size = new Size(infoWidth - 40, pageHeight - 390);

            if (vizView != null)
            {
                vizView.Location = new Point(14, 14);
                vizView.Size = new Size(viewportWidth, pageHeight - 28);
                vizView.Anchor = AnchorStyles.Top | AnchorStyles.Bottom |
                                 AnchorStyles.Left | AnchorStyles.Right;
            }
        }

        private void ApplyStatusColors()
        {
            SetCalibrationStatus(lblCalibrationStatus.Text);
            SetTrackingStatus(lblTrackingStatus.Text);
            SetReachStatus(lblReachStatus.Text);
        }

        private void ApplyWindowChrome()
        {
            if (Environment.OSVersion.Platform != PlatformID.Win32NT)
                return;

            int dark = 1;
            // Windows 11 uses attribute 20; Windows 10 1809+ uses 19.
            DwmSetWindowAttribute(Handle, 20, ref dark, sizeof(int));
            DwmSetWindowAttribute(Handle, 19, ref dark, sizeof(int));

            // Windows 11 also allows an explicit caption color. These calls
            // fail harmlessly on older Windows builds.
            int caption = ColorTranslator.ToWin32(Header);
            int border = ColorTranslator.ToWin32(Rule);
            int captionText = ColorTranslator.ToWin32(Bone);
            DwmSetWindowAttribute(Handle, 35, ref caption, sizeof(int));
            DwmSetWindowAttribute(Handle, 34, ref border, sizeof(int));
            DwmSetWindowAttribute(Handle, 36, ref captionText, sizeof(int));
        }

        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            ApplyWindowChrome();
        }

        [DllImport("dwmapi.dll")]
        private static extern int DwmSetWindowAttribute(
            IntPtr hwnd, int attribute, ref int value, int size);

        [DllImport("uxtheme.dll", CharSet = CharSet.Unicode)]
        private static extern int SetWindowTheme(
            IntPtr hwnd, string subAppName, string subIdList);
    }
}

using System;
using System.Drawing;
using System.Windows.Forms;

namespace robotics_control
{
    /// <summary>
    /// Reusable skeleton/depth settings panel. The same SkeletonDisplayConfig
    /// instance is shared by Kinect Config and the 3D tab. Layout lives in
    /// SkeletonSettingsControl.Designer.cs; this file only binds the config.
    /// </summary>
    public sealed partial class SkeletonSettingsControl : UserControl
    {
        private SkeletonDisplayConfig _config;
        private bool _updating;
        private bool _rowsPrepared;

        public SkeletonSettingsControl()
        {
            InitializeComponent();

            chkShowSkeleton.CheckedChanged += ShowSkeletonChanged;
            cmbContentMode.SelectedIndexChanged += ContentModeChanged;
            cmbDepthMode.SelectedIndexChanged += DepthModeChanged;
            cmbPreset.SelectedIndexChanged += PresetChanged;
            btnShowAll.Click += delegate { if (_config != null) _config.SetAllPartsVisible(true); };
            btnHideAll.Click += delegate { if (_config != null) _config.SetAllPartsVisible(false); };
            dgvParts.CellClick += PartCellClick;
        }

        public SkeletonSettingsControl(SkeletonDisplayConfig config) : this()
        {
            Initialize(config);
        }

        public SkeletonDisplayConfig Config
        {
            get { return _config; }
        }

        /// <summary>Raised with the CLI equivalent when the user changes a combo.</summary>
        public event Action<string> CommandIssued;

        public void Initialize(SkeletonDisplayConfig config)
        {
            if (_config != null)
                _config.Changed -= ConfigChanged;

            _config = config;
            if (_config != null)
                _config.Changed += ConfigChanged;

            RefreshFromConfig();
        }

        /// <summary>Selects a preset by index for the CLI; returns false if invalid.</summary>
        public bool SetPresetIndex(int index)
        {
            if (cmbPreset == null || index < 0 || index >= cmbPreset.Items.Count)
                return false;
            cmbPreset.SelectedIndex = index;
            return true;
        }

        /// <summary>Sets a skeleton part visible by grid row (0 = all parts).</summary>
        public bool SetPartVisible(int row, bool visible)
        {
            if (_config == null || row < 0 || row >= dgvParts.Rows.Count)
                return false;

            if (row == 0)
            {
                _config.SetAllPartsVisible(visible);
                return true;
            }

            SkeletonPart part = dgvParts.Rows[row].Tag is SkeletonPart
                ? (SkeletonPart)dgvParts.Rows[row].Tag
                : SkeletonPart.Neck;
            _config.SetPartVisible(part, visible);
            return true;
        }

        public void SetPalette(UiPalette palette)
        {
            if (palette == null)
                return;

            BackColor = palette.Surface;
            ForeColor = palette.Text;
            layout.BackColor = palette.Surface;
            ApplyPalette(layout.Controls, palette);

            dgvParts.BackgroundColor = palette.Surface;
            dgvParts.GridColor = palette.Divider;
            dgvParts.ColumnHeadersDefaultCellStyle.BackColor = palette.SurfaceAlt;
            dgvParts.ColumnHeadersDefaultCellStyle.ForeColor = palette.Text;
            dgvParts.ColumnHeadersDefaultCellStyle.SelectionBackColor = palette.SurfaceAlt;
            dgvParts.ColumnHeadersDefaultCellStyle.SelectionForeColor = palette.Text;
            dgvParts.DefaultCellStyle.BackColor = palette.Surface;
            dgvParts.DefaultCellStyle.ForeColor = palette.Text;
            dgvParts.DefaultCellStyle.SelectionBackColor = palette.Selection;
            dgvParts.DefaultCellStyle.SelectionForeColor = palette.SelectionText;
            dgvParts.AlternatingRowsDefaultCellStyle.BackColor = palette.GridAlternate;
            dgvParts.AlternatingRowsDefaultCellStyle.ForeColor = palette.Text;

            RefreshFromConfig();
        }

        private static void ApplyPalette(Control.ControlCollection controls,
                                         UiPalette palette)
        {
            foreach (Control control in controls)
            {
                if (control is Label)
                {
                    control.BackColor = Color.Transparent;
                    control.ForeColor = palette.TextMuted;
                }
                else if (control is ComboBox)
                {
                    Form1.StyleComboBox((ComboBox)control, palette);
                }
                else if (control is CheckBox)
                {
                    CheckBox check = (CheckBox)control;
                    check.BackColor = palette.Surface;
                    check.ForeColor = palette.Text;
                    check.FlatStyle = FlatStyle.Standard;
                }
                else if (control is Button)
                {
                    Form1.StyleFlatButton((Button)control, palette);
                }
                else if (control is Panel || control is TableLayoutPanel)
                {
                    control.BackColor = palette.Surface;
                }

                if (control.Controls.Count > 0)
                    ApplyPalette(control.Controls, palette);
            }
        }

        private void ShowSkeletonChanged(object sender, EventArgs e)
        {
            if (_updating || _config == null)
                return;
            _config.SetShowSkeleton(chkShowSkeleton.Checked);
        }

        private void ContentModeChanged(object sender, EventArgs e)
        {
            if (_updating || _config == null || cmbContentMode.SelectedIndex < 0)
                return;
            _config.SetContentMode((VizContentMode)cmbContentMode.SelectedIndex);
            RaiseCommand("content " + ContentToken((VizContentMode)cmbContentMode.SelectedIndex));
        }

        private void DepthModeChanged(object sender, EventArgs e)
        {
            if (_updating || _config == null || cmbDepthMode.SelectedIndex < 0)
                return;
            _config.SetDepthMode((DepthColorMode)cmbDepthMode.SelectedIndex);
            RaiseCommand("depth " + DepthToken((DepthColorMode)cmbDepthMode.SelectedIndex));
        }

        private void PresetChanged(object sender, EventArgs e)
        {
            if (_updating || _config == null || cmbPreset.SelectedIndex < 0)
                return;
            _config.SetPreset((SkeletonColorPreset)cmbPreset.SelectedIndex);
            RaiseCommand("preset " + PresetToken((SkeletonColorPreset)cmbPreset.SelectedIndex));
        }

        private void RaiseCommand(string command)
        {
            if (CommandIssued != null)
                CommandIssued(command);
        }

        internal static string ContentToken(VizContentMode mode)
        {
            switch (mode)
            {
                case VizContentMode.Skeleton: return "skeleton";
                case VizContentMode.Depth: return "depth";
                default: return "both";
            }
        }

        internal static string PartTokenFor(SkeletonPart part)
        {
            switch (part)
            {
                case SkeletonPart.LeftShoulder: return "lshoulder";
                case SkeletonPart.RightShoulder: return "rshoulder";
                case SkeletonPart.LeftElbow: return "lelbow";
                case SkeletonPart.RightElbow: return "relbow";
                case SkeletonPart.LeftWrist: return "lwrist";
                case SkeletonPart.RightWrist: return "rwrist";
                default: return "neck";
            }
        }

        internal static string PresetToken(SkeletonColorPreset preset)
        {
            switch (preset)
            {
                case SkeletonColorPreset.Neon: return "neon";
                case SkeletonColorPreset.ColorblindSafe: return "colorblind";
                case SkeletonColorPreset.Pastel: return "pastel";
                case SkeletonColorPreset.Monochrome: return "mono";
                case SkeletonColorPreset.Custom: return "custom";
                default: return "motion";
            }
        }

        internal static string DepthToken(DepthColorMode mode)
        {
            return mode == DepthColorMode.GreenRed ? "greenred" : "gray";
        }

        private void ConfigChanged(object sender, EventArgs e)
        {
            RefreshFromConfig();
        }

        /// <summary>
        /// The designer declares the ALL row and the seven part rows. Tag each part
        /// row with its SkeletonPart and repair the labels from
        /// SkeletonDisplayConfig if the designer order drifted, so a click can never
        /// edit the wrong part. Runs once per control instance.
        /// </summary>
        private void EnsurePartRows()
        {
            if (_rowsPrepared)
                return;
            _rowsPrepared = true;

            SkeletonPart[] parts = SkeletonDisplayConfig.AllParts;
            int expected = parts.Length + 1;

            // The WinForms designer cannot declare DataGridView rows, so the fixed
            // row set is created here on first use: ALL plus one row per part.
            int declared = dgvParts.Rows.Count;
            if (declared == 0)
                dgvParts.Rows.Add(new object[] { "ALL", "ON", "custom" });
            int present = dgvParts.Rows.Count - 1;
            for (int i = present; i < parts.Length; i++)
            {
                dgvParts.Rows.Add(new object[]
                    { SkeletonDisplayConfig.GetPartName(parts[i]), "ON", "#000000" });
            }
            if (declared > 0 && declared != expected)
            {
                Program.LogMessage("Skeleton grid: " + declared + " rows before fill, " +
                    expected + " expected; rebuilt the missing ones");
            }

            dgvParts.Rows[0].Tag = null;
            dgvParts.Rows[0].DefaultCellStyle.Font =
                new Font("Segoe UI", 8.5f, FontStyle.Bold);

            int count = Math.Min(parts.Length, dgvParts.Rows.Count - 1);
            for (int i = 0; i < count; i++)
            {
                DataGridViewRow row = dgvParts.Rows[i + 1];
                string expectedName = SkeletonDisplayConfig.GetPartName(parts[i]);
                string current = Convert.ToString(row.Cells[0].Value);
                if (!string.Equals(current, expectedName, StringComparison.Ordinal))
                {
                    Program.LogMessage("Skeleton grid: row " + (i + 1) + " reads '" +
                        current + "', expected '" + expectedName +
                        "'; using the skeleton config.");
                    row.Cells[0].Value = expectedName;
                }
                row.Tag = parts[i];
            }
        }

        private void RefreshFromConfig()
        {
            if (_config == null)
                return;

            if (InvokeRequired)
            {
                BeginInvoke((Action)RefreshFromConfig);
                return;
            }

            _updating = true;
            try
            {
                EnsurePartRows();

                chkShowSkeleton.Checked = _config.ShowSkeleton;
                cmbContentMode.SelectedIndex = (int)_config.ContentMode;
                cmbDepthMode.SelectedIndex = (int)_config.DepthMode;
                cmbPreset.SelectedIndex = (int)_config.Preset;

                SkeletonPart[] parts = SkeletonDisplayConfig.AllParts;
                Color first = _config.GetPartColor(parts[0]);
                bool allSame = true;
                bool allVisible = _config.ShowSkeleton;

                for (int i = 0; i < parts.Length; i++)
                {
                    if (_config.GetPartColor(parts[i]) != first)
                        allSame = false;
                    if (!_config.IsPartVisible(parts[i]))
                        allVisible = false;
                }

                UiPalette palette = UiTheme.Current;
                SetVisibleCell(dgvParts.Rows[0].Cells[1], allVisible, palette);
                SetColorCell(dgvParts.Rows[0].Cells[2], first, allSame, palette);

                for (int i = 0; i < parts.Length; i++)
                {
                    DataGridViewRow row = dgvParts.Rows[i + 1];
                    Color color = _config.GetPartColor(parts[i]);
                    bool visible = _config.IsPartVisible(parts[i]);
                    SetVisibleCell(row.Cells[1], visible, palette);
                    SetColorCell(row.Cells[2], color, true, palette);
                }
            }
            finally
            {
                _updating = false;
            }
        }

        private static void SetVisibleCell(DataGridViewCell cell, bool visible,
                                           UiPalette palette)
        {
            cell.Value = visible ? "ON" : "OFF";
            cell.Style.ForeColor = visible ? palette.Success : palette.TextMuted;
        }

        private static void SetColorCell(DataGridViewCell cell, Color color, bool exact,
                                         UiPalette palette)
        {
            if (exact)
            {
                cell.Value = Hex(color);
                cell.Style.BackColor = color;
                cell.Style.ForeColor = Luminance(color) > 140 ? Color.Black : Color.White;
            }
            else
            {
                cell.Value = "custom";
                cell.Style.BackColor = palette.SurfaceAlt;
                cell.Style.ForeColor = palette.TextMuted;
            }
        }

        private void PartCellClick(object sender, DataGridViewCellEventArgs e)
        {
            if (_config == null || e.RowIndex < 0)
                return;

            if (e.ColumnIndex == 1)
            {
                if (e.RowIndex == 0)
                {
                    _config.SetAllPartsVisible(!IsAllVisible());
                    RaiseCommand("skeleton 0 visible " + Form1.OnOff(IsAllVisible()));
                }
                else
                {
                    SkeletonPart part = (SkeletonPart)dgvParts.Rows[e.RowIndex].Tag;
                    _config.SetPartVisible(part, !_config.IsPartVisible(part));
                    RaiseCommand("skeleton " + e.RowIndex + " visible " +
                                 Form1.OnOff(_config.IsPartVisible(part)));
                }
                return;
            }

            if (e.ColumnIndex != 2)
                return;

            if (e.RowIndex == 0)
            {
                Color seed = AllSameColor()
                    ? _config.GetPartColor(SkeletonPart.Neck)
                    : UiTheme.Current.Warning;
                using (ColorDialog dialog = new ColorDialog())
                {
                    dialog.Color = seed;
                    dialog.FullOpen = true;
                    if (dialog.ShowDialog(this) == DialogResult.OK)
                    {
                        _config.SetAllPartColors(dialog.Color);
                        RaiseCommand("part all " + Form1.ToHex(dialog.Color));
                    }
                }
                return;
            }

            SkeletonPart part2 = (SkeletonPart)dgvParts.Rows[e.RowIndex].Tag;
            using (ColorDialog dialog = new ColorDialog())
            {
                dialog.Color = _config.GetPartColor(part2);
                dialog.FullOpen = true;
                if (dialog.ShowDialog(this) == DialogResult.OK)
                {
                    _config.SetPartColor(part2, dialog.Color);
                    RaiseCommand("part " + PartTokenFor(part2) + " " +
                                 Form1.ToHex(dialog.Color));
                }
            }
        }

        private bool IsAllVisible()
        {
            SkeletonPart[] parts = SkeletonDisplayConfig.AllParts;
            for (int i = 0; i < parts.Length; i++)
            {
                if (!_config.IsPartVisible(parts[i]))
                    return false;
            }
            return true;
        }

        private bool AllSameColor()
        {
            SkeletonPart[] parts = SkeletonDisplayConfig.AllParts;
            Color first = _config.GetPartColor(parts[0]);
            for (int i = 1; i < parts.Length; i++)
            {
                if (_config.GetPartColor(parts[i]) != first)
                    return false;
            }
            return true;
        }

        private static string Hex(Color color)
        {
            return string.Format("#{0:X2}{1:X2}{2:X2}", color.R, color.G, color.B);
        }

        private static int Luminance(Color color)
        {
            return (color.R * 299 + color.G * 587 + color.B * 114) / 1000;
        }
    }
}

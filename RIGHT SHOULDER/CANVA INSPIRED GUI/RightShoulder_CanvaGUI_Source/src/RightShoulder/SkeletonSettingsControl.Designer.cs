namespace robotics_control
{
    partial class SkeletonSettingsControl
    {
        private System.ComponentModel.IContainer components = null;
        private System.Windows.Forms.TableLayoutPanel layout;
        private System.Windows.Forms.CheckBox chkShowSkeleton;
        private System.Windows.Forms.Label lblView;
        private System.Windows.Forms.Label lblDepth;
        private System.Windows.Forms.Label lblPreset;
        private robotics_control.ThemeComboBox cmbContentMode;
        private robotics_control.ThemeComboBox cmbDepthMode;
        private robotics_control.ThemeComboBox cmbPreset;
        private System.Windows.Forms.DataGridView dgvParts;
        private System.Windows.Forms.FlowLayoutPanel buttonsPanel;
        private System.Windows.Forms.Button btnShowAll;
        private System.Windows.Forms.Button btnHideAll;

        protected override void Dispose(bool disposing)
        {
            if (disposing && components != null)
                components.Dispose();
            base.Dispose(disposing);
        }

        private void InitializeComponent()
        {
            System.Windows.Forms.DataGridViewCellStyle dataGridViewCellStyle1 = new System.Windows.Forms.DataGridViewCellStyle();
            System.Windows.Forms.DataGridViewCellStyle dataGridViewCellStyle2 = new System.Windows.Forms.DataGridViewCellStyle();
            System.Windows.Forms.DataGridViewCellStyle dataGridViewCellStyle3 = new System.Windows.Forms.DataGridViewCellStyle();
            this.PartColumn = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.VisibleColumn = new System.Windows.Forms.DataGridViewButtonColumn();
            this.ColorColumn = new System.Windows.Forms.DataGridViewButtonColumn();
            this.layout = new System.Windows.Forms.TableLayoutPanel();
            this.chkShowSkeleton = new System.Windows.Forms.CheckBox();
            this.lblView = new System.Windows.Forms.Label();
            this.cmbContentMode = new robotics_control.ThemeComboBox();
            this.lblDepth = new System.Windows.Forms.Label();
            this.cmbDepthMode = new robotics_control.ThemeComboBox();
            this.lblPreset = new System.Windows.Forms.Label();
            this.cmbPreset = new robotics_control.ThemeComboBox();
            this.dgvParts = new System.Windows.Forms.DataGridView();
            this.buttonsPanel = new System.Windows.Forms.FlowLayoutPanel();
            this.btnShowAll = new System.Windows.Forms.Button();
            this.btnHideAll = new System.Windows.Forms.Button();
            this.layout.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvParts)).BeginInit();
            this.buttonsPanel.SuspendLayout();
            this.SuspendLayout();
            // 
            // PartColumn
            // 
            this.PartColumn.FillWeight = 34F;
            this.PartColumn.HeaderText = "Part";
            this.PartColumn.Name = "PartColumn";
            this.PartColumn.ReadOnly = true;
            // 
            // VisibleColumn
            // 
            this.VisibleColumn.FillWeight = 16F;
            this.VisibleColumn.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.VisibleColumn.HeaderText = "Visible";
            this.VisibleColumn.Name = "VisibleColumn";
            // 
            // ColorColumn
            // 
            this.ColorColumn.FillWeight = 52F;
            this.ColorColumn.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.ColorColumn.HeaderText = "Color";
            this.ColorColumn.Name = "ColorColumn";
            // 
            // layout
            // 
            this.layout.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.layout.ColumnCount = 2;
            this.layout.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Absolute, 92F));
            this.layout.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.layout.Controls.Add(this.chkShowSkeleton, 0, 0);
            this.layout.Controls.Add(this.lblView, 0, 1);
            this.layout.Controls.Add(this.cmbContentMode, 1, 1);
            this.layout.Controls.Add(this.lblDepth, 0, 2);
            this.layout.Controls.Add(this.cmbDepthMode, 1, 2);
            this.layout.Controls.Add(this.lblPreset, 0, 3);
            this.layout.Controls.Add(this.cmbPreset, 1, 3);
            this.layout.Controls.Add(this.dgvParts, 0, 4);
            this.layout.Controls.Add(this.buttonsPanel, 0, 5);
            this.layout.Dock = System.Windows.Forms.DockStyle.Fill;
            this.layout.Location = new System.Drawing.Point(0, 0);
            this.layout.Name = "layout";
            this.layout.Padding = new System.Windows.Forms.Padding(6);
            this.layout.RowCount = 6;
            this.layout.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 24F));
            this.layout.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 24F));
            this.layout.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 24F));
            this.layout.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 24F));
            this.layout.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.layout.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 28F));
            this.layout.Size = new System.Drawing.Size(460, 300);
            this.layout.TabIndex = 0;
            // 
            // chkShowSkeleton
            // 
            this.chkShowSkeleton.AutoSize = true;
            this.chkShowSkeleton.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.layout.SetColumnSpan(this.chkShowSkeleton, 2);
            this.chkShowSkeleton.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.chkShowSkeleton.Location = new System.Drawing.Point(9, 9);
            this.chkShowSkeleton.Name = "chkShowSkeleton";
            this.chkShowSkeleton.Size = new System.Drawing.Size(96, 17);
            this.chkShowSkeleton.TabIndex = 0;
            this.chkShowSkeleton.Text = "Show skeleton";
            this.chkShowSkeleton.UseVisualStyleBackColor = false;
            // 
            // lblView
            // 
            this.lblView.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblView.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblView.Location = new System.Drawing.Point(9, 30);
            this.lblView.Name = "lblView";
            this.lblView.Size = new System.Drawing.Size(86, 24);
            this.lblView.TabIndex = 1;
            this.lblView.Text = "View";
            this.lblView.TextAlign = System.Drawing.ContentAlignment.MiddleLeft;
            // 
            // cmbContentMode
            // 
            this.cmbContentMode.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbContentMode.Dock = System.Windows.Forms.DockStyle.Fill;
            this.cmbContentMode.DropDownStyle = System.Windows.Forms.ComboBoxStyle.DropDownList;
            this.cmbContentMode.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbContentMode.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbContentMode.Items.AddRange(new object[] {
            "Skeleton only",
            "Depth only",
            "Skeleton + depth"});
            this.cmbContentMode.Location = new System.Drawing.Point(98, 32);
            this.cmbContentMode.Margin = new System.Windows.Forms.Padding(0, 2, 0, 2);
            this.cmbContentMode.Name = "cmbContentMode";
            this.cmbContentMode.Size = new System.Drawing.Size(356, 21);
            this.cmbContentMode.TabIndex = 2;
            // 
            // lblDepth
            // 
            this.lblDepth.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblDepth.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblDepth.Location = new System.Drawing.Point(9, 54);
            this.lblDepth.Name = "lblDepth";
            this.lblDepth.Size = new System.Drawing.Size(86, 24);
            this.lblDepth.TabIndex = 3;
            this.lblDepth.Text = "Depth";
            this.lblDepth.TextAlign = System.Drawing.ContentAlignment.MiddleLeft;
            // 
            // cmbDepthMode
            // 
            this.cmbDepthMode.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbDepthMode.Dock = System.Windows.Forms.DockStyle.Fill;
            this.cmbDepthMode.DropDownStyle = System.Windows.Forms.ComboBoxStyle.DropDownList;
            this.cmbDepthMode.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbDepthMode.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbDepthMode.Items.AddRange(new object[] {
            "Grayscale (B/W)",
            "Green to red"});
            this.cmbDepthMode.Location = new System.Drawing.Point(98, 56);
            this.cmbDepthMode.Margin = new System.Windows.Forms.Padding(0, 2, 0, 2);
            this.cmbDepthMode.Name = "cmbDepthMode";
            this.cmbDepthMode.Size = new System.Drawing.Size(356, 21);
            this.cmbDepthMode.TabIndex = 4;
            // 
            // lblPreset
            // 
            this.lblPreset.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblPreset.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblPreset.Location = new System.Drawing.Point(9, 78);
            this.lblPreset.Name = "lblPreset";
            this.lblPreset.Size = new System.Drawing.Size(86, 24);
            this.lblPreset.TabIndex = 5;
            this.lblPreset.Text = "Preset";
            this.lblPreset.TextAlign = System.Drawing.ContentAlignment.MiddleLeft;
            // 
            // cmbPreset
            // 
            this.cmbPreset.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbPreset.Dock = System.Windows.Forms.DockStyle.Fill;
            this.cmbPreset.DropDownStyle = System.Windows.Forms.ComboBoxStyle.DropDownList;
            this.cmbPreset.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbPreset.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbPreset.Items.AddRange(new object[] {
            "Motion Lab",
            "Neon",
            "Colorblind-safe",
            "Pastel",
            "Monochrome",
            "Custom"});
            this.cmbPreset.Location = new System.Drawing.Point(98, 80);
            this.cmbPreset.Margin = new System.Windows.Forms.Padding(0, 2, 0, 2);
            this.cmbPreset.Name = "cmbPreset";
            this.cmbPreset.Size = new System.Drawing.Size(356, 21);
            this.cmbPreset.TabIndex = 6;
            // 
            // dgvParts
            // 
            this.dgvParts.AllowUserToAddRows = false;
            this.dgvParts.AllowUserToDeleteRows = false;
            this.dgvParts.AllowUserToResizeRows = false;
            dataGridViewCellStyle1.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(39)))), ((int)(((byte)(39)))), ((int)(((byte)(42)))));
            dataGridViewCellStyle1.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.dgvParts.AlternatingRowsDefaultCellStyle = dataGridViewCellStyle1;
            this.dgvParts.AutoSizeColumnsMode = System.Windows.Forms.DataGridViewAutoSizeColumnsMode.Fill;
            this.dgvParts.BackgroundColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            dataGridViewCellStyle2.Alignment = System.Windows.Forms.DataGridViewContentAlignment.MiddleLeft;
            dataGridViewCellStyle2.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            dataGridViewCellStyle2.Font = new System.Drawing.Font("Segoe UI", 9F);
            dataGridViewCellStyle2.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            dataGridViewCellStyle2.SelectionBackColor = System.Drawing.SystemColors.Highlight;
            dataGridViewCellStyle2.SelectionForeColor = System.Drawing.SystemColors.HighlightText;
            dataGridViewCellStyle2.WrapMode = System.Windows.Forms.DataGridViewTriState.True;
            this.dgvParts.ColumnHeadersDefaultCellStyle = dataGridViewCellStyle2;
            this.dgvParts.ColumnHeadersHeight = 22;
            this.dgvParts.Columns.AddRange(new System.Windows.Forms.DataGridViewColumn[] {
            this.PartColumn,
            this.VisibleColumn,
            this.ColorColumn});
            this.layout.SetColumnSpan(this.dgvParts, 2);
            dataGridViewCellStyle3.Alignment = System.Windows.Forms.DataGridViewContentAlignment.MiddleLeft;
            dataGridViewCellStyle3.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            dataGridViewCellStyle3.Font = new System.Drawing.Font("Segoe UI", 9F);
            dataGridViewCellStyle3.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            dataGridViewCellStyle3.SelectionBackColor = System.Drawing.SystemColors.Highlight;
            dataGridViewCellStyle3.SelectionForeColor = System.Drawing.SystemColors.HighlightText;
            dataGridViewCellStyle3.WrapMode = System.Windows.Forms.DataGridViewTriState.False;
            this.dgvParts.DefaultCellStyle = dataGridViewCellStyle3;
            this.dgvParts.Dock = System.Windows.Forms.DockStyle.Fill;
            this.dgvParts.EnableHeadersVisualStyles = false;
            this.dgvParts.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.dgvParts.GridColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.dgvParts.Location = new System.Drawing.Point(6, 104);
            this.dgvParts.Margin = new System.Windows.Forms.Padding(0, 2, 0, 2);
            this.dgvParts.MultiSelect = false;
            this.dgvParts.Name = "dgvParts";
            this.dgvParts.RowHeadersVisible = false;
            this.dgvParts.RowTemplate.Height = 16;
            this.dgvParts.SelectionMode = System.Windows.Forms.DataGridViewSelectionMode.CellSelect;
            this.dgvParts.Size = new System.Drawing.Size(448, 160);
            this.dgvParts.TabIndex = 7;
            // 
            // buttonsPanel
            // 
            this.layout.SetColumnSpan(this.buttonsPanel, 2);
            this.buttonsPanel.Controls.Add(this.btnShowAll);
            this.buttonsPanel.Controls.Add(this.btnHideAll);
            this.buttonsPanel.Dock = System.Windows.Forms.DockStyle.Fill;
            this.buttonsPanel.Location = new System.Drawing.Point(6, 266);
            this.buttonsPanel.Margin = new System.Windows.Forms.Padding(0);
            this.buttonsPanel.Name = "buttonsPanel";
            this.buttonsPanel.Size = new System.Drawing.Size(448, 28);
            this.buttonsPanel.TabIndex = 8;
            this.buttonsPanel.WrapContents = false;
            // 
            // btnShowAll
            // 
            this.btnShowAll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnShowAll.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnShowAll.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnShowAll.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnShowAll.Location = new System.Drawing.Point(3, 3);
            this.btnShowAll.Name = "btnShowAll";
            this.btnShowAll.Size = new System.Drawing.Size(150, 24);
            this.btnShowAll.TabIndex = 0;
            this.btnShowAll.Text = "Show all parts";
            this.btnShowAll.UseVisualStyleBackColor = false;
            // 
            // btnHideAll
            // 
            this.btnHideAll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnHideAll.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnHideAll.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnHideAll.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnHideAll.Location = new System.Drawing.Point(159, 3);
            this.btnHideAll.Name = "btnHideAll";
            this.btnHideAll.Size = new System.Drawing.Size(150, 24);
            this.btnHideAll.TabIndex = 1;
            this.btnHideAll.Text = "Hide all parts";
            this.btnHideAll.UseVisualStyleBackColor = false;
            // 
            // SkeletonSettingsControl
            // 
            this.AutoScaleDimensions = new System.Drawing.SizeF(96F, 96F);
            this.AutoScaleMode = System.Windows.Forms.AutoScaleMode.Dpi;
            this.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.Controls.Add(this.layout);
            this.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.Name = "SkeletonSettingsControl";
            this.Size = new System.Drawing.Size(460, 300);
            this.layout.ResumeLayout(false);
            this.layout.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvParts)).EndInit();
            this.buttonsPanel.ResumeLayout(false);
            this.ResumeLayout(false);

        }

        private System.Windows.Forms.DataGridViewTextBoxColumn PartColumn;
        private System.Windows.Forms.DataGridViewButtonColumn VisibleColumn;
        private System.Windows.Forms.DataGridViewButtonColumn ColorColumn;
    }
}

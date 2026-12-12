namespace head_control
{
    partial class Form1
    {
        private System.ComponentModel.IContainer components = null;

        protected override void Dispose(bool disposing)
        {
            if (disposing && (components != null))
                components.Dispose();
            base.Dispose(disposing);
        }

        #region Windows Form Designer generated code

        private void InitializeComponent()
        {
            this.components = new System.ComponentModel.Container();
            System.Windows.Forms.PictureBox pictureBox1;
            pictureBox1 = new System.Windows.Forms.PictureBox();
            this.tabControl1 = new System.Windows.Forms.TabControl();
            this.tabPage1 = new System.Windows.Forms.TabPage();
            this.groupBoxCamera = new System.Windows.Forms.GroupBox();
            this.imageBox2 = new Emgu.CV.UI.ImageBox();
            this.lblCameraHint = new System.Windows.Forms.Label();
            this.labelPositionsTitle = new System.Windows.Forms.Label();
            this.tblPositions = new System.Windows.Forms.TableLayoutPanel();
            this.posWristR = new System.Windows.Forms.TextBox();
            this.labelAnglesTitle = new System.Windows.Forms.Label();
            this.tblAngles = new System.Windows.Forms.TableLayoutPanel();
            this.angWristR = new System.Windows.Forms.TextBox();
            this.lblCalibrationStatus = new System.Windows.Forms.Label();
            this.lblTrackingStatus = new System.Windows.Forms.Label();
            this.lblReachStatus = new System.Windows.Forms.Label();
            this.tabPage2 = new System.Windows.Forms.TabPage();
            this.groupBoxSerial = new System.Windows.Forms.GroupBox();
            this.lblSerialStatus = new System.Windows.Forms.Label();
            this.btnDisconnect = new System.Windows.Forms.Button();
            this.btnConnect = new System.Windows.Forms.Button();
            this.btnRefreshPorts = new System.Windows.Forms.Button();
            this.cmbBaud = new System.Windows.Forms.ComboBox();
            this.cmbPort = new System.Windows.Forms.ComboBox();
            this.groupBoxOutput = new System.Windows.Forms.GroupBox();
            this.lblReachStatus2 = new System.Windows.Forms.Label();
            this.lblTrackingStatus2 = new System.Windows.Forms.Label();
            this.lblCalibrationStatus2 = new System.Windows.Forms.Label();
            this.btnApplyConfig = new System.Windows.Forms.Button();
            this.btnEstop = new System.Windows.Forms.Button();
            this.btnCalibrate = new System.Windows.Forms.Button();
            this.chkOutput = new System.Windows.Forms.CheckBox();
            this.dgvServoConfig = new System.Windows.Forms.DataGridView();
            this.tabPage3 = new System.Windows.Forms.TabPage();
            this.groupBoxKinectDisplay = new System.Windows.Forms.GroupBox();
            this.lblSmoothing = new System.Windows.Forms.Label();
            this.numSmoothing = new System.Windows.Forms.NumericUpDown();
            this.lblIkRate = new System.Windows.Forms.Label();
            this.numIkRate = new System.Windows.Forms.NumericUpDown();
            this.lblUiRate = new System.Windows.Forms.Label();
            this.numUiRate = new System.Windows.Forms.NumericUpDown();
            this.lblDisplayScale = new System.Windows.Forms.Label();
            this.cmbDisplayScale = new System.Windows.Forms.ComboBox();
            this.chkSkeletonOverlay = new System.Windows.Forms.CheckBox();
            this.chkShowCamera = new System.Windows.Forms.CheckBox();
            this.groupBoxKinectTracking = new System.Windows.Forms.GroupBox();
            this.btnResetKinect = new System.Windows.Forms.Button();
            this.btnApplyKinect = new System.Windows.Forms.Button();
            this.lblBodyMode = new System.Windows.Forms.Label();
            this.cmbBodyMode = new System.Windows.Forms.ComboBox();
            this.groupBoxKinectInfo = new System.Windows.Forms.GroupBox();
            this.lblKinectInfo = new System.Windows.Forms.Label();
            this.lblKinectNote = new System.Windows.Forms.Label();
            this.tabPage4 = new System.Windows.Forms.TabPage();
            this.groupBoxVizInfo = new System.Windows.Forms.GroupBox();
            this.lblVizAngles = new System.Windows.Forms.Label();
            this.btnResetView = new System.Windows.Forms.Button();
            this.lblVizInstructions = new System.Windows.Forms.Label();
            this.lblVizLegend = new System.Windows.Forms.Label();
            this.tabControl1.SuspendLayout();
            this.tabPage1.SuspendLayout();
            this.groupBoxCamera.SuspendLayout();
            this.tblPositions.SuspendLayout();
            this.tblAngles.SuspendLayout();
            this.tabPage2.SuspendLayout();
            this.groupBoxSerial.SuspendLayout();
            this.groupBoxOutput.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvServoConfig)).BeginInit();
            this.tabPage3.SuspendLayout();
            this.groupBoxKinectDisplay.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.numSmoothing)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numIkRate)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numUiRate)).BeginInit();
            this.groupBoxKinectTracking.SuspendLayout();
            this.groupBoxKinectInfo.SuspendLayout();
            this.tabPage4.SuspendLayout();
            this.groupBoxVizInfo.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(pictureBox1)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.imageBox2)).BeginInit();
            this.SuspendLayout();
            // 
            // tabControl1
            // 
            this.tabControl1.Controls.Add(this.tabPage1);
            this.tabControl1.Controls.Add(this.tabPage2);
            this.tabControl1.Controls.Add(this.tabPage3);
            this.tabControl1.Controls.Add(this.tabPage4);
            this.tabControl1.Font = new System.Drawing.Font("Segoe UI", 10F);
            this.tabControl1.ItemSize = new System.Drawing.Size(190, 40);
            this.tabControl1.Location = new System.Drawing.Point(4, 4);
            this.tabControl1.Name = "tabControl1";
            this.tabControl1.SelectedIndex = 0;
            this.tabControl1.Size = new System.Drawing.Size(1892, 992);
            this.tabControl1.TabIndex = 0;
            // 
            // tabPage1
            // 
            this.tabPage1.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(246)))), ((int)(((byte)(247)))), ((int)(((byte)(250)))));
            this.tabPage1.Controls.Add(this.groupBoxCamera);
            this.tabPage1.Controls.Add(this.lblCameraHint);
            this.tabPage1.Controls.Add(this.labelAnglesTitle);
            this.tabPage1.Controls.Add(this.tblAngles);
            this.tabPage1.Controls.Add(this.labelPositionsTitle);
            this.tabPage1.Controls.Add(this.tblPositions);
            this.tabPage1.Controls.Add(this.lblCalibrationStatus);
            this.tabPage1.Controls.Add(this.lblTrackingStatus);
            this.tabPage1.Controls.Add(this.lblReachStatus);
            this.tabPage1.Controls.Add(pictureBox1);
            this.tabPage1.Location = new System.Drawing.Point(4, 44);
            this.tabPage1.Name = "tabPage1";
            this.tabPage1.Padding = new System.Windows.Forms.Padding(4);
            this.tabPage1.Size = new System.Drawing.Size(1884, 948);
            this.tabPage1.TabIndex = 0;
            this.tabPage1.Text = "Joint Tracking";
            // 
            // groupBoxCamera
            // 
            this.groupBoxCamera.Controls.Add(this.imageBox2);
            this.groupBoxCamera.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxCamera.Location = new System.Drawing.Point(12, 12);
            this.groupBoxCamera.Name = "groupBoxCamera";
            this.groupBoxCamera.Size = new System.Drawing.Size(822, 660);
            this.groupBoxCamera.TabIndex = 0;
            this.groupBoxCamera.TabStop = false;
            this.groupBoxCamera.Text = "Kinect Color + Skeleton";
            // 
            // imageBox2
            // 
            this.imageBox2.Anchor = ((System.Windows.Forms.AnchorStyles)((((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Bottom)
            | System.Windows.Forms.AnchorStyles.Left)
            | System.Windows.Forms.AnchorStyles.Right)));
            this.imageBox2.BackColor = System.Drawing.Color.DimGray;
            this.imageBox2.Location = new System.Drawing.Point(12, 28);
            this.imageBox2.Name = "imageBox2";
            this.imageBox2.Size = new System.Drawing.Size(798, 618);
            this.imageBox2.SizeMode = System.Windows.Forms.PictureBoxSizeMode.Zoom;
            this.imageBox2.TabIndex = 0;
            this.imageBox2.TabStop = false;
            // 
            // lblCameraHint
            // 
            this.lblCameraHint.AutoSize = true;
            this.lblCameraHint.Font = new System.Drawing.Font("Segoe UI", 9F, System.Drawing.FontStyle.Italic);
            this.lblCameraHint.ForeColor = System.Drawing.Color.DimGray;
            this.lblCameraHint.Location = new System.Drawing.Point(14, 682);
            this.lblCameraHint.Name = "lblCameraHint";
            this.lblCameraHint.Size = new System.Drawing.Size(560, 20);
            this.lblCameraHint.TabIndex = 1;
            this.lblCameraHint.Text = "Camera scaling and skeleton overlay are controlled on the Kinect Config tab.";
            // 
            // labelPositionsTitle
            // 
            this.labelPositionsTitle.AutoSize = true;
            this.labelPositionsTitle.Font = new System.Drawing.Font("Segoe UI Semibold", 13F);
            this.labelPositionsTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(60)))), ((int)(((byte)(110)))));
            this.labelPositionsTitle.Location = new System.Drawing.Point(852, 14);
            this.labelPositionsTitle.Name = "labelPositionsTitle";
            this.labelPositionsTitle.Size = new System.Drawing.Size(196, 30);
            this.labelPositionsTitle.TabIndex = 2;
            this.labelPositionsTitle.Text = "POSITION (metres)";
            // 
            // tblPositions
            // 
            this.tblPositions.ColumnCount = 1;
            this.tblPositions.BackColor = System.Drawing.Color.Transparent;
            this.tblPositions.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.tblPositions.Controls.Add(this.posWristR, 0, 0);
            this.tblPositions.Location = new System.Drawing.Point(854, 48);
            this.tblPositions.Name = "tblPositions";
            this.tblPositions.RowCount = 1;
            this.tblPositions.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 94F));
            this.tblPositions.Size = new System.Drawing.Size(650, 376);
            this.tblPositions.TabIndex = 3;
            //
            // posWristR
            // 
            this.posWristR.BackColor = System.Drawing.Color.White;
            this.posWristR.BorderStyle = System.Windows.Forms.BorderStyle.FixedSingle;
            this.posWristR.Dock = System.Windows.Forms.DockStyle.Fill;
            this.posWristR.Font = new System.Drawing.Font("Consolas", 10F);
            this.posWristR.Location = new System.Drawing.Point(436, 298);
            this.posWristR.Margin = new System.Windows.Forms.Padding(4);
            this.posWristR.Multiline = true;
            this.posWristR.Name = "posWristR";
            this.posWristR.ReadOnly = true;
            this.posWristR.ScrollBars = System.Windows.Forms.ScrollBars.None;
            this.posWristR.Size = new System.Drawing.Size(210, 86);
            this.posWristR.TabIndex = 6;
            this.posWristR.Text = "Wrist R\r\nX  0.000\r\nY  0.000\r\nZ  0.000";
            // 
            // labelAnglesTitle
            // 
            this.labelAnglesTitle.AutoSize = true;
            this.labelAnglesTitle.Font = new System.Drawing.Font("Segoe UI Semibold", 13F);
            this.labelAnglesTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(90)))), ((int)(((byte)(70)))));
            this.labelAnglesTitle.Location = new System.Drawing.Point(852, 438);
            this.labelAnglesTitle.Name = "labelAnglesTitle";
            this.labelAnglesTitle.Size = new System.Drawing.Size(190, 30);
            this.labelAnglesTitle.TabIndex = 4;
            this.labelAnglesTitle.Text = "ANGLES (degrees)";
            // 
            // tblAngles
            // 
            this.tblAngles.ColumnCount = 1;
            this.tblAngles.BackColor = System.Drawing.Color.Transparent;
            this.tblAngles.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.tblAngles.Controls.Add(this.angWristR, 0, 0);
            this.tblAngles.Location = new System.Drawing.Point(854, 472);
            this.tblAngles.Name = "tblAngles";
            this.tblAngles.RowCount = 1;
            this.tblAngles.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 94F));
            this.tblAngles.Size = new System.Drawing.Size(650, 376);
            this.tblAngles.TabIndex = 5;
            //
            // angWristR
            // 
            this.angWristR.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(252)))), ((int)(((byte)(248)))));
            this.angWristR.BorderStyle = System.Windows.Forms.BorderStyle.FixedSingle;
            this.angWristR.Dock = System.Windows.Forms.DockStyle.Fill;
            this.angWristR.Font = new System.Drawing.Font("Consolas", 10F);
            this.angWristR.Location = new System.Drawing.Point(436, 298);
            this.angWristR.Margin = new System.Windows.Forms.Padding(4);
            this.angWristR.Multiline = true;
            this.angWristR.Name = "angWristR";
            this.angWristR.ReadOnly = true;
            this.angWristR.ScrollBars = System.Windows.Forms.ScrollBars.None;
            this.angWristR.Size = new System.Drawing.Size(210, 86);
            this.angWristR.TabIndex = 6;
            this.angWristR.Text = "Wrist R\r\nP  0\r\nY  0";
            // 
            // lblCalibrationStatus
            // 
            this.lblCalibrationStatus.AutoSize = true;
            this.lblCalibrationStatus.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblCalibrationStatus.ForeColor = System.Drawing.Color.DimGray;
            this.lblCalibrationStatus.Location = new System.Drawing.Point(854, 870);
            this.lblCalibrationStatus.Name = "lblCalibrationStatus";
            this.lblCalibrationStatus.Size = new System.Drawing.Size(112, 21);
            this.lblCalibrationStatus.TabIndex = 6;
            this.lblCalibrationStatus.Text = "Calibration: -";
            // 
            // lblTrackingStatus
            // 
            this.lblTrackingStatus.AutoSize = true;
            this.lblTrackingStatus.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblTrackingStatus.ForeColor = System.Drawing.Color.DimGray;
            this.lblTrackingStatus.Location = new System.Drawing.Point(854, 895);
            this.lblTrackingStatus.Name = "lblTrackingStatus";
            this.lblTrackingStatus.Size = new System.Drawing.Size(96, 21);
            this.lblTrackingStatus.TabIndex = 7;
            this.lblTrackingStatus.Text = "Tracking: -";
            // 
            // lblReachStatus
            // 
            this.lblReachStatus.AutoSize = true;
            this.lblReachStatus.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblReachStatus.ForeColor = System.Drawing.Color.DimGray;
            this.lblReachStatus.Location = new System.Drawing.Point(854, 920);
            this.lblReachStatus.Name = "lblReachStatus";
            this.lblReachStatus.Size = new System.Drawing.Size(72, 21);
            this.lblReachStatus.TabIndex = 8;
            this.lblReachStatus.Text = "Reach: -";
            // 
            // pictureBox1
            // 
            pictureBox1.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            pictureBox1.BorderStyle = System.Windows.Forms.BorderStyle.FixedSingle;
            pictureBox1.Image = global::head_control.Properties.Resources._431818086_861681945763078_4575584682850779740_n1;
            pictureBox1.Location = new System.Drawing.Point(1540, 12);
            pictureBox1.Name = "pictureBox1";
            pictureBox1.Size = new System.Drawing.Size(352, 330);
            pictureBox1.SizeMode = System.Windows.Forms.PictureBoxSizeMode.Zoom;
            pictureBox1.TabIndex = 9;
            pictureBox1.TabStop = false;
            // 
            // tabPage2
            // 
            this.tabPage2.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(246)))), ((int)(((byte)(247)))), ((int)(((byte)(250)))));
            this.tabPage2.Controls.Add(this.dgvServoConfig);
            this.tabPage2.Controls.Add(this.groupBoxOutput);
            this.tabPage2.Controls.Add(this.groupBoxSerial);
            this.tabPage2.Location = new System.Drawing.Point(4, 44);
            this.tabPage2.Name = "tabPage2";
            this.tabPage2.Padding = new System.Windows.Forms.Padding(4);
            this.tabPage2.Size = new System.Drawing.Size(1884, 948);
            this.tabPage2.TabIndex = 1;
            this.tabPage2.Text = "Servo Control";
            // 
            // groupBoxSerial
            // 
            this.groupBoxSerial.Controls.Add(this.lblSerialStatus);
            this.groupBoxSerial.Controls.Add(this.btnDisconnect);
            this.groupBoxSerial.Controls.Add(this.btnConnect);
            this.groupBoxSerial.Controls.Add(this.btnRefreshPorts);
            this.groupBoxSerial.Controls.Add(this.cmbBaud);
            this.groupBoxSerial.Controls.Add(this.cmbPort);
            this.groupBoxSerial.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxSerial.Location = new System.Drawing.Point(20, 20);
            this.groupBoxSerial.Name = "groupBoxSerial";
            this.groupBoxSerial.Size = new System.Drawing.Size(540, 160);
            this.groupBoxSerial.TabIndex = 0;
            this.groupBoxSerial.TabStop = false;
            this.groupBoxSerial.Text = "Serial Connection";
            // 
            // cmbPort
            // 
            this.cmbPort.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbPort.FormattingEnabled = true;
            this.cmbPort.Location = new System.Drawing.Point(20, 32);
            this.cmbPort.Name = "cmbPort";
            this.cmbPort.Size = new System.Drawing.Size(200, 24);
            this.cmbPort.TabIndex = 0;
            // 
            // cmbBaud
            // 
            this.cmbBaud.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbBaud.FormattingEnabled = true;
            this.cmbBaud.Location = new System.Drawing.Point(235, 32);
            this.cmbBaud.Name = "cmbBaud";
            this.cmbBaud.Size = new System.Drawing.Size(120, 24);
            this.cmbBaud.TabIndex = 1;
            // 
            // btnRefreshPorts
            // 
            this.btnRefreshPorts.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnRefreshPorts.Location = new System.Drawing.Point(370, 30);
            this.btnRefreshPorts.Name = "btnRefreshPorts";
            this.btnRefreshPorts.Size = new System.Drawing.Size(150, 28);
            this.btnRefreshPorts.TabIndex = 2;
            this.btnRefreshPorts.Text = "Refresh Ports";
            this.btnRefreshPorts.UseVisualStyleBackColor = true;
            this.btnRefreshPorts.Click += new System.EventHandler(this.btnRefreshPorts_Click);
            // 
            // btnConnect
            // 
            this.btnConnect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnConnect.Location = new System.Drawing.Point(20, 72);
            this.btnConnect.Name = "btnConnect";
            this.btnConnect.Size = new System.Drawing.Size(150, 32);
            this.btnConnect.TabIndex = 3;
            this.btnConnect.Text = "Connect";
            this.btnConnect.UseVisualStyleBackColor = true;
            this.btnConnect.Click += new System.EventHandler(this.btnConnect_Click);
            // 
            // btnDisconnect
            // 
            this.btnDisconnect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnDisconnect.Location = new System.Drawing.Point(185, 72);
            this.btnDisconnect.Name = "btnDisconnect";
            this.btnDisconnect.Size = new System.Drawing.Size(150, 32);
            this.btnDisconnect.TabIndex = 4;
            this.btnDisconnect.Text = "Disconnect";
            this.btnDisconnect.UseVisualStyleBackColor = true;
            this.btnDisconnect.Click += new System.EventHandler(this.btnDisconnect_Click);
            // 
            // lblSerialStatus
            // 
            this.lblSerialStatus.AutoSize = true;
            this.lblSerialStatus.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblSerialStatus.Location = new System.Drawing.Point(20, 122);
            this.lblSerialStatus.Name = "lblSerialStatus";
            this.lblSerialStatus.Size = new System.Drawing.Size(150, 20);
            this.lblSerialStatus.TabIndex = 5;
            this.lblSerialStatus.Text = "Serial: Disconnected";
            // 
            // groupBoxOutput
            // 
            this.groupBoxOutput.Controls.Add(this.lblReachStatus2);
            this.groupBoxOutput.Controls.Add(this.lblTrackingStatus2);
            this.groupBoxOutput.Controls.Add(this.lblCalibrationStatus2);
            this.groupBoxOutput.Controls.Add(this.btnApplyConfig);
            this.groupBoxOutput.Controls.Add(this.btnEstop);
            this.groupBoxOutput.Controls.Add(this.btnCalibrate);
            this.groupBoxOutput.Controls.Add(this.chkOutput);
            this.groupBoxOutput.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxOutput.Location = new System.Drawing.Point(20, 195);
            this.groupBoxOutput.Name = "groupBoxOutput";
            this.groupBoxOutput.Size = new System.Drawing.Size(540, 220);
            this.groupBoxOutput.TabIndex = 1;
            this.groupBoxOutput.TabStop = false;
            this.groupBoxOutput.Text = "Output & Conditioning";
            // 
            // chkOutput
            // 
            this.chkOutput.AutoSize = true;
            this.chkOutput.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.chkOutput.Location = new System.Drawing.Point(20, 30);
            this.chkOutput.Name = "chkOutput";
            this.chkOutput.Size = new System.Drawing.Size(190, 25);
            this.chkOutput.TabIndex = 0;
            this.chkOutput.Text = "Enable angle output";
            this.chkOutput.UseVisualStyleBackColor = true;
            this.chkOutput.CheckedChanged += new System.EventHandler(this.chkOutput_CheckedChanged);
            // 
            // btnCalibrate
            // 
            this.btnCalibrate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnCalibrate.Location = new System.Drawing.Point(20, 70);
            this.btnCalibrate.Name = "btnCalibrate";
            this.btnCalibrate.Size = new System.Drawing.Size(150, 32);
            this.btnCalibrate.TabIndex = 1;
            this.btnCalibrate.Text = "Calibrate";
            this.btnCalibrate.UseVisualStyleBackColor = true;
            this.btnCalibrate.Click += new System.EventHandler(this.btnCalibrate_Click);
            // 
            // btnEstop
            // 
            this.btnEstop.BackColor = System.Drawing.Color.MistyRose;
            this.btnEstop.Font = new System.Drawing.Font("Segoe UI Semibold", 9.5F);
            this.btnEstop.Location = new System.Drawing.Point(185, 70);
            this.btnEstop.Name = "btnEstop";
            this.btnEstop.Size = new System.Drawing.Size(170, 32);
            this.btnEstop.TabIndex = 2;
            this.btnEstop.Text = "E-STOP / Neutral";
            this.btnEstop.UseVisualStyleBackColor = false;
            this.btnEstop.Click += new System.EventHandler(this.btnEstop_Click);
            // 
            // btnApplyConfig
            // 
            this.btnApplyConfig.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnApplyConfig.Location = new System.Drawing.Point(370, 70);
            this.btnApplyConfig.Name = "btnApplyConfig";
            this.btnApplyConfig.Size = new System.Drawing.Size(150, 32);
            this.btnApplyConfig.TabIndex = 3;
            this.btnApplyConfig.Text = "Apply Servo Config";
            this.btnApplyConfig.UseVisualStyleBackColor = true;
            this.btnApplyConfig.Click += new System.EventHandler(this.btnApplyConfig_Click);
            // 
            // lblCalibrationStatus2
            // 
            this.lblCalibrationStatus2.AutoSize = true;
            this.lblCalibrationStatus2.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblCalibrationStatus2.Location = new System.Drawing.Point(20, 120);
            this.lblCalibrationStatus2.Name = "lblCalibrationStatus2";
            this.lblCalibrationStatus2.Size = new System.Drawing.Size(112, 20);
            this.lblCalibrationStatus2.TabIndex = 4;
            this.lblCalibrationStatus2.Text = "Calibration: -";
            // 
            // lblTrackingStatus2
            // 
            this.lblTrackingStatus2.AutoSize = true;
            this.lblTrackingStatus2.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblTrackingStatus2.Location = new System.Drawing.Point(20, 148);
            this.lblTrackingStatus2.Name = "lblTrackingStatus2";
            this.lblTrackingStatus2.Size = new System.Drawing.Size(96, 20);
            this.lblTrackingStatus2.TabIndex = 5;
            this.lblTrackingStatus2.Text = "Tracking: -";
            // 
            // lblReachStatus2
            // 
            this.lblReachStatus2.AutoSize = true;
            this.lblReachStatus2.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblReachStatus2.Location = new System.Drawing.Point(20, 176);
            this.lblReachStatus2.Name = "lblReachStatus2";
            this.lblReachStatus2.Size = new System.Drawing.Size(72, 20);
            this.lblReachStatus2.TabIndex = 6;
            this.lblReachStatus2.Text = "Reach: -";
            // 
            // dgvServoConfig
            // 
            this.dgvServoConfig.AllowUserToAddRows = false;
            this.dgvServoConfig.AllowUserToDeleteRows = false;
            this.dgvServoConfig.BackgroundColor = System.Drawing.Color.White;
            this.dgvServoConfig.ColumnHeadersHeightSizeMode = System.Windows.Forms.DataGridViewColumnHeadersHeightSizeMode.AutoSize;
            this.dgvServoConfig.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.dgvServoConfig.Location = new System.Drawing.Point(590, 20);
            this.dgvServoConfig.Name = "dgvServoConfig";
            this.dgvServoConfig.RowHeadersVisible = false;
            this.dgvServoConfig.Size = new System.Drawing.Size(1290, 700);
            this.dgvServoConfig.TabIndex = 2;
            // 
            // tabPage3
            // 
            this.tabPage3.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(246)))), ((int)(((byte)(247)))), ((int)(((byte)(250)))));
            this.tabPage3.Controls.Add(this.lblKinectNote);
            this.tabPage3.Controls.Add(this.groupBoxKinectInfo);
            this.tabPage3.Controls.Add(this.groupBoxKinectTracking);
            this.tabPage3.Controls.Add(this.groupBoxKinectDisplay);
            this.tabPage3.Location = new System.Drawing.Point(4, 44);
            this.tabPage3.Name = "tabPage3";
            this.tabPage3.Padding = new System.Windows.Forms.Padding(4);
            this.tabPage3.Size = new System.Drawing.Size(1884, 948);
            this.tabPage3.TabIndex = 2;
            this.tabPage3.Text = "Kinect Config";
            // 
            // groupBoxKinectDisplay
            // 
            this.groupBoxKinectDisplay.Controls.Add(this.chkSkeletonOverlay);
            this.groupBoxKinectDisplay.Controls.Add(this.chkShowCamera);
            this.groupBoxKinectDisplay.Controls.Add(this.cmbDisplayScale);
            this.groupBoxKinectDisplay.Controls.Add(this.lblDisplayScale);
            this.groupBoxKinectDisplay.Controls.Add(this.numUiRate);
            this.groupBoxKinectDisplay.Controls.Add(this.lblUiRate);
            this.groupBoxKinectDisplay.Controls.Add(this.numIkRate);
            this.groupBoxKinectDisplay.Controls.Add(this.lblIkRate);
            this.groupBoxKinectDisplay.Controls.Add(this.numSmoothing);
            this.groupBoxKinectDisplay.Controls.Add(this.lblSmoothing);
            this.groupBoxKinectDisplay.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxKinectDisplay.Location = new System.Drawing.Point(20, 20);
            this.groupBoxKinectDisplay.Name = "groupBoxKinectDisplay";
            this.groupBoxKinectDisplay.Size = new System.Drawing.Size(560, 300);
            this.groupBoxKinectDisplay.TabIndex = 0;
            this.groupBoxKinectDisplay.TabStop = false;
            this.groupBoxKinectDisplay.Text = "Display && Processing";
            // 
            // lblDisplayScale
            // 
            this.lblDisplayScale.AutoSize = true;
            this.lblDisplayScale.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblDisplayScale.Location = new System.Drawing.Point(20, 40);
            this.lblDisplayScale.Name = "lblDisplayScale";
            this.lblDisplayScale.Size = new System.Drawing.Size(112, 21);
            this.lblDisplayScale.TabIndex = 0;
            this.lblDisplayScale.Text = "Display scale";
            // 
            // cmbDisplayScale
            // 
            this.cmbDisplayScale.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbDisplayScale.FormattingEnabled = true;
            this.cmbDisplayScale.Location = new System.Drawing.Point(220, 37);
            this.cmbDisplayScale.Name = "cmbDisplayScale";
            this.cmbDisplayScale.Size = new System.Drawing.Size(200, 24);
            this.cmbDisplayScale.TabIndex = 1;
            // 
            // lblUiRate
            // 
            this.lblUiRate.AutoSize = true;
            this.lblUiRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblUiRate.Location = new System.Drawing.Point(20, 80);
            this.lblUiRate.Name = "lblUiRate";
            this.lblUiRate.Size = new System.Drawing.Size(135, 21);
            this.lblUiRate.TabIndex = 2;
            this.lblUiRate.Text = "UI refresh (Hz)";
            // 
            // numUiRate
            // 
            this.numUiRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numUiRate.Location = new System.Drawing.Point(220, 77);
            this.numUiRate.Name = "numUiRate";
            this.numUiRate.Size = new System.Drawing.Size(100, 25);
            this.numUiRate.TabIndex = 3;
            // 
            // lblIkRate
            // 
            this.lblIkRate.AutoSize = true;
            this.lblIkRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblIkRate.Location = new System.Drawing.Point(20, 120);
            this.lblIkRate.Name = "lblIkRate";
            this.lblIkRate.Size = new System.Drawing.Size(140, 21);
            this.lblIkRate.TabIndex = 4;
            this.lblIkRate.Text = "IK solve rate (Hz)";
            // 
            // numIkRate
            // 
            this.numIkRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numIkRate.Location = new System.Drawing.Point(220, 117);
            this.numIkRate.Name = "numIkRate";
            this.numIkRate.Size = new System.Drawing.Size(100, 25);
            this.numIkRate.TabIndex = 5;
            // 
            // lblSmoothing
            // 
            this.lblSmoothing.AutoSize = true;
            this.lblSmoothing.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblSmoothing.Location = new System.Drawing.Point(20, 160);
            this.lblSmoothing.Name = "lblSmoothing";
            this.lblSmoothing.Size = new System.Drawing.Size(155, 21);
            this.lblSmoothing.TabIndex = 6;
            this.lblSmoothing.Text = "Joint smoothing (%)";
            // 
            // numSmoothing
            // 
            this.numSmoothing.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numSmoothing.Location = new System.Drawing.Point(220, 157);
            this.numSmoothing.Name = "numSmoothing";
            this.numSmoothing.Size = new System.Drawing.Size(100, 25);
            this.numSmoothing.TabIndex = 7;
            // 
            // chkShowCamera
            // 
            this.chkShowCamera.AutoSize = true;
            this.chkShowCamera.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.chkShowCamera.Location = new System.Drawing.Point(24, 200);
            this.chkShowCamera.Name = "chkShowCamera";
            this.chkShowCamera.Size = new System.Drawing.Size(180, 25);
            this.chkShowCamera.TabIndex = 8;
            this.chkShowCamera.Text = "Show camera feed";
            this.chkShowCamera.UseVisualStyleBackColor = true;
            // 
            // chkSkeletonOverlay
            // 
            this.chkSkeletonOverlay.AutoSize = true;
            this.chkSkeletonOverlay.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.chkSkeletonOverlay.Location = new System.Drawing.Point(24, 230);
            this.chkSkeletonOverlay.Name = "chkSkeletonOverlay";
            this.chkSkeletonOverlay.Size = new System.Drawing.Size(200, 25);
            this.chkSkeletonOverlay.TabIndex = 9;
            this.chkSkeletonOverlay.Text = "Draw skeleton overlay";
            this.chkSkeletonOverlay.UseVisualStyleBackColor = true;
            // 
            // groupBoxKinectTracking
            // 
            this.groupBoxKinectTracking.Controls.Add(this.btnResetKinect);
            this.groupBoxKinectTracking.Controls.Add(this.btnApplyKinect);
            this.groupBoxKinectTracking.Controls.Add(this.cmbBodyMode);
            this.groupBoxKinectTracking.Controls.Add(this.lblBodyMode);
            this.groupBoxKinectTracking.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxKinectTracking.Location = new System.Drawing.Point(20, 340);
            this.groupBoxKinectTracking.Name = "groupBoxKinectTracking";
            this.groupBoxKinectTracking.Size = new System.Drawing.Size(560, 170);
            this.groupBoxKinectTracking.TabIndex = 1;
            this.groupBoxKinectTracking.TabStop = false;
            this.groupBoxKinectTracking.Text = "Tracking";
            // 
            // lblBodyMode
            // 
            this.lblBodyMode.AutoSize = true;
            this.lblBodyMode.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblBodyMode.Location = new System.Drawing.Point(20, 40);
            this.lblBodyMode.Name = "lblBodyMode";
            this.lblBodyMode.Size = new System.Drawing.Size(118, 21);
            this.lblBodyMode.TabIndex = 0;
            this.lblBodyMode.Text = "Body selection";
            // 
            // cmbBodyMode
            // 
            this.cmbBodyMode.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbBodyMode.FormattingEnabled = true;
            this.cmbBodyMode.Location = new System.Drawing.Point(220, 37);
            this.cmbBodyMode.Name = "cmbBodyMode";
            this.cmbBodyMode.Size = new System.Drawing.Size(250, 24);
            this.cmbBodyMode.TabIndex = 1;
            // 
            // btnApplyKinect
            // 
            this.btnApplyKinect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnApplyKinect.Location = new System.Drawing.Point(20, 95);
            this.btnApplyKinect.Name = "btnApplyKinect";
            this.btnApplyKinect.Size = new System.Drawing.Size(160, 34);
            this.btnApplyKinect.TabIndex = 2;
            this.btnApplyKinect.Text = "Apply Settings";
            this.btnApplyKinect.UseVisualStyleBackColor = true;
            this.btnApplyKinect.Click += new System.EventHandler(this.btnApplyKinect_Click);
            // 
            // btnResetKinect
            // 
            this.btnResetKinect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnResetKinect.Location = new System.Drawing.Point(200, 95);
            this.btnResetKinect.Name = "btnResetKinect";
            this.btnResetKinect.Size = new System.Drawing.Size(160, 34);
            this.btnResetKinect.TabIndex = 3;
            this.btnResetKinect.Text = "Reset Defaults";
            this.btnResetKinect.UseVisualStyleBackColor = true;
            this.btnResetKinect.Click += new System.EventHandler(this.btnResetKinect_Click);
            // 
            // groupBoxKinectInfo
            // 
            this.groupBoxKinectInfo.Controls.Add(this.lblKinectInfo);
            this.groupBoxKinectInfo.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxKinectInfo.Location = new System.Drawing.Point(610, 20);
            this.groupBoxKinectInfo.Name = "groupBoxKinectInfo";
            this.groupBoxKinectInfo.Size = new System.Drawing.Size(940, 560);
            this.groupBoxKinectInfo.TabIndex = 2;
            this.groupBoxKinectInfo.TabStop = false;
            this.groupBoxKinectInfo.Text = "Sensor Information";
            // 
            // lblKinectInfo
            // 
            this.lblKinectInfo.Font = new System.Drawing.Font("Consolas", 10F);
            this.lblKinectInfo.Location = new System.Drawing.Point(20, 32);
            this.lblKinectInfo.Name = "lblKinectInfo";
            this.lblKinectInfo.Size = new System.Drawing.Size(900, 510);
            this.lblKinectInfo.TabIndex = 0;
            this.lblKinectInfo.Text = "Reading sensor information...";
            // 
            // lblKinectNote
            // 
            this.lblKinectNote.Font = new System.Drawing.Font("Segoe UI", 9F, System.Drawing.FontStyle.Italic);
            this.lblKinectNote.ForeColor = System.Drawing.Color.DimGray;
            this.lblKinectNote.Location = new System.Drawing.Point(610, 595);
            this.lblKinectNote.Name = "lblKinectNote";
            this.lblKinectNote.Size = new System.Drawing.Size(940, 80);
            this.lblKinectNote.TabIndex = 3;
            this.lblKinectNote.Text = "Kinect v2 color is fixed at 1920 x 1080 @ 30 Hz at the hardware level. The settings below scale the display and set the PC-side UI / IK processing rates; they do not change the sensor stream.";
            // 
            // tabPage4
            // 
            this.tabPage4.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(22)))), ((int)(((byte)(24)))), ((int)(((byte)(30)))));
            this.tabPage4.Controls.Add(this.groupBoxVizInfo);
            this.tabPage4.Location = new System.Drawing.Point(4, 44);
            this.tabPage4.Name = "tabPage4";
            this.tabPage4.Padding = new System.Windows.Forms.Padding(4);
            this.tabPage4.Size = new System.Drawing.Size(1884, 948);
            this.tabPage4.TabIndex = 3;
            this.tabPage4.Text = "3D Visualization";
            // 
            // groupBoxVizInfo
            // 
            this.groupBoxVizInfo.Anchor = ((System.Windows.Forms.AnchorStyles)(((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Bottom)
            | System.Windows.Forms.AnchorStyles.Right)));
            this.groupBoxVizInfo.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(246)))), ((int)(((byte)(247)))), ((int)(((byte)(250)))));
            this.groupBoxVizInfo.Controls.Add(this.lblVizAngles);
            this.groupBoxVizInfo.Controls.Add(this.btnResetView);
            this.groupBoxVizInfo.Controls.Add(this.lblVizInstructions);
            this.groupBoxVizInfo.Controls.Add(this.lblVizLegend);
            this.groupBoxVizInfo.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxVizInfo.Location = new System.Drawing.Point(1245, 12);
            this.groupBoxVizInfo.Name = "groupBoxVizInfo";
            this.groupBoxVizInfo.Size = new System.Drawing.Size(645, 950);
            this.groupBoxVizInfo.TabIndex = 1;
            this.groupBoxVizInfo.TabStop = false;
            this.groupBoxVizInfo.Text = "IK Model";
            // 
            // lblVizLegend
            // 
            this.lblVizLegend.Font = new System.Drawing.Font("Segoe UI", 10F);
            this.lblVizLegend.Location = new System.Drawing.Point(20, 32);
            this.lblVizLegend.Name = "lblVizLegend";
            this.lblVizLegend.Size = new System.Drawing.Size(600, 120);
            this.lblVizLegend.TabIndex = 0;
            this.lblVizLegend.Text = "ORANGE  = Kinect tracked skeleton\r\nGREEN   = IK solved model\r\n\r\nBoth skeletons are drawn in the same 3D viewport.";
            // 
            // lblVizInstructions
            // 
            this.lblVizInstructions.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblVizInstructions.ForeColor = System.Drawing.Color.DimGray;
            this.lblVizInstructions.Location = new System.Drawing.Point(20, 160);
            this.lblVizInstructions.Name = "lblVizInstructions";
            this.lblVizInstructions.Size = new System.Drawing.Size(600, 120);
            this.lblVizInstructions.TabIndex = 1;
            this.lblVizInstructions.Text = "Left-drag inside the viewport to orbit.\r\nMouse wheel to zoom.\r\nDouble-click (or the button below) to reset the camera.";
            // 
            // btnResetView
            // 
            this.btnResetView.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnResetView.Location = new System.Drawing.Point(20, 290);
            this.btnResetView.Name = "btnResetView";
            this.btnResetView.Size = new System.Drawing.Size(180, 34);
            this.btnResetView.TabIndex = 2;
            this.btnResetView.Text = "Reset 3D View";
            this.btnResetView.UseVisualStyleBackColor = true;
            this.btnResetView.Click += new System.EventHandler(this.btnResetView_Click);
            // 
            // lblVizAngles
            // 
            this.lblVizAngles.Font = new System.Drawing.Font("Consolas", 10.5F);
            this.lblVizAngles.Location = new System.Drawing.Point(20, 345);
            this.lblVizAngles.Name = "lblVizAngles";
            this.lblVizAngles.Size = new System.Drawing.Size(600, 580);
            this.lblVizAngles.TabIndex = 3;
            this.lblVizAngles.Text = "Waiting for joint angles...";
            // 
            // Form1
            // 
            this.AutoScaleDimensions = new System.Drawing.SizeF(8F, 16F);
            this.AutoScaleMode = System.Windows.Forms.AutoScaleMode.Font;
            this.ClientSize = new System.Drawing.Size(1900, 1000);
            this.Controls.Add(this.tabControl1);
            this.Name = "Form1";
            this.Text = "Kinect V2 - Joint Tracking & Servo Control";
            this.FormClosing += new System.Windows.Forms.FormClosingEventHandler(this.Form1_FormClosing);
            this.tabControl1.ResumeLayout(false);
            this.tabPage1.ResumeLayout(false);
            this.tabPage1.PerformLayout();
            this.groupBoxCamera.ResumeLayout(false);
            this.tblPositions.ResumeLayout(false);
            this.tblPositions.PerformLayout();
            this.tblAngles.ResumeLayout(false);
            this.tblAngles.PerformLayout();
            this.tabPage2.ResumeLayout(false);
            this.tabPage2.PerformLayout();
            this.groupBoxSerial.ResumeLayout(false);
            this.groupBoxSerial.PerformLayout();
            this.groupBoxOutput.ResumeLayout(false);
            this.groupBoxOutput.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvServoConfig)).EndInit();
            this.tabPage3.ResumeLayout(false);
            this.tabPage3.PerformLayout();
            this.groupBoxKinectDisplay.ResumeLayout(false);
            this.groupBoxKinectDisplay.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.numSmoothing)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numIkRate)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numUiRate)).EndInit();
            this.groupBoxKinectTracking.ResumeLayout(false);
            this.groupBoxKinectTracking.PerformLayout();
            this.groupBoxKinectInfo.ResumeLayout(false);
            this.tabPage4.ResumeLayout(false);
            this.groupBoxVizInfo.ResumeLayout(false);
            ((System.ComponentModel.ISupportInitialize)(pictureBox1)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.imageBox2)).EndInit();
            this.ResumeLayout(false);
        }

        #endregion

        private System.Windows.Forms.TabControl tabControl1;
        private System.Windows.Forms.TabPage tabPage1;
        private System.Windows.Forms.TabPage tabPage2;
        private System.Windows.Forms.TabPage tabPage3;
        private System.Windows.Forms.TabPage tabPage4;
        private System.Windows.Forms.GroupBox groupBoxCamera;
        private Emgu.CV.UI.ImageBox imageBox2;
        private System.Windows.Forms.Label lblCameraHint;
        private System.Windows.Forms.Label labelPositionsTitle;
        private System.Windows.Forms.TableLayoutPanel tblPositions;
        private System.Windows.Forms.TextBox posWristR;
        private System.Windows.Forms.Label labelAnglesTitle;
        private System.Windows.Forms.TableLayoutPanel tblAngles;
        private System.Windows.Forms.TextBox angWristR;
        private System.Windows.Forms.Label lblCalibrationStatus;
        private System.Windows.Forms.Label lblTrackingStatus;
        private System.Windows.Forms.Label lblReachStatus;
        private System.Windows.Forms.GroupBox groupBoxSerial;
        private System.Windows.Forms.ComboBox cmbPort;
        private System.Windows.Forms.ComboBox cmbBaud;
        private System.Windows.Forms.Button btnRefreshPorts;
        private System.Windows.Forms.Button btnConnect;
        private System.Windows.Forms.Button btnDisconnect;
        private System.Windows.Forms.Label lblSerialStatus;
        private System.Windows.Forms.GroupBox groupBoxOutput;
        private System.Windows.Forms.CheckBox chkOutput;
        private System.Windows.Forms.Button btnCalibrate;
        private System.Windows.Forms.Button btnEstop;
        private System.Windows.Forms.Button btnApplyConfig;
        private System.Windows.Forms.Label lblCalibrationStatus2;
        private System.Windows.Forms.Label lblTrackingStatus2;
        private System.Windows.Forms.Label lblReachStatus2;
        private System.Windows.Forms.DataGridView dgvServoConfig;
        private System.Windows.Forms.GroupBox groupBoxKinectDisplay;
        private System.Windows.Forms.Label lblDisplayScale;
        private System.Windows.Forms.ComboBox cmbDisplayScale;
        private System.Windows.Forms.Label lblUiRate;
        private System.Windows.Forms.NumericUpDown numUiRate;
        private System.Windows.Forms.Label lblIkRate;
        private System.Windows.Forms.NumericUpDown numIkRate;
        private System.Windows.Forms.Label lblSmoothing;
        private System.Windows.Forms.NumericUpDown numSmoothing;
        private System.Windows.Forms.CheckBox chkShowCamera;
        private System.Windows.Forms.CheckBox chkSkeletonOverlay;
        private System.Windows.Forms.GroupBox groupBoxKinectTracking;
        private System.Windows.Forms.Label lblBodyMode;
        private System.Windows.Forms.ComboBox cmbBodyMode;
        private System.Windows.Forms.Button btnApplyKinect;
        private System.Windows.Forms.Button btnResetKinect;
        private System.Windows.Forms.GroupBox groupBoxKinectInfo;
        private System.Windows.Forms.Label lblKinectInfo;
        private System.Windows.Forms.Label lblKinectNote;
        private System.Windows.Forms.GroupBox groupBoxVizInfo;
        private System.Windows.Forms.Label lblVizLegend;
        private System.Windows.Forms.Label lblVizInstructions;
        private System.Windows.Forms.Button btnResetView;
        private System.Windows.Forms.Label lblVizAngles;
    }
}

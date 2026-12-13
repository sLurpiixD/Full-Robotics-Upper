namespace robotics_control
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
            System.Windows.Forms.DataGridViewCellStyle dataGridViewCellStyle1 = new System.Windows.Forms.DataGridViewCellStyle();
            System.Windows.Forms.DataGridViewCellStyle dataGridViewCellStyle2 = new System.Windows.Forms.DataGridViewCellStyle();
            System.Windows.Forms.DataGridViewCellStyle dataGridViewCellStyle3 = new System.Windows.Forms.DataGridViewCellStyle();
            System.ComponentModel.ComponentResourceManager resources = new System.ComponentModel.ComponentResourceManager(typeof(Form1));
            this.ColIndex = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColServo = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColPin = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColMin = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColMax = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColServoMin = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColServoMax = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColServoNeutral = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColSpeed = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColAccel = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColTau = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColDeadband = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColSatEnabled = new System.Windows.Forms.DataGridViewCheckBoxColumn();
            this.ColSatMin = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColSatMax = new System.Windows.Forms.DataGridViewTextBoxColumn();
            this.ColSatTarget = new System.Windows.Forms.DataGridViewComboBoxColumn();
            this.ColSourceTail = new System.Windows.Forms.DataGridViewComboBoxColumn();
            this.ColSourceHead = new System.Windows.Forms.DataGridViewComboBoxColumn();
            this.ColTargetTail = new System.Windows.Forms.DataGridViewComboBoxColumn();
            this.ColTargetHead = new System.Windows.Forms.DataGridViewComboBoxColumn();
            this.configTable = new System.Windows.Forms.TableLayoutPanel();
            this.configLeftScroll = new System.Windows.Forms.Panel();
            this.leftStack = new System.Windows.Forms.TableLayoutPanel();
            this.groupBoxKinectDisplay = new System.Windows.Forms.GroupBox();
            this.displayScroll = new System.Windows.Forms.Panel();
            this.chkSkeletonOverlay = new System.Windows.Forms.CheckBox();
            this.chkShowCamera = new System.Windows.Forms.CheckBox();
            this.cmbDisplayScale = new robotics_control.ThemeComboBox();
            this.lblDisplayScale = new System.Windows.Forms.Label();
            this.numUiRate = new System.Windows.Forms.NumericUpDown();
            this.lblUiRate = new System.Windows.Forms.Label();
            this.numIkRate = new System.Windows.Forms.NumericUpDown();
            this.lblIkRate = new System.Windows.Forms.Label();
            this.numSmoothing = new System.Windows.Forms.NumericUpDown();
            this.lblSmoothing = new System.Windows.Forms.Label();
            this.numNeutralHold = new System.Windows.Forms.NumericUpDown();
            this.lblNeutralHold = new System.Windows.Forms.Label();
            this.groupBoxKinectTracking = new System.Windows.Forms.GroupBox();
            this.trackingScroll = new System.Windows.Forms.Panel();
            this.btnResetKinect = new System.Windows.Forms.Button();
            this.btnApplyKinect = new System.Windows.Forms.Button();
            this.lblKinectState = new System.Windows.Forms.Label();
            this.btnKinectDisconnect = new System.Windows.Forms.Button();
            this.btnKinectConnect = new System.Windows.Forms.Button();
            this.cmbBodyMode = new robotics_control.ThemeComboBox();
            this.lblBodyMode = new System.Windows.Forms.Label();
            this.groupBoxSkeletonConfig = new System.Windows.Forms.GroupBox();
            this.skeletonScroll = new System.Windows.Forms.Panel();
            this.skeletonSettingsHost = new System.Windows.Forms.Panel();
            this.skeletonSettingsConfig = new robotics_control.SkeletonSettingsControl();
            this.configRightPanel = new System.Windows.Forms.Panel();
            this.rightStack = new System.Windows.Forms.TableLayoutPanel();
            this.groupBoxKinectLive = new System.Windows.Forms.GroupBox();
            this.imageBoxConfig = new Emgu.CV.UI.ImageBox();
            this.lblKinectFps = new System.Windows.Forms.Label();
            this.groupBoxKinectInfo = new System.Windows.Forms.GroupBox();
            this.lblKinectInfo = new System.Windows.Forms.RichTextBox();
            this.lblKinectNote = new System.Windows.Forms.Label();
            this.servoTabTable = new System.Windows.Forms.TableLayoutPanel();
            this.servoLeftScroll = new System.Windows.Forms.Panel();
            this.groupBoxOutput = new System.Windows.Forms.GroupBox();
            this.lblReachStatus2 = new System.Windows.Forms.Label();
            this.lblTrackingStatus2 = new System.Windows.Forms.Label();
            this.lblCalibrationStatus2 = new System.Windows.Forms.Label();
            this.btnApplyConfig = new System.Windows.Forms.Button();
            this.btnEstop = new System.Windows.Forms.Button();
            this.btnCalibrate = new System.Windows.Forms.Button();
            this.btnLoadConfig = new System.Windows.Forms.Button();
            this.btnSaveConfig = new System.Windows.Forms.Button();
            this.lblCalibrationNote = new System.Windows.Forms.Label();
            this.chkOutput = new System.Windows.Forms.CheckBox();
            this.lblConfigFiles = new System.Windows.Forms.Label();
            this.lstConfigFiles = new System.Windows.Forms.ListBox();
            this.lblConfigName = new System.Windows.Forms.Label();
            this.txtConfigName = new System.Windows.Forms.TextBox();
            this.btnSaveConfigAs = new System.Windows.Forms.Button();
            this.lblConfigFolder = new System.Windows.Forms.Label();
            this.lblParkSpeed = new System.Windows.Forms.Label();
            this.numParkSpeed = new System.Windows.Forms.NumericUpDown();
            this.lblParkSpeedUnit = new System.Windows.Forms.Label();
            this.lblParkAccel = new System.Windows.Forms.Label();
            this.numParkAccel = new System.Windows.Forms.NumericUpDown();
            this.lblParkAccelUnit = new System.Windows.Forms.Label();
            this.lblLinkTimeout = new System.Windows.Forms.Label();
            this.numLinkTimeout = new System.Windows.Forms.NumericUpDown();
            this.lblLinkTimeoutUnit = new System.Windows.Forms.Label();
            this.groupBoxSerial = new System.Windows.Forms.GroupBox();
            this.lblSerialStatus = new System.Windows.Forms.Label();
            this.btnDisconnect = new System.Windows.Forms.Button();
            this.btnConnect = new System.Windows.Forms.Button();
            this.btnRefreshPorts = new System.Windows.Forms.Button();
            this.cmbBaud = new robotics_control.ThemeComboBox();
            this.cmbPort = new robotics_control.McuPortComboBox();
            this.dgvServoConfig = new System.Windows.Forms.DataGridView();
            this._appHeader = new System.Windows.Forms.Panel();
            this.headerTitle = new System.Windows.Forms.Label();
            this.headerSubtitle = new System.Windows.Forms.Label();
            this._headerProfile = new System.Windows.Forms.Label();
            this._headerSensor = new System.Windows.Forms.Label();
            this._headerMcu = new System.Windows.Forms.Label();
            this.btnMcuConnect = new System.Windows.Forms.Button();
            this.btnFreeze = new System.Windows.Forms.Button();
            this.btnShot = new System.Windows.Forms.Button();
            this._statusRail = new System.Windows.Forms.Panel();
            this.statusRailTitle = new System.Windows.Forms.Label();
            this.lblCalibrationStatus = new System.Windows.Forms.Label();
            this.lblTrackingStatus = new System.Windows.Forms.Label();
            this.lblReachStatus = new System.Windows.Forms.Label();
            this._btnCalibrateTracking = new System.Windows.Forms.Button();
            this.jointTable = new System.Windows.Forms.TableLayoutPanel();
            this.jointLeft = new System.Windows.Forms.TableLayoutPanel();
            this.groupBoxCamera = new System.Windows.Forms.GroupBox();
            this.btnJointConnect = new System.Windows.Forms.Button();
            this.imageBox2 = new Emgu.CV.UI.ImageBox();
            this.lblCameraFps = new System.Windows.Forms.Label();
            this.lblCameraHint = new System.Windows.Forms.Label();
            this.groupBoxJointViz = new System.Windows.Forms.GroupBox();
            this.vizViewJointHost = new System.Windows.Forms.Panel();
            this.vizViewJoint = new robotics_control.Skeleton3DView();
            this.jointRight = new System.Windows.Forms.TableLayoutPanel();
            this.jointFarRight = new System.Windows.Forms.TableLayoutPanel();
            this._jointActionCard = new System.Windows.Forms.Panel();
            this.groupBoxShoulderReadout = new System.Windows.Forms.GroupBox();
            this.lblShoulderReadout = new System.Windows.Forms.Label();
            this.groupBoxSkeletonMap = new System.Windows.Forms.GroupBox();
            this.imageBoxSkeleton = new System.Windows.Forms.PictureBox();
            this.tabControl1 = new System.Windows.Forms.TabControl();
            this.tabPage1 = new System.Windows.Forms.TabPage();
            this.tabPage2 = new System.Windows.Forms.TabPage();
            this.tabPage3 = new System.Windows.Forms.TabPage();
            this.tabPageAdvanced = new System.Windows.Forms.TabPage();
            this.advancedScroll = new System.Windows.Forms.Panel();
            this.groupBoxAdvancedDevices = new System.Windows.Forms.GroupBox();
            this.lblMcuHint = new System.Windows.Forms.Label();
            this.dgvMcus = new System.Windows.Forms.DataGridView();
            this.btnMcuAdd = new System.Windows.Forms.Button();
            this.btnMcuRemove = new System.Windows.Forms.Button();
            this.btnMcuUp = new System.Windows.Forms.Button();
            this.btnMcuDown = new System.Windows.Forms.Button();
            this.btnMcuReset = new System.Windows.Forms.Button();
            this.lblMcuStatus = new System.Windows.Forms.Label();
            this.groupBoxAdvancedAppearance = new System.Windows.Forms.GroupBox();
            this.lblAdvancedTheme = new System.Windows.Forms.Label();
            this.cmbAdvancedTheme = new robotics_control.ThemeComboBox();
            this.chkAdvancedFlip2D = new System.Windows.Forms.CheckBox();
            this.groupBoxAdvancedParameters = new System.Windows.Forms.GroupBox();
            this.dgvMathParameters = new System.Windows.Forms.DataGridView();
            this.btnResetMathParameters = new System.Windows.Forms.Button();
            this.lblMathParametersHint = new System.Windows.Forms.Label();
            this.configTable.SuspendLayout();
            this.configLeftScroll.SuspendLayout();
            this.leftStack.SuspendLayout();
            this.groupBoxKinectDisplay.SuspendLayout();
            this.displayScroll.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.numUiRate)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numIkRate)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numSmoothing)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numNeutralHold)).BeginInit();
            this.groupBoxKinectTracking.SuspendLayout();
            this.trackingScroll.SuspendLayout();
            this.groupBoxSkeletonConfig.SuspendLayout();
            this.skeletonScroll.SuspendLayout();
            this.skeletonSettingsHost.SuspendLayout();
            this.configRightPanel.SuspendLayout();
            this.rightStack.SuspendLayout();
            this.groupBoxKinectLive.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBoxConfig)).BeginInit();
            this.groupBoxKinectInfo.SuspendLayout();
            this.servoTabTable.SuspendLayout();
            this.servoLeftScroll.SuspendLayout();
            this.groupBoxOutput.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.numParkSpeed)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numParkAccel)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.numLinkTimeout)).BeginInit();
            this.groupBoxSerial.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvServoConfig)).BeginInit();
            this._appHeader.SuspendLayout();
            this._statusRail.SuspendLayout();
            this.jointTable.SuspendLayout();
            this.jointLeft.SuspendLayout();
            this.groupBoxJointViz.SuspendLayout();
            this.vizViewJointHost.SuspendLayout();
            this.groupBoxCamera.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBox2)).BeginInit();
            this.jointRight.SuspendLayout();
            this.jointFarRight.SuspendLayout();
            this.groupBoxShoulderReadout.SuspendLayout();
            this.groupBoxSkeletonMap.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBoxSkeleton)).BeginInit();
            this.tabControl1.SuspendLayout();
            this.tabPage1.SuspendLayout();
            this.tabPage2.SuspendLayout();
            this.tabPage3.SuspendLayout();
            this.tabPageAdvanced.SuspendLayout();
            this.advancedScroll.SuspendLayout();
            this.groupBoxAdvancedDevices.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvMcus)).BeginInit();
            this.groupBoxAdvancedAppearance.SuspendLayout();
            this.groupBoxAdvancedParameters.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvMathParameters)).BeginInit();
            this.SuspendLayout();
            // 
            // ColIndex
            // 
            this.ColIndex.HeaderText = "#";
            this.ColIndex.Name = "ColIndex";
            this.ColIndex.ReadOnly = true;
            this.ColIndex.Width = 46;
            // 
            // ColServo
            // 
            this.ColServo.HeaderText = "Servo";
            this.ColServo.Name = "ColServo";
            this.ColServo.ReadOnly = true;
            this.ColServo.Width = 128;
            // 
            // ColPin
            // 
            this.ColPin.HeaderText = "Pin";
            this.ColPin.Name = "ColPin";
            this.ColPin.Width = 52;
            // 
            // ColMin
            // 
            this.ColMin.HeaderText = "Min remap";
            this.ColMin.Name = "ColMin";
            this.ColMin.Width = 74;
            // 
            // ColMax
            // 
            this.ColMax.HeaderText = "Max remap";
            this.ColMax.Name = "ColMax";
            this.ColMax.Width = 74;
            // 
            // ColServoMin
            // 
            this.ColServoMin.HeaderText = "Servo min";
            this.ColServoMin.Name = "ColServoMin";
            this.ColServoMin.Width = 74;
            // 
            // ColServoMax
            // 
            this.ColServoMax.HeaderText = "Servo max";
            this.ColServoMax.Name = "ColServoMax";
            this.ColServoMax.Width = 74;
            // 
            // ColServoNeutral
            // 
            this.ColServoNeutral.HeaderText = "Servo neutral angle";
            this.ColServoNeutral.Name = "ColServoNeutral";
            this.ColServoNeutral.Width = 122;
            // 
            // ColSpeed
            // 
            this.ColSpeed.HeaderText = "Speed unit/sec";
            this.ColSpeed.Name = "ColSpeed";
            this.ColSpeed.Width = 64;
            // 
            // ColAccel
            // 
            this.ColAccel.HeaderText = "Accel unit/sec2";
            this.ColAccel.Name = "ColAccel";
            this.ColAccel.Width = 64;
            // 
            // ColTau
            // 
            this.ColTau.HeaderText = "Tau ms";
            this.ColTau.Name = "ColTau";
            this.ColTau.Width = 58;
            // 
            // ColDeadband
            // 
            this.ColDeadband.HeaderText = "Dead";
            this.ColDeadband.Name = "ColDeadband";
            this.ColDeadband.Width = 60;
            // 
            // ColSatEnabled
            // 
            this.ColSatEnabled.HeaderText = "Sat";
            this.ColSatEnabled.Name = "ColSatEnabled";
            this.ColSatEnabled.Width = 50;
            // 
            // ColSatMin
            // 
            this.ColSatMin.HeaderText = "Sat min";
            this.ColSatMin.Name = "ColSatMin";
            this.ColSatMin.Width = 68;
            // 
            // ColSatMax
            // 
            this.ColSatMax.HeaderText = "Sat max";
            this.ColSatMax.Name = "ColSatMax";
            this.ColSatMax.Width = 68;
            // 
            // ColSatTarget
            // 
            this.ColSatTarget.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.ColSatTarget.HeaderText = "Overflow to";
            this.ColSatTarget.Name = "ColSatTarget";
            this.ColSatTarget.Width = 120;
            // 
            // ColSourceTail
            // 
            this.ColSourceTail.HeaderText = "Source tail";
            this.ColSourceTail.Name = "ColSourceTail";
            // 
            // ColSourceHead
            // 
            this.ColSourceHead.HeaderText = "Source head";
            this.ColSourceHead.Name = "ColSourceHead";
            // 
            // ColTargetTail
            // 
            this.ColTargetTail.HeaderText = "Target tail";
            this.ColTargetTail.Name = "ColTargetTail";
            // 
            // ColTargetHead
            // 
            this.ColTargetHead.HeaderText = "Target head";
            this.ColTargetHead.Name = "ColTargetHead";
            // 
            // configTable
            // 
            this.configTable.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.configTable.ColumnCount = 2;
            this.configTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 38F));
            this.configTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 62F));
            this.configTable.Controls.Add(this.configLeftScroll, 0, 0);
            this.configTable.Controls.Add(this.configRightPanel, 1, 0);
            this.configTable.Dock = System.Windows.Forms.DockStyle.Fill;
            this.configTable.Location = new System.Drawing.Point(18, 18);
            this.configTable.Margin = new System.Windows.Forms.Padding(0);
            this.configTable.Name = "configTable";
            this.configTable.Padding = new System.Windows.Forms.Padding(20);
            this.configTable.RowCount = 1;
            this.configTable.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.configTable.Size = new System.Drawing.Size(1856, 800);
            this.configTable.TabIndex = 0;
            // 
            // configLeftScroll
            // 
            this.configLeftScroll.AutoScroll = true;
            this.configLeftScroll.AutoScrollMinSize = new System.Drawing.Size(540, 756);
            this.configLeftScroll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.configLeftScroll.Controls.Add(this.leftStack);
            this.configLeftScroll.Dock = System.Windows.Forms.DockStyle.Fill;
            this.configLeftScroll.Location = new System.Drawing.Point(22, 22);
            this.configLeftScroll.Margin = new System.Windows.Forms.Padding(2);
            this.configLeftScroll.Name = "configLeftScroll";
            this.configLeftScroll.Padding = new System.Windows.Forms.Padding(20, 12, 20, 0);
            this.configLeftScroll.Size = new System.Drawing.Size(686, 756);
            this.configLeftScroll.TabIndex = 0;
            // 
            // leftStack
            // 
            this.leftStack.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.leftStack.ColumnCount = 1;
            this.leftStack.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.leftStack.Controls.Add(this.groupBoxKinectDisplay, 0, 0);
            this.leftStack.Controls.Add(this.groupBoxKinectTracking, 0, 2);
            this.leftStack.Controls.Add(this.groupBoxSkeletonConfig, 0, 4);
            this.leftStack.Dock = System.Windows.Forms.DockStyle.Top;
            this.leftStack.Location = new System.Drawing.Point(20, 12);
            this.leftStack.Margin = new System.Windows.Forms.Padding(0);
            this.leftStack.MinimumSize = new System.Drawing.Size(500, 736);
            this.leftStack.Name = "leftStack";
            this.leftStack.RowCount = 5;
            this.leftStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 230F));
            this.leftStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 12F));
            this.leftStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 150F));
            this.leftStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 12F));
            this.leftStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 332F));
            this.leftStack.Size = new System.Drawing.Size(646, 736);
            this.leftStack.TabIndex = 0;
            // 
            // groupBoxKinectDisplay
            // 
            this.groupBoxKinectDisplay.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxKinectDisplay.Controls.Add(this.displayScroll);
            this.groupBoxKinectDisplay.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxKinectDisplay.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxKinectDisplay.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxKinectDisplay.Location = new System.Drawing.Point(0, 0);
            this.groupBoxKinectDisplay.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxKinectDisplay.Name = "groupBoxKinectDisplay";
            this.groupBoxKinectDisplay.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxKinectDisplay.Size = new System.Drawing.Size(646, 230);
            this.groupBoxKinectDisplay.TabIndex = 0;
            this.groupBoxKinectDisplay.TabStop = false;
            this.groupBoxKinectDisplay.Text = "Display && Processing";
            // 
            // displayScroll
            // 
            this.displayScroll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.displayScroll.Controls.Add(this.chkSkeletonOverlay);
            this.displayScroll.Controls.Add(this.chkShowCamera);
            this.displayScroll.Controls.Add(this.cmbDisplayScale);
            this.displayScroll.Controls.Add(this.lblDisplayScale);
            this.displayScroll.Controls.Add(this.numUiRate);
            this.displayScroll.Controls.Add(this.lblUiRate);
            this.displayScroll.Controls.Add(this.numIkRate);
            this.displayScroll.Controls.Add(this.lblIkRate);
            this.displayScroll.Controls.Add(this.numSmoothing);
            this.displayScroll.Controls.Add(this.lblSmoothing);
            this.displayScroll.Controls.Add(this.numNeutralHold);
            this.displayScroll.Controls.Add(this.lblNeutralHold);
            this.displayScroll.Dock = System.Windows.Forms.DockStyle.Fill;
            this.displayScroll.Location = new System.Drawing.Point(2, 19);
            this.displayScroll.Margin = new System.Windows.Forms.Padding(2);
            this.displayScroll.Name = "displayScroll";
            this.displayScroll.Size = new System.Drawing.Size(642, 209);
            this.displayScroll.TabIndex = 0;
            // 
            // chkSkeletonOverlay
            // 
            this.chkSkeletonOverlay.AutoSize = true;
            this.chkSkeletonOverlay.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.chkSkeletonOverlay.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.chkSkeletonOverlay.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.chkSkeletonOverlay.Location = new System.Drawing.Point(18, 181);
            this.chkSkeletonOverlay.Margin = new System.Windows.Forms.Padding(2);
            this.chkSkeletonOverlay.Name = "chkSkeletonOverlay";
            this.chkSkeletonOverlay.Size = new System.Drawing.Size(155, 21);
            this.chkSkeletonOverlay.TabIndex = 11;
            this.chkSkeletonOverlay.Text = "Draw skeleton overlay";
            this.chkSkeletonOverlay.UseVisualStyleBackColor = false;
            // 
            // chkShowCamera
            // 
            this.chkShowCamera.AutoSize = true;
            this.chkShowCamera.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.chkShowCamera.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.chkShowCamera.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.chkShowCamera.Location = new System.Drawing.Point(18, 162);
            this.chkShowCamera.Margin = new System.Windows.Forms.Padding(2);
            this.chkShowCamera.Name = "chkShowCamera";
            this.chkShowCamera.Size = new System.Drawing.Size(135, 21);
            this.chkShowCamera.TabIndex = 10;
            this.chkShowCamera.Text = "Show camera feed";
            this.chkShowCamera.UseVisualStyleBackColor = false;
            // 
            // cmbDisplayScale
            // 
            this.cmbDisplayScale.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbDisplayScale.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbDisplayScale.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbDisplayScale.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbDisplayScale.FormattingEnabled = true;
            this.cmbDisplayScale.Location = new System.Drawing.Point(165, 25);
            this.cmbDisplayScale.Margin = new System.Windows.Forms.Padding(2);
            this.cmbDisplayScale.Name = "cmbDisplayScale";
            this.cmbDisplayScale.Size = new System.Drawing.Size(151, 25);
            this.cmbDisplayScale.TabIndex = 1;
            // 
            // lblDisplayScale
            // 
            this.lblDisplayScale.AutoSize = true;
            this.lblDisplayScale.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblDisplayScale.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblDisplayScale.Location = new System.Drawing.Point(15, 28);
            this.lblDisplayScale.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblDisplayScale.Name = "lblDisplayScale";
            this.lblDisplayScale.Size = new System.Drawing.Size(83, 17);
            this.lblDisplayScale.TabIndex = 0;
            this.lblDisplayScale.Text = "Display scale";
            // 
            // numUiRate
            // 
            this.numUiRate.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numUiRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numUiRate.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numUiRate.Location = new System.Drawing.Point(165, 53);
            this.numUiRate.Margin = new System.Windows.Forms.Padding(2);
            this.numUiRate.Name = "numUiRate";
            this.numUiRate.Size = new System.Drawing.Size(75, 24);
            this.numUiRate.TabIndex = 3;
            // 
            // lblUiRate
            // 
            this.lblUiRate.AutoSize = true;
            this.lblUiRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblUiRate.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblUiRate.Location = new System.Drawing.Point(15, 55);
            this.lblUiRate.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblUiRate.Name = "lblUiRate";
            this.lblUiRate.Size = new System.Drawing.Size(92, 17);
            this.lblUiRate.TabIndex = 2;
            this.lblUiRate.Text = "UI refresh (Hz)";
            // 
            // numIkRate
            // 
            this.numIkRate.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numIkRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numIkRate.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numIkRate.Location = new System.Drawing.Point(165, 80);
            this.numIkRate.Margin = new System.Windows.Forms.Padding(2);
            this.numIkRate.Name = "numIkRate";
            this.numIkRate.Size = new System.Drawing.Size(75, 24);
            this.numIkRate.TabIndex = 5;
            // 
            // lblIkRate
            // 
            this.lblIkRate.AutoSize = true;
            this.lblIkRate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblIkRate.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblIkRate.Location = new System.Drawing.Point(15, 83);
            this.lblIkRate.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblIkRate.Name = "lblIkRate";
            this.lblIkRate.Size = new System.Drawing.Size(107, 17);
            this.lblIkRate.TabIndex = 4;
            this.lblIkRate.Text = "IK solve rate (Hz)";
            // 
            // numSmoothing
            // 
            this.numSmoothing.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numSmoothing.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numSmoothing.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numSmoothing.Location = new System.Drawing.Point(165, 108);
            this.numSmoothing.Margin = new System.Windows.Forms.Padding(2);
            this.numSmoothing.Name = "numSmoothing";
            this.numSmoothing.Size = new System.Drawing.Size(75, 24);
            this.numSmoothing.TabIndex = 7;
            // 
            // lblSmoothing
            // 
            this.lblSmoothing.AutoSize = true;
            this.lblSmoothing.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblSmoothing.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblSmoothing.Location = new System.Drawing.Point(15, 110);
            this.lblSmoothing.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblSmoothing.Name = "lblSmoothing";
            this.lblSmoothing.Size = new System.Drawing.Size(124, 17);
            this.lblSmoothing.TabIndex = 6;
            this.lblSmoothing.Text = "Joint smoothing (%)";
            // 
            // numNeutralHold
            // 
            this.numNeutralHold.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numNeutralHold.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numNeutralHold.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numNeutralHold.Location = new System.Drawing.Point(165, 135);
            this.numNeutralHold.Margin = new System.Windows.Forms.Padding(2);
            this.numNeutralHold.Maximum = new decimal(new int[] {
            5000,
            0,
            0,
            0});
            this.numNeutralHold.Name = "numNeutralHold";
            this.numNeutralHold.Size = new System.Drawing.Size(75, 24);
            this.numNeutralHold.TabIndex = 9;
            this.numNeutralHold.Value = new decimal(new int[] {
            500,
            0,
            0,
            0});
            // 
            // lblNeutralHold
            // 
            this.lblNeutralHold.AutoSize = true;
            this.lblNeutralHold.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblNeutralHold.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblNeutralHold.Location = new System.Drawing.Point(15, 137);
            this.lblNeutralHold.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblNeutralHold.Name = "lblNeutralHold";
            this.lblNeutralHold.Size = new System.Drawing.Size(119, 17);
            this.lblNeutralHold.TabIndex = 8;
            this.lblNeutralHold.Text = "Neutral buffer (ms)";
            // 
            // groupBoxKinectTracking
            // 
            this.groupBoxKinectTracking.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxKinectTracking.Controls.Add(this.trackingScroll);
            this.groupBoxKinectTracking.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxKinectTracking.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxKinectTracking.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxKinectTracking.Location = new System.Drawing.Point(0, 242);
            this.groupBoxKinectTracking.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxKinectTracking.Name = "groupBoxKinectTracking";
            this.groupBoxKinectTracking.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxKinectTracking.Size = new System.Drawing.Size(646, 150);
            this.groupBoxKinectTracking.TabIndex = 1;
            this.groupBoxKinectTracking.TabStop = false;
            this.groupBoxKinectTracking.Text = "Tracking";
            // 
            // trackingScroll
            // 
            this.trackingScroll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.trackingScroll.Controls.Add(this.btnResetKinect);
            this.trackingScroll.Controls.Add(this.btnApplyKinect);
            this.trackingScroll.Controls.Add(this.lblKinectState);
            this.trackingScroll.Controls.Add(this.btnKinectDisconnect);
            this.trackingScroll.Controls.Add(this.btnKinectConnect);
            this.trackingScroll.Controls.Add(this.cmbBodyMode);
            this.trackingScroll.Controls.Add(this.lblBodyMode);
            this.trackingScroll.Dock = System.Windows.Forms.DockStyle.Fill;
            this.trackingScroll.Location = new System.Drawing.Point(2, 19);
            this.trackingScroll.Margin = new System.Windows.Forms.Padding(2);
            this.trackingScroll.Name = "trackingScroll";
            this.trackingScroll.Size = new System.Drawing.Size(642, 129);
            this.trackingScroll.TabIndex = 0;
            // 
            // btnResetKinect
            // 
            this.btnResetKinect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnResetKinect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnResetKinect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnResetKinect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnResetKinect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnResetKinect.Location = new System.Drawing.Point(165, 86);
            this.btnResetKinect.Margin = new System.Windows.Forms.Padding(2);
            this.btnResetKinect.Name = "btnResetKinect";
            this.btnResetKinect.Size = new System.Drawing.Size(135, 24);
            this.btnResetKinect.TabIndex = 6;
            this.btnResetKinect.Text = "Reset Defaults";
            this.btnResetKinect.UseVisualStyleBackColor = false;
            this.btnResetKinect.Click += new System.EventHandler(this.btnResetKinect_Click);
            // 
            // btnApplyKinect
            // 
            this.btnApplyKinect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnApplyKinect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnApplyKinect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnApplyKinect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnApplyKinect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnApplyKinect.Location = new System.Drawing.Point(15, 86);
            this.btnApplyKinect.Margin = new System.Windows.Forms.Padding(2);
            this.btnApplyKinect.Name = "btnApplyKinect";
            this.btnApplyKinect.Size = new System.Drawing.Size(135, 24);
            this.btnApplyKinect.TabIndex = 5;
            this.btnApplyKinect.Text = "Apply Settings";
            this.btnApplyKinect.UseVisualStyleBackColor = false;
            this.btnApplyKinect.Click += new System.EventHandler(this.btnApplyKinect_Click);
            // 
            // lblKinectState
            // 
            this.lblKinectState.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblKinectState.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblKinectState.Location = new System.Drawing.Point(315, 59);
            this.lblKinectState.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblKinectState.Name = "lblKinectState";
            this.lblKinectState.Size = new System.Drawing.Size(98, 20);
            this.lblKinectState.TabIndex = 4;
            this.lblKinectState.Text = "Disconnected";
            this.lblKinectState.TextAlign = System.Drawing.ContentAlignment.MiddleLeft;
            // 
            // btnKinectDisconnect
            // 
            this.btnKinectDisconnect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnKinectDisconnect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnKinectDisconnect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnKinectDisconnect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnKinectDisconnect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnKinectDisconnect.Location = new System.Drawing.Point(165, 57);
            this.btnKinectDisconnect.Margin = new System.Windows.Forms.Padding(2);
            this.btnKinectDisconnect.Name = "btnKinectDisconnect";
            this.btnKinectDisconnect.Size = new System.Drawing.Size(135, 24);
            this.btnKinectDisconnect.TabIndex = 3;
            this.btnKinectDisconnect.Text = "Disconnect Kinect";
            this.btnKinectDisconnect.UseVisualStyleBackColor = false;
            this.btnKinectDisconnect.Click += new System.EventHandler(this.btnKinectDisconnect_Click);
            // 
            // btnKinectConnect
            // 
            this.btnKinectConnect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnKinectConnect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnKinectConnect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnKinectConnect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnKinectConnect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnKinectConnect.Location = new System.Drawing.Point(15, 57);
            this.btnKinectConnect.Margin = new System.Windows.Forms.Padding(2);
            this.btnKinectConnect.Name = "btnKinectConnect";
            this.btnKinectConnect.Size = new System.Drawing.Size(135, 24);
            this.btnKinectConnect.TabIndex = 2;
            this.btnKinectConnect.Text = "Connect Kinect";
            this.btnKinectConnect.UseVisualStyleBackColor = false;
            this.btnKinectConnect.Click += new System.EventHandler(this.btnKinectConnect_Click);
            // 
            // cmbBodyMode
            // 
            this.cmbBodyMode.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbBodyMode.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbBodyMode.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbBodyMode.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbBodyMode.FormattingEnabled = true;
            this.cmbBodyMode.Location = new System.Drawing.Point(165, 25);
            this.cmbBodyMode.Margin = new System.Windows.Forms.Padding(2);
            this.cmbBodyMode.Name = "cmbBodyMode";
            this.cmbBodyMode.Size = new System.Drawing.Size(188, 25);
            this.cmbBodyMode.TabIndex = 1;
            // 
            // lblBodyMode
            // 
            this.lblBodyMode.AutoSize = true;
            this.lblBodyMode.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblBodyMode.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblBodyMode.Location = new System.Drawing.Point(15, 28);
            this.lblBodyMode.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblBodyMode.Name = "lblBodyMode";
            this.lblBodyMode.Size = new System.Drawing.Size(92, 17);
            this.lblBodyMode.TabIndex = 0;
            this.lblBodyMode.Text = "Body selection";
            // 
            // groupBoxSkeletonConfig
            // 
            this.groupBoxSkeletonConfig.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxSkeletonConfig.Controls.Add(this.skeletonScroll);
            this.groupBoxSkeletonConfig.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxSkeletonConfig.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxSkeletonConfig.Location = new System.Drawing.Point(0, 404);
            this.groupBoxSkeletonConfig.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxSkeletonConfig.Name = "groupBoxSkeletonConfig";
            this.groupBoxSkeletonConfig.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxSkeletonConfig.Size = new System.Drawing.Size(646, 332);
            this.groupBoxSkeletonConfig.TabIndex = 2;
            this.groupBoxSkeletonConfig.TabStop = false;
            this.groupBoxSkeletonConfig.Text = "Skeleton and depth";
            // 
            // skeletonScroll
            // 
            this.skeletonScroll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.skeletonScroll.Controls.Add(this.skeletonSettingsHost);
            this.skeletonScroll.Dock = System.Windows.Forms.DockStyle.Fill;
            this.skeletonScroll.Location = new System.Drawing.Point(2, 20);
            this.skeletonScroll.Margin = new System.Windows.Forms.Padding(2);
            this.skeletonScroll.Name = "skeletonScroll";
            this.skeletonScroll.Size = new System.Drawing.Size(642, 310);
            this.skeletonScroll.TabIndex = 0;
            // 
            // skeletonSettingsHost
            // 
            this.skeletonSettingsHost.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.skeletonSettingsHost.Controls.Add(this.skeletonSettingsConfig);
            this.skeletonSettingsHost.Dock = System.Windows.Forms.DockStyle.Fill;
            this.skeletonSettingsHost.Location = new System.Drawing.Point(0, 0);
            this.skeletonSettingsHost.Margin = new System.Windows.Forms.Padding(2);
            this.skeletonSettingsHost.Name = "skeletonSettingsHost";
            this.skeletonSettingsHost.Size = new System.Drawing.Size(642, 310);
            this.skeletonSettingsHost.TabIndex = 0;
            // 
            // skeletonSettingsConfig
            // 
            this.skeletonSettingsConfig.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.skeletonSettingsConfig.Dock = System.Windows.Forms.DockStyle.Fill;
            this.skeletonSettingsConfig.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.skeletonSettingsConfig.Location = new System.Drawing.Point(0, 0);
            this.skeletonSettingsConfig.Name = "skeletonSettingsConfig";
            this.skeletonSettingsConfig.Size = new System.Drawing.Size(642, 310);
            this.skeletonSettingsConfig.TabIndex = 0;
            // 
            // configRightPanel
            // 
            this.configRightPanel.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.configRightPanel.Controls.Add(this.rightStack);
            this.configRightPanel.Dock = System.Windows.Forms.DockStyle.Fill;
            this.configRightPanel.Location = new System.Drawing.Point(712, 22);
            this.configRightPanel.Margin = new System.Windows.Forms.Padding(2);
            this.configRightPanel.Name = "configRightPanel";
            this.configRightPanel.Size = new System.Drawing.Size(1122, 756);
            this.configRightPanel.TabIndex = 1;
            // 
            // rightStack
            // 
            this.rightStack.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.rightStack.ColumnCount = 1;
            this.rightStack.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.rightStack.Controls.Add(this.groupBoxKinectLive, 0, 0);
            this.rightStack.Controls.Add(this.groupBoxKinectInfo, 0, 1);
            this.rightStack.Controls.Add(this.lblKinectNote, 0, 2);
            this.rightStack.Dock = System.Windows.Forms.DockStyle.Fill;
            this.rightStack.Location = new System.Drawing.Point(0, 0);
            this.rightStack.Margin = new System.Windows.Forms.Padding(0);
            this.rightStack.Name = "rightStack";
            this.rightStack.RowCount = 3;
            this.rightStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 356F));
            this.rightStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.rightStack.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 72F));
            this.rightStack.Size = new System.Drawing.Size(1122, 756);
            this.rightStack.TabIndex = 0;
            // 
            // groupBoxKinectLive
            // 
            this.groupBoxKinectLive.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxKinectLive.Controls.Add(this.imageBoxConfig);
            this.groupBoxKinectLive.Controls.Add(this.lblKinectFps);
            this.groupBoxKinectLive.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxKinectLive.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxKinectLive.Location = new System.Drawing.Point(0, 0);
            this.groupBoxKinectLive.Margin = new System.Windows.Forms.Padding(0, 0, 0, 12);
            this.groupBoxKinectLive.Name = "groupBoxKinectLive";
            this.groupBoxKinectLive.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxKinectLive.Size = new System.Drawing.Size(1122, 344);
            this.groupBoxKinectLive.TabIndex = 0;
            this.groupBoxKinectLive.TabStop = false;
            this.groupBoxKinectLive.Text = "Live Kinect view";
            // 
            // imageBoxConfig
            // 
            this.imageBoxConfig.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.imageBoxConfig.FunctionalMode = Emgu.CV.UI.ImageBox.FunctionalModeOption.Minimum;
            this.imageBoxConfig.Location = new System.Drawing.Point(0, 0);
            this.imageBoxConfig.Margin = new System.Windows.Forms.Padding(2);
            this.imageBoxConfig.Name = "imageBoxConfig";
            this.imageBoxConfig.Size = new System.Drawing.Size(0, 0);
            this.imageBoxConfig.SizeMode = System.Windows.Forms.PictureBoxSizeMode.Zoom;
            this.imageBoxConfig.TabIndex = 2;
            this.imageBoxConfig.TabStop = false;
            // 
            // lblKinectFps
            // 
            this.lblKinectFps.AutoSize = true;
            this.lblKinectFps.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.lblKinectFps.Font = new System.Drawing.Font("Consolas", 8.5F);
            this.lblKinectFps.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblKinectFps.Location = new System.Drawing.Point(10, 26);
            this.lblKinectFps.Margin = new System.Windows.Forms.Padding(0);
            this.lblKinectFps.Name = "lblKinectFps";
            this.lblKinectFps.Padding = new System.Windows.Forms.Padding(3, 1, 3, 1);
            this.lblKinectFps.Size = new System.Drawing.Size(55, 16);
            this.lblKinectFps.TabIndex = 3;
            this.lblKinectFps.Text = "FPS --";
            // 
            // groupBoxKinectInfo
            // 
            this.groupBoxKinectInfo.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxKinectInfo.Controls.Add(this.lblKinectInfo);
            this.groupBoxKinectInfo.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxKinectInfo.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxKinectInfo.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxKinectInfo.Location = new System.Drawing.Point(0, 356);
            this.groupBoxKinectInfo.Margin = new System.Windows.Forms.Padding(0, 0, 0, 12);
            this.groupBoxKinectInfo.Name = "groupBoxKinectInfo";
            this.groupBoxKinectInfo.Padding = new System.Windows.Forms.Padding(12, 4, 12, 4);
            this.groupBoxKinectInfo.Size = new System.Drawing.Size(1122, 316);
            this.groupBoxKinectInfo.TabIndex = 2;
            this.groupBoxKinectInfo.TabStop = false;
            this.groupBoxKinectInfo.Text = "Sensor Information";
            // 
            // lblKinectInfo
            // 
            this.lblKinectInfo.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.lblKinectInfo.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.lblKinectInfo.DetectUrls = false;
            this.lblKinectInfo.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblKinectInfo.Font = new System.Drawing.Font("Consolas", 10F);
            this.lblKinectInfo.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblKinectInfo.Location = new System.Drawing.Point(12, 21);
            this.lblKinectInfo.Margin = new System.Windows.Forms.Padding(2);
            this.lblKinectInfo.Name = "lblKinectInfo";
            this.lblKinectInfo.ReadOnly = true;
            this.lblKinectInfo.ScrollBars = System.Windows.Forms.RichTextBoxScrollBars.Vertical;
            this.lblKinectInfo.Size = new System.Drawing.Size(1098, 291);
            this.lblKinectInfo.TabIndex = 0;
            this.lblKinectInfo.TabStop = false;
            this.lblKinectInfo.Text = "Reading sensor information...";
            // 
            // lblKinectNote
            // 
            this.lblKinectNote.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblKinectNote.Font = new System.Drawing.Font("Segoe UI", 9F, System.Drawing.FontStyle.Italic);
            this.lblKinectNote.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblKinectNote.Location = new System.Drawing.Point(12, 684);
            this.lblKinectNote.Margin = new System.Windows.Forms.Padding(12, 0, 0, 0);
            this.lblKinectNote.Name = "lblKinectNote";
            this.lblKinectNote.Size = new System.Drawing.Size(1110, 72);
            this.lblKinectNote.TabIndex = 3;
            this.lblKinectNote.Text = "Kinect v2 color is fixed at 1920 x 1080 @ 30 Hz at the hardware level. The settin" +
    "gs below scale the display and set the PC-side UI / IK processing rates; they do" +
    " not change the sensor stream.";
            // 
            // servoTabTable
            // 
            this.servoTabTable.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.servoTabTable.ColumnCount = 2;
            this.servoTabTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Absolute, 620F));
            this.servoTabTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.servoTabTable.Controls.Add(this.servoLeftScroll, 0, 0);
            this.servoTabTable.Controls.Add(this.dgvServoConfig, 1, 0);
            this.servoTabTable.Dock = System.Windows.Forms.DockStyle.Fill;
            this.servoTabTable.Location = new System.Drawing.Point(18, 18);
            this.servoTabTable.Margin = new System.Windows.Forms.Padding(0);
            this.servoTabTable.Name = "servoTabTable";
            this.servoTabTable.RowCount = 1;
            this.servoTabTable.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.servoTabTable.Size = new System.Drawing.Size(1856, 800);
            this.servoTabTable.TabIndex = 0;
            // 
            // servoLeftScroll
            // 
            this.servoLeftScroll.AutoScroll = true;
            this.servoLeftScroll.AutoScrollMinSize = new System.Drawing.Size(0, 700);
            this.servoLeftScroll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.servoLeftScroll.Controls.Add(this.groupBoxOutput);
            this.servoLeftScroll.Controls.Add(this.groupBoxSerial);
            this.servoLeftScroll.Dock = System.Windows.Forms.DockStyle.Fill;
            this.servoLeftScroll.Location = new System.Drawing.Point(0, 0);
            this.servoLeftScroll.Margin = new System.Windows.Forms.Padding(0, 0, 15, 0);
            this.servoLeftScroll.Name = "servoLeftScroll";
            this.servoLeftScroll.Size = new System.Drawing.Size(605, 800);
            this.servoLeftScroll.TabIndex = 3;
            // 
            // groupBoxOutput
            // 
            this.groupBoxOutput.Anchor = ((System.Windows.Forms.AnchorStyles)(((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Left) 
            | System.Windows.Forms.AnchorStyles.Right)));
            this.groupBoxOutput.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxOutput.Controls.Add(this.lblReachStatus2);
            this.groupBoxOutput.Controls.Add(this.lblTrackingStatus2);
            this.groupBoxOutput.Controls.Add(this.lblCalibrationStatus2);
            this.groupBoxOutput.Controls.Add(this.btnApplyConfig);
            this.groupBoxOutput.Controls.Add(this.btnEstop);
            this.groupBoxOutput.Controls.Add(this.btnCalibrate);
            this.groupBoxOutput.Controls.Add(this.btnLoadConfig);
            this.groupBoxOutput.Controls.Add(this.btnSaveConfig);
            this.groupBoxOutput.Controls.Add(this.lblCalibrationNote);
            this.groupBoxOutput.Controls.Add(this.chkOutput);
            this.groupBoxOutput.Controls.Add(this.lblConfigFiles);
            this.groupBoxOutput.Controls.Add(this.lstConfigFiles);
            this.groupBoxOutput.Controls.Add(this.lblConfigName);
            this.groupBoxOutput.Controls.Add(this.txtConfigName);
            this.groupBoxOutput.Controls.Add(this.btnSaveConfigAs);
            this.groupBoxOutput.Controls.Add(this.lblConfigFolder);
            this.groupBoxOutput.Controls.Add(this.lblParkSpeed);
            this.groupBoxOutput.Controls.Add(this.numParkSpeed);
            this.groupBoxOutput.Controls.Add(this.lblParkSpeedUnit);
            this.groupBoxOutput.Controls.Add(this.lblParkAccel);
            this.groupBoxOutput.Controls.Add(this.numParkAccel);
            this.groupBoxOutput.Controls.Add(this.lblParkAccelUnit);
            this.groupBoxOutput.Controls.Add(this.lblLinkTimeout);
            this.groupBoxOutput.Controls.Add(this.numLinkTimeout);
            this.groupBoxOutput.Controls.Add(this.lblLinkTimeoutUnit);
            this.groupBoxOutput.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxOutput.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxOutput.Location = new System.Drawing.Point(20, 200);
            this.groupBoxOutput.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxOutput.Name = "groupBoxOutput";
            this.groupBoxOutput.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxOutput.Size = new System.Drawing.Size(565, 490);
            this.groupBoxOutput.TabIndex = 1;
            this.groupBoxOutput.TabStop = false;
            this.groupBoxOutput.Text = "Output & Conditioning";
            // 
            // lblReachStatus2
            // 
            this.lblReachStatus2.AutoSize = true;
            this.lblReachStatus2.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblReachStatus2.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblReachStatus2.Location = new System.Drawing.Point(20, 218);
            this.lblReachStatus2.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblReachStatus2.Name = "lblReachStatus2";
            this.lblReachStatus2.Size = new System.Drawing.Size(50, 15);
            this.lblReachStatus2.TabIndex = 6;
            this.lblReachStatus2.Text = "Reach: -";
            // 
            // lblTrackingStatus2
            // 
            this.lblTrackingStatus2.AutoSize = true;
            this.lblTrackingStatus2.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblTrackingStatus2.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblTrackingStatus2.Location = new System.Drawing.Point(20, 194);
            this.lblTrackingStatus2.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblTrackingStatus2.Name = "lblTrackingStatus2";
            this.lblTrackingStatus2.Size = new System.Drawing.Size(63, 15);
            this.lblTrackingStatus2.TabIndex = 5;
            this.lblTrackingStatus2.Text = "Tracking: -";
            // 
            // lblCalibrationStatus2
            // 
            this.lblCalibrationStatus2.AutoSize = true;
            this.lblCalibrationStatus2.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblCalibrationStatus2.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblCalibrationStatus2.Location = new System.Drawing.Point(20, 170);
            this.lblCalibrationStatus2.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblCalibrationStatus2.Name = "lblCalibrationStatus2";
            this.lblCalibrationStatus2.Size = new System.Drawing.Size(76, 15);
            this.lblCalibrationStatus2.TabIndex = 4;
            this.lblCalibrationStatus2.Text = "Calibration: -";
            // 
            // btnApplyConfig
            // 
            this.btnApplyConfig.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnApplyConfig.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnApplyConfig.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnApplyConfig.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnApplyConfig.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnApplyConfig.Location = new System.Drawing.Point(330, 84);
            this.btnApplyConfig.Margin = new System.Windows.Forms.Padding(2);
            this.btnApplyConfig.Name = "btnApplyConfig";
            this.btnApplyConfig.Size = new System.Drawing.Size(140, 32);
            this.btnApplyConfig.TabIndex = 3;
            this.btnApplyConfig.Text = "Apply Servo Config";
            this.btnApplyConfig.UseVisualStyleBackColor = false;
            this.btnApplyConfig.Click += new System.EventHandler(this.btnApplyConfig_Click);
            // 
            // btnEstop
            // 
            this.btnEstop.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(107)))), ((int)(((byte)(90)))));
            this.btnEstop.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(107)))), ((int)(((byte)(90)))));
            this.btnEstop.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnEstop.Font = new System.Drawing.Font("Segoe UI Semibold", 9.5F);
            this.btnEstop.ForeColor = System.Drawing.Color.White;
            this.btnEstop.Location = new System.Drawing.Point(170, 84);
            this.btnEstop.Margin = new System.Windows.Forms.Padding(2);
            this.btnEstop.Name = "btnEstop";
            this.btnEstop.Size = new System.Drawing.Size(140, 32);
            this.btnEstop.TabIndex = 2;
            this.btnEstop.Text = "E-STOP / Neutral";
            this.btnEstop.UseVisualStyleBackColor = false;
            this.btnEstop.Click += new System.EventHandler(this.btnEstop_Click);
            // 
            // btnCalibrate
            // 
            this.btnCalibrate.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnCalibrate.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnCalibrate.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnCalibrate.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnCalibrate.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnCalibrate.Location = new System.Drawing.Point(20, 84);
            this.btnCalibrate.Margin = new System.Windows.Forms.Padding(2);
            this.btnCalibrate.Name = "btnCalibrate";
            this.btnCalibrate.Size = new System.Drawing.Size(140, 32);
            this.btnCalibrate.TabIndex = 1;
            this.btnCalibrate.Text = "Calibrate";
            this.btnCalibrate.UseVisualStyleBackColor = false;
            this.btnCalibrate.Click += new System.EventHandler(this.btnCalibrate_Click);
            // 
            // btnLoadConfig
            // 
            this.btnLoadConfig.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnLoadConfig.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnLoadConfig.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnLoadConfig.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnLoadConfig.Location = new System.Drawing.Point(170, 260);
            this.btnLoadConfig.Name = "btnLoadConfig";
            this.btnLoadConfig.Size = new System.Drawing.Size(140, 28);
            this.btnLoadConfig.TabIndex = 11;
            this.btnLoadConfig.Text = "Load config";
            this.btnLoadConfig.UseVisualStyleBackColor = false;
            // 
            // btnSaveConfig
            // 
            this.btnSaveConfig.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnSaveConfig.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnSaveConfig.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnSaveConfig.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnSaveConfig.Location = new System.Drawing.Point(20, 260);
            this.btnSaveConfig.Name = "btnSaveConfig";
            this.btnSaveConfig.Size = new System.Drawing.Size(140, 28);
            this.btnSaveConfig.TabIndex = 10;
            this.btnSaveConfig.Text = "Save config";
            this.btnSaveConfig.UseVisualStyleBackColor = false;
            // 
            // lblCalibrationNote
            // 
            this.lblCalibrationNote.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblCalibrationNote.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblCalibrationNote.Location = new System.Drawing.Point(20, 128);
            this.lblCalibrationNote.Name = "lblCalibrationNote";
            this.lblCalibrationNote.Size = new System.Drawing.Size(520, 34);
            this.lblCalibrationNote.TabIndex = 9;
            this.lblCalibrationNote.Text = "Calibration only shifts the angle origin, from an arms-forward capture. The refer" +
    "ence math is the primary path; use Calibrate as the last resort.";
            // 
            // chkOutput
            // 
            this.chkOutput.AutoSize = true;
            this.chkOutput.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.chkOutput.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.chkOutput.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.chkOutput.Location = new System.Drawing.Point(20, 20);
            this.chkOutput.Margin = new System.Windows.Forms.Padding(2);
            this.chkOutput.Name = "chkOutput";
            this.chkOutput.Size = new System.Drawing.Size(144, 21);
            this.chkOutput.TabIndex = 0;
            this.chkOutput.Text = "Enable angle output";
            this.chkOutput.UseVisualStyleBackColor = false;
            this.chkOutput.CheckedChanged += new System.EventHandler(this.chkOutput_CheckedChanged);
            // 
            // lblConfigFiles
            // 
            this.lblConfigFiles.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(200)))), ((int)(((byte)(205)))), ((int)(((byte)(210)))));
            this.lblConfigFiles.Location = new System.Drawing.Point(15, 298);
            this.lblConfigFiles.Name = "lblConfigFiles";
            this.lblConfigFiles.Size = new System.Drawing.Size(300, 18);
            this.lblConfigFiles.TabIndex = 14;
            this.lblConfigFiles.Text = "Config files";
            // 
            // lstConfigFiles
            // 
            this.lstConfigFiles.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.lstConfigFiles.BorderStyle = System.Windows.Forms.BorderStyle.FixedSingle;
            this.lstConfigFiles.Font = new System.Drawing.Font("Consolas", 10F);
            this.lstConfigFiles.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lstConfigFiles.FormattingEnabled = true;
            this.lstConfigFiles.IntegralHeight = false;
            this.lstConfigFiles.ItemHeight = 15;
            this.lstConfigFiles.Location = new System.Drawing.Point(15, 318);
            this.lstConfigFiles.Name = "lstConfigFiles";
            this.lstConfigFiles.Size = new System.Drawing.Size(300, 140);
            this.lstConfigFiles.TabIndex = 15;
            // 
            // lblConfigName
            // 
            this.lblConfigName.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(200)))), ((int)(((byte)(205)))), ((int)(((byte)(210)))));
            this.lblConfigName.Location = new System.Drawing.Point(330, 298);
            this.lblConfigName.Name = "lblConfigName";
            this.lblConfigName.Size = new System.Drawing.Size(215, 18);
            this.lblConfigName.TabIndex = 16;
            this.lblConfigName.Text = "File name";
            // 
            // txtConfigName
            // 
            this.txtConfigName.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.txtConfigName.BorderStyle = System.Windows.Forms.BorderStyle.FixedSingle;
            this.txtConfigName.Font = new System.Drawing.Font("Consolas", 10F);
            this.txtConfigName.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.txtConfigName.Location = new System.Drawing.Point(330, 318);
            this.txtConfigName.Name = "txtConfigName";
            this.txtConfigName.Size = new System.Drawing.Size(215, 23);
            this.txtConfigName.TabIndex = 17;
            // 
            // btnSaveConfigAs
            // 
            this.btnSaveConfigAs.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnSaveConfigAs.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnSaveConfigAs.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnSaveConfigAs.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnSaveConfigAs.Location = new System.Drawing.Point(330, 350);
            this.btnSaveConfigAs.Name = "btnSaveConfigAs";
            this.btnSaveConfigAs.Size = new System.Drawing.Size(140, 28);
            this.btnSaveConfigAs.TabIndex = 18;
            this.btnSaveConfigAs.Text = "Save As";
            this.btnSaveConfigAs.UseVisualStyleBackColor = false;
            // 
            // lblConfigFolder
            // 
            this.lblConfigFolder.Font = new System.Drawing.Font("Consolas", 8.5F);
            this.lblConfigFolder.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(150)))), ((int)(((byte)(155)))), ((int)(((byte)(160)))));
            this.lblConfigFolder.Location = new System.Drawing.Point(330, 386);
            this.lblConfigFolder.Name = "lblConfigFolder";
            this.lblConfigFolder.Size = new System.Drawing.Size(220, 72);
            this.lblConfigFolder.TabIndex = 19;
            this.lblConfigFolder.Text = "bin\\Demos\\servo-config";
            // 
            // lblParkSpeed
            // 
            this.lblParkSpeed.AutoSize = true;
            this.lblParkSpeed.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblParkSpeed.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblParkSpeed.Location = new System.Drawing.Point(20, 47);
            this.lblParkSpeed.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblParkSpeed.Name = "lblParkSpeed";
            this.lblParkSpeed.Size = new System.Drawing.Size(88, 15);
            this.lblParkSpeed.TabIndex = 20;
            this.lblParkSpeed.Text = "Min park speed";
            // 
            // numParkSpeed
            // 
            this.numParkSpeed.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numParkSpeed.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numParkSpeed.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numParkSpeed.Location = new System.Drawing.Point(124, 43);
            this.numParkSpeed.Margin = new System.Windows.Forms.Padding(2);
            this.numParkSpeed.Maximum = new decimal(new int[] {
            400,
            0,
            0,
            0});
            this.numParkSpeed.Name = "numParkSpeed";
            this.numParkSpeed.Size = new System.Drawing.Size(52, 24);
            this.numParkSpeed.TabIndex = 21;
            this.numParkSpeed.Value = new decimal(new int[] {
            30,
            0,
            0,
            0});
            // 
            // lblParkSpeedUnit
            // 
            this.lblParkSpeedUnit.AutoSize = true;
            this.lblParkSpeedUnit.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblParkSpeedUnit.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblParkSpeedUnit.Location = new System.Drawing.Point(180, 47);
            this.lblParkSpeedUnit.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblParkSpeedUnit.Name = "lblParkSpeedUnit";
            this.lblParkSpeedUnit.Size = new System.Drawing.Size(50, 15);
            this.lblParkSpeedUnit.TabIndex = 22;
            this.lblParkSpeedUnit.Text = "unit/sec";
            // 
            // lblParkAccel
            // 
            this.lblParkAccel.AutoSize = true;
            this.lblParkAccel.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblParkAccel.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblParkAccel.Location = new System.Drawing.Point(240, 47);
            this.lblParkAccel.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblParkAccel.Name = "lblParkAccel";
            this.lblParkAccel.Size = new System.Drawing.Size(60, 15);
            this.lblParkAccel.TabIndex = 23;
            this.lblParkAccel.Text = "Park accel";
            // 
            // numParkAccel
            // 
            this.numParkAccel.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numParkAccel.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numParkAccel.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numParkAccel.Location = new System.Drawing.Point(310, 43);
            this.numParkAccel.Margin = new System.Windows.Forms.Padding(2);
            this.numParkAccel.Maximum = new decimal(new int[] {
            200,
            0,
            0,
            0});
            this.numParkAccel.Minimum = new decimal(new int[] {
            10,
            0,
            0,
            0});
            this.numParkAccel.Name = "numParkAccel";
            this.numParkAccel.Size = new System.Drawing.Size(48, 24);
            this.numParkAccel.TabIndex = 24;
            this.numParkAccel.Value = new decimal(new int[] {
            100,
            0,
            0,
            0});
            // 
            // lblParkAccelUnit
            // 
            this.lblParkAccelUnit.AutoSize = true;
            this.lblParkAccelUnit.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblParkAccelUnit.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblParkAccelUnit.Location = new System.Drawing.Point(362, 47);
            this.lblParkAccelUnit.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblParkAccelUnit.Name = "lblParkAccelUnit";
            this.lblParkAccelUnit.Size = new System.Drawing.Size(17, 15);
            this.lblParkAccelUnit.TabIndex = 25;
            this.lblParkAccelUnit.Text = "%";
            // 
            // lblLinkTimeout
            // 
            this.lblLinkTimeout.AutoSize = true;
            this.lblLinkTimeout.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblLinkTimeout.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblLinkTimeout.Location = new System.Drawing.Point(384, 47);
            this.lblLinkTimeout.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblLinkTimeout.Name = "lblLinkTimeout";
            this.lblLinkTimeout.Size = new System.Drawing.Size(74, 15);
            this.lblLinkTimeout.TabIndex = 26;
            this.lblLinkTimeout.Text = "Link timeout";
            // 
            // numLinkTimeout
            // 
            this.numLinkTimeout.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.numLinkTimeout.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.numLinkTimeout.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.numLinkTimeout.Location = new System.Drawing.Point(462, 43);
            this.numLinkTimeout.Margin = new System.Windows.Forms.Padding(2);
            this.numLinkTimeout.Maximum = new decimal(new int[] {
            5000,
            0,
            0,
            0});
            this.numLinkTimeout.Minimum = new decimal(new int[] {
            200,
            0,
            0,
            0});
            this.numLinkTimeout.Name = "numLinkTimeout";
            this.numLinkTimeout.Size = new System.Drawing.Size(56, 24);
            this.numLinkTimeout.TabIndex = 27;
            this.numLinkTimeout.Value = new decimal(new int[] {
            1000,
            0,
            0,
            0});
            // 
            // lblLinkTimeoutUnit
            // 
            this.lblLinkTimeoutUnit.AutoSize = true;
            this.lblLinkTimeoutUnit.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblLinkTimeoutUnit.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblLinkTimeoutUnit.Location = new System.Drawing.Point(522, 47);
            this.lblLinkTimeoutUnit.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblLinkTimeoutUnit.Name = "lblLinkTimeoutUnit";
            this.lblLinkTimeoutUnit.Size = new System.Drawing.Size(23, 15);
            this.lblLinkTimeoutUnit.TabIndex = 28;
            this.lblLinkTimeoutUnit.Text = "ms";
            // 
            // groupBoxSerial
            // 
            this.groupBoxSerial.Anchor = ((System.Windows.Forms.AnchorStyles)(((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Left) 
            | System.Windows.Forms.AnchorStyles.Right)));
            this.groupBoxSerial.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxSerial.Controls.Add(this.lblSerialStatus);
            this.groupBoxSerial.Controls.Add(this.btnDisconnect);
            this.groupBoxSerial.Controls.Add(this.btnConnect);
            this.groupBoxSerial.Controls.Add(this.btnRefreshPorts);
            this.groupBoxSerial.Controls.Add(this.cmbBaud);
            this.groupBoxSerial.Controls.Add(this.cmbPort);
            this.groupBoxSerial.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxSerial.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxSerial.Location = new System.Drawing.Point(20, 20);
            this.groupBoxSerial.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxSerial.Name = "groupBoxSerial";
            this.groupBoxSerial.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxSerial.Size = new System.Drawing.Size(565, 160);
            this.groupBoxSerial.TabIndex = 0;
            this.groupBoxSerial.TabStop = false;
            this.groupBoxSerial.Text = "Serial Connection";
            // 
            // lblSerialStatus
            // 
            this.lblSerialStatus.AutoSize = true;
            this.lblSerialStatus.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.lblSerialStatus.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblSerialStatus.Location = new System.Drawing.Point(15, 116);
            this.lblSerialStatus.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblSerialStatus.Name = "lblSerialStatus";
            this.lblSerialStatus.Size = new System.Drawing.Size(113, 15);
            this.lblSerialStatus.TabIndex = 5;
            this.lblSerialStatus.Text = "Serial: Disconnected";
            // 
            // btnDisconnect
            // 
            this.btnDisconnect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnDisconnect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnDisconnect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnDisconnect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnDisconnect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnDisconnect.Location = new System.Drawing.Point(139, 80);
            this.btnDisconnect.Margin = new System.Windows.Forms.Padding(2);
            this.btnDisconnect.Name = "btnDisconnect";
            this.btnDisconnect.Size = new System.Drawing.Size(112, 26);
            this.btnDisconnect.TabIndex = 4;
            this.btnDisconnect.Text = "Disconnect";
            this.btnDisconnect.UseVisualStyleBackColor = false;
            this.btnDisconnect.Click += new System.EventHandler(this.btnDisconnect_Click);
            // 
            // btnConnect
            // 
            this.btnConnect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnConnect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnConnect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnConnect.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnConnect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnConnect.Location = new System.Drawing.Point(15, 80);
            this.btnConnect.Margin = new System.Windows.Forms.Padding(2);
            this.btnConnect.Name = "btnConnect";
            this.btnConnect.Size = new System.Drawing.Size(112, 26);
            this.btnConnect.TabIndex = 3;
            this.btnConnect.Text = "Connect";
            this.btnConnect.UseVisualStyleBackColor = false;
            this.btnConnect.Click += new System.EventHandler(this.btnConnect_Click);
            // 
            // btnRefreshPorts
            // 
            this.btnRefreshPorts.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnRefreshPorts.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnRefreshPorts.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnRefreshPorts.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.btnRefreshPorts.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnRefreshPorts.Location = new System.Drawing.Point(424, 32);
            this.btnRefreshPorts.Margin = new System.Windows.Forms.Padding(2);
            this.btnRefreshPorts.Name = "btnRefreshPorts";
            this.btnRefreshPorts.Size = new System.Drawing.Size(112, 27);
            this.btnRefreshPorts.TabIndex = 2;
            this.btnRefreshPorts.Text = "Refresh Ports";
            this.btnRefreshPorts.UseVisualStyleBackColor = false;
            this.btnRefreshPorts.Click += new System.EventHandler(this.btnRefreshPorts_Click);
            // 
            // cmbBaud
            // 
            this.cmbBaud.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbBaud.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbBaud.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbBaud.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbBaud.FormattingEnabled = true;
            this.cmbBaud.Location = new System.Drawing.Point(325, 32);
            this.cmbBaud.Margin = new System.Windows.Forms.Padding(2);
            this.cmbBaud.Name = "cmbBaud";
            this.cmbBaud.Size = new System.Drawing.Size(91, 25);
            this.cmbBaud.TabIndex = 1;
            // 
            // cmbPort
            // 
            this.cmbPort.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbPort.DrawMode = System.Windows.Forms.DrawMode.OwnerDrawFixed;
            this.cmbPort.DropDownStyle = System.Windows.Forms.ComboBoxStyle.DropDownList;
            this.cmbPort.DropDownWidth = 360;
            this.cmbPort.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbPort.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.cmbPort.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbPort.FormattingEnabled = true;
            this.cmbPort.IntegralHeight = false;
            this.cmbPort.ItemHeight = 40;
            this.cmbPort.Location = new System.Drawing.Point(15, 24);
            this.cmbPort.Margin = new System.Windows.Forms.Padding(2);
            this.cmbPort.Name = "cmbPort";
            this.cmbPort.Ports = new robotics_control.McuPort[0];
            this.cmbPort.Size = new System.Drawing.Size(300, 46);
            this.cmbPort.TabIndex = 0;
            // 
            // dgvServoConfig
            // 
            this.dgvServoConfig.AllowUserToAddRows = false;
            this.dgvServoConfig.AllowUserToDeleteRows = false;
            dataGridViewCellStyle1.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(39)))), ((int)(((byte)(39)))), ((int)(((byte)(42)))));
            dataGridViewCellStyle1.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.dgvServoConfig.AlternatingRowsDefaultCellStyle = dataGridViewCellStyle1;
            this.dgvServoConfig.BackgroundColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            dataGridViewCellStyle2.Alignment = System.Windows.Forms.DataGridViewContentAlignment.MiddleLeft;
            dataGridViewCellStyle2.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            dataGridViewCellStyle2.Font = new System.Drawing.Font("Segoe UI", 9F);
            dataGridViewCellStyle2.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            dataGridViewCellStyle2.SelectionBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            dataGridViewCellStyle2.SelectionForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            dataGridViewCellStyle2.WrapMode = System.Windows.Forms.DataGridViewTriState.True;
            this.dgvServoConfig.ColumnHeadersDefaultCellStyle = dataGridViewCellStyle2;
            this.dgvServoConfig.ColumnHeadersHeightSizeMode = System.Windows.Forms.DataGridViewColumnHeadersHeightSizeMode.AutoSize;
            this.dgvServoConfig.Columns.AddRange(new System.Windows.Forms.DataGridViewColumn[] {
            this.ColIndex,
            this.ColServo,
            this.ColPin,
            this.ColMin,
            this.ColMax,
            this.ColServoMin,
            this.ColServoMax,
            this.ColServoNeutral,
            this.ColSpeed,
            this.ColAccel,
            this.ColTau,
            this.ColDeadband,
            this.ColSatEnabled,
            this.ColSatMin,
            this.ColSatMax,
            this.ColSatTarget,
            this.ColSourceTail,
            this.ColSourceHead,
            this.ColTargetTail,
            this.ColTargetHead});
            dataGridViewCellStyle3.Alignment = System.Windows.Forms.DataGridViewContentAlignment.MiddleLeft;
            dataGridViewCellStyle3.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            dataGridViewCellStyle3.Font = new System.Drawing.Font("Segoe UI", 9F);
            dataGridViewCellStyle3.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            dataGridViewCellStyle3.SelectionBackColor = System.Drawing.SystemColors.Highlight;
            dataGridViewCellStyle3.SelectionForeColor = System.Drawing.SystemColors.HighlightText;
            dataGridViewCellStyle3.WrapMode = System.Windows.Forms.DataGridViewTriState.False;
            this.dgvServoConfig.DefaultCellStyle = dataGridViewCellStyle3;
            this.dgvServoConfig.Dock = System.Windows.Forms.DockStyle.Fill;
            this.dgvServoConfig.EnableHeadersVisualStyles = false;
            this.dgvServoConfig.Font = new System.Drawing.Font("Segoe UI", 9F);
            this.dgvServoConfig.GridColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.dgvServoConfig.Location = new System.Drawing.Point(635, 0);
            this.dgvServoConfig.Margin = new System.Windows.Forms.Padding(15, 0, 0, 0);
            this.dgvServoConfig.Name = "dgvServoConfig";
            this.dgvServoConfig.RowHeadersVisible = false;
            this.dgvServoConfig.Size = new System.Drawing.Size(1221, 800);
            this.dgvServoConfig.TabIndex = 2;
            // 
            // _appHeader
            // 
            this._appHeader.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(37)))), ((int)(((byte)(37)))), ((int)(((byte)(38)))));
            this._appHeader.Controls.Add(this.headerTitle);
            this._appHeader.Controls.Add(this.headerSubtitle);
            this._appHeader.Controls.Add(this._headerProfile);
            this._appHeader.Controls.Add(this._headerSensor);
            this._appHeader.Controls.Add(this._headerMcu);
            this._appHeader.Controls.Add(this.btnMcuConnect);
            this._appHeader.Controls.Add(this.btnFreeze);
            this._appHeader.Controls.Add(this.btnShot);
            this._appHeader.Dock = System.Windows.Forms.DockStyle.Top;
            this._appHeader.Location = new System.Drawing.Point(0, 0);
            this._appHeader.Margin = new System.Windows.Forms.Padding(2);
            this._appHeader.Name = "_appHeader";
            this._appHeader.Size = new System.Drawing.Size(1900, 116);
            this._appHeader.TabIndex = 1;
            // 
            // headerTitle
            // 
            this.headerTitle.AutoSize = true;
            this.headerTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.headerTitle.Location = new System.Drawing.Point(22, 10);
            this.headerTitle.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.headerTitle.Name = "headerTitle";
            this.headerTitle.Size = new System.Drawing.Size(93, 13);
            this.headerTitle.TabIndex = 0;
            this.headerTitle.Text = "RIGHT SHOULDER";
            // 
            // headerSubtitle
            // 
            this.headerSubtitle.AutoSize = true;
            this.headerSubtitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.headerSubtitle.Location = new System.Drawing.Point(24, 48);
            this.headerSubtitle.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.headerSubtitle.Name = "headerSubtitle";
            this.headerSubtitle.Size = new System.Drawing.Size(273, 13);
            this.headerSubtitle.TabIndex = 1;
            this.headerSubtitle.Visible = false;
            // 
            // _headerProfile
            // 
            this._headerProfile.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this._headerProfile.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this._headerProfile.Location = new System.Drawing.Point(1540, 16);
            this._headerProfile.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this._headerProfile.Name = "_headerProfile";
            this._headerProfile.Size = new System.Drawing.Size(338, 18);
            this._headerProfile.TabIndex = 2;
            this._headerProfile.TextAlign = System.Drawing.ContentAlignment.MiddleRight;
            // 
            // _headerSensor
            // 
            this._headerSensor.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this._headerSensor.AutoEllipsis = true;
            this._headerSensor.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this._headerSensor.Location = new System.Drawing.Point(1540, 42);
            this._headerSensor.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this._headerSensor.Name = "_headerSensor";
            this._headerSensor.Size = new System.Drawing.Size(338, 16);
            this._headerSensor.TabIndex = 3;
            this._headerSensor.Text = "Kinect v2 / starting";
            this._headerSensor.TextAlign = System.Drawing.ContentAlignment.MiddleRight;
            // 
            // _headerMcu
            // 
            this._headerMcu.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this._headerMcu.AutoEllipsis = true;
            this._headerMcu.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this._headerMcu.Location = new System.Drawing.Point(1540, 64);
            this._headerMcu.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this._headerMcu.Name = "_headerMcu";
            this._headerMcu.Size = new System.Drawing.Size(338, 16);
            this._headerMcu.TabIndex = 9;
            this._headerMcu.Text = "MCU / waiting";
            this._headerMcu.TextAlign = System.Drawing.ContentAlignment.MiddleRight;
            // 
            // btnMcuConnect
            // 
            this.btnMcuConnect.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this.btnMcuConnect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnMcuConnect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnMcuConnect.FlatAppearance.MouseDownBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.btnMcuConnect.FlatAppearance.MouseOverBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.btnMcuConnect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnMcuConnect.Font = new System.Drawing.Font("Segoe UI", 8.5F);
            this.btnMcuConnect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnMcuConnect.Location = new System.Drawing.Point(1554, 84);
            this.btnMcuConnect.Name = "btnMcuConnect";
            this.btnMcuConnect.Size = new System.Drawing.Size(104, 24);
            this.btnMcuConnect.TabIndex = 6;
            this.btnMcuConnect.Text = "Connect MCU";
            this.btnMcuConnect.UseVisualStyleBackColor = false;
            this.btnMcuConnect.Click += new System.EventHandler(this.btnMcuConnect_Click);
            // 
            // btnFreeze
            // 
            this.btnFreeze.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this.btnFreeze.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnFreeze.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnFreeze.FlatAppearance.MouseDownBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.btnFreeze.FlatAppearance.MouseOverBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.btnFreeze.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnFreeze.Font = new System.Drawing.Font("Segoe UI", 8.5F);
            this.btnFreeze.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnFreeze.Location = new System.Drawing.Point(1668, 84);
            this.btnFreeze.Name = "btnFreeze";
            this.btnFreeze.Size = new System.Drawing.Size(100, 24);
            this.btnFreeze.TabIndex = 5;
            this.btnFreeze.Text = "Freeze";
            this.btnFreeze.UseVisualStyleBackColor = false;
            // 
            // btnShot
            // 
            this.btnShot.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this.btnShot.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnShot.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnShot.FlatAppearance.MouseDownBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.btnShot.FlatAppearance.MouseOverBackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.btnShot.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnShot.Font = new System.Drawing.Font("Segoe UI", 8.5F);
            this.btnShot.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnShot.Location = new System.Drawing.Point(1778, 84);
            this.btnShot.Name = "btnShot";
            this.btnShot.Size = new System.Drawing.Size(100, 24);
            this.btnShot.TabIndex = 4;
            this.btnShot.Text = "Screenshot";
            this.btnShot.UseVisualStyleBackColor = false;
            // 
            // _statusRail
            // 
            this._statusRail.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(37)))), ((int)(((byte)(37)))), ((int)(((byte)(38)))));
            this._statusRail.Controls.Add(this.statusRailTitle);
            this._statusRail.Controls.Add(this.lblCalibrationStatus);
            this._statusRail.Controls.Add(this.lblTrackingStatus);
            this._statusRail.Controls.Add(this.lblReachStatus);
            this._statusRail.Controls.Add(this._btnCalibrateTracking);
            this._statusRail.Dock = System.Windows.Forms.DockStyle.Fill;
            this._statusRail.Location = new System.Drawing.Point(0, 674);
            this._statusRail.Margin = new System.Windows.Forms.Padding(0);
            this._statusRail.Name = "_statusRail";
            this._statusRail.Size = new System.Drawing.Size(604, 94);
            this._statusRail.TabIndex = 1;
            // 
            // statusRailTitle
            // 
            this.statusRailTitle.AutoSize = true;
            this.statusRailTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.statusRailTitle.Location = new System.Drawing.Point(15, 6);
            this.statusRailTitle.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.statusRailTitle.Name = "statusRailTitle";
            this.statusRailTitle.Size = new System.Drawing.Size(87, 19);
            this.statusRailTitle.TabIndex = 0;
            this.statusRailTitle.Text = "System state";
            // 
            // lblCalibrationStatus
            // 
            this.lblCalibrationStatus.AutoSize = true;
            this.lblCalibrationStatus.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblCalibrationStatus.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblCalibrationStatus.Location = new System.Drawing.Point(15, 28);
            this.lblCalibrationStatus.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblCalibrationStatus.Name = "lblCalibrationStatus";
            this.lblCalibrationStatus.Size = new System.Drawing.Size(83, 17);
            this.lblCalibrationStatus.TabIndex = 6;
            this.lblCalibrationStatus.Text = "Calibration: -";
            // 
            // lblTrackingStatus
            // 
            this.lblTrackingStatus.AutoSize = true;
            this.lblTrackingStatus.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblTrackingStatus.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblTrackingStatus.Location = new System.Drawing.Point(15, 47);
            this.lblTrackingStatus.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblTrackingStatus.Name = "lblTrackingStatus";
            this.lblTrackingStatus.Size = new System.Drawing.Size(68, 17);
            this.lblTrackingStatus.TabIndex = 7;
            this.lblTrackingStatus.Text = "Tracking: -";
            // 
            // lblReachStatus
            // 
            this.lblReachStatus.AutoSize = true;
            this.lblReachStatus.Font = new System.Drawing.Font("Segoe UI", 9.5F);
            this.lblReachStatus.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblReachStatus.Location = new System.Drawing.Point(15, 67);
            this.lblReachStatus.Margin = new System.Windows.Forms.Padding(2, 0, 2, 0);
            this.lblReachStatus.Name = "lblReachStatus";
            this.lblReachStatus.Size = new System.Drawing.Size(55, 17);
            this.lblReachStatus.TabIndex = 8;
            this.lblReachStatus.Text = "Reach: -";
            // 
            // _btnCalibrateTracking
            // 
            this._btnCalibrateTracking.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Right)));
            this._btnCalibrateTracking.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this._btnCalibrateTracking.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this._btnCalibrateTracking.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this._btnCalibrateTracking.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this._btnCalibrateTracking.Location = new System.Drawing.Point(978, 5);
            this._btnCalibrateTracking.Margin = new System.Windows.Forms.Padding(2);
            this._btnCalibrateTracking.Name = "_btnCalibrateTracking";
            this._btnCalibrateTracking.Size = new System.Drawing.Size(124, 24);
            this._btnCalibrateTracking.TabIndex = 9;
            this._btnCalibrateTracking.Text = "Calibrate (arms fwd)";
            this._btnCalibrateTracking.UseVisualStyleBackColor = false;
            // 
            // jointTable
            // 
            this.jointTable.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.jointTable.ColumnCount = 3;
            this.jointTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 45F));
            this.jointTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 31F));
            this.jointTable.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 24F));
            this.jointTable.Controls.Add(this.jointLeft, 0, 0);
            this.jointTable.Controls.Add(this.jointRight, 1, 0);
            this.jointTable.Controls.Add(this.jointFarRight, 2, 0);
            this.jointTable.Dock = System.Windows.Forms.DockStyle.Fill;
            this.jointTable.Location = new System.Drawing.Point(18, 18);
            this.jointTable.Margin = new System.Windows.Forms.Padding(0);
            this.jointTable.Name = "jointTable";
            this.jointTable.Padding = new System.Windows.Forms.Padding(15, 16, 15, 16);
            this.jointTable.RowCount = 1;
            this.jointTable.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.jointTable.Size = new System.Drawing.Size(1856, 800);
            this.jointTable.TabIndex = 0;
            // 
            // jointLeft
            // 
            this.jointLeft.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.jointLeft.ColumnCount = 1;
            this.jointLeft.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.jointLeft.Controls.Add(this.groupBoxCamera, 0, 0);
            this.jointLeft.Controls.Add(this.lblCameraHint, 0, 1);
            this.jointLeft.Controls.Add(this.groupBoxJointViz, 0, 2);
            this.jointLeft.Dock = System.Windows.Forms.DockStyle.Fill;
            this.jointLeft.Location = new System.Drawing.Point(15, 16);
            this.jointLeft.Margin = new System.Windows.Forms.Padding(0);
            this.jointLeft.Name = "jointLeft";
            this.jointLeft.RowCount = 3;
            this.jointLeft.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 50F));
            this.jointLeft.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 23F));
            this.jointLeft.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 50F));
            this.jointLeft.Size = new System.Drawing.Size(839, 768);
            this.jointLeft.TabIndex = 0;
            // 
            // groupBoxCamera
            // 
            this.groupBoxCamera.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxCamera.Controls.Add(this.btnJointConnect);
            this.groupBoxCamera.Controls.Add(this.imageBox2);
            this.groupBoxCamera.Controls.Add(this.lblCameraFps);
            this.groupBoxCamera.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxCamera.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxCamera.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxCamera.Location = new System.Drawing.Point(0, 0);
            this.groupBoxCamera.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxCamera.Name = "groupBoxCamera";
            this.groupBoxCamera.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxCamera.Size = new System.Drawing.Size(839, 254);
            this.groupBoxCamera.TabIndex = 0;
            this.groupBoxCamera.TabStop = false;
            this.groupBoxCamera.Text = "Kinect Color + Skeleton";
            // 
            // btnJointConnect
            // 
            this.btnJointConnect.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnJointConnect.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnJointConnect.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnJointConnect.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnJointConnect.Location = new System.Drawing.Point(345, 118);
            this.btnJointConnect.Margin = new System.Windows.Forms.Padding(2);
            this.btnJointConnect.Name = "btnJointConnect";
            this.btnJointConnect.Size = new System.Drawing.Size(135, 32);
            this.btnJointConnect.TabIndex = 0;
            this.btnJointConnect.Text = "Connect Kinect";
            this.btnJointConnect.UseVisualStyleBackColor = false;
            this.btnJointConnect.Visible = false;
            // 
            // imageBox2
            // 
            this.imageBox2.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.imageBox2.Dock = System.Windows.Forms.DockStyle.Fill;
            this.imageBox2.Location = new System.Drawing.Point(2, 19);
            this.imageBox2.Margin = new System.Windows.Forms.Padding(2);
            this.imageBox2.Name = "imageBox2";
            this.imageBox2.Size = new System.Drawing.Size(835, 233);
            this.imageBox2.SizeMode = System.Windows.Forms.PictureBoxSizeMode.Zoom;
            this.imageBox2.TabIndex = 0;
            this.imageBox2.TabStop = false;
            // 
            // lblCameraFps
            // 
            this.lblCameraFps.AutoSize = true;
            this.lblCameraFps.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.lblCameraFps.Font = new System.Drawing.Font("Consolas", 8.5F);
            this.lblCameraFps.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblCameraFps.Location = new System.Drawing.Point(10, 26);
            this.lblCameraFps.Margin = new System.Windows.Forms.Padding(0);
            this.lblCameraFps.Name = "lblCameraFps";
            this.lblCameraFps.Padding = new System.Windows.Forms.Padding(3, 1, 3, 1);
            this.lblCameraFps.Size = new System.Drawing.Size(55, 16);
            this.lblCameraFps.TabIndex = 1;
            this.lblCameraFps.Text = "FPS --";
            // 
            // lblCameraHint
            // 
            this.lblCameraHint.AutoSize = true;
            this.lblCameraHint.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblCameraHint.Font = new System.Drawing.Font("Segoe UI", 9F, System.Drawing.FontStyle.Italic);
            this.lblCameraHint.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblCameraHint.Location = new System.Drawing.Point(2, 254);
            this.lblCameraHint.Margin = new System.Windows.Forms.Padding(2, 0, 0, 0);
            this.lblCameraHint.Name = "lblCameraHint";
            this.lblCameraHint.Size = new System.Drawing.Size(837, 23);
            this.lblCameraHint.TabIndex = 1;
            this.lblCameraHint.Text = "Camera scaling and skeleton overlay are controlled on the Kinect Config tab.";
            // 
            // groupBoxShoulderReadout
            // 
            this.groupBoxShoulderReadout.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxShoulderReadout.Controls.Add(this.lblShoulderReadout);
            this.groupBoxShoulderReadout.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxShoulderReadout.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxShoulderReadout.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxShoulderReadout.Location = new System.Drawing.Point(0, 0);
            this.groupBoxShoulderReadout.Margin = new System.Windows.Forms.Padding(0, 0, 0, 8);
            this.groupBoxShoulderReadout.Name = "groupBoxShoulderReadout";
            this.groupBoxShoulderReadout.Padding = new System.Windows.Forms.Padding(8);
            this.groupBoxShoulderReadout.Size = new System.Drawing.Size(604, 666);
            this.groupBoxShoulderReadout.TabIndex = 0;
            this.groupBoxShoulderReadout.TabStop = false;
            this.groupBoxShoulderReadout.Text = "Right shoulder";
            // 
            // lblShoulderReadout
            // 
            this.lblShoulderReadout.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.lblShoulderReadout.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblShoulderReadout.Font = new System.Drawing.Font("Consolas", 9.5F);
            this.lblShoulderReadout.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblShoulderReadout.Location = new System.Drawing.Point(8, 24);
            this.lblShoulderReadout.Name = "lblShoulderReadout";
            this.lblShoulderReadout.Padding = new System.Windows.Forms.Padding(8);
            this.lblShoulderReadout.Size = new System.Drawing.Size(588, 634);
            this.lblShoulderReadout.TabIndex = 0;
            this.lblShoulderReadout.Text = "Waiting for the Kinect...";
            this.lblShoulderReadout.TextAlign = System.Drawing.ContentAlignment.TopLeft;
            // 
            // groupBoxJointViz
            // 
            this.groupBoxJointViz.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxJointViz.Controls.Add(this.vizViewJointHost);
            this.groupBoxJointViz.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxJointViz.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxJointViz.Location = new System.Drawing.Point(0, 277);
            this.groupBoxJointViz.Margin = new System.Windows.Forms.Padding(0, 6, 0, 0);
            this.groupBoxJointViz.Name = "groupBoxJointViz";
            this.groupBoxJointViz.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxJointViz.Size = new System.Drawing.Size(839, 491);
            this.groupBoxJointViz.TabIndex = 2;
            this.groupBoxJointViz.TabStop = false;
            this.groupBoxJointViz.Text = "3D Visualization";
            // 
            // vizViewJointHost
            // 
            this.vizViewJointHost.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.vizViewJointHost.Controls.Add(this.vizViewJoint);
            this.vizViewJointHost.Dock = System.Windows.Forms.DockStyle.Fill;
            this.vizViewJointHost.Location = new System.Drawing.Point(2, 20);
            this.vizViewJointHost.Margin = new System.Windows.Forms.Padding(2);
            this.vizViewJointHost.Name = "vizViewJointHost";
            this.vizViewJointHost.Size = new System.Drawing.Size(835, 469);
            this.vizViewJointHost.TabIndex = 0;
            // 
            // vizViewJoint
            // 
            this.vizViewJoint.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.vizViewJoint.Dock = System.Windows.Forms.DockStyle.Fill;
            this.vizViewJoint.Location = new System.Drawing.Point(0, 0);
            this.vizViewJoint.Name = "vizViewJoint";
            this.vizViewJoint.Size = new System.Drawing.Size(835, 469);
            this.vizViewJoint.TabIndex = 0;
            // 
            // jointRight
            // 
            this.jointRight.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.jointRight.ColumnCount = 1;
            this.jointRight.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.jointRight.Controls.Add(this.groupBoxShoulderReadout, 0, 0);
            this.jointRight.Controls.Add(this._statusRail, 0, 1);
            this.jointRight.Dock = System.Windows.Forms.DockStyle.Fill;
            this.jointRight.Location = new System.Drawing.Point(870, 16);
            this.jointRight.Margin = new System.Windows.Forms.Padding(16, 0, 0, 0);
            this.jointRight.Name = "jointRight";
            this.jointRight.RowCount = 2;
            this.jointRight.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.jointRight.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Absolute, 94F));
            this.jointRight.Size = new System.Drawing.Size(604, 768);
            this.jointRight.TabIndex = 1;
            // 
            // jointFarRight
            // 
            this.jointFarRight.ColumnCount = 1;
            this.jointFarRight.ColumnStyles.Add(new System.Windows.Forms.ColumnStyle(System.Windows.Forms.SizeType.Percent, 100F));
            this.jointFarRight.Controls.Add(this._jointActionCard, 0, 0);
            this.jointFarRight.Controls.Add(this.groupBoxSkeletonMap, 0, 1);
            this.jointFarRight.Dock = System.Windows.Forms.DockStyle.Fill;
            this.jointFarRight.Location = new System.Drawing.Point(1490, 16);
            this.jointFarRight.Margin = new System.Windows.Forms.Padding(16, 0, 8, 0);
            this.jointFarRight.Name = "jointFarRight";
            this.jointFarRight.RowCount = 2;
            this.jointFarRight.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 40F));
            this.jointFarRight.RowStyles.Add(new System.Windows.Forms.RowStyle(System.Windows.Forms.SizeType.Percent, 60F));
            this.jointFarRight.Size = new System.Drawing.Size(343, 768);
            this.jointFarRight.TabIndex = 2;
            // 
            // _jointActionCard
            // 
            this._jointActionCard.BorderStyle = System.Windows.Forms.BorderStyle.FixedSingle;
            this._jointActionCard.Dock = System.Windows.Forms.DockStyle.Fill;
            this._jointActionCard.Location = new System.Drawing.Point(0, 0);
            this._jointActionCard.Margin = new System.Windows.Forms.Padding(0, 0, 0, 12);
            this._jointActionCard.Name = "_jointActionCard";
            this._jointActionCard.Size = new System.Drawing.Size(343, 295);
            this._jointActionCard.TabIndex = 0;
            // 
            // groupBoxSkeletonMap
            // 
            this.groupBoxSkeletonMap.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxSkeletonMap.Controls.Add(this.imageBoxSkeleton);
            this.groupBoxSkeletonMap.Dock = System.Windows.Forms.DockStyle.Fill;
            this.groupBoxSkeletonMap.Font = new System.Drawing.Font("Segoe UI", 9.5F, System.Drawing.FontStyle.Bold);
            this.groupBoxSkeletonMap.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxSkeletonMap.Location = new System.Drawing.Point(0, 307);
            this.groupBoxSkeletonMap.Margin = new System.Windows.Forms.Padding(0);
            this.groupBoxSkeletonMap.Name = "groupBoxSkeletonMap";
            this.groupBoxSkeletonMap.Padding = new System.Windows.Forms.Padding(2);
            this.groupBoxSkeletonMap.Size = new System.Drawing.Size(343, 768);
            this.groupBoxSkeletonMap.TabIndex = 2;
            this.groupBoxSkeletonMap.TabStop = false;
            this.groupBoxSkeletonMap.Text = "Skeleton Diagram";
            // 
            // imageBoxSkeleton
            // 
            this.imageBoxSkeleton.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.imageBoxSkeleton.Dock = System.Windows.Forms.DockStyle.Fill;
            this.imageBoxSkeleton.Image = global::robotics_control.Properties.Resources.kinect_skeleton;
            this.imageBoxSkeleton.Location = new System.Drawing.Point(2, 19);
            this.imageBoxSkeleton.Margin = new System.Windows.Forms.Padding(2);
            this.imageBoxSkeleton.Name = "imageBoxSkeleton";
            this.imageBoxSkeleton.Size = new System.Drawing.Size(339, 747);
            this.imageBoxSkeleton.SizeMode = System.Windows.Forms.PictureBoxSizeMode.Zoom;
            this.imageBoxSkeleton.TabIndex = 0;
            this.imageBoxSkeleton.TabStop = false;
            // 
            // tabControl1
            // 
            this.tabControl1.Controls.Add(this.tabPage1);
            this.tabControl1.Controls.Add(this.tabPage2);
            this.tabControl1.Controls.Add(this.tabPage3);
            this.tabControl1.Controls.Add(this.tabPageAdvanced);
            this.tabControl1.Dock = System.Windows.Forms.DockStyle.Fill;
            this.tabControl1.Font = new System.Drawing.Font("Segoe UI", 10F);
            this.tabControl1.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.tabControl1.ItemSize = new System.Drawing.Size(196, 46);
            this.tabControl1.Location = new System.Drawing.Point(0, 116);
            this.tabControl1.Margin = new System.Windows.Forms.Padding(2);
            this.tabControl1.Name = "tabControl1";
            this.tabControl1.Padding = new System.Drawing.Point(0, 0);
            this.tabControl1.SelectedIndex = 0;
            this.tabControl1.Size = new System.Drawing.Size(1900, 884);
            this.tabControl1.SizeMode = System.Windows.Forms.TabSizeMode.Fixed;
            this.tabControl1.TabIndex = 0;
            // 
            // tabPage1
            // 
            this.tabPage1.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.tabPage1.Controls.Add(this.jointTable);
            this.tabPage1.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.tabPage1.Location = new System.Drawing.Point(4, 44);
            this.tabPage1.Margin = new System.Windows.Forms.Padding(1);
            this.tabPage1.Name = "tabPage1";
            this.tabPage1.Padding = new System.Windows.Forms.Padding(18);
            this.tabPage1.Size = new System.Drawing.Size(1892, 836);
            this.tabPage1.TabIndex = 0;
            this.tabPage1.Text = "Joint Tracking";
            // 
            // tabPage2
            // 
            this.tabPage2.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.tabPage2.Controls.Add(this.servoTabTable);
            this.tabPage2.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.tabPage2.Location = new System.Drawing.Point(4, 44);
            this.tabPage2.Margin = new System.Windows.Forms.Padding(2);
            this.tabPage2.Name = "tabPage2";
            this.tabPage2.Padding = new System.Windows.Forms.Padding(18);
            this.tabPage2.Size = new System.Drawing.Size(1892, 836);
            this.tabPage2.TabIndex = 2;
            this.tabPage2.Text = "Servo Control";
            // 
            // tabPage3
            // 
            this.tabPage3.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.tabPage3.Controls.Add(this.configTable);
            this.tabPage3.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.tabPage3.Location = new System.Drawing.Point(4, 44);
            this.tabPage3.Margin = new System.Windows.Forms.Padding(2);
            this.tabPage3.Name = "tabPage3";
            this.tabPage3.Padding = new System.Windows.Forms.Padding(18);
            this.tabPage3.Size = new System.Drawing.Size(1892, 836);
            this.tabPage3.TabIndex = 3;
            this.tabPage3.Text = "Kinect Config";
            // 
            // tabPageAdvanced
            // 
            this.tabPageAdvanced.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.tabPageAdvanced.Controls.Add(this.advancedScroll);
            this.tabPageAdvanced.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.tabPageAdvanced.Location = new System.Drawing.Point(4, 44);
            this.tabPageAdvanced.Name = "tabPageAdvanced";
            this.tabPageAdvanced.Padding = new System.Windows.Forms.Padding(18);
            this.tabPageAdvanced.Size = new System.Drawing.Size(1892, 836);
            this.tabPageAdvanced.TabIndex = 7;
            this.tabPageAdvanced.Text = "Advanced";
            // 
            // advancedScroll
            // 
            this.advancedScroll.AutoScroll = true;
            this.advancedScroll.AutoScrollMinSize = new System.Drawing.Size(1500, 1180);
            this.advancedScroll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.advancedScroll.Controls.Add(this.groupBoxAdvancedDevices);
            this.advancedScroll.Controls.Add(this.groupBoxAdvancedAppearance);
            this.advancedScroll.Controls.Add(this.groupBoxAdvancedParameters);
            this.advancedScroll.Dock = System.Windows.Forms.DockStyle.Fill;
            this.advancedScroll.Location = new System.Drawing.Point(18, 18);
            this.advancedScroll.Name = "advancedScroll";
            this.advancedScroll.Size = new System.Drawing.Size(1856, 800);
            this.advancedScroll.TabIndex = 0;
            // 
            // groupBoxAdvancedDevices
            // 
            this.groupBoxAdvancedDevices.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxAdvancedDevices.Controls.Add(this.lblMcuHint);
            this.groupBoxAdvancedDevices.Controls.Add(this.dgvMcus);
            this.groupBoxAdvancedDevices.Controls.Add(this.btnMcuAdd);
            this.groupBoxAdvancedDevices.Controls.Add(this.btnMcuRemove);
            this.groupBoxAdvancedDevices.Controls.Add(this.btnMcuUp);
            this.groupBoxAdvancedDevices.Controls.Add(this.btnMcuDown);
            this.groupBoxAdvancedDevices.Controls.Add(this.btnMcuReset);
            this.groupBoxAdvancedDevices.Controls.Add(this.lblMcuStatus);
            this.groupBoxAdvancedDevices.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxAdvancedDevices.Location = new System.Drawing.Point(20, 20);
            this.groupBoxAdvancedDevices.Name = "groupBoxAdvancedDevices";
            this.groupBoxAdvancedDevices.Size = new System.Drawing.Size(700, 256);
            this.groupBoxAdvancedDevices.TabIndex = 5;
            this.groupBoxAdvancedDevices.TabStop = false;
            this.groupBoxAdvancedDevices.Text = "Microcontrollers";
            // 
            // lblMcuHint
            // 
            this.lblMcuHint.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblMcuHint.Location = new System.Drawing.Point(16, 26);
            this.lblMcuHint.Name = "lblMcuHint";
            this.lblMcuHint.Size = new System.Drawing.Size(420, 18);
            this.lblMcuHint.TabIndex = 0;
            this.lblMcuHint.Text = "Names match the port description Windows reports.";
            // 
            // dgvMcus
            // 
            this.dgvMcus.AllowUserToAddRows = false;
            this.dgvMcus.AllowUserToDeleteRows = false;
            this.dgvMcus.BackgroundColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.dgvMcus.ColumnHeadersHeightSizeMode = System.Windows.Forms.DataGridViewColumnHeadersHeightSizeMode.AutoSize;
            this.dgvMcus.EnableHeadersVisualStyles = false;
            this.dgvMcus.GridColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.dgvMcus.Location = new System.Drawing.Point(16, 48);
            this.dgvMcus.MultiSelect = false;
            this.dgvMcus.Name = "dgvMcus";
            this.dgvMcus.RowHeadersVisible = false;
            this.dgvMcus.SelectionMode = System.Windows.Forms.DataGridViewSelectionMode.CellSelect;
            this.dgvMcus.Size = new System.Drawing.Size(420, 170);
            this.dgvMcus.TabIndex = 1;
            // 
            // btnMcuAdd
            // 
            this.btnMcuAdd.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnMcuAdd.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnMcuAdd.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnMcuAdd.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnMcuAdd.Location = new System.Drawing.Point(452, 48);
            this.btnMcuAdd.Name = "btnMcuAdd";
            this.btnMcuAdd.Size = new System.Drawing.Size(110, 26);
            this.btnMcuAdd.TabIndex = 2;
            this.btnMcuAdd.Text = "Add";
            this.btnMcuAdd.UseVisualStyleBackColor = false;
            // 
            // btnMcuRemove
            // 
            this.btnMcuRemove.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnMcuRemove.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnMcuRemove.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnMcuRemove.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnMcuRemove.Location = new System.Drawing.Point(452, 80);
            this.btnMcuRemove.Name = "btnMcuRemove";
            this.btnMcuRemove.Size = new System.Drawing.Size(110, 26);
            this.btnMcuRemove.TabIndex = 3;
            this.btnMcuRemove.Text = "Remove";
            this.btnMcuRemove.UseVisualStyleBackColor = false;
            // 
            // btnMcuUp
            // 
            this.btnMcuUp.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnMcuUp.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnMcuUp.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnMcuUp.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnMcuUp.Location = new System.Drawing.Point(452, 112);
            this.btnMcuUp.Name = "btnMcuUp";
            this.btnMcuUp.Size = new System.Drawing.Size(110, 26);
            this.btnMcuUp.TabIndex = 4;
            this.btnMcuUp.Text = "Move up";
            this.btnMcuUp.UseVisualStyleBackColor = false;
            // 
            // btnMcuDown
            // 
            this.btnMcuDown.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnMcuDown.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnMcuDown.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnMcuDown.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnMcuDown.Location = new System.Drawing.Point(452, 144);
            this.btnMcuDown.Name = "btnMcuDown";
            this.btnMcuDown.Size = new System.Drawing.Size(110, 26);
            this.btnMcuDown.TabIndex = 5;
            this.btnMcuDown.Text = "Move down";
            this.btnMcuDown.UseVisualStyleBackColor = false;
            // 
            // btnMcuReset
            // 
            this.btnMcuReset.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnMcuReset.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnMcuReset.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnMcuReset.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnMcuReset.Location = new System.Drawing.Point(452, 184);
            this.btnMcuReset.Name = "btnMcuReset";
            this.btnMcuReset.Size = new System.Drawing.Size(110, 26);
            this.btnMcuReset.TabIndex = 6;
            this.btnMcuReset.Text = "Reset list";
            this.btnMcuReset.UseVisualStyleBackColor = false;
            // 
            // lblMcuStatus
            // 
            this.lblMcuStatus.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblMcuStatus.Location = new System.Drawing.Point(16, 226);
            this.lblMcuStatus.Name = "lblMcuStatus";
            this.lblMcuStatus.Size = new System.Drawing.Size(546, 20);
            this.lblMcuStatus.TabIndex = 7;
            this.lblMcuStatus.Text = "MCU: -";
            // 
            // groupBoxAdvancedAppearance
            // 
            this.groupBoxAdvancedAppearance.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxAdvancedAppearance.Controls.Add(this.lblAdvancedTheme);
            this.groupBoxAdvancedAppearance.Controls.Add(this.cmbAdvancedTheme);
            this.groupBoxAdvancedAppearance.Controls.Add(this.chkAdvancedFlip2D);
            this.groupBoxAdvancedAppearance.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxAdvancedAppearance.Location = new System.Drawing.Point(20, 296);
            this.groupBoxAdvancedAppearance.Name = "groupBoxAdvancedAppearance";
            this.groupBoxAdvancedAppearance.Size = new System.Drawing.Size(700, 136);
            this.groupBoxAdvancedAppearance.TabIndex = 3;
            this.groupBoxAdvancedAppearance.TabStop = false;
            this.groupBoxAdvancedAppearance.Text = "Appearance";
            // 
            // lblAdvancedTheme
            // 
            this.lblAdvancedTheme.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.lblAdvancedTheme.Location = new System.Drawing.Point(16, 30);
            this.lblAdvancedTheme.Name = "lblAdvancedTheme";
            this.lblAdvancedTheme.Size = new System.Drawing.Size(100, 24);
            this.lblAdvancedTheme.TabIndex = 0;
            this.lblAdvancedTheme.Text = "Colour theme";
            this.lblAdvancedTheme.TextAlign = System.Drawing.ContentAlignment.MiddleLeft;
            // 
            // cmbAdvancedTheme
            // 
            this.cmbAdvancedTheme.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(51)))), ((int)(((byte)(51)))), ((int)(((byte)(55)))));
            this.cmbAdvancedTheme.DropDownStyle = System.Windows.Forms.ComboBoxStyle.DropDownList;
            this.cmbAdvancedTheme.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.cmbAdvancedTheme.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.cmbAdvancedTheme.Location = new System.Drawing.Point(120, 28);
            this.cmbAdvancedTheme.Name = "cmbAdvancedTheme";
            this.cmbAdvancedTheme.Size = new System.Drawing.Size(300, 25);
            this.cmbAdvancedTheme.TabIndex = 1;
            // 
            // chkAdvancedFlip2D
            // 
            this.chkAdvancedFlip2D.AutoSize = true;
            this.chkAdvancedFlip2D.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.chkAdvancedFlip2D.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.chkAdvancedFlip2D.Location = new System.Drawing.Point(16, 64);
            this.chkAdvancedFlip2D.Name = "chkAdvancedFlip2D";
            this.chkAdvancedFlip2D.Size = new System.Drawing.Size(167, 23);
            this.chkAdvancedFlip2D.TabIndex = 2;
            this.chkAdvancedFlip2D.Text = "Flip 2d (mirror camera)";
            this.chkAdvancedFlip2D.UseVisualStyleBackColor = false;
            // 
            // groupBoxAdvancedParameters
            // 
            this.groupBoxAdvancedParameters.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.groupBoxAdvancedParameters.Controls.Add(this.dgvMathParameters);
            this.groupBoxAdvancedParameters.Controls.Add(this.btnResetMathParameters);
            this.groupBoxAdvancedParameters.Controls.Add(this.lblMathParametersHint);
            this.groupBoxAdvancedParameters.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.groupBoxAdvancedParameters.Location = new System.Drawing.Point(20, 452);
            this.groupBoxAdvancedParameters.Name = "groupBoxAdvancedParameters";
            this.groupBoxAdvancedParameters.Size = new System.Drawing.Size(1460, 430);
            this.groupBoxAdvancedParameters.TabIndex = 4;
            this.groupBoxAdvancedParameters.TabStop = false;
            this.groupBoxAdvancedParameters.Text = "Additional parameters";
            // 
            // dgvMathParameters
            // 
            this.dgvMathParameters.AllowUserToAddRows = false;
            this.dgvMathParameters.AllowUserToDeleteRows = false;
            this.dgvMathParameters.Anchor = ((System.Windows.Forms.AnchorStyles)((((System.Windows.Forms.AnchorStyles.Top | System.Windows.Forms.AnchorStyles.Bottom) 
            | System.Windows.Forms.AnchorStyles.Left) 
            | System.Windows.Forms.AnchorStyles.Right)));
            this.dgvMathParameters.BackgroundColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.dgvMathParameters.ColumnHeadersHeightSizeMode = System.Windows.Forms.DataGridViewColumnHeadersHeightSizeMode.AutoSize;
            this.dgvMathParameters.EnableHeadersVisualStyles = false;
            this.dgvMathParameters.GridColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.dgvMathParameters.Location = new System.Drawing.Point(16, 32);
            this.dgvMathParameters.MultiSelect = false;
            this.dgvMathParameters.Name = "dgvMathParameters";
            this.dgvMathParameters.RowHeadersVisible = false;
            this.dgvMathParameters.SelectionMode = System.Windows.Forms.DataGridViewSelectionMode.CellSelect;
            this.dgvMathParameters.Size = new System.Drawing.Size(1428, 330);
            this.dgvMathParameters.TabIndex = 0;
            // 
            // btnResetMathParameters
            // 
            this.btnResetMathParameters.Anchor = ((System.Windows.Forms.AnchorStyles)((System.Windows.Forms.AnchorStyles.Bottom | System.Windows.Forms.AnchorStyles.Left)));
            this.btnResetMathParameters.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(45)))), ((int)(((byte)(45)))), ((int)(((byte)(48)))));
            this.btnResetMathParameters.FlatAppearance.BorderColor = System.Drawing.Color.FromArgb(((int)(((byte)(63)))), ((int)(((byte)(63)))), ((int)(((byte)(70)))));
            this.btnResetMathParameters.FlatStyle = System.Windows.Forms.FlatStyle.Flat;
            this.btnResetMathParameters.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.btnResetMathParameters.Location = new System.Drawing.Point(16, 378);
            this.btnResetMathParameters.Name = "btnResetMathParameters";
            this.btnResetMathParameters.Size = new System.Drawing.Size(180, 32);
            this.btnResetMathParameters.TabIndex = 1;
            this.btnResetMathParameters.Text = "Reset to defaults";
            this.btnResetMathParameters.UseVisualStyleBackColor = false;
            // 
            // lblMathParametersHint
            // 
            this.lblMathParametersHint.Anchor = ((System.Windows.Forms.AnchorStyles)(((System.Windows.Forms.AnchorStyles.Bottom | System.Windows.Forms.AnchorStyles.Left) 
            | System.Windows.Forms.AnchorStyles.Right)));
            this.lblMathParametersHint.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(160)))), ((int)(((byte)(160)))), ((int)(((byte)(160)))));
            this.lblMathParametersHint.Location = new System.Drawing.Point(210, 380);
            this.lblMathParametersHint.Name = "lblMathParametersHint";
            this.lblMathParametersHint.Size = new System.Drawing.Size(1230, 28);
            this.lblMathParametersHint.TabIndex = 2;
            this.lblMathParametersHint.Text = "Values save automatically. Reset restores the solver defaults.";
            this.lblMathParametersHint.TextAlign = System.Drawing.ContentAlignment.MiddleLeft;
            // 
            // Form1
            // 
            this.AutoScaleDimensions = new System.Drawing.SizeF(96F, 96F);
            this.AutoScaleMode = System.Windows.Forms.AutoScaleMode.Dpi;
            this.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(30)))), ((int)(((byte)(30)))), ((int)(((byte)(30)))));
            this.ClientSize = new System.Drawing.Size(1900, 1000);
            this.Controls.Add(this.tabControl1);
            this.Controls.Add(this._appHeader);
            this.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(241)))), ((int)(((byte)(241)))), ((int)(((byte)(241)))));
            this.Margin = new System.Windows.Forms.Padding(2);
            this.Name = "Form1";
            this.FormClosing += new System.Windows.Forms.FormClosingEventHandler(this.Form1_FormClosing);
            this.configTable.ResumeLayout(false);
            this.configLeftScroll.ResumeLayout(false);
            this.leftStack.ResumeLayout(false);
            this.groupBoxKinectDisplay.ResumeLayout(false);
            this.displayScroll.ResumeLayout(false);
            this.displayScroll.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.numUiRate)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numIkRate)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numSmoothing)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numNeutralHold)).EndInit();
            this.groupBoxKinectTracking.ResumeLayout(false);
            this.trackingScroll.ResumeLayout(false);
            this.trackingScroll.PerformLayout();
            this.groupBoxSkeletonConfig.ResumeLayout(false);
            this.skeletonScroll.ResumeLayout(false);
            this.skeletonSettingsHost.ResumeLayout(false);
            this.configRightPanel.ResumeLayout(false);
            this.rightStack.ResumeLayout(false);
            this.groupBoxKinectLive.ResumeLayout(false);
            this.groupBoxKinectLive.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBoxConfig)).EndInit();
            this.groupBoxKinectInfo.ResumeLayout(false);
            this.servoTabTable.ResumeLayout(false);
            this.servoLeftScroll.ResumeLayout(false);
            this.groupBoxOutput.ResumeLayout(false);
            this.groupBoxOutput.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.numParkSpeed)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numParkAccel)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.numLinkTimeout)).EndInit();
            this.groupBoxSerial.ResumeLayout(false);
            this.groupBoxSerial.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.dgvServoConfig)).EndInit();
            this._appHeader.ResumeLayout(false);
            this._appHeader.PerformLayout();
            this._statusRail.ResumeLayout(false);
            this._statusRail.PerformLayout();
            this.jointTable.ResumeLayout(false);
            this.jointLeft.ResumeLayout(false);
            this.groupBoxJointViz.ResumeLayout(false);
            this.vizViewJointHost.ResumeLayout(false);
            this.jointLeft.PerformLayout();
            this.groupBoxCamera.ResumeLayout(false);
            this.groupBoxCamera.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBox2)).EndInit();
            this.jointRight.ResumeLayout(false);
            this.jointFarRight.ResumeLayout(false);
            this.groupBoxShoulderReadout.ResumeLayout(false);
            this.groupBoxSkeletonMap.ResumeLayout(false);
            ((System.ComponentModel.ISupportInitialize)(this.imageBoxSkeleton)).EndInit();
            this.tabControl1.ResumeLayout(false);
            this.tabPage1.ResumeLayout(false);
            this.tabPage1.PerformLayout();
            this.tabPage2.ResumeLayout(false);
            this.tabPage3.ResumeLayout(false);
            this.tabPageAdvanced.ResumeLayout(false);
            this.advancedScroll.ResumeLayout(false);
            this.groupBoxAdvancedDevices.ResumeLayout(false);
            ((System.ComponentModel.ISupportInitialize)(this.dgvMcus)).EndInit();
            this.groupBoxAdvancedAppearance.ResumeLayout(false);
            this.groupBoxAdvancedAppearance.PerformLayout();
            this.groupBoxAdvancedParameters.ResumeLayout(false);
            ((System.ComponentModel.ISupportInitialize)(this.dgvMathParameters)).EndInit();
            this.ResumeLayout(false);

        }

        #endregion

        private System.Windows.Forms.TabControl tabControl1;
        private System.Windows.Forms.TabPage tabPage1;
        private System.Windows.Forms.TabPage tabPage2;
        private System.Windows.Forms.TabPage tabPage3;
        private System.Windows.Forms.TabPage tabPageAdvanced;
        private System.Windows.Forms.Panel advancedScroll;
        private System.Windows.Forms.CheckBox chkAdvancedFlip2D;
        private System.Windows.Forms.GroupBox groupBoxAdvancedAppearance;
        private System.Windows.Forms.GroupBox groupBoxAdvancedParameters;
        private System.Windows.Forms.GroupBox groupBoxAdvancedDevices;
        private System.Windows.Forms.Label lblMcuHint;
        private System.Windows.Forms.DataGridView dgvMcus;
        private System.Windows.Forms.Button btnMcuAdd;
        private System.Windows.Forms.Button btnMcuRemove;
        private System.Windows.Forms.Button btnMcuUp;
        private System.Windows.Forms.Button btnMcuDown;
        private System.Windows.Forms.Button btnMcuReset;
        private System.Windows.Forms.Label lblMcuStatus;
        private System.Windows.Forms.DataGridView dgvMathParameters;
        private System.Windows.Forms.Button btnResetMathParameters;
        private System.Windows.Forms.Label lblMathParametersHint;
        private System.Windows.Forms.Label lblAdvancedTheme;
        private robotics_control.ThemeComboBox cmbAdvancedTheme;
        private System.Windows.Forms.GroupBox groupBoxCamera;
        private Emgu.CV.UI.ImageBox imageBox2;
        private System.Windows.Forms.Label lblCameraHint;
        private System.Windows.Forms.Label lblCameraFps;
        private System.Windows.Forms.Label lblKinectFps;
        private System.Windows.Forms.Label lblCalibrationStatus;
        private System.Windows.Forms.Label lblTrackingStatus;
        private System.Windows.Forms.Label lblReachStatus;
        private System.Windows.Forms.GroupBox groupBoxSerial;
        private robotics_control.McuPortComboBox cmbPort;
        private robotics_control.ThemeComboBox cmbBaud;
        private System.Windows.Forms.Button btnRefreshPorts;
        private System.Windows.Forms.Button btnConnect;
        private System.Windows.Forms.Button btnDisconnect;
        private System.Windows.Forms.Label lblSerialStatus;
        private System.Windows.Forms.GroupBox groupBoxOutput;
        private System.Windows.Forms.Label lblParkSpeed;
        private System.Windows.Forms.NumericUpDown numParkSpeed;
        private System.Windows.Forms.Label lblParkSpeedUnit;
        private System.Windows.Forms.Label lblParkAccel;
        private System.Windows.Forms.NumericUpDown numParkAccel;
        private System.Windows.Forms.Label lblParkAccelUnit;
        private System.Windows.Forms.Label lblLinkTimeout;
        private System.Windows.Forms.NumericUpDown numLinkTimeout;
        private System.Windows.Forms.Label lblLinkTimeoutUnit;
        private System.Windows.Forms.Label lblConfigFiles;
        private System.Windows.Forms.ListBox lstConfigFiles;
        private System.Windows.Forms.Label lblConfigName;
        private System.Windows.Forms.TextBox txtConfigName;
        private System.Windows.Forms.Button btnSaveConfigAs;
        private System.Windows.Forms.Label lblConfigFolder;
        private System.Windows.Forms.CheckBox chkOutput;
        private System.Windows.Forms.Label lblCalibrationNote;
        private System.Windows.Forms.Button btnSaveConfig;
        private System.Windows.Forms.Button btnLoadConfig;
        private System.Windows.Forms.Button btnCalibrate;
        private System.Windows.Forms.Button btnEstop;
        private System.Windows.Forms.Button btnApplyConfig;
        private System.Windows.Forms.Label lblCalibrationStatus2;
        private System.Windows.Forms.Label lblTrackingStatus2;
        private System.Windows.Forms.Label lblReachStatus2;
        private System.Windows.Forms.DataGridView dgvServoConfig;
        private System.Windows.Forms.GroupBox groupBoxKinectDisplay;
        private System.Windows.Forms.Label lblDisplayScale;
        private robotics_control.ThemeComboBox cmbDisplayScale;
        private System.Windows.Forms.Label lblUiRate;
        private System.Windows.Forms.NumericUpDown numUiRate;
        private System.Windows.Forms.Label lblIkRate;
        private System.Windows.Forms.NumericUpDown numIkRate;
        private System.Windows.Forms.Label lblSmoothing;
        private System.Windows.Forms.NumericUpDown numSmoothing;
        private System.Windows.Forms.NumericUpDown numNeutralHold;
        private System.Windows.Forms.Label lblNeutralHold;
        private System.Windows.Forms.CheckBox chkShowCamera;
        private System.Windows.Forms.CheckBox chkSkeletonOverlay;
        private System.Windows.Forms.GroupBox groupBoxKinectTracking;
        private System.Windows.Forms.Label lblBodyMode;
        private robotics_control.ThemeComboBox cmbBodyMode;
        private System.Windows.Forms.Button btnApplyKinect;
        private System.Windows.Forms.Button btnResetKinect;
        private System.Windows.Forms.Button btnKinectConnect;
        private System.Windows.Forms.Button btnKinectDisconnect;
        private System.Windows.Forms.Label lblKinectState;
        private System.Windows.Forms.GroupBox groupBoxKinectInfo;
        private System.Windows.Forms.RichTextBox lblKinectInfo;
        private System.Windows.Forms.Label lblKinectNote;
        private System.Windows.Forms.TableLayoutPanel configTable;
        private System.Windows.Forms.Panel configLeftScroll;
        private System.Windows.Forms.TableLayoutPanel leftStack;
        private System.Windows.Forms.Panel configRightPanel;
        private System.Windows.Forms.TableLayoutPanel rightStack;
        private System.Windows.Forms.Panel displayScroll;
        private System.Windows.Forms.Panel trackingScroll;
        private System.Windows.Forms.Panel skeletonScroll;
        private System.Windows.Forms.TableLayoutPanel servoTabTable;
        private System.Windows.Forms.Panel servoLeftScroll;
        private System.Windows.Forms.Panel _appHeader;
        private System.Windows.Forms.Label headerTitle;
        private System.Windows.Forms.Label headerSubtitle;
        private System.Windows.Forms.Label _headerProfile;
        private System.Windows.Forms.Label _headerSensor;
        private System.Windows.Forms.Label _headerMcu;
        private System.Windows.Forms.Button btnMcuConnect;
        private System.Windows.Forms.Button btnFreeze;
        private System.Windows.Forms.Button btnShot;
        private System.Windows.Forms.Panel _statusRail;
        private System.Windows.Forms.Label statusRailTitle;
        private System.Windows.Forms.Button _btnCalibrateTracking;
        private System.Windows.Forms.TableLayoutPanel jointTable;
        private System.Windows.Forms.TableLayoutPanel jointLeft;
        private System.Windows.Forms.GroupBox groupBoxJointViz;
        private System.Windows.Forms.Panel vizViewJointHost;
        private robotics_control.Skeleton3DView vizViewJoint;
        private System.Windows.Forms.TableLayoutPanel jointRight;
        private System.Windows.Forms.TableLayoutPanel jointFarRight;
        private System.Windows.Forms.GroupBox groupBoxShoulderReadout;
        private System.Windows.Forms.Label lblShoulderReadout;
        private System.Windows.Forms.GroupBox groupBoxSkeletonMap;
        private System.Windows.Forms.PictureBox imageBoxSkeleton;
        private robotics_control.SkeletonSettingsControl skeletonSettingsConfig;
        private System.Windows.Forms.Button btnJointConnect;
        private System.Windows.Forms.GroupBox groupBoxKinectLive;
        private Emgu.CV.UI.ImageBox imageBoxConfig;
        private System.Windows.Forms.GroupBox groupBoxSkeletonConfig;
        private System.Windows.Forms.Panel skeletonSettingsHost;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColIndex;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColServo;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColPin;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColMin;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColMax;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColServoMin;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColServoMax;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColServoNeutral;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColSpeed;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColAccel;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColTau;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColDeadband;
        private System.Windows.Forms.DataGridViewCheckBoxColumn ColSatEnabled;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColSatMin;
        private System.Windows.Forms.DataGridViewTextBoxColumn ColSatMax;
        private System.Windows.Forms.DataGridViewComboBoxColumn ColSatTarget;
        private System.Windows.Forms.DataGridViewComboBoxColumn ColSourceTail;
        private System.Windows.Forms.DataGridViewComboBoxColumn ColSourceHead;
        private System.Windows.Forms.DataGridViewComboBoxColumn ColTargetTail;
        private System.Windows.Forms.DataGridViewComboBoxColumn ColTargetHead;
    }
}

namespace head_control
{
    partial class Form1
    {
        /// <summary>
        /// Required designer variable.
        /// </summary>
        private System.ComponentModel.IContainer components = null;

        /// <summary>
        /// Clean up any resources being used.
        /// </summary>
        /// <param name="disposing">true if managed resources should be disposed; otherwise, false.</param>
        protected override void Dispose(bool disposing)
        {
            if (disposing && (components != null))
            {
                components.Dispose();
            }
            base.Dispose(disposing);
        }

        #region Windows Form Designer generated code

        /// <summary>
        /// Required method for Designer support - do not modify
        /// the contents of this method with the code editor.
        /// </summary>
        private void InitializeComponent()
        {
            this.components = new System.ComponentModel.Container();
            this.tabPage1 = new System.Windows.Forms.Panel();
            this.pnlHeader = new System.Windows.Forms.Panel();
            this.lblHeaderTitle = new System.Windows.Forms.Label();
            this.lblHeaderSubtitle = new System.Windows.Forms.Label();
            this.pnlBadge = new System.Windows.Forms.Panel();
            this.lblBadgeText = new System.Windows.Forms.Label();
            this.pnlCameraFrame = new System.Windows.Forms.Panel();
            this.lblCameraCaption = new System.Windows.Forms.Label();
            this.imageBox2 = new Emgu.CV.UI.ImageBox();
            this.lblChainTitle = new System.Windows.Forms.Label();
            this.lblChainPath = new System.Windows.Forms.Label();
            this.lblChainWarning = new System.Windows.Forms.Label();
            this.grpRightShoulder = new System.Windows.Forms.Panel();
            this.lblShoulderTitle = new System.Windows.Forms.Label();
            this.lblShoulderSubtitle = new System.Windows.Forms.Label();
            this.pnlShoulderX = new System.Windows.Forms.Panel();
            this.lblShoulderX = new System.Windows.Forms.Label();
            this.txtRightShoulderX = new System.Windows.Forms.TextBox();
            this.pnlShoulderY = new System.Windows.Forms.Panel();
            this.lblShoulderY = new System.Windows.Forms.Label();
            this.txtRightShoulderY = new System.Windows.Forms.TextBox();
            this.pnlShoulderZ = new System.Windows.Forms.Panel();
            this.lblShoulderZ = new System.Windows.Forms.Label();
            this.txtRightShoulderZ = new System.Windows.Forms.TextBox();
            this.grpRightElbow = new System.Windows.Forms.Panel();
            this.lblElbowTitle = new System.Windows.Forms.Label();
            this.lblElbowSubtitle = new System.Windows.Forms.Label();
            this.pnlPitchCard = new System.Windows.Forms.Panel();
            this.lblPitchCaption = new System.Windows.Forms.Label();
            this.lblPitchSub = new System.Windows.Forms.Label();
            this.txtRightElbowPitch = new System.Windows.Forms.TextBox();
            this.lblPitchUnit = new System.Windows.Forms.Label();
            this.pnlRollCard = new System.Windows.Forms.Panel();
            this.lblRollCaption = new System.Windows.Forms.Label();
            this.lblRollSub = new System.Windows.Forms.Label();
            this.txtRightElbowRoll = new System.Windows.Forms.TextBox();
            this.lblRollUnit = new System.Windows.Forms.Label();
            this.lblElbowPositionCaption = new System.Windows.Forms.Label();
            this.txtRightElbowPosition = new System.Windows.Forms.TextBox();
            this.lblElbowHint = new System.Windows.Forms.Label();
            this.grpRightWrist = new System.Windows.Forms.Panel();
            this.lblWristTitle = new System.Windows.Forms.Label();
            this.lblWristSubtitle = new System.Windows.Forms.Label();
            this.pnlWristX = new System.Windows.Forms.Panel();
            this.lblWristX = new System.Windows.Forms.Label();
            this.txtRightWristX = new System.Windows.Forms.TextBox();
            this.pnlWristY = new System.Windows.Forms.Panel();
            this.lblWristY = new System.Windows.Forms.Label();
            this.txtRightWristY = new System.Windows.Forms.TextBox();
            this.pnlWristZ = new System.Windows.Forms.Panel();
            this.lblWristZ = new System.Windows.Forms.Label();
            this.txtRightWristZ = new System.Windows.Forms.TextBox();
            this.serialPort1 = new System.IO.Ports.SerialPort(this.components);
            this.timerKinect = new System.Windows.Forms.Timer(this.components);
            this.tabPage1.SuspendLayout();
            this.pnlHeader.SuspendLayout();
            this.pnlBadge.SuspendLayout();
            this.pnlCameraFrame.SuspendLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBox2)).BeginInit();
            this.grpRightShoulder.SuspendLayout();
            this.pnlShoulderX.SuspendLayout();
            this.pnlShoulderY.SuspendLayout();
            this.pnlShoulderZ.SuspendLayout();
            this.grpRightElbow.SuspendLayout();
            this.pnlPitchCard.SuspendLayout();
            this.pnlRollCard.SuspendLayout();
            this.grpRightWrist.SuspendLayout();
            this.pnlWristX.SuspendLayout();
            this.pnlWristY.SuspendLayout();
            this.pnlWristZ.SuspendLayout();
            this.SuspendLayout();
            // 
            // tabPage1
            // 
            this.tabPage1.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(6)))), ((int)(((byte)(8)))), ((int)(((byte)(15)))));
            this.tabPage1.Controls.Add(this.pnlHeader);
            this.tabPage1.Controls.Add(this.pnlCameraFrame);
            this.tabPage1.Controls.Add(this.grpRightShoulder);
            this.tabPage1.Controls.Add(this.grpRightElbow);
            this.tabPage1.Controls.Add(this.grpRightWrist);
            this.tabPage1.Dock = System.Windows.Forms.DockStyle.Fill;
            this.tabPage1.Location = new System.Drawing.Point(0, 0);
            this.tabPage1.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.tabPage1.Name = "tabPage1";
            this.tabPage1.Size = new System.Drawing.Size(1707, 1009);
            this.tabPage1.TabIndex = 0;
            // 
            // pnlHeader
            // 
            this.pnlHeader.BackColor = System.Drawing.Color.Transparent;
            this.pnlHeader.Controls.Add(this.lblHeaderTitle);
            this.pnlHeader.Controls.Add(this.lblHeaderSubtitle);
            this.pnlHeader.Controls.Add(this.pnlBadge);
            this.pnlHeader.Location = new System.Drawing.Point(0, 0);
            this.pnlHeader.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlHeader.Name = "pnlHeader";
            this.pnlHeader.Size = new System.Drawing.Size(1707, 69);
            this.pnlHeader.TabIndex = 0;
            // 
            // lblHeaderTitle
            // 
            this.lblHeaderTitle.AutoSize = true;
            this.lblHeaderTitle.BackColor = System.Drawing.Color.Transparent;
            this.lblHeaderTitle.Font = new System.Drawing.Font("Segoe UI", 19F, System.Drawing.FontStyle.Bold);
            this.lblHeaderTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(242)))), ((int)(((byte)(246)))), ((int)(((byte)(255)))));
            this.lblHeaderTitle.Location = new System.Drawing.Point(32, 10);
            this.lblHeaderTitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblHeaderTitle.Name = "lblHeaderTitle";
            this.lblHeaderTitle.Size = new System.Drawing.Size(516, 45);
            this.lblHeaderTitle.TabIndex = 0;
            this.lblHeaderTitle.Text = "RIGHT ARM // ELBOW CONTROL";
            this.lblHeaderTitle.Click += new System.EventHandler(this.lblHeaderTitle_Click);
            // 
            // lblHeaderSubtitle
            // 
            this.lblHeaderSubtitle.AutoSize = true;
            this.lblHeaderSubtitle.BackColor = System.Drawing.Color.Transparent;
            this.lblHeaderSubtitle.Font = new System.Drawing.Font("Segoe UI", 8.5F, System.Drawing.FontStyle.Bold);
            this.lblHeaderSubtitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(125)))), ((int)(((byte)(155)))), ((int)(((byte)(196)))));
            this.lblHeaderSubtitle.Location = new System.Drawing.Point(35, 48);
            this.lblHeaderSubtitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblHeaderSubtitle.Name = "lblHeaderSubtitle";
            this.lblHeaderSubtitle.Size = new System.Drawing.Size(581, 20);
            this.lblHeaderSubtitle.TabIndex = 1;
            this.lblHeaderSubtitle.Text = "KINECT V2  //  RIGHT SHOULDER -> ELBOW -> WRIST  //  LEFT INPUT DISABLED";
            // 
            // pnlBadge
            // 
            this.pnlBadge.BackColor = System.Drawing.Color.Transparent;
            this.pnlBadge.Controls.Add(this.lblBadgeText);
            this.pnlBadge.Location = new System.Drawing.Point(1421, 14);
            this.pnlBadge.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlBadge.Name = "pnlBadge";
            this.pnlBadge.Size = new System.Drawing.Size(259, 42);
            this.pnlBadge.TabIndex = 2;
            // 
            // lblBadgeText
            // 
            this.lblBadgeText.BackColor = System.Drawing.Color.Transparent;
            this.lblBadgeText.Dock = System.Windows.Forms.DockStyle.Fill;
            this.lblBadgeText.Font = new System.Drawing.Font("Segoe UI", 10F, System.Drawing.FontStyle.Bold);
            this.lblBadgeText.ForeColor = System.Drawing.Color.White;
            this.lblBadgeText.Location = new System.Drawing.Point(0, 0);
            this.lblBadgeText.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblBadgeText.Name = "lblBadgeText";
            this.lblBadgeText.Size = new System.Drawing.Size(259, 42);
            this.lblBadgeText.TabIndex = 0;
            this.lblBadgeText.Text = "RIGHT SIDE ONLY";
            this.lblBadgeText.TextAlign = System.Drawing.ContentAlignment.MiddleCenter;
            // 
            // pnlCameraFrame
            // 
            this.pnlCameraFrame.BackColor = System.Drawing.Color.Transparent;
            this.pnlCameraFrame.Controls.Add(this.lblCameraCaption);
            this.pnlCameraFrame.Controls.Add(this.imageBox2);
            this.pnlCameraFrame.Controls.Add(this.lblChainTitle);
            this.pnlCameraFrame.Controls.Add(this.lblChainPath);
            this.pnlCameraFrame.Controls.Add(this.lblChainWarning);
            this.pnlCameraFrame.Location = new System.Drawing.Point(21, 91);
            this.pnlCameraFrame.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlCameraFrame.Name = "pnlCameraFrame";
            this.pnlCameraFrame.Size = new System.Drawing.Size(1013, 743);
            this.pnlCameraFrame.TabIndex = 1;
            // 
            // lblCameraCaption
            // 
            this.lblCameraCaption.AutoSize = true;
            this.lblCameraCaption.BackColor = System.Drawing.Color.Transparent;
            this.lblCameraCaption.Font = new System.Drawing.Font("Segoe UI", 10F, System.Drawing.FontStyle.Bold);
            this.lblCameraCaption.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(74)))), ((int)(((byte)(220)))), ((int)(((byte)(255)))));
            this.lblCameraCaption.Location = new System.Drawing.Point(21, 14);
            this.lblCameraCaption.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblCameraCaption.Name = "lblCameraCaption";
            this.lblCameraCaption.Size = new System.Drawing.Size(376, 23);
            this.lblCameraCaption.TabIndex = 0;
            this.lblCameraCaption.Text = "KINECT COLOR FEED // RIGHT ARM OVERLAY";
            // 
            // imageBox2
            // 
            this.imageBox2.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(7)))), ((int)(((byte)(11)))), ((int)(((byte)(20)))));
            this.imageBox2.Location = new System.Drawing.Point(11, 49);
            this.imageBox2.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.imageBox2.Name = "imageBox2";
            this.imageBox2.Size = new System.Drawing.Size(992, 514);
            this.imageBox2.SizeMode = System.Windows.Forms.PictureBoxSizeMode.StretchImage;
            this.imageBox2.TabIndex = 2;
            this.imageBox2.TabStop = false;
            // 
            // lblChainTitle
            // 
            this.lblChainTitle.AutoSize = true;
            this.lblChainTitle.BackColor = System.Drawing.Color.Transparent;
            this.lblChainTitle.Font = new System.Drawing.Font("Segoe UI", 9F, System.Drawing.FontStyle.Bold);
            this.lblChainTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(125)))), ((int)(((byte)(155)))), ((int)(((byte)(196)))));
            this.lblChainTitle.Location = new System.Drawing.Point(21, 578);
            this.lblChainTitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblChainTitle.Name = "lblChainTitle";
            this.lblChainTitle.Size = new System.Drawing.Size(217, 20);
            this.lblChainTitle.TabIndex = 3;
            this.lblChainTitle.Text = "ACTIVE CHAIN // RIGHT SIDE";
            // 
            // lblChainPath
            // 
            this.lblChainPath.AutoSize = true;
            this.lblChainPath.BackColor = System.Drawing.Color.Transparent;
            this.lblChainPath.Font = new System.Drawing.Font("Segoe UI", 16F, System.Drawing.FontStyle.Bold);
            this.lblChainPath.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(86)))), ((int)(((byte)(158)))));
            this.lblChainPath.Location = new System.Drawing.Point(21, 606);
            this.lblChainPath.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblChainPath.Name = "lblChainPath";
            this.lblChainPath.Size = new System.Drawing.Size(452, 37);
            this.lblChainPath.TabIndex = 4;
            this.lblChainPath.Text = "SHOULDER  ->  ELBOW  ->  WRIST";
            // 
            // lblChainWarning
            // 
            this.lblChainWarning.AutoSize = true;
            this.lblChainWarning.BackColor = System.Drawing.Color.Transparent;
            this.lblChainWarning.Font = new System.Drawing.Font("Segoe UI", 8F);
            this.lblChainWarning.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(118)))), ((int)(((byte)(139)))), ((int)(((byte)(170)))));
            this.lblChainWarning.Location = new System.Drawing.Point(21, 655);
            this.lblChainWarning.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblChainWarning.Name = "lblChainWarning";
            this.lblChainWarning.Size = new System.Drawing.Size(551, 19);
            this.lblChainWarning.TabIndex = 5;
            this.lblChainWarning.Text = "NO VALUES ARE SENT UNTIL THE RIGHT SHOULDER, ELBOW AND WRIST ARE TRACKED";
            // 
            // grpRightShoulder
            // 
            this.grpRightShoulder.BackColor = System.Drawing.Color.Transparent;
            this.grpRightShoulder.Controls.Add(this.lblShoulderTitle);
            this.grpRightShoulder.Controls.Add(this.lblShoulderSubtitle);
            this.grpRightShoulder.Controls.Add(this.pnlShoulderX);
            this.grpRightShoulder.Controls.Add(this.pnlShoulderY);
            this.grpRightShoulder.Controls.Add(this.pnlShoulderZ);
            this.grpRightShoulder.Location = new System.Drawing.Point(1067, 91);
            this.grpRightShoulder.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.grpRightShoulder.Name = "grpRightShoulder";
            this.grpRightShoulder.Size = new System.Drawing.Size(619, 155);
            this.grpRightShoulder.TabIndex = 10;
            // 
            // lblShoulderTitle
            // 
            this.lblShoulderTitle.AutoSize = true;
            this.lblShoulderTitle.BackColor = System.Drawing.Color.Transparent;
            this.lblShoulderTitle.Font = new System.Drawing.Font("Segoe UI", 12F, System.Drawing.FontStyle.Bold);
            this.lblShoulderTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(74)))), ((int)(((byte)(220)))), ((int)(((byte)(255)))));
            this.lblShoulderTitle.Location = new System.Drawing.Point(21, 14);
            this.lblShoulderTitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblShoulderTitle.Name = "lblShoulderTitle";
            this.lblShoulderTitle.Size = new System.Drawing.Size(182, 28);
            this.lblShoulderTitle.TabIndex = 0;
            this.lblShoulderTitle.Text = "RIGHT SHOULDER";
            // 
            // lblShoulderSubtitle
            // 
            this.lblShoulderSubtitle.AutoSize = true;
            this.lblShoulderSubtitle.BackColor = System.Drawing.Color.Transparent;
            this.lblShoulderSubtitle.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblShoulderSubtitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(118)))), ((int)(((byte)(139)))), ((int)(((byte)(170)))));
            this.lblShoulderSubtitle.Location = new System.Drawing.Point(21, 43);
            this.lblShoulderSubtitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblShoulderSubtitle.Name = "lblShoulderSubtitle";
            this.lblShoulderSubtitle.Size = new System.Drawing.Size(185, 19);
            this.lblShoulderSubtitle.TabIndex = 1;
            this.lblShoulderSubtitle.Text = "JOINT POSITION / METERS";
            // 
            // pnlShoulderX
            // 
            this.pnlShoulderX.BackColor = System.Drawing.Color.Transparent;
            this.pnlShoulderX.Controls.Add(this.lblShoulderX);
            this.pnlShoulderX.Controls.Add(this.txtRightShoulderX);
            this.pnlShoulderX.Location = new System.Drawing.Point(21, 71);
            this.pnlShoulderX.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlShoulderX.Name = "pnlShoulderX";
            this.pnlShoulderX.Size = new System.Drawing.Size(181, 66);
            this.pnlShoulderX.TabIndex = 2;
            // 
            // lblShoulderX
            // 
            this.lblShoulderX.AutoSize = true;
            this.lblShoulderX.BackColor = System.Drawing.Color.Transparent;
            this.lblShoulderX.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblShoulderX.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(74)))), ((int)(((byte)(220)))), ((int)(((byte)(255)))));
            this.lblShoulderX.Location = new System.Drawing.Point(13, 6);
            this.lblShoulderX.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblShoulderX.Name = "lblShoulderX";
            this.lblShoulderX.Size = new System.Drawing.Size(18, 19);
            this.lblShoulderX.TabIndex = 0;
            this.lblShoulderX.Text = "X";
            // 
            // txtRightShoulderX
            // 
            this.txtRightShoulderX.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(11)))), ((int)(((byte)(20)))), ((int)(((byte)(36)))));
            this.txtRightShoulderX.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightShoulderX.Font = new System.Drawing.Font("Consolas", 12F, System.Drawing.FontStyle.Bold);
            this.txtRightShoulderX.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(196)))), ((int)(((byte)(233)))), ((int)(((byte)(255)))));
            this.txtRightShoulderX.Location = new System.Drawing.Point(11, 27);
            this.txtRightShoulderX.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightShoulderX.Name = "txtRightShoulderX";
            this.txtRightShoulderX.ReadOnly = true;
            this.txtRightShoulderX.Size = new System.Drawing.Size(160, 24);
            this.txtRightShoulderX.TabIndex = 1;
            this.txtRightShoulderX.TabStop = false;
            this.txtRightShoulderX.Text = "--";
            this.txtRightShoulderX.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // pnlShoulderY
            // 
            this.pnlShoulderY.BackColor = System.Drawing.Color.Transparent;
            this.pnlShoulderY.Controls.Add(this.lblShoulderY);
            this.pnlShoulderY.Controls.Add(this.txtRightShoulderY);
            this.pnlShoulderY.Location = new System.Drawing.Point(219, 71);
            this.pnlShoulderY.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlShoulderY.Name = "pnlShoulderY";
            this.pnlShoulderY.Size = new System.Drawing.Size(181, 66);
            this.pnlShoulderY.TabIndex = 3;
            // 
            // lblShoulderY
            // 
            this.lblShoulderY.AutoSize = true;
            this.lblShoulderY.BackColor = System.Drawing.Color.Transparent;
            this.lblShoulderY.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblShoulderY.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(74)))), ((int)(((byte)(220)))), ((int)(((byte)(255)))));
            this.lblShoulderY.Location = new System.Drawing.Point(13, 6);
            this.lblShoulderY.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblShoulderY.Name = "lblShoulderY";
            this.lblShoulderY.Size = new System.Drawing.Size(18, 19);
            this.lblShoulderY.TabIndex = 0;
            this.lblShoulderY.Text = "Y";
            // 
            // txtRightShoulderY
            // 
            this.txtRightShoulderY.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(11)))), ((int)(((byte)(20)))), ((int)(((byte)(36)))));
            this.txtRightShoulderY.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightShoulderY.Font = new System.Drawing.Font("Consolas", 12F, System.Drawing.FontStyle.Bold);
            this.txtRightShoulderY.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(196)))), ((int)(((byte)(233)))), ((int)(((byte)(255)))));
            this.txtRightShoulderY.Location = new System.Drawing.Point(11, 27);
            this.txtRightShoulderY.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightShoulderY.Name = "txtRightShoulderY";
            this.txtRightShoulderY.ReadOnly = true;
            this.txtRightShoulderY.Size = new System.Drawing.Size(160, 24);
            this.txtRightShoulderY.TabIndex = 1;
            this.txtRightShoulderY.TabStop = false;
            this.txtRightShoulderY.Text = "--";
            this.txtRightShoulderY.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // pnlShoulderZ
            // 
            this.pnlShoulderZ.BackColor = System.Drawing.Color.Transparent;
            this.pnlShoulderZ.Controls.Add(this.lblShoulderZ);
            this.pnlShoulderZ.Controls.Add(this.txtRightShoulderZ);
            this.pnlShoulderZ.Location = new System.Drawing.Point(416, 71);
            this.pnlShoulderZ.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlShoulderZ.Name = "pnlShoulderZ";
            this.pnlShoulderZ.Size = new System.Drawing.Size(181, 66);
            this.pnlShoulderZ.TabIndex = 4;
            // 
            // lblShoulderZ
            // 
            this.lblShoulderZ.AutoSize = true;
            this.lblShoulderZ.BackColor = System.Drawing.Color.Transparent;
            this.lblShoulderZ.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblShoulderZ.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(74)))), ((int)(((byte)(220)))), ((int)(((byte)(255)))));
            this.lblShoulderZ.Location = new System.Drawing.Point(13, 6);
            this.lblShoulderZ.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblShoulderZ.Name = "lblShoulderZ";
            this.lblShoulderZ.Size = new System.Drawing.Size(18, 19);
            this.lblShoulderZ.TabIndex = 0;
            this.lblShoulderZ.Text = "Z";
            // 
            // txtRightShoulderZ
            // 
            this.txtRightShoulderZ.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(11)))), ((int)(((byte)(20)))), ((int)(((byte)(36)))));
            this.txtRightShoulderZ.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightShoulderZ.Font = new System.Drawing.Font("Consolas", 12F, System.Drawing.FontStyle.Bold);
            this.txtRightShoulderZ.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(196)))), ((int)(((byte)(233)))), ((int)(((byte)(255)))));
            this.txtRightShoulderZ.Location = new System.Drawing.Point(11, 27);
            this.txtRightShoulderZ.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightShoulderZ.Name = "txtRightShoulderZ";
            this.txtRightShoulderZ.ReadOnly = true;
            this.txtRightShoulderZ.Size = new System.Drawing.Size(160, 24);
            this.txtRightShoulderZ.TabIndex = 1;
            this.txtRightShoulderZ.TabStop = false;
            this.txtRightShoulderZ.Text = "--";
            this.txtRightShoulderZ.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // grpRightElbow
            // 
            this.grpRightElbow.BackColor = System.Drawing.Color.Transparent;
            this.grpRightElbow.Controls.Add(this.lblElbowTitle);
            this.grpRightElbow.Controls.Add(this.lblElbowSubtitle);
            this.grpRightElbow.Controls.Add(this.pnlPitchCard);
            this.grpRightElbow.Controls.Add(this.pnlRollCard);
            this.grpRightElbow.Controls.Add(this.lblElbowPositionCaption);
            this.grpRightElbow.Controls.Add(this.txtRightElbowPosition);
            this.grpRightElbow.Controls.Add(this.lblElbowHint);
            this.grpRightElbow.Location = new System.Drawing.Point(1067, 261);
            this.grpRightElbow.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.grpRightElbow.Name = "grpRightElbow";
            this.grpRightElbow.Size = new System.Drawing.Size(619, 418);
            this.grpRightElbow.TabIndex = 20;
            // 
            // lblElbowTitle
            // 
            this.lblElbowTitle.AutoSize = true;
            this.lblElbowTitle.BackColor = System.Drawing.Color.Transparent;
            this.lblElbowTitle.Font = new System.Drawing.Font("Segoe UI", 14F, System.Drawing.FontStyle.Bold);
            this.lblElbowTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(86)))), ((int)(((byte)(158)))));
            this.lblElbowTitle.Location = new System.Drawing.Point(21, 12);
            this.lblElbowTitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblElbowTitle.Name = "lblElbowTitle";
            this.lblElbowTitle.Size = new System.Drawing.Size(176, 32);
            this.lblElbowTitle.TabIndex = 0;
            this.lblElbowTitle.Text = "RIGHT ELBOW";
            // 
            // lblElbowSubtitle
            // 
            this.lblElbowSubtitle.AutoSize = true;
            this.lblElbowSubtitle.BackColor = System.Drawing.Color.Transparent;
            this.lblElbowSubtitle.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblElbowSubtitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(118)))), ((int)(((byte)(139)))), ((int)(((byte)(170)))));
            this.lblElbowSubtitle.Location = new System.Drawing.Point(21, 47);
            this.lblElbowSubtitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblElbowSubtitle.Name = "lblElbowSubtitle";
            this.lblElbowSubtitle.Size = new System.Drawing.Size(271, 19);
            this.lblElbowSubtitle.TabIndex = 1;
            this.lblElbowSubtitle.Text = "CONTROL AXES // LIVE SERVO TARGETS";
            // 
            // pnlPitchCard
            // 
            this.pnlPitchCard.BackColor = System.Drawing.Color.Transparent;
            this.pnlPitchCard.Controls.Add(this.lblPitchCaption);
            this.pnlPitchCard.Controls.Add(this.lblPitchSub);
            this.pnlPitchCard.Controls.Add(this.txtRightElbowPitch);
            this.pnlPitchCard.Controls.Add(this.lblPitchUnit);
            this.pnlPitchCard.Location = new System.Drawing.Point(21, 71);
            this.pnlPitchCard.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlPitchCard.Name = "pnlPitchCard";
            this.pnlPitchCard.Size = new System.Drawing.Size(280, 185);
            this.pnlPitchCard.TabIndex = 2;
            // 
            // lblPitchCaption
            // 
            this.lblPitchCaption.AutoSize = true;
            this.lblPitchCaption.BackColor = System.Drawing.Color.Transparent;
            this.lblPitchCaption.Font = new System.Drawing.Font("Segoe UI", 11F, System.Drawing.FontStyle.Bold);
            this.lblPitchCaption.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(179)))), ((int)(((byte)(107)))));
            this.lblPitchCaption.Location = new System.Drawing.Point(16, 12);
            this.lblPitchCaption.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblPitchCaption.Name = "lblPitchCaption";
            this.lblPitchCaption.Size = new System.Drawing.Size(151, 25);
            this.lblPitchCaption.TabIndex = 0;
            this.lblPitchCaption.Text = "PITCH // AXIS 1";
            // 
            // lblPitchSub
            // 
            this.lblPitchSub.AutoSize = true;
            this.lblPitchSub.BackColor = System.Drawing.Color.Transparent;
            this.lblPitchSub.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblPitchSub.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(149)))), ((int)(((byte)(149)))));
            this.lblPitchSub.Location = new System.Drawing.Point(16, 38);
            this.lblPitchSub.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblPitchSub.Name = "lblPitchSub";
            this.lblPitchSub.Size = new System.Drawing.Size(192, 19);
            this.lblPitchSub.TabIndex = 1;
            this.lblPitchSub.Text = "FLEXION / EXTENSION - E15";
            this.lblPitchSub.Click += new System.EventHandler(this.lblPitchSub_Click);
            // 
            // txtRightElbowPitch
            // 
            this.txtRightElbowPitch.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(28)))), ((int)(((byte)(10)))), ((int)(((byte)(17)))));
            this.txtRightElbowPitch.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightElbowPitch.Font = new System.Drawing.Font("Consolas", 32F, System.Drawing.FontStyle.Bold);
            this.txtRightElbowPitch.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(190)))), ((int)(((byte)(92)))));
            this.txtRightElbowPitch.Location = new System.Drawing.Point(16, 64);
            this.txtRightElbowPitch.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightElbowPitch.Name = "txtRightElbowPitch";
            this.txtRightElbowPitch.ReadOnly = true;
            this.txtRightElbowPitch.Size = new System.Drawing.Size(248, 63);
            this.txtRightElbowPitch.TabIndex = 2;
            this.txtRightElbowPitch.TabStop = false;
            this.txtRightElbowPitch.Text = "--";
            this.txtRightElbowPitch.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // lblPitchUnit
            // 
            this.lblPitchUnit.AutoSize = true;
            this.lblPitchUnit.BackColor = System.Drawing.Color.Transparent;
            this.lblPitchUnit.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblPitchUnit.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(255)))), ((int)(((byte)(149)))), ((int)(((byte)(149)))));
            this.lblPitchUnit.Location = new System.Drawing.Point(16, 154);
            this.lblPitchUnit.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblPitchUnit.Name = "lblPitchUnit";
            this.lblPitchUnit.Size = new System.Drawing.Size(163, 19);
            this.lblPitchUnit.TabIndex = 3;
            this.lblPitchUnit.Text = "DS5180SSG // DEGREES";
            // 
            // pnlRollCard
            // 
            this.pnlRollCard.BackColor = System.Drawing.Color.Transparent;
            this.pnlRollCard.Controls.Add(this.lblRollCaption);
            this.pnlRollCard.Controls.Add(this.lblRollSub);
            this.pnlRollCard.Controls.Add(this.txtRightElbowRoll);
            this.pnlRollCard.Controls.Add(this.lblRollUnit);
            this.pnlRollCard.Location = new System.Drawing.Point(317, 71);
            this.pnlRollCard.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlRollCard.Name = "pnlRollCard";
            this.pnlRollCard.Size = new System.Drawing.Size(280, 185);
            this.pnlRollCard.TabIndex = 3;
            // 
            // lblRollCaption
            // 
            this.lblRollCaption.AutoSize = true;
            this.lblRollCaption.BackColor = System.Drawing.Color.Transparent;
            this.lblRollCaption.Font = new System.Drawing.Font("Segoe UI", 11F, System.Drawing.FontStyle.Bold);
            this.lblRollCaption.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(126)))), ((int)(((byte)(226)))), ((int)(((byte)(255)))));
            this.lblRollCaption.Location = new System.Drawing.Point(16, 12);
            this.lblRollCaption.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblRollCaption.Name = "lblRollCaption";
            this.lblRollCaption.Size = new System.Drawing.Size(142, 25);
            this.lblRollCaption.TabIndex = 0;
            this.lblRollCaption.Text = "ROLL // AXIS 2";
            // 
            // lblRollSub
            // 
            this.lblRollSub.AutoSize = true;
            this.lblRollSub.BackColor = System.Drawing.Color.Transparent;
            this.lblRollSub.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblRollSub.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(137)))), ((int)(((byte)(207)))), ((int)(((byte)(255)))));
            this.lblRollSub.Location = new System.Drawing.Point(16, 38);
            this.lblRollSub.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblRollSub.Name = "lblRollSub";
            this.lblRollSub.Size = new System.Drawing.Size(228, 19);
            this.lblRollSub.TabIndex = 1;
            this.lblRollSub.Text = "PRONATION / SUPINATION - E07";
            // 
            // txtRightElbowRoll
            // 
            this.txtRightElbowRoll.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(9)))), ((int)(((byte)(26)))), ((int)(((byte)(40)))));
            this.txtRightElbowRoll.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightElbowRoll.Font = new System.Drawing.Font("Consolas", 32F, System.Drawing.FontStyle.Bold);
            this.txtRightElbowRoll.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(108)))), ((int)(((byte)(226)))), ((int)(((byte)(255)))));
            this.txtRightElbowRoll.Location = new System.Drawing.Point(16, 64);
            this.txtRightElbowRoll.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightElbowRoll.Name = "txtRightElbowRoll";
            this.txtRightElbowRoll.ReadOnly = true;
            this.txtRightElbowRoll.Size = new System.Drawing.Size(248, 63);
            this.txtRightElbowRoll.TabIndex = 2;
            this.txtRightElbowRoll.TabStop = false;
            this.txtRightElbowRoll.Text = "--";
            this.txtRightElbowRoll.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // lblRollUnit
            // 
            this.lblRollUnit.AutoSize = true;
            this.lblRollUnit.BackColor = System.Drawing.Color.Transparent;
            this.lblRollUnit.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblRollUnit.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(137)))), ((int)(((byte)(207)))), ((int)(((byte)(255)))));
            this.lblRollUnit.Location = new System.Drawing.Point(16, 154);
            this.lblRollUnit.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblRollUnit.Name = "lblRollUnit";
            this.lblRollUnit.Size = new System.Drawing.Size(143, 19);
            this.lblRollUnit.TabIndex = 3;
            this.lblRollUnit.Text = "MG996R // DEGREES";
            // 
            // lblElbowPositionCaption
            // 
            this.lblElbowPositionCaption.AutoSize = true;
            this.lblElbowPositionCaption.BackColor = System.Drawing.Color.Transparent;
            this.lblElbowPositionCaption.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblElbowPositionCaption.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(118)))), ((int)(((byte)(139)))), ((int)(((byte)(170)))));
            this.lblElbowPositionCaption.Location = new System.Drawing.Point(21, 271);
            this.lblElbowPositionCaption.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblElbowPositionCaption.Name = "lblElbowPositionCaption";
            this.lblElbowPositionCaption.Size = new System.Drawing.Size(289, 19);
            this.lblElbowPositionCaption.TabIndex = 4;
            this.lblElbowPositionCaption.Text = "ELBOW JOINT POSITION / CAMERA SPACE";
            // 
            // txtRightElbowPosition
            // 
            this.txtRightElbowPosition.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(10)))), ((int)(((byte)(16)))), ((int)(((byte)(28)))));
            this.txtRightElbowPosition.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightElbowPosition.Font = new System.Drawing.Font("Consolas", 10F, System.Drawing.FontStyle.Bold);
            this.txtRightElbowPosition.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(184)))), ((int)(((byte)(216)))), ((int)(((byte)(255)))));
            this.txtRightElbowPosition.Location = new System.Drawing.Point(21, 295);
            this.txtRightElbowPosition.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightElbowPosition.Multiline = true;
            this.txtRightElbowPosition.Name = "txtRightElbowPosition";
            this.txtRightElbowPosition.ReadOnly = true;
            this.txtRightElbowPosition.Size = new System.Drawing.Size(576, 84);
            this.txtRightElbowPosition.TabIndex = 5;
            this.txtRightElbowPosition.TabStop = false;
            this.txtRightElbowPosition.Text = "--";
            // 
            // lblElbowHint
            // 
            this.lblElbowHint.AutoSize = true;
            this.lblElbowHint.BackColor = System.Drawing.Color.Transparent;
            this.lblElbowHint.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Italic);
            this.lblElbowHint.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(118)))), ((int)(((byte)(139)))), ((int)(((byte)(170)))));
            this.lblElbowHint.Location = new System.Drawing.Point(21, 389);
            this.lblElbowHint.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblElbowHint.Name = "lblElbowHint";
            this.lblElbowHint.Size = new System.Drawing.Size(486, 19);
            this.lblElbowHint.TabIndex = 6;
            this.lblElbowHint.Text = "HIGHLIGHTED PITCH AND ROLL ARE THE TWO VALUES SENT TO THE ROBOT";
            // 
            // grpRightWrist
            // 
            this.grpRightWrist.BackColor = System.Drawing.Color.Transparent;
            this.grpRightWrist.Controls.Add(this.lblWristTitle);
            this.grpRightWrist.Controls.Add(this.lblWristSubtitle);
            this.grpRightWrist.Controls.Add(this.pnlWristX);
            this.grpRightWrist.Controls.Add(this.pnlWristY);
            this.grpRightWrist.Controls.Add(this.pnlWristZ);
            this.grpRightWrist.Location = new System.Drawing.Point(1067, 694);
            this.grpRightWrist.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.grpRightWrist.Name = "grpRightWrist";
            this.grpRightWrist.Size = new System.Drawing.Size(619, 155);
            this.grpRightWrist.TabIndex = 30;
            // 
            // lblWristTitle
            // 
            this.lblWristTitle.AutoSize = true;
            this.lblWristTitle.BackColor = System.Drawing.Color.Transparent;
            this.lblWristTitle.Font = new System.Drawing.Font("Segoe UI", 12F, System.Drawing.FontStyle.Bold);
            this.lblWristTitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(138)))), ((int)(((byte)(148)))), ((int)(((byte)(255)))));
            this.lblWristTitle.Location = new System.Drawing.Point(21, 14);
            this.lblWristTitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblWristTitle.Name = "lblWristTitle";
            this.lblWristTitle.Size = new System.Drawing.Size(140, 28);
            this.lblWristTitle.TabIndex = 0;
            this.lblWristTitle.Text = "RIGHT WRIST";
            // 
            // lblWristSubtitle
            // 
            this.lblWristSubtitle.AutoSize = true;
            this.lblWristSubtitle.BackColor = System.Drawing.Color.Transparent;
            this.lblWristSubtitle.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblWristSubtitle.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(118)))), ((int)(((byte)(139)))), ((int)(((byte)(170)))));
            this.lblWristSubtitle.Location = new System.Drawing.Point(21, 43);
            this.lblWristSubtitle.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblWristSubtitle.Name = "lblWristSubtitle";
            this.lblWristSubtitle.Size = new System.Drawing.Size(185, 19);
            this.lblWristSubtitle.TabIndex = 1;
            this.lblWristSubtitle.Text = "JOINT POSITION / METERS";
            // 
            // pnlWristX
            // 
            this.pnlWristX.BackColor = System.Drawing.Color.Transparent;
            this.pnlWristX.Controls.Add(this.lblWristX);
            this.pnlWristX.Controls.Add(this.txtRightWristX);
            this.pnlWristX.Location = new System.Drawing.Point(21, 71);
            this.pnlWristX.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlWristX.Name = "pnlWristX";
            this.pnlWristX.Size = new System.Drawing.Size(181, 66);
            this.pnlWristX.TabIndex = 2;
            // 
            // lblWristX
            // 
            this.lblWristX.AutoSize = true;
            this.lblWristX.BackColor = System.Drawing.Color.Transparent;
            this.lblWristX.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblWristX.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(138)))), ((int)(((byte)(148)))), ((int)(((byte)(255)))));
            this.lblWristX.Location = new System.Drawing.Point(13, 6);
            this.lblWristX.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblWristX.Name = "lblWristX";
            this.lblWristX.Size = new System.Drawing.Size(18, 19);
            this.lblWristX.TabIndex = 0;
            this.lblWristX.Text = "X";
            // 
            // txtRightWristX
            // 
            this.txtRightWristX.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(11)))), ((int)(((byte)(20)))), ((int)(((byte)(36)))));
            this.txtRightWristX.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightWristX.Font = new System.Drawing.Font("Consolas", 12F, System.Drawing.FontStyle.Bold);
            this.txtRightWristX.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(196)))), ((int)(((byte)(216)))), ((int)(((byte)(255)))));
            this.txtRightWristX.Location = new System.Drawing.Point(11, 27);
            this.txtRightWristX.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightWristX.Name = "txtRightWristX";
            this.txtRightWristX.ReadOnly = true;
            this.txtRightWristX.Size = new System.Drawing.Size(160, 24);
            this.txtRightWristX.TabIndex = 1;
            this.txtRightWristX.TabStop = false;
            this.txtRightWristX.Text = "--";
            this.txtRightWristX.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // pnlWristY
            // 
            this.pnlWristY.BackColor = System.Drawing.Color.Transparent;
            this.pnlWristY.Controls.Add(this.lblWristY);
            this.pnlWristY.Controls.Add(this.txtRightWristY);
            this.pnlWristY.Location = new System.Drawing.Point(219, 71);
            this.pnlWristY.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlWristY.Name = "pnlWristY";
            this.pnlWristY.Size = new System.Drawing.Size(181, 66);
            this.pnlWristY.TabIndex = 3;
            // 
            // lblWristY
            // 
            this.lblWristY.AutoSize = true;
            this.lblWristY.BackColor = System.Drawing.Color.Transparent;
            this.lblWristY.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblWristY.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(138)))), ((int)(((byte)(148)))), ((int)(((byte)(255)))));
            this.lblWristY.Location = new System.Drawing.Point(13, 6);
            this.lblWristY.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblWristY.Name = "lblWristY";
            this.lblWristY.Size = new System.Drawing.Size(18, 19);
            this.lblWristY.TabIndex = 0;
            this.lblWristY.Text = "Y";
            // 
            // txtRightWristY
            // 
            this.txtRightWristY.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(11)))), ((int)(((byte)(20)))), ((int)(((byte)(36)))));
            this.txtRightWristY.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightWristY.Font = new System.Drawing.Font("Consolas", 12F, System.Drawing.FontStyle.Bold);
            this.txtRightWristY.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(196)))), ((int)(((byte)(216)))), ((int)(((byte)(255)))));
            this.txtRightWristY.Location = new System.Drawing.Point(11, 27);
            this.txtRightWristY.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightWristY.Name = "txtRightWristY";
            this.txtRightWristY.ReadOnly = true;
            this.txtRightWristY.Size = new System.Drawing.Size(160, 24);
            this.txtRightWristY.TabIndex = 1;
            this.txtRightWristY.TabStop = false;
            this.txtRightWristY.Text = "--";
            this.txtRightWristY.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // pnlWristZ
            // 
            this.pnlWristZ.BackColor = System.Drawing.Color.Transparent;
            this.pnlWristZ.Controls.Add(this.lblWristZ);
            this.pnlWristZ.Controls.Add(this.txtRightWristZ);
            this.pnlWristZ.Location = new System.Drawing.Point(416, 71);
            this.pnlWristZ.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.pnlWristZ.Name = "pnlWristZ";
            this.pnlWristZ.Size = new System.Drawing.Size(181, 66);
            this.pnlWristZ.TabIndex = 4;
            // 
            // lblWristZ
            // 
            this.lblWristZ.AutoSize = true;
            this.lblWristZ.BackColor = System.Drawing.Color.Transparent;
            this.lblWristZ.Font = new System.Drawing.Font("Segoe UI", 8F, System.Drawing.FontStyle.Bold);
            this.lblWristZ.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(138)))), ((int)(((byte)(148)))), ((int)(((byte)(255)))));
            this.lblWristZ.Location = new System.Drawing.Point(13, 6);
            this.lblWristZ.Margin = new System.Windows.Forms.Padding(4, 0, 4, 0);
            this.lblWristZ.Name = "lblWristZ";
            this.lblWristZ.Size = new System.Drawing.Size(18, 19);
            this.lblWristZ.TabIndex = 0;
            this.lblWristZ.Text = "Z";
            // 
            // txtRightWristZ
            // 
            this.txtRightWristZ.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(11)))), ((int)(((byte)(20)))), ((int)(((byte)(36)))));
            this.txtRightWristZ.BorderStyle = System.Windows.Forms.BorderStyle.None;
            this.txtRightWristZ.Font = new System.Drawing.Font("Consolas", 12F, System.Drawing.FontStyle.Bold);
            this.txtRightWristZ.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(196)))), ((int)(((byte)(216)))), ((int)(((byte)(255)))));
            this.txtRightWristZ.Location = new System.Drawing.Point(11, 27);
            this.txtRightWristZ.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.txtRightWristZ.Name = "txtRightWristZ";
            this.txtRightWristZ.ReadOnly = true;
            this.txtRightWristZ.Size = new System.Drawing.Size(160, 24);
            this.txtRightWristZ.TabIndex = 1;
            this.txtRightWristZ.TabStop = false;
            this.txtRightWristZ.Text = "--";
            this.txtRightWristZ.TextAlign = System.Windows.Forms.HorizontalAlignment.Center;
            // 
            // serialPort1
            // 
            this.serialPort1.PortName = "COM14";
            // 
            // timerKinect
            // 
            this.timerKinect.Enabled = true;
            this.timerKinect.Interval = 30;
            // 
            // Form1
            // 
            this.AutoScaleDimensions = new System.Drawing.SizeF(8F, 16F);
            // Custom full-screen scaling in Form1.cs owns all layout; WinForms DPI
            // auto-scaling would otherwise scale the controls a second time.
            this.AutoScaleMode = System.Windows.Forms.AutoScaleMode.None;
            this.BackColor = System.Drawing.Color.FromArgb(((int)(((byte)(4)))), ((int)(((byte)(5)))), ((int)(((byte)(10)))));
            this.ClientSize = new System.Drawing.Size(1707, 1009);
            this.Controls.Add(this.tabPage1);
            this.FormBorderStyle = System.Windows.Forms.FormBorderStyle.None;
            this.Margin = new System.Windows.Forms.Padding(4, 4, 4, 4);
            this.Name = "Form1";
            this.StartPosition = System.Windows.Forms.FormStartPosition.CenterScreen;
            this.Text = "RIGHT ARM // ELBOW CONTROL HUD";
            this.FormClosing += new System.Windows.Forms.FormClosingEventHandler(this.Form1_FormClosing);
            this.Load += new System.EventHandler(this.Form1_Load);
            this.tabPage1.ResumeLayout(false);
            this.pnlHeader.ResumeLayout(false);
            this.pnlHeader.PerformLayout();
            this.pnlBadge.ResumeLayout(false);
            this.pnlCameraFrame.ResumeLayout(false);
            this.pnlCameraFrame.PerformLayout();
            ((System.ComponentModel.ISupportInitialize)(this.imageBox2)).EndInit();
            this.grpRightShoulder.ResumeLayout(false);
            this.grpRightShoulder.PerformLayout();
            this.pnlShoulderX.ResumeLayout(false);
            this.pnlShoulderX.PerformLayout();
            this.pnlShoulderY.ResumeLayout(false);
            this.pnlShoulderY.PerformLayout();
            this.pnlShoulderZ.ResumeLayout(false);
            this.pnlShoulderZ.PerformLayout();
            this.grpRightElbow.ResumeLayout(false);
            this.grpRightElbow.PerformLayout();
            this.pnlPitchCard.ResumeLayout(false);
            this.pnlPitchCard.PerformLayout();
            this.pnlRollCard.ResumeLayout(false);
            this.pnlRollCard.PerformLayout();
            this.grpRightWrist.ResumeLayout(false);
            this.grpRightWrist.PerformLayout();
            this.pnlWristX.ResumeLayout(false);
            this.pnlWristX.PerformLayout();
            this.pnlWristY.ResumeLayout(false);
            this.pnlWristY.PerformLayout();
            this.pnlWristZ.ResumeLayout(false);
            this.pnlWristZ.PerformLayout();
            this.ResumeLayout(false);

        }

        #endregion

        private System.Windows.Forms.Panel tabPage1;
        private System.Windows.Forms.Panel pnlHeader;
        private System.Windows.Forms.Label lblHeaderTitle;
        private System.Windows.Forms.Label lblHeaderSubtitle;
        private System.Windows.Forms.Panel pnlBadge;
        private System.Windows.Forms.Label lblBadgeText;
        private System.Windows.Forms.Panel pnlCameraFrame;
        private System.Windows.Forms.Label lblCameraCaption;
        private Emgu.CV.UI.ImageBox imageBox2;
        private System.Windows.Forms.Label lblChainTitle;
        private System.Windows.Forms.Label lblChainPath;
        private System.Windows.Forms.Label lblChainWarning;
        private System.Windows.Forms.Panel grpRightShoulder;
        private System.Windows.Forms.Label lblShoulderTitle;
        private System.Windows.Forms.Label lblShoulderSubtitle;
        private System.Windows.Forms.Panel pnlShoulderX;
        private System.Windows.Forms.Panel pnlShoulderY;
        private System.Windows.Forms.Panel pnlShoulderZ;
        private System.Windows.Forms.TextBox txtRightShoulderX;
        private System.Windows.Forms.TextBox txtRightShoulderY;
        private System.Windows.Forms.TextBox txtRightShoulderZ;
        private System.Windows.Forms.Label lblShoulderX;
        private System.Windows.Forms.Label lblShoulderY;
        private System.Windows.Forms.Label lblShoulderZ;
        private System.Windows.Forms.Panel grpRightElbow;
        private System.Windows.Forms.Label lblElbowTitle;
        private System.Windows.Forms.Label lblElbowSubtitle;
        private System.Windows.Forms.Panel pnlPitchCard;
        private System.Windows.Forms.Panel pnlRollCard;
        private System.Windows.Forms.Label lblPitchCaption;
        private System.Windows.Forms.Label lblPitchSub;
        private System.Windows.Forms.Label lblPitchUnit;
        private System.Windows.Forms.Label lblRollCaption;
        private System.Windows.Forms.Label lblRollSub;
        private System.Windows.Forms.Label lblRollUnit;
        private System.Windows.Forms.TextBox txtRightElbowPitch;
        private System.Windows.Forms.TextBox txtRightElbowRoll;
        private System.Windows.Forms.Label lblElbowPositionCaption;
        private System.Windows.Forms.TextBox txtRightElbowPosition;
        private System.Windows.Forms.Label lblElbowHint;
        private System.Windows.Forms.Panel grpRightWrist;
        private System.Windows.Forms.Label lblWristTitle;
        private System.Windows.Forms.Label lblWristSubtitle;
        private System.Windows.Forms.Panel pnlWristX;
        private System.Windows.Forms.Panel pnlWristY;
        private System.Windows.Forms.Panel pnlWristZ;
        private System.Windows.Forms.TextBox txtRightWristX;
        private System.Windows.Forms.TextBox txtRightWristY;
        private System.Windows.Forms.TextBox txtRightWristZ;
        private System.Windows.Forms.Label lblWristX;
        private System.Windows.Forms.Label lblWristY;
        private System.Windows.Forms.Label lblWristZ;
        private System.IO.Ports.SerialPort serialPort1;
        private System.Windows.Forms.Timer timerKinect;
    }
}

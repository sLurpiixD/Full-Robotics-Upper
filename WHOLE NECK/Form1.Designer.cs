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
        protected override void Dispose(bool disposing)
        {
            if (disposing && (components != null))
            {
                components.Dispose();
            }
            base.Dispose(disposing);
        }

        #region Windows Form Designer generated code

        private void InitializeComponent()
        {
            System.ComponentModel.ComponentResourceManager resources = new System.ComponentModel.ComponentResourceManager(typeof(Form1));
            this.picBackground = new System.Windows.Forms.PictureBox();
            this.cyberPanelYaw = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberPanelRoll = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberPanelPitch = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberTitleQuaternion = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberPanelW = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberPanelX = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberPanelY = new ReaLTaiizor.Controls.CyberTextBox();
            this.cyberPanelZ = new ReaLTaiizor.Controls.CyberTextBox();
            this.btnConnect = new ReaLTaiizor.Controls.CyberButton();
            this.cmbPort = new System.Windows.Forms.ComboBox();
            this.txtYaw = new System.Windows.Forms.TextBox();
            this.txtRoll = new System.Windows.Forms.TextBox();
            this.txtPitch = new System.Windows.Forms.TextBox();
            this.txtY = new System.Windows.Forms.TextBox();
            this.txtW = new System.Windows.Forms.TextBox();
            this.txtX = new System.Windows.Forms.TextBox();
            this.txtZ = new System.Windows.Forms.TextBox();
            this.lblYaw = new System.Windows.Forms.Label();
            this.lblRoll = new System.Windows.Forms.Label();
            this.lblPitch = new System.Windows.Forms.Label();
            this.lblW = new System.Windows.Forms.Label();
            this.lblY = new System.Windows.Forms.Label();
            this.lblX = new System.Windows.Forms.Label();
            this.lblZ = new System.Windows.Forms.Label();
            this.picCamera = new System.Windows.Forms.PictureBox();
            this.btnCenter = new ReaLTaiizor.Controls.CyberButton();
            ((System.ComponentModel.ISupportInitialize)(this.picBackground)).BeginInit();
            ((System.ComponentModel.ISupportInitialize)(this.picCamera)).BeginInit();
            this.SuspendLayout();
            // 
            // picBackground
            // 
            this.picBackground.ErrorImage = ((System.Drawing.Image)(resources.GetObject("picBackground.ErrorImage")));
            this.picBackground.Image = ((System.Drawing.Image)(resources.GetObject("picBackground.Image")));
            this.picBackground.Location = new System.Drawing.Point(2, 1);
            this.picBackground.Name = "picBackground";
            this.picBackground.Size = new System.Drawing.Size(801, 452);
            this.picBackground.SizeMode = System.Windows.Forms.PictureBoxSizeMode.StretchImage;
            this.picBackground.TabIndex = 0;
            this.picBackground.TabStop = false;
            // 
            // cyberPanelYaw
            // 
            this.cyberPanelYaw.Alpha = 20;
            this.cyberPanelYaw.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelYaw.Background_WidthPen = 3F;
            this.cyberPanelYaw.BackgroundPen = true;
            this.cyberPanelYaw.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelYaw.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelYaw.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelYaw.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelYaw.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelYaw.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelYaw.Font = new System.Drawing.Font("Arial", 17F);
            this.cyberPanelYaw.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelYaw.Lighting = false;
            this.cyberPanelYaw.LinearGradientPen = false;
            this.cyberPanelYaw.Location = new System.Drawing.Point(24, 355);
            this.cyberPanelYaw.Name = "cyberPanelYaw";
            this.cyberPanelYaw.PenWidth = 15;
            this.cyberPanelYaw.RGB = false;
            this.cyberPanelYaw.Rounding = true;
            this.cyberPanelYaw.RoundingInt = 60;
            this.cyberPanelYaw.Size = new System.Drawing.Size(160, 71);
            this.cyberPanelYaw.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelYaw.TabIndex = 1;
            this.cyberPanelYaw.Tag = "Cyber";
            this.cyberPanelYaw.TextButton = "";
            this.cyberPanelYaw.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelYaw.Timer_RGB = 300;
            // 
            // cyberPanelRoll
            // 
            this.cyberPanelRoll.Alpha = 20;
            this.cyberPanelRoll.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelRoll.Background_WidthPen = 3F;
            this.cyberPanelRoll.BackgroundPen = true;
            this.cyberPanelRoll.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelRoll.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelRoll.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelRoll.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelRoll.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelRoll.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelRoll.Font = new System.Drawing.Font("Arial", 17F);
            this.cyberPanelRoll.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelRoll.Lighting = false;
            this.cyberPanelRoll.LinearGradientPen = false;
            this.cyberPanelRoll.Location = new System.Drawing.Point(205, 355);
            this.cyberPanelRoll.Name = "cyberPanelRoll";
            this.cyberPanelRoll.PenWidth = 15;
            this.cyberPanelRoll.RGB = false;
            this.cyberPanelRoll.Rounding = true;
            this.cyberPanelRoll.RoundingInt = 60;
            this.cyberPanelRoll.Size = new System.Drawing.Size(164, 71);
            this.cyberPanelRoll.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelRoll.TabIndex = 3;
            this.cyberPanelRoll.Tag = "Cyber";
            this.cyberPanelRoll.TextButton = "";
            this.cyberPanelRoll.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelRoll.Timer_RGB = 300;
            // 
            // cyberPanelPitch
            // 
            this.cyberPanelPitch.Alpha = 20;
            this.cyberPanelPitch.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelPitch.Background_WidthPen = 3F;
            this.cyberPanelPitch.BackgroundPen = true;
            this.cyberPanelPitch.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelPitch.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelPitch.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelPitch.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelPitch.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelPitch.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelPitch.Font = new System.Drawing.Font("Arial", 17F);
            this.cyberPanelPitch.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelPitch.Lighting = false;
            this.cyberPanelPitch.LinearGradientPen = false;
            this.cyberPanelPitch.Location = new System.Drawing.Point(391, 354);
            this.cyberPanelPitch.Name = "cyberPanelPitch";
            this.cyberPanelPitch.PenWidth = 15;
            this.cyberPanelPitch.RGB = false;
            this.cyberPanelPitch.Rounding = true;
            this.cyberPanelPitch.RoundingInt = 60;
            this.cyberPanelPitch.Size = new System.Drawing.Size(164, 71);
            this.cyberPanelPitch.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelPitch.TabIndex = 4;
            this.cyberPanelPitch.Tag = "Cyber";
            this.cyberPanelPitch.TextButton = "";
            this.cyberPanelPitch.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelPitch.Timer_RGB = 300;
            // 
            // cyberTitleQuaternion
            // 
            this.cyberTitleQuaternion.Alpha = 20;
            this.cyberTitleQuaternion.BackColor = System.Drawing.Color.Transparent;
            this.cyberTitleQuaternion.Background_WidthPen = 3F;
            this.cyberTitleQuaternion.BackgroundPen = true;
            this.cyberTitleQuaternion.ColorBackground = System.Drawing.Color.DimGray;
            this.cyberTitleQuaternion.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberTitleQuaternion.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberTitleQuaternion.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberTitleQuaternion.ColorPen_2 = System.Drawing.Color.DimGray;
            this.cyberTitleQuaternion.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberTitleQuaternion.Font = new System.Drawing.Font("Gill Sans Ultra Bold", 13F);
            this.cyberTitleQuaternion.ForeColor = System.Drawing.Color.Black;
            this.cyberTitleQuaternion.Lighting = false;
            this.cyberTitleQuaternion.LinearGradientPen = false;
            this.cyberTitleQuaternion.Location = new System.Drawing.Point(571, 12);
            this.cyberTitleQuaternion.Name = "cyberTitleQuaternion";
            this.cyberTitleQuaternion.PenWidth = 15;
            this.cyberTitleQuaternion.RGB = false;
            this.cyberTitleQuaternion.Rounding = true;
            this.cyberTitleQuaternion.RoundingInt = 60;
            this.cyberTitleQuaternion.Size = new System.Drawing.Size(217, 55);
            this.cyberTitleQuaternion.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberTitleQuaternion.TabIndex = 5;
            this.cyberTitleQuaternion.Tag = "Cyber";
            this.cyberTitleQuaternion.TextButton = "QUATERNION";
            this.cyberTitleQuaternion.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberTitleQuaternion.Timer_RGB = 300;
            this.cyberTitleQuaternion.Load += new System.EventHandler(this.cyberTitleQuaternion_Load);
            // 
            // cyberPanelW
            // 
            this.cyberPanelW.Alpha = 20;
            this.cyberPanelW.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelW.Background_WidthPen = 3F;
            this.cyberPanelW.BackgroundPen = true;
            this.cyberPanelW.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelW.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelW.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelW.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelW.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelW.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelW.Font = new System.Drawing.Font("Arial", 15F);
            this.cyberPanelW.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelW.Lighting = false;
            this.cyberPanelW.LinearGradientPen = false;
            this.cyberPanelW.Location = new System.Drawing.Point(571, 83);
            this.cyberPanelW.Name = "cyberPanelW";
            this.cyberPanelW.PenWidth = 15;
            this.cyberPanelW.RGB = false;
            this.cyberPanelW.Rounding = true;
            this.cyberPanelW.RoundingInt = 60;
            this.cyberPanelW.Size = new System.Drawing.Size(105, 62);
            this.cyberPanelW.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelW.TabIndex = 6;
            this.cyberPanelW.Tag = "Cyber";
            this.cyberPanelW.TextButton = "";
            this.cyberPanelW.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelW.Timer_RGB = 300;
            // 
            // cyberPanelX
            // 
            this.cyberPanelX.Alpha = 20;
            this.cyberPanelX.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelX.Background_WidthPen = 3F;
            this.cyberPanelX.BackgroundPen = true;
            this.cyberPanelX.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelX.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelX.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelX.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelX.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelX.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelX.Font = new System.Drawing.Font("Arial", 15F);
            this.cyberPanelX.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelX.Lighting = false;
            this.cyberPanelX.LinearGradientPen = false;
            this.cyberPanelX.Location = new System.Drawing.Point(682, 83);
            this.cyberPanelX.Name = "cyberPanelX";
            this.cyberPanelX.PenWidth = 15;
            this.cyberPanelX.RGB = false;
            this.cyberPanelX.Rounding = true;
            this.cyberPanelX.RoundingInt = 60;
            this.cyberPanelX.Size = new System.Drawing.Size(106, 62);
            this.cyberPanelX.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelX.TabIndex = 7;
            this.cyberPanelX.Tag = "Cyber";
            this.cyberPanelX.TextButton = "";
            this.cyberPanelX.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelX.Timer_RGB = 300;
            // 
            // cyberPanelY
            // 
            this.cyberPanelY.Alpha = 20;
            this.cyberPanelY.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelY.Background_WidthPen = 3F;
            this.cyberPanelY.BackgroundPen = true;
            this.cyberPanelY.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelY.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelY.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelY.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelY.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelY.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelY.Font = new System.Drawing.Font("Arial", 15F);
            this.cyberPanelY.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelY.Lighting = false;
            this.cyberPanelY.LinearGradientPen = false;
            this.cyberPanelY.Location = new System.Drawing.Point(571, 162);
            this.cyberPanelY.Name = "cyberPanelY";
            this.cyberPanelY.PenWidth = 15;
            this.cyberPanelY.RGB = false;
            this.cyberPanelY.Rounding = true;
            this.cyberPanelY.RoundingInt = 60;
            this.cyberPanelY.Size = new System.Drawing.Size(105, 62);
            this.cyberPanelY.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelY.TabIndex = 8;
            this.cyberPanelY.Tag = "Cyber";
            this.cyberPanelY.TextButton = "";
            this.cyberPanelY.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelY.Timer_RGB = 300;
            // 
            // cyberPanelZ
            // 
            this.cyberPanelZ.Alpha = 20;
            this.cyberPanelZ.BackColor = System.Drawing.Color.Transparent;
            this.cyberPanelZ.Background_WidthPen = 3F;
            this.cyberPanelZ.BackgroundPen = true;
            this.cyberPanelZ.ColorBackground = System.Drawing.Color.Silver;
            this.cyberPanelZ.ColorBackground_Pen = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelZ.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelZ.ColorPen_1 = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.cyberPanelZ.ColorPen_2 = System.Drawing.Color.Gray;
            this.cyberPanelZ.CyberTextBoxStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.cyberPanelZ.Font = new System.Drawing.Font("Arial", 15F);
            this.cyberPanelZ.ForeColor = System.Drawing.Color.FromArgb(((int)(((byte)(245)))), ((int)(((byte)(245)))), ((int)(((byte)(245)))));
            this.cyberPanelZ.Lighting = false;
            this.cyberPanelZ.LinearGradientPen = false;
            this.cyberPanelZ.Location = new System.Drawing.Point(682, 162);
            this.cyberPanelZ.Name = "cyberPanelZ";
            this.cyberPanelZ.PenWidth = 15;
            this.cyberPanelZ.RGB = false;
            this.cyberPanelZ.Rounding = true;
            this.cyberPanelZ.RoundingInt = 60;
            this.cyberPanelZ.Size = new System.Drawing.Size(100, 62);
            this.cyberPanelZ.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.cyberPanelZ.TabIndex = 9;
            this.cyberPanelZ.Tag = "Cyber";
            this.cyberPanelZ.TextButton = "";
            this.cyberPanelZ.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.cyberPanelZ.Timer_RGB = 300;
            // 
            // btnConnect
            // 
            this.btnConnect.Alpha = 20;
            this.btnConnect.BackColor = System.Drawing.Color.Transparent;
            this.btnConnect.Background = true;
            this.btnConnect.Background_WidthPen = 4F;
            this.btnConnect.BackgroundPen = true;
            this.btnConnect.ColorBackground = System.Drawing.Color.Gray;
            this.btnConnect.ColorBackground_1 = System.Drawing.Color.Gray;
            this.btnConnect.ColorBackground_2 = System.Drawing.Color.Gray;
            this.btnConnect.ColorBackground_Pen = System.Drawing.Color.Gray;
            this.btnConnect.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.btnConnect.ColorPen_1 = System.Drawing.Color.Gray;
            this.btnConnect.ColorPen_2 = System.Drawing.Color.FromArgb(((int)(((byte)(64)))), ((int)(((byte)(64)))), ((int)(((byte)(64)))));
            this.btnConnect.CyberButtonStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.btnConnect.Effect_1 = true;
            this.btnConnect.Effect_1_ColorBackground = System.Drawing.Color.FromArgb(((int)(((byte)(64)))), ((int)(((byte)(64)))), ((int)(((byte)(64)))));
            this.btnConnect.Effect_1_Transparency = 25;
            this.btnConnect.Effect_2 = true;
            this.btnConnect.Effect_2_ColorBackground = System.Drawing.Color.DimGray;
            this.btnConnect.Effect_2_Transparency = 20;
            this.btnConnect.Font = new System.Drawing.Font("Gill Sans Ultra Bold", 10.2F, System.Drawing.FontStyle.Regular, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.btnConnect.ForeColor = System.Drawing.Color.Black;
            this.btnConnect.Lighting = false;
            this.btnConnect.LinearGradient_Background = false;
            this.btnConnect.LinearGradientPen = false;
            this.btnConnect.Location = new System.Drawing.Point(618, 315);
            this.btnConnect.Name = "btnConnect";
            this.btnConnect.PenWidth = 15;
            this.btnConnect.Rounding = true;
            this.btnConnect.RoundingInt = 70;
            this.btnConnect.Size = new System.Drawing.Size(121, 47);
            this.btnConnect.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.btnConnect.TabIndex = 10;
            this.btnConnect.Tag = "Cyber";
            this.btnConnect.TextButton = "CONNECT";
            this.btnConnect.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.btnConnect.Timer_Effect_1 = 5;
            this.btnConnect.Timer_RGB = 300;
            this.btnConnect.Click += new System.EventHandler(this.btnConnect_Click);
            // 
            // cmbPort
            // 
            this.cmbPort.FormattingEnabled = true;
            this.cmbPort.Location = new System.Drawing.Point(618, 285);
            this.cmbPort.Name = "cmbPort";
            this.cmbPort.Size = new System.Drawing.Size(121, 24);
            this.cmbPort.TabIndex = 11;
            this.cmbPort.SelectedIndexChanged += new System.EventHandler(this.cmbPort_SelectedIndexChanged);
            // 
            // txtYaw
            // 
            this.txtYaw.BackColor = System.Drawing.Color.Silver;
            this.txtYaw.Location = new System.Drawing.Point(86, 393);
            this.txtYaw.Name = "txtYaw";
            this.txtYaw.Size = new System.Drawing.Size(36, 22);
            this.txtYaw.TabIndex = 12;
            this.txtYaw.TextChanged += new System.EventHandler(this.txtYaw_TextChanged);
            // 
            // txtRoll
            // 
            this.txtRoll.BackColor = System.Drawing.Color.Silver;
            this.txtRoll.ForeColor = System.Drawing.Color.Black;
            this.txtRoll.Location = new System.Drawing.Point(270, 390);
            this.txtRoll.Name = "txtRoll";
            this.txtRoll.Size = new System.Drawing.Size(39, 22);
            this.txtRoll.TabIndex = 13;
            this.txtRoll.TextChanged += new System.EventHandler(this.txtRoll_TextChanged);
            // 
            // txtPitch
            // 
            this.txtPitch.BackColor = System.Drawing.Color.Silver;
            this.txtPitch.Location = new System.Drawing.Point(456, 390);
            this.txtPitch.Name = "txtPitch";
            this.txtPitch.Size = new System.Drawing.Size(38, 22);
            this.txtPitch.TabIndex = 14;
            this.txtPitch.TextChanged += new System.EventHandler(this.txtPitch_TextChanged);
            // 
            // txtY
            // 
            this.txtY.BackColor = System.Drawing.Color.Silver;
            this.txtY.Location = new System.Drawing.Point(608, 194);
            this.txtY.Name = "txtY";
            this.txtY.Size = new System.Drawing.Size(33, 22);
            this.txtY.TabIndex = 15;
            this.txtY.TextChanged += new System.EventHandler(this.txtY_TextChanged);
            // 
            // txtW
            // 
            this.txtW.BackColor = System.Drawing.Color.Silver;
            this.txtW.ForeColor = System.Drawing.Color.Black;
            this.txtW.Location = new System.Drawing.Point(606, 114);
            this.txtW.Name = "txtW";
            this.txtW.Size = new System.Drawing.Size(33, 22);
            this.txtW.TabIndex = 16;
            this.txtW.TextChanged += new System.EventHandler(this.txtW_TextChanged);
            // 
            // txtX
            // 
            this.txtX.BackColor = System.Drawing.Color.Silver;
            this.txtX.Location = new System.Drawing.Point(722, 114);
            this.txtX.Name = "txtX";
            this.txtX.Size = new System.Drawing.Size(30, 22);
            this.txtX.TabIndex = 17;
            this.txtX.TextChanged += new System.EventHandler(this.txtX_TextChanged);
            // 
            // txtZ
            // 
            this.txtZ.BackColor = System.Drawing.Color.Silver;
            this.txtZ.Location = new System.Drawing.Point(720, 193);
            this.txtZ.Name = "txtZ";
            this.txtZ.Size = new System.Drawing.Size(30, 22);
            this.txtZ.TabIndex = 18;
            this.txtZ.TextChanged += new System.EventHandler(this.txtZ_TextChanged);
            // 
            // lblYaw
            // 
            this.lblYaw.AutoSize = true;
            this.lblYaw.BackColor = System.Drawing.Color.Silver;
            this.lblYaw.Font = new System.Drawing.Font("Arial Narrow", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblYaw.Location = new System.Drawing.Point(76, 362);
            this.lblYaw.Name = "lblYaw";
            this.lblYaw.Size = new System.Drawing.Size(57, 27);
            this.lblYaw.TabIndex = 19;
            this.lblYaw.Text = "YAW";
            // 
            // lblRoll
            // 
            this.lblRoll.AutoSize = true;
            this.lblRoll.BackColor = System.Drawing.Color.Silver;
            this.lblRoll.Font = new System.Drawing.Font("Arial Narrow", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblRoll.ForeColor = System.Drawing.Color.Black;
            this.lblRoll.Location = new System.Drawing.Point(262, 362);
            this.lblRoll.Name = "lblRoll";
            this.lblRoll.Size = new System.Drawing.Size(65, 27);
            this.lblRoll.TabIndex = 20;
            this.lblRoll.Text = "ROLL";
            // 
            // lblPitch
            // 
            this.lblPitch.AutoSize = true;
            this.lblPitch.BackColor = System.Drawing.Color.Silver;
            this.lblPitch.Font = new System.Drawing.Font("Arial Narrow", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblPitch.Location = new System.Drawing.Point(444, 360);
            this.lblPitch.Name = "lblPitch";
            this.lblPitch.Size = new System.Drawing.Size(70, 27);
            this.lblPitch.TabIndex = 21;
            this.lblPitch.Text = "PITCH";
            // 
            // lblW
            // 
            this.lblW.AutoSize = true;
            this.lblW.BackColor = System.Drawing.Color.Silver;
            this.lblW.Font = new System.Drawing.Font("Arial Narrow", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblW.Location = new System.Drawing.Point(609, 86);
            this.lblW.Name = "lblW";
            this.lblW.Size = new System.Drawing.Size(30, 27);
            this.lblW.TabIndex = 22;
            this.lblW.Text = "W";
            // 
            // lblY
            // 
            this.lblY.AutoSize = true;
            this.lblY.BackColor = System.Drawing.Color.Silver;
            this.lblY.Font = new System.Drawing.Font("Arial Narrow", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblY.Location = new System.Drawing.Point(613, 166);
            this.lblY.Name = "lblY";
            this.lblY.Size = new System.Drawing.Size(25, 27);
            this.lblY.TabIndex = 23;
            this.lblY.Text = "Y";
            this.lblY.Click += new System.EventHandler(this.lblY_Click);
            // 
            // lblX
            // 
            this.lblX.AutoSize = true;
            this.lblX.BackColor = System.Drawing.Color.Silver;
            this.lblX.Font = new System.Drawing.Font("Arial", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblX.Location = new System.Drawing.Point(725, 86);
            this.lblX.Name = "lblX";
            this.lblX.Size = new System.Drawing.Size(27, 27);
            this.lblX.TabIndex = 24;
            this.lblX.Text = "X";
            // 
            // lblZ
            // 
            this.lblZ.AutoSize = true;
            this.lblZ.BackColor = System.Drawing.Color.Silver;
            this.lblZ.Font = new System.Drawing.Font("Arial Narrow", 13.8F, System.Drawing.FontStyle.Bold, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.lblZ.Location = new System.Drawing.Point(724, 165);
            this.lblZ.Name = "lblZ";
            this.lblZ.Size = new System.Drawing.Size(24, 27);
            this.lblZ.TabIndex = 25;
            this.lblZ.Text = "Z";
            // 
            // picCamera
            // 
            this.picCamera.Location = new System.Drawing.Point(24, 74);
            this.picCamera.Name = "picCamera";
            this.picCamera.Size = new System.Drawing.Size(531, 265);
            this.picCamera.TabIndex = 26;
            this.picCamera.TabStop = false;
            // 
            // btnCenter
            // 
            this.btnCenter.Alpha = 20;
            this.btnCenter.BackColor = System.Drawing.Color.Transparent;
            this.btnCenter.Background = true;
            this.btnCenter.Background_WidthPen = 4F;
            this.btnCenter.BackgroundPen = true;
            this.btnCenter.ColorBackground = System.Drawing.Color.Gray;
            this.btnCenter.ColorBackground_1 = System.Drawing.Color.Gray;
            this.btnCenter.ColorBackground_2 = System.Drawing.Color.Gray;
            this.btnCenter.ColorBackground_Pen = System.Drawing.Color.Gray;
            this.btnCenter.ColorLighting = System.Drawing.Color.FromArgb(((int)(((byte)(29)))), ((int)(((byte)(200)))), ((int)(((byte)(238)))));
            this.btnCenter.ColorPen_1 = System.Drawing.Color.Gray;
            this.btnCenter.ColorPen_2 = System.Drawing.Color.FromArgb(((int)(((byte)(64)))), ((int)(((byte)(64)))), ((int)(((byte)(64)))));
            this.btnCenter.CyberButtonStyle = ReaLTaiizor.Enum.Cyber.StateStyle.Custom;
            this.btnCenter.Effect_1 = true;
            this.btnCenter.Effect_1_ColorBackground = System.Drawing.Color.FromArgb(((int)(((byte)(64)))), ((int)(((byte)(64)))), ((int)(((byte)(64)))));
            this.btnCenter.Effect_1_Transparency = 25;
            this.btnCenter.Effect_2 = true;
            this.btnCenter.Effect_2_ColorBackground = System.Drawing.Color.DimGray;
            this.btnCenter.Effect_2_Transparency = 20;
            this.btnCenter.Font = new System.Drawing.Font("Gill Sans Ultra Bold", 10.2F, System.Drawing.FontStyle.Regular, System.Drawing.GraphicsUnit.Point, ((byte)(0)));
            this.btnCenter.ForeColor = System.Drawing.Color.Black;
            this.btnCenter.Lighting = false;
            this.btnCenter.LinearGradient_Background = false;
            this.btnCenter.LinearGradientPen = false;
            this.btnCenter.Location = new System.Drawing.Point(618, 368);
            this.btnCenter.Name = "btnCenter";
            this.btnCenter.PenWidth = 15;
            this.btnCenter.Rounding = true;
            this.btnCenter.RoundingInt = 70;
            this.btnCenter.Size = new System.Drawing.Size(121, 47);
            this.btnCenter.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.HighQuality;
            this.btnCenter.TabIndex = 27;
            this.btnCenter.Tag = "Cyber";
            this.btnCenter.TextButton = "CENTER";
            this.btnCenter.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            this.btnCenter.Timer_Effect_1 = 5;
            this.btnCenter.Timer_RGB = 300;
            this.btnCenter.Click += new System.EventHandler(this.btnCenter_Click);
            // 
            // Form1
            // 
            this.ClientSize = new System.Drawing.Size(800, 450);
            this.Controls.Add(this.btnCenter);
            this.Controls.Add(this.picCamera);
            this.Controls.Add(this.lblZ);
            this.Controls.Add(this.lblX);
            this.Controls.Add(this.lblY);
            this.Controls.Add(this.lblW);
            this.Controls.Add(this.lblPitch);
            this.Controls.Add(this.lblRoll);
            this.Controls.Add(this.lblYaw);
            this.Controls.Add(this.txtZ);
            this.Controls.Add(this.txtX);
            this.Controls.Add(this.txtW);
            this.Controls.Add(this.txtY);
            this.Controls.Add(this.txtPitch);
            this.Controls.Add(this.txtRoll);
            this.Controls.Add(this.txtYaw);
            this.Controls.Add(this.cmbPort);
            this.Controls.Add(this.btnConnect);
            this.Controls.Add(this.cyberPanelZ);
            this.Controls.Add(this.cyberPanelY);
            this.Controls.Add(this.cyberPanelX);
            this.Controls.Add(this.cyberPanelW);
            this.Controls.Add(this.cyberTitleQuaternion);
            this.Controls.Add(this.cyberPanelPitch);
            this.Controls.Add(this.cyberPanelRoll);
            this.Controls.Add(this.cyberPanelYaw);
            this.Controls.Add(this.picBackground);
            this.Name = "Form1";
            this.ShowInTaskbar = false;
            this.FormClosing += new System.Windows.Forms.FormClosingEventHandler(this.Form1_FormClosing);
            this.Load += new System.EventHandler(this.Form1_Load);
            ((System.ComponentModel.ISupportInitialize)(this.picBackground)).EndInit();
            ((System.ComponentModel.ISupportInitialize)(this.picCamera)).EndInit();
            this.ResumeLayout(false);
            this.PerformLayout();

        }

        #endregion

        private System.Windows.Forms.PictureBox picBackground;
        private System.Windows.Forms.PictureBox picCamera;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelYaw;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelRoll;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelPitch;
        private ReaLTaiizor.Controls.CyberTextBox cyberTitleQuaternion;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelW;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelX;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelY;
        private ReaLTaiizor.Controls.CyberTextBox cyberPanelZ;
        private ReaLTaiizor.Controls.CyberButton btnConnect;
        private System.Windows.Forms.ComboBox cmbPort;
        private System.Windows.Forms.TextBox txtYaw;
        private System.Windows.Forms.TextBox txtRoll;
        private System.Windows.Forms.TextBox txtPitch;
        private System.Windows.Forms.TextBox txtY;
        private System.Windows.Forms.TextBox txtW;
        private System.Windows.Forms.TextBox txtX;
        private System.Windows.Forms.TextBox txtZ;
        private System.Windows.Forms.Label lblYaw;
        private System.Windows.Forms.Label lblRoll;
        private System.Windows.Forms.Label lblPitch;
        private System.Windows.Forms.Label lblW;
        private System.Windows.Forms.Label lblY;
        private System.Windows.Forms.Label lblX;
        private System.Windows.Forms.Label lblZ;
        private ReaLTaiizor.Controls.CyberButton btnCenter;
    }
}
using System;
using System.Drawing;
using System.Windows.Forms;

namespace robotics_control
{
    /// <summary>
    /// Final-build-only startup notice. Compatible systems never see a dialog.
    /// </summary>
    internal static class StartupCheck
    {
        internal static bool ShouldContinue()
        {
            string reason = null;
            if (WindowsCompat.OsVersion < new Version(6, 2))
                reason = "Windows 7 cannot run Kinect v2. Tracking will be unavailable.";
            else if (!DependencyResolver.IsKinectAvailable())
                reason = "Microsoft.Kinect.dll was not found in the package or in an installed Kinect SDK.";

            if (reason == null)
                return true;

            Program.LogMessage("Startup notice: " + reason);
            return Show(reason);
        }

        private static bool Show(string reason)
        {
            UiPalette palette = UiTheme.Current;
            using (Form dialog = new Form())
            {
                dialog.Text = "Kinect Motion Lab - compatibility";
                dialog.FormBorderStyle = FormBorderStyle.FixedDialog;
                dialog.StartPosition = FormStartPosition.CenterScreen;
                dialog.MinimizeBox = false;
                dialog.MaximizeBox = false;
                dialog.ShowInTaskbar = false;
                dialog.BackColor = palette.Surface;
                dialog.ForeColor = palette.Text;
                dialog.ClientSize = new Size(440, 168);

                Label text = new Label();
                text.Location = new Point(16, 14);
                text.Size = new Size(408, 70);
                text.ForeColor = palette.TextMuted;
                text.Text = reason + "\r\n\r\n" +
                            "You can open the interface with tracking disabled, or exit now.";

                Button cont = new Button();
                cont.Text = "Continue anyway";
                cont.DialogResult = DialogResult.OK;
                cont.Location = new Point(140, 118);
                cont.Size = new Size(150, 30);
                cont.UseVisualStyleBackColor = true;

                Button exit = new Button();
                exit.Text = "Exit";
                exit.DialogResult = DialogResult.Cancel;
                exit.Location = new Point(300, 118);
                exit.Size = new Size(120, 30);
                exit.UseVisualStyleBackColor = true;

                dialog.AcceptButton = cont;
                dialog.CancelButton = exit;
                dialog.Controls.Add(text);
                dialog.Controls.Add(cont);
                dialog.Controls.Add(exit);
                return dialog.ShowDialog() == DialogResult.OK;
            }
        }
    }
}

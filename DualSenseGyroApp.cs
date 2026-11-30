using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Windows.Forms;

namespace DualSenseGyro
{
    internal static class App
    {
        [STAThread]
        private static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainWindow());
        }
    }

    internal sealed class MainWindow : Form
    {
        private readonly Button start = new Button();
        private readonly Button stop = new Button();
        private readonly Label status = new Label();
        private readonly Label pose = new Label();
        private readonly Label raw = new Label();
        private readonly Label axes = new Label();
        private readonly Timer updates = new Timer();
        private readonly ConcurrentQueue<string> messages = new ConcurrentQueue<string>();
        private Process worker;
        private bool stopping;
        private bool closing;
        private string lastError;

        internal MainWindow()
        {
            Text = "DualSense Gyro";
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(610, 301);
            MinimumSize = new Size(550, 330);
            Font = SystemFonts.MessageBoxFont;

            var view = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(18), ColumnCount = 1, RowCount = 6 };
            view.RowStyles.Add(new RowStyle(SizeType.Absolute, 52));
            view.RowStyles.Add(new RowStyle(SizeType.Absolute, 49));
            view.RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
            view.RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
            view.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            view.RowStyles.Add(new RowStyle(SizeType.Absolute, 30));
            Controls.Add(view);
            var buttons = new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = false };
            start.Text = "Start";
            stop.Text = "Stop";
            start.Size = stop.Size = new Size(104, 36);
            stop.Enabled = false;
            start.Click += delegate { StartWorker(); };
            stop.Click += delegate { StopWorker(); };
            buttons.Controls.Add(start);
            buttons.Controls.Add(stop);
            view.Controls.Add(buttons, 0, 0);
            AddLabel(view, status, 1, "Connect the DualSense by USB, then press Start.");
            AddLabel(view, pose, 2, "Gyro angle (deg)     --");
            AddLabel(view, raw, 3, "Raw gyro counts     --");
            AddLabel(view, axes, 4, "vJoy axes     --");
            AddLabel(view, new Label(), 5, "Press the controller's mic-mute button to toggle gyro.");

            updates.Interval = 70;
            updates.Tick += delegate { UpdateDisplay(); };
            FormClosing += OnClosing;
            FormClosed += delegate { updates.Dispose(); };
        }

        private static void AddLabel(TableLayoutPanel panel, Label label, int row, string text)
        {
            label.Text = text;
            label.Dock = DockStyle.Fill;
            panel.Controls.Add(label, 0, row);
        }

        private void StartWorker()
        {
            var child = new Process();
            try
            {
                string root = AppDomain.CurrentDomain.BaseDirectory;
                string[] setup = File.ReadAllLines(Path.Combine(root, "device.txt"));
                int device;
                if (setup.Length != 3 || !int.TryParse(setup[1], out device) || device < 1 || device > 16)
                    throw new InvalidOperationException("Run DualSense Gyro setup again to select a vJoy device.");
                child.StartInfo = new ProcessStartInfo
                {
                    FileName = Path.Combine(root, setup[0], "python.exe"),
                    Arguments = string.Format("-u \"{0}\" --desktop --unified --device {1} --vjoy-dll \"{2}\"",
                        Path.Combine(root, "DualSenseGyro.py"), device, setup[2]),
                    WorkingDirectory = root,
                    UseShellExecute = false,
                    RedirectStandardInput = true,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    CreateNoWindow = true
                };
                child.OutputDataReceived += delegate(object sender, DataReceivedEventArgs args)
                {
                    if (!string.IsNullOrEmpty(args.Data)) messages.Enqueue(args.Data);
                };
                child.ErrorDataReceived += delegate(object sender, DataReceivedEventArgs args)
                {
                    if (!string.IsNullOrEmpty(args.Data)) messages.Enqueue("ERROR\t" + args.Data);
                };
                child.Start();
                child.BeginOutputReadLine();
                child.BeginErrorReadLine();
                worker = child;
                stopping = false;
                lastError = null;
                status.Text = "Starting...";
                start.Enabled = false;
                stop.Enabled = true;
                updates.Start();
            }
            catch (Exception error)
            {
                child.Dispose();
                status.Text = "Could not start. " + error.Message;
            }
        }

        private void StopWorker()
        {
            if (worker == null || stopping) return;
            stopping = true;
            stop.Enabled = false;
            status.Text = "Stopping and centering controls...";
            worker.StandardInput.Close();
        }

        private void UpdateDisplay()
        {
            if (worker == null) return;
            bool exited = worker.HasExited;
            if (exited) worker.WaitForExit();
            string line;
            while (messages.TryDequeue(out line))
            {
                if (line.StartsWith("STATS\t", StringComparison.Ordinal))
                {
                    string[] fields = line.Split('\t');
                    if (fields.Length != 4) continue;
                    pose.Text = "Gyro angle (deg)     " + fields[1];
                    raw.Text = "Raw gyro counts     " + fields[2];
                    axes.Text = "vJoy axes     " + fields[3];
                }
                else if (line.StartsWith("ERROR\t", StringComparison.Ordinal))
                    lastError = line.Substring(6);
                else if (!stopping && (line.StartsWith("Keep ", StringComparison.Ordinal)
                    || line.StartsWith("Gyro ", StringComparison.Ordinal)))
                    status.Text = line;
            }
            if (!exited) return;
            int exitCode = worker.ExitCode;
            worker.Dispose();
            worker = null;
            updates.Stop();
            start.Enabled = true;
            stop.Enabled = false;
            status.Text = lastError ?? (exitCode == 0 ? "Stopped." : "Stopped with exit code " + exitCode + ".");
            if (closing) Close();
        }

        private void OnClosing(object sender, FormClosingEventArgs args)
        {
            if (worker == null) return;
            args.Cancel = true;
            closing = true;
            StopWorker();
        }
    }
}

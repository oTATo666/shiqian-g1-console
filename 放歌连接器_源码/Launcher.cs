using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO;
using System.IO.Compression;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace ShiqianSongConnector
{
    internal static class Program
    {
        private const string MutexName = @"Local\ShiqianSongConnector_Mutex_v1";
        private const string StopEventName = @"Local\ShiqianSongConnector_Stop_v1";

        [DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        [STAThread]
        private static int Main(string[] args)
        {
            string outFile = null;
            bool headlessCheck = false;
            if (args != null)
            {
                for (int i = 0; i < args.Length; i++)
                {
                    if (string.Equals(args[i], "--headless-check", StringComparison.OrdinalIgnoreCase))
                    {
                        headlessCheck = true;
                    }
                    else if (string.Equals(args[i], "--out-file", StringComparison.OrdinalIgnoreCase) && i + 1 < args.Length)
                    {
                        outFile = args[i + 1];
                        i++;
                    }
                }
            }

            if (headlessCheck)
            {
                return RunHeadlessCheck(outFile);
            }

            try
            {
                SetProcessDPIAware();
            }
            catch
            {
            }

            bool createdNew;
            using (var mutex = new Mutex(true, MutexName, out createdNew))
            using (var stopEvent = new EventWaitHandle(false, EventResetMode.AutoReset, StopEventName))
            {
                if (!createdNew)
                {
                    // 已有实例正在放歌：先通知旧实例优雅停止并退出，避免双路推流重叠
                    try { stopEvent.Set(); } catch { }
                    try
                    {
                        if (!mutex.WaitOne(4000, false))
                        {
                            // 若旧实例未能及时释放，继续等待 1s 后仍退出提示
                            return 0;
                        }
                    }
                    catch (AbandonedMutexException)
                    {
                        // 旧实例异常退出，已接管互斥体
                    }
                }

                try
                {
                    stopEvent.Reset();
                    Application.EnableVisualStyles();
                    Application.SetCompatibleTextRenderingDefault(false);
                    Application.Run(new PlayerForm(stopEvent));
                }
                finally
                {
                    try { mutex.ReleaseMutex(); } catch { }
                }
            }

            return 0;
        }

        internal static string GetCacheRoot()
        {
            string localApp = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
            if (string.IsNullOrEmpty(localApp))
            {
                localApp = Path.GetTempPath();
            }
            return Path.Combine(localApp, "ShiqianSongConnector");
        }

        internal static string EnsurePayloadExtracted()
        {
            string root = GetCacheRoot();
            string targetDir = Path.Combine(root, PayloadVersion.Hash);
            string readyFlag = Path.Combine(targetDir, ".ready");

            if (File.Exists(readyFlag) &&
                File.Exists(Path.Combine(targetDir, "py", "python.exe")) &&
                File.Exists(Path.Combine(targetDir, "play_song.py")) &&
                File.Exists(Path.Combine(targetDir, "阳光总在风雨后.wav")))
            {
                return targetDir;
            }

            Directory.CreateDirectory(root);
            string tmpDir = Path.Combine(root, PayloadVersion.Hash + ".tmp_" + Process.GetCurrentProcess().Id);
            if (Directory.Exists(tmpDir))
            {
                TryDeleteDirectory(tmpDir);
            }
            Directory.CreateDirectory(tmpDir);

            try
            {
                Assembly asm = Assembly.GetExecutingAssembly();
                using (Stream stream = asm.GetManifestResourceStream("payload.zip"))
                {
                    if (stream == null)
                    {
                        throw new InvalidOperationException("程序内缺少内置资源 payload.zip");
                    }
                    using (var archive = new ZipArchive(stream, ZipArchiveMode.Read, false))
                    {
                        string tmpFull = Path.GetFullPath(tmpDir);
                        foreach (ZipArchiveEntry entry in archive.Entries)
                        {
                            string rel = entry.FullName.Replace('/', Path.DirectorySeparatorChar);
                            string destPath = Path.GetFullPath(Path.Combine(tmpFull, rel));
                            if (!destPath.StartsWith(tmpFull, StringComparison.OrdinalIgnoreCase))
                            {
                                continue;
                            }
                            if (string.IsNullOrEmpty(entry.Name))
                            {
                                Directory.CreateDirectory(destPath);
                                continue;
                            }
                            string parent = Path.GetDirectoryName(destPath);
                            if (!string.IsNullOrEmpty(parent))
                            {
                                Directory.CreateDirectory(parent);
                            }
                            using (Stream src = entry.Open())
                            using (FileStream dst = File.Create(destPath))
                            {
                                src.CopyTo(dst);
                            }
                        }
                    }
                }

                File.WriteAllText(Path.Combine(tmpDir, ".ready"), PayloadVersion.Hash, Encoding.UTF8);

                if (Directory.Exists(targetDir))
                {
                    TryDeleteDirectory(targetDir);
                }

                try
                {
                    Directory.Move(tmpDir, targetDir);
                }
                catch
                {
                    if (!File.Exists(readyFlag))
                    {
                        throw;
                    }
                    TryDeleteDirectory(tmpDir);
                }
            }
            catch
            {
                TryDeleteDirectory(tmpDir);
                throw;
            }

            CleanupOldVersions(root, PayloadVersion.Hash);
            return targetDir;
        }

        private static void CleanupOldVersions(string root, string currentHash)
        {
            try
            {
                foreach (string dir in Directory.GetDirectories(root))
                {
                    string name = Path.GetFileName(dir);
                    if (string.Equals(name, currentHash, StringComparison.OrdinalIgnoreCase))
                    {
                        continue;
                    }
                    if (name.Contains(".tmp_"))
                    {
                        continue;
                    }
                    TryDeleteDirectory(dir);
                }
            }
            catch
            {
            }
        }

        private static void TryDeleteDirectory(string path)
        {
            try
            {
                if (Directory.Exists(path))
                {
                    Directory.Delete(path, true);
                }
            }
            catch
            {
            }
        }

        internal static ProcessStartInfo BuildPythonStartInfo(string workDir, string extraArgs)
        {
            string pyExe = Path.Combine(workDir, "py", "python.exe");
            string scriptPath = Path.Combine(workDir, "play_song.py");
            var psi = new ProcessStartInfo
            {
                FileName = pyExe,
                Arguments = "-u \"" + scriptPath + "\" " + extraArgs,
                WorkingDirectory = workDir,
                CreateNoWindow = true,
                UseShellExecute = false,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            psi.EnvironmentVariables["PYTHONUTF8"] = "1";
            psi.EnvironmentVariables["PYTHONIOENCODING"] = "utf-8";
            psi.EnvironmentVariables["PYTHONNOUSERSITE"] = "1";
            psi.EnvironmentVariables.Remove("PYTHONPATH");
            psi.EnvironmentVariables.Remove("PYTHONHOME");
            return psi;
        }

        private static int RunHeadlessCheck(string outFile)
        {
            var sb = new StringBuilder();
            try
            {
                string workDir = EnsurePayloadExtracted();
                sb.AppendLine("EXTRACTED_DIR=" + workDir);
                ProcessStartInfo psi = BuildPythonStartInfo(workDir, "--check-only");
                using (Process proc = Process.Start(psi))
                {
                    string stdOut = proc.StandardOutput.ReadToEnd();
                    string stdErr = proc.StandardError.ReadToEnd();
                    proc.WaitForExit();
                    if (!string.IsNullOrEmpty(stdOut)) sb.Append(stdOut);
                    if (!string.IsNullOrEmpty(stdErr)) sb.AppendLine("STDERR=" + stdErr.Trim());
                    WriteHeadlessOutput(outFile, sb.ToString());
                    return proc.ExitCode;
                }
            }
            catch (Exception ex)
            {
                sb.AppendLine("ERROR=" + ex.GetType().Name + ": " + ex.Message);
                WriteHeadlessOutput(outFile, sb.ToString());
                return 1;
            }
        }

        private static void WriteHeadlessOutput(string outFile, string text)
        {
            if (!string.IsNullOrEmpty(outFile))
            {
                try
                {
                    string dir = Path.GetDirectoryName(Path.GetFullPath(outFile));
                    if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                    File.WriteAllText(outFile, text, new UTF8Encoding(false));
                }
                catch
                {
                }
            }
            else
            {
                try { Console.Write(text); } catch { }
            }
        }
    }

    internal sealed class PlayerForm : Form
    {
        private readonly EventWaitHandle _stopEvent;
        private readonly Label _titleLabel;
        private readonly Label _netBadge;
        private readonly Label _statusLabel;
        private readonly ProgressBar _progressBar;
        private readonly Button _stopBtn;
        private readonly Button _retryBtn;
        private readonly Button _closeBtn;
        private readonly System.Windows.Forms.Timer _autoCloseTimer;

        private Thread _workerThread;
        private Thread _ipcWatchThread;
        private volatile bool _stopRequested;
        private volatile bool _exiting;
        private volatile bool _allowClose;
        private int _runGeneration;

        private readonly object _procLock = new object();
        private Process _childProc;
        private string _stopFlagPath;
        private double _totalDur;
        private string _lastError = "";
        private string _stderrTail = "";
        private bool _gotTerminalState;

        private static readonly Color BgColor = Color.FromArgb(24, 24, 34);
        private static readonly Color CardBorder = Color.FromArgb(62, 54, 72);
        private static readonly Color TitleColor = Color.FromArgb(250, 240, 245);
        private static readonly Color AccentPink = Color.FromArgb(236, 128, 165);
        private static readonly Color SubTextColor = Color.FromArgb(196, 198, 214);
        private static readonly Color ErrorColor = Color.FromArgb(255, 118, 118);
        private static readonly Color DoneColor = Color.FromArgb(132, 224, 172);
        private static readonly Color BadgeBg = Color.FromArgb(44, 42, 60);
        private static readonly Color BtnBg = Color.FromArgb(48, 46, 66);
        private static readonly Color BtnBorder = Color.FromArgb(92, 82, 108);

        public PlayerForm(EventWaitHandle stopEvent)
        {
            _stopEvent = stopEvent;

            Text = "时迁放歌";
            ClientSize = new Size(396, 158);
            FormBorderStyle = FormBorderStyle.FixedSingle;
            MaximizeBox = false;
            MinimizeBox = true;
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BgColor;
            ForeColor = TitleColor;
            Font = new Font("Microsoft YaHei UI", 9f, FontStyle.Regular);
            KeyPreview = true;

            try
            {
                Icon exeIcon = Icon.ExtractAssociatedIcon(Application.ExecutablePath);
                if (exeIcon != null) Icon = exeIcon;
            }
            catch
            {
            }

            _titleLabel = new Label
            {
                Text = "♪ 阳光总在风雨后",
                Font = new Font("Microsoft YaHei UI", 12.5f, FontStyle.Bold),
                ForeColor = TitleColor,
                Location = new Point(20, 16),
                Size = new Size(216, 28),
                AutoEllipsis = true,
                TextAlign = ContentAlignment.MiddleLeft
            };

            _netBadge = new Label
            {
                Text = "",
                Font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Regular),
                ForeColor = AccentPink,
                BackColor = BadgeBg,
                Location = new Point(236, 19),
                Size = new Size(140, 22),
                TextAlign = ContentAlignment.MiddleCenter,
                Visible = false
            };

            _statusLabel = new Label
            {
                Text = "正在准备环境...",
                Font = new Font("Microsoft YaHei UI", 9.2f, FontStyle.Regular),
                ForeColor = SubTextColor,
                Location = new Point(20, 50),
                Size = new Size(356, 38),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _progressBar = new ProgressBar
            {
                Location = new Point(20, 94),
                Size = new Size(356, 8),
                Minimum = 0,
                Maximum = 1000,
                Style = ProgressBarStyle.Marquee,
                MarqueeAnimationSpeed = 28
            };

            _stopBtn = MakeButton("停止", new Point(296, 114), new Size(80, 28), true);
            _stopBtn.Click += (s, e) => StopAndClose();

            _retryBtn = MakeButton("重试", new Point(208, 114), new Size(80, 28), true);
            _retryBtn.Visible = false;
            _retryBtn.Click += (s, e) => StartPlaybackRun();

            _closeBtn = MakeButton("关闭", new Point(296, 114), new Size(80, 28), false);
            _closeBtn.Visible = false;
            _closeBtn.Click += (s, e) => StopAndClose();

            Controls.Add(_titleLabel);
            Controls.Add(_netBadge);
            Controls.Add(_statusLabel);
            Controls.Add(_progressBar);
            Controls.Add(_stopBtn);
            Controls.Add(_retryBtn);
            Controls.Add(_closeBtn);

            _autoCloseTimer = new System.Windows.Forms.Timer { Interval = 1200 };
            _autoCloseTimer.Tick += (s, e) =>
            {
                _autoCloseTimer.Stop();
                _allowClose = true;
                Close();
            };

            Paint += (s, e) =>
            {
                using (var pen = new Pen(CardBorder, 1f))
                {
                    e.Graphics.DrawRectangle(pen, 0, 0, ClientSize.Width - 1, ClientSize.Height - 1);
                }
                using (var brush = new LinearGradientBrush(
                    new Rectangle(0, 0, ClientSize.Width, 3),
                    AccentPink,
                    Color.FromArgb(146, 178, 224),
                    LinearGradientMode.Horizontal))
                {
                    e.Graphics.FillRectangle(brush, 0, 0, ClientSize.Width, 3);
                }
            };

            KeyDown += (s, e) =>
            {
                if (e.KeyCode == Keys.Escape)
                {
                    StopAndClose();
                }
            };

            Shown += (s, e) =>
            {
                StartIpcWatcher();
                StartPlaybackRun();
            };

            FormClosing += OnFormClosingHandler;
        }

        private static Button MakeButton(string text, Point loc, Size size, bool accent)
        {
            var btn = new Button
            {
                Text = text,
                Location = loc,
                Size = size,
                FlatStyle = FlatStyle.Flat,
                BackColor = accent ? Color.FromArgb(74, 46, 66) : BtnBg,
                ForeColor = TitleColor,
                Cursor = Cursors.Hand,
                Font = new Font("Microsoft YaHei UI", 8.8f, FontStyle.Regular)
            };
            btn.FlatAppearance.BorderColor = accent ? AccentPink : BtnBorder;
            btn.FlatAppearance.BorderSize = 1;
            return btn;
        }

        private void StartIpcWatcher()
        {
            _ipcWatchThread = new Thread(() =>
            {
                while (!_exiting)
                {
                    if (_stopEvent.WaitOne(200))
                    {
                        if (_exiting) break;
                        SafeUi(() => StopAndClose());
                        break;
                    }
                }
            })
            {
                IsBackground = true,
                Name = "ipc-stop-watch"
            };
            _ipcWatchThread.Start();
        }

        private void StartPlaybackRun()
        {
            _autoCloseTimer.Stop();
            _stopRequested = false;
            _lastError = "";
            _stderrTail = "";
            _gotTerminalState = false;
            _totalDur = 0;

            int gen = Interlocked.Increment(ref _runGeneration);

            _netBadge.Visible = false;
            _statusLabel.ForeColor = SubTextColor;
            _statusLabel.Text = "正在准备环境...";
            _progressBar.Style = ProgressBarStyle.Marquee;
            _progressBar.Value = 0;
            _stopBtn.Visible = true;
            _stopBtn.Enabled = true;
            _retryBtn.Visible = false;
            _closeBtn.Visible = false;

            _workerThread = new Thread(() => RunWorker(gen))
            {
                IsBackground = true,
                Name = "song-worker-" + gen
            };
            _workerThread.Start();
        }

        private void RunWorker(int gen)
        {
            string workDir;
            try
            {
                workDir = Program.EnsurePayloadExtracted();
            }
            catch (Exception ex)
            {
                if (gen == _runGeneration && !_exiting)
                {
                    SafeUi(() => ShowError("释放运行环境失败：" + ex.Message));
                }
                return;
            }

            if (gen != _runGeneration || _stopRequested || _exiting) return;

            string flagPath = Path.Combine(
                Path.GetTempPath(),
                "shiqian_song_stop_" + Process.GetCurrentProcess().Id + "_" + gen + ".flag"
            );
            TryDeleteFile(flagPath);

            Process proc = null;
            try
            {
                SafeUi(() =>
                {
                    if (gen == _runGeneration)
                    {
                        _statusLabel.Text = "正在连接机器人...";
                    }
                });

                string args = "--stop-file \"" + flagPath + "\"";
                ProcessStartInfo psi = Program.BuildPythonStartInfo(workDir, args);
                proc = new Process { StartInfo = psi };

                proc.OutputDataReceived += (s, e) =>
                {
                    if (e.Data != null && gen == _runGeneration)
                    {
                        HandleLine(e.Data, gen);
                    }
                };
                proc.ErrorDataReceived += (s, e) =>
                {
                    if (!string.IsNullOrWhiteSpace(e.Data) && gen == _runGeneration)
                    {
                        _stderrTail = e.Data.Trim();
                    }
                };

                lock (_procLock)
                {
                    if (gen != _runGeneration || _stopRequested || _exiting)
                    {
                        return;
                    }
                    _stopFlagPath = flagPath;
                    _childProc = proc;
                    proc.Start();
                }

                proc.BeginOutputReadLine();
                proc.BeginErrorReadLine();
                proc.WaitForExit();
                int exitCode = proc.ExitCode;

                if (gen == _runGeneration && !_exiting && !_stopRequested && !_gotTerminalState)
                {
                    if (exitCode == 0)
                    {
                        SafeUi(ShowDone);
                    }
                    else
                    {
                        string msg = !string.IsNullOrEmpty(_lastError)
                            ? _lastError
                            : (!string.IsNullOrEmpty(_stderrTail)
                                ? "运行异常：" + _stderrTail
                                : "连接或播放失败（退出码 " + exitCode + "）");
                        SafeUi(() => ShowError(msg));
                    }
                }
            }
            catch (Exception ex)
            {
                if (gen == _runGeneration && !_exiting && !_stopRequested)
                {
                    SafeUi(() => ShowError("启动播放进程失败：" + ex.Message));
                }
            }
            finally
            {
                lock (_procLock)
                {
                    if (ReferenceEquals(_childProc, proc))
                    {
                        _childProc = null;
                        _stopFlagPath = null;
                    }
                }
                if (proc != null)
                {
                    try { proc.Dispose(); } catch { }
                }
                TryDeleteFile(flagPath);
            }
        }

        private void HandleLine(string raw, int gen)
        {
            string line = raw.Trim();
            if (line.Length == 0 || gen != _runGeneration || _exiting) return;

            if (line.StartsWith("STATUS "))
            {
                string msg = line.Substring(7).Trim();
                SafeUi(() =>
                {
                    if (gen == _runGeneration && !_gotTerminalState)
                    {
                        _statusLabel.ForeColor = SubTextColor;
                        _statusLabel.Text = msg;
                    }
                });
            }
            else if (line.StartsWith("NET "))
            {
                string addr = GetTokenValue(line, "addr");
                string link = GetTokenValue(line, "link");
                string up = GetTokenValue(line, "up");
                string badge = (string.IsNullOrEmpty(link) ? "" : link + " ") + addr;
                bool isUp = up == "1";
                SafeUi(() =>
                {
                    if (gen == _runGeneration)
                    {
                        _netBadge.Text = badge.Trim();
                        _netBadge.ForeColor = isUp ? DoneColor : ErrorColor;
                        _netBadge.Visible = _netBadge.Text.Length > 0;
                    }
                });
            }
            else if (line.StartsWith("PLAYING "))
            {
                double dur = ParseDouble(GetTokenValue(line, "dur"));
                _totalDur = dur;
                SafeUi(() =>
                {
                    if (gen == _runGeneration && !_gotTerminalState)
                    {
                        _progressBar.Style = ProgressBarStyle.Continuous;
                        _progressBar.Value = 0;
                        _statusLabel.ForeColor = TitleColor;
                        _statusLabel.Text = "正在机器人端播放  00:00 / " + FormatTime(dur);
                    }
                });
            }
            else if (line.StartsWith("PROGRESS "))
            {
                double pos = ParseDouble(GetTokenValue(line, "pos"));
                double dur = ParseDouble(GetTokenValue(line, "dur"));
                if (dur > 0) _totalDur = dur;
                double d = _totalDur > 0 ? _totalDur : dur;
                int permille = d > 0 ? (int)Math.Max(0, Math.Min(1000, Math.Round((pos / d) * 1000.0))) : 0;
                SafeUi(() =>
                {
                    if (gen == _runGeneration && !_gotTerminalState)
                    {
                        if (_progressBar.Style != ProgressBarStyle.Continuous)
                        {
                            _progressBar.Style = ProgressBarStyle.Continuous;
                        }
                        _progressBar.Value = permille;
                        _statusLabel.ForeColor = TitleColor;
                        _statusLabel.Text = "正在机器人端播放  " + FormatTime(pos) + " / " + FormatTime(d);
                    }
                });
            }
            else if (line.StartsWith("ERROR "))
            {
                _lastError = line.Substring(6).Trim();
                _gotTerminalState = true;
                SafeUi(() =>
                {
                    if (gen == _runGeneration)
                    {
                        ShowError(_lastError);
                    }
                });
            }
            else if (line.StartsWith("DONE "))
            {
                _gotTerminalState = true;
                SafeUi(() =>
                {
                    if (gen == _runGeneration)
                    {
                        ShowDone();
                    }
                });
            }
            else if (line.StartsWith("STOPPED "))
            {
                _gotTerminalState = true;
            }
        }

        private void ShowDone()
        {
            _progressBar.Style = ProgressBarStyle.Continuous;
            _progressBar.Value = 1000;
            _statusLabel.ForeColor = DoneColor;
            _statusLabel.Text = _totalDur > 0
                ? "播放完成  " + FormatTime(_totalDur) + " / " + FormatTime(_totalDur)
                : "播放完成";
            _stopBtn.Visible = false;
            _retryBtn.Visible = false;
            _closeBtn.Visible = true;
            _autoCloseTimer.Start();
        }

        private void ShowError(string message)
        {
            _progressBar.Style = ProgressBarStyle.Continuous;
            _progressBar.Value = 0;
            _statusLabel.ForeColor = ErrorColor;
            _statusLabel.Text = message;
            _stopBtn.Visible = false;
            _retryBtn.Visible = true;
            _closeBtn.Visible = true;
        }

        private void StopAndClose()
        {
            if (_exiting) return;
            _exiting = true;
            _stopRequested = true;
            _autoCloseTimer.Stop();
            _stopBtn.Enabled = false;
            _retryBtn.Enabled = false;
            _closeBtn.Enabled = false;
            _statusLabel.ForeColor = SubTextColor;
            _statusLabel.Text = "正在停止...";

            var closer = new Thread(() =>
            {
                StopActiveProcess();
                SafeUi(() =>
                {
                    _allowClose = true;
                    Close();
                });
            })
            {
                IsBackground = true,
                Name = "song-stop"
            };
            closer.Start();
        }

        private void OnFormClosingHandler(object sender, FormClosingEventArgs e)
        {
            if (_allowClose) return;
            e.Cancel = true;
            StopAndClose();
        }

        private void StopActiveProcess()
        {
            Process proc;
            string flagPath;
            lock (_procLock)
            {
                proc = _childProc;
                flagPath = _stopFlagPath;
            }

            if (!string.IsNullOrEmpty(flagPath))
            {
                try { File.WriteAllText(flagPath, "stop", Encoding.UTF8); } catch { }
            }

            if (proc != null)
            {
                try
                {
                    if (!proc.HasExited)
                    {
                        if (!proc.WaitForExit(3000))
                        {
                            try { proc.Kill(); } catch { }
                            try { proc.WaitForExit(1000); } catch { }
                        }
                    }
                }
                catch
                {
                }
            }

            if (!string.IsNullOrEmpty(flagPath))
            {
                TryDeleteFile(flagPath);
            }
        }

        private void SafeUi(Action action)
        {
            if (IsDisposed || !IsHandleCreated) return;
            try
            {
                if (InvokeRequired)
                {
                    BeginInvoke(action);
                }
                else
                {
                    action();
                }
            }
            catch
            {
            }
        }

        private static string GetTokenValue(string line, string key)
        {
            string prefix = key + "=";
            string[] parts = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            for (int i = 1; i < parts.Length; i++)
            {
                if (parts[i].StartsWith(prefix, StringComparison.Ordinal))
                {
                    return parts[i].Substring(prefix.Length);
                }
            }
            return "";
        }

        private static double ParseDouble(string s)
        {
            double v;
            if (double.TryParse(s, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out v))
            {
                return v;
            }
            return 0.0;
        }

        private static string FormatTime(double sec)
        {
            if (sec < 0) sec = 0;
            int total = (int)Math.Floor(sec + 0.001);
            int m = total / 60;
            int s = total % 60;
            return m.ToString("00") + ":" + s.ToString("00");
        }

        private static void TryDeleteFile(string path)
        {
            try
            {
                if (!string.IsNullOrEmpty(path) && File.Exists(path))
                {
                    File.Delete(path);
                }
            }
            catch
            {
            }
        }
    }
}

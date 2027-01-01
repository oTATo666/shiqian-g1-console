using System;
using System.Collections.Generic;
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

namespace ShiqianOnboardDeployer
{
    internal static class Program
    {
        internal const string SshExePath = @"C:\Windows\System32\OpenSSH\ssh.exe";
        internal const string ScpExePath = @"C:\Windows\System32\OpenSSH\scp.exe";
        internal const string TarExePath = @"C:\Windows\System32\tar.exe";

        [DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        [STAThread]
        private static int Main(string[] args)
        {
            bool selfTest = false;
            string outFile = null;
            if (args != null)
            {
                for (int i = 0; i < args.Length; i++)
                {
                    if (string.Equals(args[i], "--self-test", StringComparison.OrdinalIgnoreCase))
                    {
                        selfTest = true;
                    }
                    else if (string.Equals(args[i], "--out-file", StringComparison.OrdinalIgnoreCase) && i + 1 < args.Length)
                    {
                        outFile = args[i + 1];
                        i++;
                    }
                }
            }

            if (selfTest)
            {
                return RunSelfTest(outFile);
            }

            try { SetProcessDPIAware(); } catch { }
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new DeployerForm());
            return 0;
        }

        internal static void ExtractResourceToFile(string resourceName, string destPath)
        {
            Assembly asm = Assembly.GetExecutingAssembly();
            using (Stream s = asm.GetManifestResourceStream(resourceName))
            {
                if (s == null)
                {
                    throw new InvalidOperationException("程序内缺少内置资源: " + resourceName);
                }
                string dir = Path.GetDirectoryName(Path.GetFullPath(destPath));
                if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                using (FileStream fs = File.Create(destPath))
                {
                    s.CopyTo(fs);
                }
            }
        }

        private static int RunSelfTest(string outFile)
        {
            var sb = new StringBuilder();
            string tmpBundle = Path.Combine(Path.GetTempPath(), "sq_selftest_bundle_" + Process.GetCurrentProcess().Id + ".tar.gz");
            string tmpAskPass = Path.Combine(Path.GetTempPath(), "sq_selftest_askpass_" + Process.GetCurrentProcess().Id + ".exe");
            try
            {
                if (!File.Exists(SshExePath)) throw new FileNotFoundException("未找到 OpenSSH ssh.exe", SshExePath);
                if (!File.Exists(ScpExePath)) throw new FileNotFoundException("未找到 OpenSSH scp.exe", ScpExePath);
                sb.AppendLine("OPENSSH_OK=1");

                // 1) 验证内嵌 onboard_bundle.tar.gz 可完整解压并含全部必备文件
                ExtractResourceToFile("onboard_bundle.tar.gz", tmpBundle);
                var fi = new FileInfo(tmpBundle);
                sb.AppendLine("BUNDLE_BYTES=" + fi.Length);
                using (var fs = File.OpenRead(tmpBundle))
                using (var gz = new GZipStream(fs, CompressionMode.Decompress))
                {
                    byte[] buf = new byte[65536];
                    long total = 0;
                    int read;
                    while ((read = gz.Read(buf, 0, buf.Length)) > 0)
                    {
                        total += read;
                    }
                    sb.AppendLine("BUNDLE_UNCOMPRESSED_BYTES=" + total);
                }

                var entries = new HashSet<string>(StringComparer.Ordinal);
                if (File.Exists(TarExePath))
                {
                    var psi = new ProcessStartInfo
                    {
                        FileName = TarExePath,
                        Arguments = "-tzf \"" + tmpBundle + "\"",
                        CreateNoWindow = true,
                        UseShellExecute = false,
                        RedirectStandardOutput = true,
                        RedirectStandardError = true,
                        StandardOutputEncoding = Encoding.UTF8,
                        StandardErrorEncoding = Encoding.UTF8
                    };
                    using (var p = Process.Start(psi))
                    {
                        string output = p.StandardOutput.ReadToEnd();
                        string err = p.StandardError.ReadToEnd();
                        p.WaitForExit();
                        if (p.ExitCode != 0)
                        {
                            throw new InvalidOperationException("tar -tzf 校验失败: " + err);
                        }
                        foreach (string rawLine in output.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries))
                        {
                            string norm = rawLine.Trim().Replace('\\', '/');
                            while (norm.StartsWith("./")) norm = norm.Substring(2);
                            entries.Add(norm);
                        }
                    }
                }
                else
                {
                    throw new FileNotFoundException("未找到 tar.exe", TarExePath);
                }

                string[] required =
                {
                    "singalong_daemon.py",
                    "onboard_play_wav.py",
                    "arm_dance.py",
                    "vosk_ctypes.py",
                    "g1_linux_net.py",
                    "songs.json",
                    "lib/libvosk.so",
                    "models/vosk-model-small-cn-0.22/am/final.mdl",
                    "music/yangguang.wav",
                    "vendor/unitree_sdk2py/g1/audio/g1_audio_client.py",
                    "install_on_g1.sh",
                    "uninstall_on_g1.sh"
                };
                foreach (string req in required)
                {
                    if (!entries.Contains(req))
                    {
                        throw new InvalidOperationException("bundle 缺少必备文件: " + req);
                    }
                }
                sb.AppendLine("BUNDLE_ENTRIES_COUNT=" + entries.Count);
                sb.AppendLine("BUNDLE_REQUIRED_OK=1");

                // 2) 验证 sq_askpass.exe 特殊字符密码回环
                ExtractResourceToFile("sq_askpass.exe", tmpAskPass);
                string samplePw = "p@ss&123|<>^%!";
                var apPsi = new ProcessStartInfo
                {
                    FileName = tmpAskPass,
                    CreateNoWindow = true,
                    UseShellExecute = false,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    StandardOutputEncoding = Encoding.UTF8,
                    StandardErrorEncoding = Encoding.UTF8
                };
                apPsi.EnvironmentVariables["SQ_SSH_PW"] = samplePw;
                using (var ap = Process.Start(apPsi))
                {
                    string got = ap.StandardOutput.ReadToEnd().TrimEnd('\r', '\n');
                    ap.WaitForExit();
                    if (ap.ExitCode != 0 || got != samplePw)
                    {
                        throw new InvalidOperationException("sq_askpass 回环校验失败 got=[" + got + "]");
                    }
                }
                sb.AppendLine("ASKPASS_OK=1");
                sb.AppendLine("SELF_TEST_OK");
                WriteOut(outFile, sb.ToString());
                return 0;
            }
            catch (Exception ex)
            {
                sb.AppendLine("ERROR=" + ex.GetType().Name + ": " + ex.Message);
                WriteOut(outFile, sb.ToString());
                return 1;
            }
            finally
            {
                try { if (File.Exists(tmpBundle)) File.Delete(tmpBundle); } catch { }
                try { if (File.Exists(tmpAskPass)) File.Delete(tmpAskPass); } catch { }
            }
        }

        private static void WriteOut(string outFile, string text)
        {
            if (!string.IsNullOrEmpty(outFile))
            {
                string dir = Path.GetDirectoryName(Path.GetFullPath(outFile));
                if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                File.WriteAllText(outFile, text, new UTF8Encoding(false));
            }
            else
            {
                Console.Write(text);
            }
        }
    }

    internal sealed class DeployerForm : Form
    {
        private readonly TextBox _ipBox;
        private readonly TextBox _userBox;
        private readonly TextBox _pwBox;
        private readonly CheckBox _showPwCheck;
        private readonly Button _installBtn;
        private readonly Button _statusBtn;
        private readonly Button _testPlayBtn;
        private readonly Button _stopPlayBtn;
        private readonly Button _uninstallBtn;
        private readonly ProgressBar _progressBar;
        private readonly TextBox _logBox;
        private volatile bool _busy;

        private static readonly Color BgColor = Color.FromArgb(24, 24, 34);
        private static readonly Color PanelBg = Color.FromArgb(32, 32, 46);
        private static readonly Color InputBg = Color.FromArgb(44, 44, 62);
        private static readonly Color BorderColor = Color.FromArgb(68, 60, 82);
        private static readonly Color TextColor = Color.FromArgb(246, 242, 248);
        private static readonly Color SubTextColor = Color.FromArgb(190, 192, 210);
        private static readonly Color AccentPink = Color.FromArgb(236, 128, 165);
        private static readonly Color AccentBlue = Color.FromArgb(146, 178, 224);

        public DeployerForm()
        {
            Text = "时迁 G1 机载下载器 · 听歌跟唱 + 站立手部舞蹈";
            ClientSize = new Size(600, 468);
            FormBorderStyle = FormBorderStyle.FixedSingle;
            MaximizeBox = false;
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BgColor;
            ForeColor = TextColor;
            Font = new Font("Microsoft YaHei UI", 9f, FontStyle.Regular);

            try
            {
                Icon exeIcon = Icon.ExtractAssociatedIcon(Application.ExecutablePath);
                if (exeIcon != null) Icon = exeIcon;
            }
            catch { }

            var titleLbl = new Label
            {
                Text = "时迁 G1 机载听歌跟唱 · 一键下载安装器",
                Font = new Font("Microsoft YaHei UI", 12.5f, FontStyle.Bold),
                ForeColor = TextColor,
                Location = new Point(20, 14),
                Size = new Size(560, 26)
            };

            var descLbl = new Label
            {
                Text = "内置《阳光总在风雨后》(83s) + 离线 Vosk ARM64 中文模型 · 装进机器人后拔掉电脑即可用\r\n头部麦听到唱这首歌或说“我唱一首歌”，自动播歌并保持站立身子不动、仅做轻柔手部舞蹈",
                Font = new Font("Microsoft YaHei UI", 8.5f, FontStyle.Regular),
                ForeColor = SubTextColor,
                Location = new Point(20, 44),
                Size = new Size(560, 36)
            };

            var connPanel = new Panel
            {
                Location = new Point(20, 86),
                Size = new Size(560, 50),
                BackColor = PanelBg
            };
            connPanel.Paint += (s, e) =>
            {
                using (var pen = new Pen(BorderColor, 1f))
                {
                    e.Graphics.DrawRectangle(pen, 0, 0, connPanel.Width - 1, connPanel.Height - 1);
                }
            };

            var ipLbl = new Label { Text = "机器人 IP:", Location = new Point(12, 15), Size = new Size(64, 22), ForeColor = SubTextColor };
            _ipBox = MakeInput("192.168.123.164", new Point(78, 12), new Size(128, 25));

            var userLbl = new Label { Text = "账号:", Location = new Point(220, 15), Size = new Size(38, 22), ForeColor = SubTextColor };
            _userBox = MakeInput("unitree", new Point(260, 12), new Size(88, 25));

            var pwLbl = new Label { Text = "密码:", Location = new Point(362, 15), Size = new Size(38, 22), ForeColor = SubTextColor };
            _pwBox = MakeInput("123", new Point(402, 12), new Size(92, 25));
            _pwBox.UseSystemPasswordChar = true;

            _showPwCheck = new CheckBox
            {
                Text = "显示",
                Location = new Point(502, 14),
                Size = new Size(52, 22),
                ForeColor = SubTextColor,
                BackColor = PanelBg
            };
            _showPwCheck.CheckedChanged += (s, e) => { _pwBox.UseSystemPasswordChar = !_showPwCheck.Checked; };

            connPanel.Controls.AddRange(new Control[] { ipLbl, _ipBox, userLbl, _userBox, pwLbl, _pwBox, _showPwCheck });

            _installBtn = MakeButton("一键下载并安装到机器人", new Point(20, 148), new Size(200, 34), true);
            _statusBtn = MakeButton("查看状态", new Point(228, 148), new Size(86, 34), false);
            _testPlayBtn = MakeButton("立即试唱", new Point(322, 148), new Size(82, 34), false);
            _stopPlayBtn = MakeButton("停止试唱", new Point(412, 148), new Size(82, 34), false);
            _uninstallBtn = MakeButton("卸载", new Point(502, 148), new Size(78, 34), false);

            _installBtn.Click += (s, e) => StartAction("正在安装到机器人...", DoInstall);
            _statusBtn.Click += (s, e) => StartAction("正在查询状态...", DoCheckStatus);
            _testPlayBtn.Click += (s, e) => StartAction("正在发送试唱指令...", DoSignal("USR1", "立即试唱"));
            _stopPlayBtn.Click += (s, e) => StartAction("正在发送停止指令...", DoSignal("USR2", "停止试唱"));
            _uninstallBtn.Click += (s, e) =>
            {
                var r = MessageBox.Show(
                    "确定要停止并卸载机器人上的 shiqian-singalong.service 吗？",
                    "确认卸载",
                    MessageBoxButtons.YesNo,
                    MessageBoxIcon.Question
                );
                if (r == DialogResult.Yes)
                {
                    StartAction("正在卸载...", DoUninstall);
                }
            };

            _progressBar = new ProgressBar
            {
                Location = new Point(20, 192),
                Size = new Size(560, 8),
                Style = ProgressBarStyle.Continuous,
                Minimum = 0,
                Maximum = 100,
                Value = 0
            };

            _logBox = new TextBox
            {
                Location = new Point(20, 210),
                Size = new Size(560, 240),
                Multiline = true,
                ReadOnly = true,
                ScrollBars = ScrollBars.Vertical,
                BackColor = Color.FromArgb(18, 18, 26),
                ForeColor = Color.FromArgb(218, 224, 236),
                BorderStyle = BorderStyle.FixedSingle,
                Font = new Font("Consolas", 9f, FontStyle.Regular)
            };

            Controls.AddRange(new Control[]
            {
                titleLbl, descLbl, connPanel,
                _installBtn, _statusBtn, _testPlayBtn, _stopPlayBtn, _uninstallBtn,
                _progressBar, _logBox
            });

            Paint += (s, e) =>
            {
                using (var brush = new LinearGradientBrush(
                    new Rectangle(0, 0, ClientSize.Width, 3),
                    AccentPink, AccentBlue, LinearGradientMode.Horizontal))
                {
                    e.Graphics.FillRectangle(brush, 0, 0, ClientSize.Width, 3);
                }
            };

            AppendLog("就绪。请确认电脑已插好机器人网线或连上 192.168.123.x Wi-Fi，默认账号/密码为 unitree / 123。");
            AppendLog("若提示 Permission denied，说明机载密码已更改，请直接在上方密码框修改后重试。");
        }

        private TextBox MakeInput(string text, Point loc, Size size)
        {
            return new TextBox
            {
                Text = text,
                Location = loc,
                Size = size,
                BackColor = InputBg,
                ForeColor = TextColor,
                BorderStyle = BorderStyle.FixedSingle,
                Font = new Font("Microsoft YaHei UI", 9f, FontStyle.Regular)
            };
        }

        private Button MakeButton(string text, Point loc, Size size, bool accent)
        {
            var btn = new Button
            {
                Text = text,
                Location = loc,
                Size = size,
                FlatStyle = FlatStyle.Flat,
                BackColor = accent ? Color.FromArgb(88, 48, 76) : Color.FromArgb(46, 46, 66),
                ForeColor = TextColor,
                Cursor = Cursors.Hand,
                Font = new Font("Microsoft YaHei UI", 9f, accent ? FontStyle.Bold : FontStyle.Regular)
            };
            btn.FlatAppearance.BorderColor = accent ? AccentPink : BorderColor;
            btn.FlatAppearance.BorderSize = 1;
            return btn;
        }

        private void SetBusy(bool busy)
        {
            _busy = busy;
            SafeUi(() =>
            {
                _installBtn.Enabled = !busy;
                _statusBtn.Enabled = !busy;
                _testPlayBtn.Enabled = !busy;
                _stopPlayBtn.Enabled = !busy;
                _uninstallBtn.Enabled = !busy;
                _ipBox.Enabled = !busy;
                _userBox.Enabled = !busy;
                _pwBox.Enabled = !busy;
                _progressBar.Style = busy ? ProgressBarStyle.Marquee : ProgressBarStyle.Continuous;
                if (!busy) _progressBar.Value = 0;
            });
        }

        private void AppendLog(string line)
        {
            SafeUi(() =>
            {
                string ts = DateTime.Now.ToString("HH:mm:ss");
                _logBox.AppendText("[" + ts + "] " + line + "\r\n");
                _logBox.SelectionStart = _logBox.TextLength;
                _logBox.ScrollToCaret();
            });
        }

        private void SafeUi(Action action)
        {
            if (IsDisposed || !IsHandleCreated) return;
            try
            {
                if (InvokeRequired) BeginInvoke(action);
                else action();
            }
            catch { }
        }

        private bool TryGetTarget(out string ip, out string user, out string pw)
        {
            ip = _ipBox.Text.Trim();
            user = _userBox.Text.Trim();
            pw = _pwBox.Text;
            if (string.IsNullOrEmpty(ip) || string.IsNullOrEmpty(user))
            {
                MessageBox.Show("请填写机器人 IP 和 SSH 账号。", "参数缺失", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return false;
            }
            return true;
        }

        private void StartAction(string label, Action<string, string, string> worker)
        {
            if (_busy) return;
            string ip, user, pw;
            if (!TryGetTarget(out ip, out user, out pw)) return;

            SetBusy(true);
            AppendLog("=== " + label + " ===");
            var t = new Thread(() =>
            {
                try
                {
                    if (!File.Exists(Program.SshExePath) || !File.Exists(Program.ScpExePath))
                    {
                        AppendLog("ERROR: 未找到系统 OpenSSH (ssh.exe / scp.exe)，请先在 Windows 可选功能中启用 OpenSSH 客户端。");
                        return;
                    }
                    worker(ip, user, pw);
                }
                catch (Exception ex)
                {
                    AppendLog("ERROR: " + ex.Message);
                }
                finally
                {
                    SetBusy(false);
                }
            })
            {
                IsBackground = true
            };
            t.Start();
        }

        private string EnsureAskPassExtracted()
        {
            string path = Path.Combine(Path.GetTempPath(), "sq_askpass_" + Process.GetCurrentProcess().Id + ".exe");
            if (!File.Exists(path))
            {
                Program.ExtractResourceToFile("sq_askpass.exe", path);
            }
            return path;
        }

        private int RunToolWithAskPass(string exePath, string arguments, string password, string stdinLine, out string allOutput)
        {
            string askPass = EnsureAskPassExtracted();
            var psi = new ProcessStartInfo
            {
                FileName = exePath,
                Arguments = arguments,
                CreateNoWindow = true,
                UseShellExecute = false,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                RedirectStandardInput = stdinLine != null,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8
            };
            psi.EnvironmentVariables["SSH_ASKPASS"] = askPass;
            psi.EnvironmentVariables["SSH_ASKPASS_REQUIRE"] = "force";
            psi.EnvironmentVariables["DISPLAY"] = "none";
            psi.EnvironmentVariables["SQ_SSH_PW"] = password ?? "";

            var buf = new StringBuilder();
            var bufLock = new object();
            using (var proc = new Process { StartInfo = psi })
            {
                proc.OutputDataReceived += (s, e) =>
                {
                    if (e.Data != null)
                    {
                        lock (bufLock) buf.AppendLine(e.Data);
                        AppendLog(e.Data);
                    }
                };
                proc.ErrorDataReceived += (s, e) =>
                {
                    if (e.Data != null)
                    {
                        lock (bufLock) buf.AppendLine(e.Data);
                        if (!e.Data.StartsWith("Warning: Permanently added", StringComparison.OrdinalIgnoreCase))
                        {
                            AppendLog(e.Data);
                        }
                    }
                };

                proc.Start();
                proc.BeginOutputReadLine();
                proc.BeginErrorReadLine();
                if (stdinLine != null)
                {
                    try
                    {
                        proc.StandardInput.Write(stdinLine + "\n");
                        proc.StandardInput.Flush();
                        proc.StandardInput.Close();
                    }
                    catch { }
                }
                proc.WaitForExit();
                lock (bufLock) allOutput = buf.ToString();
                return proc.ExitCode;
            }
        }

        private void ReportFriendlyHint(string output)
        {
            string low = (output ?? "").ToLowerInvariant();
            if (low.Contains("permission denied"))
            {
                AppendLog("提示：SSH 登录被拒绝（Permission denied）。旧默认密码 123 可能已在机器人上修改，请在上方「密码」框输入当前有效密码后重试。");
            }
            else if (low.Contains("timed out") || low.Contains("no route to host") || low.Contains("unreachable"))
            {
                AppendLog("提示：连不上机器人，请确认已插好网线或连接 5GHz Wi-Fi（本机需为 192.168.123.x 网段）且机器人已开机。");
            }
            else if (low.Contains("connection refused"))
            {
                AppendLog("提示：目标 IP 拒绝了 SSH 22 端口连接，请确认机器人开发板已启动且开启了 sshd 服务。");
            }
            else if (low.Contains("cyclonedds"))
            {
                AppendLog("提示：机器人上未检测到带 cyclonedds 的 Python 环境，请查看上方日志中列出的已检查路径。");
            }
        }

        private string CommonSshOpts()
        {
            return "-o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL -o ConnectTimeout=8 -o NumberOfPasswordPrompts=1";
        }

        private void DoInstall(string ip, string user, string pw)
        {
            string target = user + "@" + ip;
            string outText;

            AppendLog("[1/4] 正在测试 SSH 连接 " + target + " ...");
            int rc = RunToolWithAskPass(
                Program.SshExePath,
                CommonSshOpts() + " " + target + " \"echo SSH_OK\"",
                pw, null, out outText
            );
            if (rc != 0 || !outText.Contains("SSH_OK"))
            {
                ReportFriendlyHint(outText);
                AppendLog("安装中止：SSH 连通性检查失败。");
                return;
            }

            string tmpBundle = Path.Combine(Path.GetTempPath(), "sq_onboard_bundle_" + Process.GetCurrentProcess().Id + ".tar.gz");
            try
            {
                AppendLog("[2/4] 正在释放内置离线安装包（含歌曲、ARM64 Vosk 动态库与中文模型）...");
                Program.ExtractResourceToFile("onboard_bundle.tar.gz", tmpBundle);
                var fi = new FileInfo(tmpBundle);
                AppendLog(string.Format("安装包大小：{0:N2} MB", fi.Length / 1048576.0));

                AppendLog("[3/4] 正在通过 SCP 上传到机器人 /tmp/shiqian_singalong_bundle.tar.gz ...");
                rc = RunToolWithAskPass(
                    Program.ScpExePath,
                    CommonSshOpts() + " \"" + tmpBundle + "\" " + target + ":/tmp/shiqian_singalong_bundle.tar.gz",
                    pw, null, out outText
                );
                if (rc != 0)
                {
                    ReportFriendlyHint(outText);
                    AppendLog("安装中止：上传失败。");
                    return;
                }

                AppendLog("[4/4] 正在机器人端解压并注册开机自启服务 shiqian-singalong.service ...");
                string remoteCmd =
                    "set -e; " +
                    "rm -rf /tmp/shiqian_singalong_unpack; " +
                    "mkdir -p /tmp/shiqian_singalong_unpack; " +
                    "tar -xzf /tmp/shiqian_singalong_bundle.tar.gz -C /tmp/shiqian_singalong_unpack; " +
                    "bash /tmp/shiqian_singalong_unpack/install_on_g1.sh --read-sudo-stdin; " +
                    "rm -rf /tmp/shiqian_singalong_unpack /tmp/shiqian_singalong_bundle.tar.gz";

                rc = RunToolWithAskPass(
                    Program.SshExePath,
                    CommonSshOpts() + " " + target + " \"" + remoteCmd + "\"",
                    pw, pw, out outText
                );
                if (rc != 0 || !outText.Contains("INSTALL_OK"))
                {
                    ReportFriendlyHint(outText);
                    AppendLog("安装失败，请查看上方日志。");
                    return;
                }

                AppendLog("安装成功！拔掉电脑后机器人仍会自动监听头部麦：唱《阳光总在风雨后》或说「我唱一首歌」即可触发播放 + 站立手部舞蹈。");
                AppendLog("你也可以现在直接点击上方「立即试唱」测试效果。");
            }
            finally
            {
                try { if (File.Exists(tmpBundle)) File.Delete(tmpBundle); } catch { }
            }
        }

        private void DoCheckStatus(string ip, string user, string pw)
        {
            string target = user + "@" + ip;
            string cmd = "systemctl is-active shiqian-singalong.service || true; echo '---'; systemctl status shiqian-singalong.service --no-pager -l || true; echo '---'; journalctl -u shiqian-singalong.service -n 25 --no-pager || true";
            string outText;
            int rc = RunToolWithAskPass(Program.SshExePath, CommonSshOpts() + " " + target + " \"" + cmd + "\"", pw, null, out outText);
            if (rc != 0) ReportFriendlyHint(outText);
        }

        private Action<string, string, string> DoSignal(string sig, string label)
        {
            return (ip, user, pw) =>
            {
                string target = user + "@" + ip;
                string cmd = "PID=$(systemctl show -p MainPID --value shiqian-singalong.service); if [ -n \"$PID\" ] && [ \"$PID\" != \"0\" ]; then kill -" + sig + " \"$PID\" && echo 'SIGNAL_SENT PID='$PID; else echo 'ERROR: 服务未运行'; exit 1; fi";
                string outText;
                int rc = RunToolWithAskPass(Program.SshExePath, CommonSshOpts() + " " + target + " \"" + cmd + "\"", pw, null, out outText);
                if (rc == 0 && outText.Contains("SIGNAL_SENT"))
                {
                    AppendLog("已发送「" + label + "」信号到机器人。");
                }
                else
                {
                    ReportFriendlyHint(outText);
                }
            };
        }

        private void DoUninstall(string ip, string user, string pw)
        {
            string target = user + "@" + ip;
            string cmd = "bash ~/shiqian_singalong/uninstall_on_g1.sh --read-sudo-stdin";
            string outText;
            int rc = RunToolWithAskPass(Program.SshExePath, CommonSshOpts() + " " + target + " \"" + cmd + "\"", pw, pw, out outText);
            if (rc == 0 && outText.Contains("UNINSTALL_OK"))
            {
                AppendLog("卸载完成。");
            }
            else
            {
                ReportFriendlyHint(outText);
            }
        }

        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            try
            {
                string path = Path.Combine(Path.GetTempPath(), "sq_askpass_" + Process.GetCurrentProcess().Id + ".exe");
                if (File.Exists(path)) File.Delete(path);
            }
            catch { }
            base.OnFormClosed(e);
        }
    }
}

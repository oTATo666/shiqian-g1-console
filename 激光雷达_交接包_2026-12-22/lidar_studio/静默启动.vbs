' LiDAR Studio 静默启动器
' 作用：后台拉起 server.py，不显示命令行窗口，然后自动打开浏览器
' 停止方法：任务管理器结束 python.exe，或运行 停止.bat
Option Explicit

Dim fso, shell, app, wd, py, cmd
Set fso = CreateObject("Scripting.FileSystemObject")
Set shell = CreateObject("WScript.Shell")
Set app = CreateObject("Shell.Application")

wd = fso.GetParentFolderName(WScript.ScriptFullName)
py = "C:\Users\<user>\miniconda3\envs\g1\python.exe"

If Not fso.FileExists(py) Then
  MsgBox "找不到 Python 解释器：" & vbCrLf & py & vbCrLf & vbCrLf & _
         "雷达驱动依赖 cyclonedds 和 numpy，必须用 g1 环境。", _
         vbCritical, "LiDAR Studio"
  WScript.Quit 1
End If

shell.CurrentDirectory = wd

' 0 = 隐藏窗口，False = 不等待
cmd = """" & py & """ -u server.py --port 8770"
shell.Run cmd, 0, False

' 给服务 4 秒起雷达，再开浏览器
' 注意：Shell.Run 走 CreateProcess，打不开 http:// 这种 URL，必须用 ShellExecute
WScript.Sleep 4000
app.ShellExecute "http://127.0.0.1:8770/"
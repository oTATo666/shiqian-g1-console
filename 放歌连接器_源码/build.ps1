# -*- coding: utf-8 -*-
$ErrorActionPreference = "Stop"

$Root = "D:\时迁主控台"
$SrcDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = Join-Path $SrcDir "build"
$DistDir = Join-Path $SrcDir "dist"
$PayloadDir = Join-Path $BuildDir "payload"
$PyDst = Join-Path $PayloadDir "py"
$PySrc = Join-Path $Root "bridge_env"
$RuntimePy = Join-Path $Root "runtime\python.exe"
$IconSrc = Join-Path $Root "时迁主控台_1.1.0\static\avatars\shiqian_sakura\icon.png"
$IconOut = Join-Path $BuildDir "app.ico"
$PayloadZip = Join-Path $BuildDir "payload.zip"
$VersionCs = Join-Path $BuildDir "PayloadVersion.cs"
$ExeName = "点我放歌_阳光总在风雨后.exe"
$ExeOut = Join-Path $DistDir $ExeName
$FinalZip = Join-Path $Root "时迁放歌连接器_阳光总在风雨后.zip"
$CscExe = "C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe"

Write-Host "=== [1/6] Clean build/dist directories ==="
if (Test-Path $BuildDir) { Remove-Item $BuildDir -Recurse -Force }
if (Test-Path $DistDir) { Remove-Item $DistDir -Recurse -Force }
New-Item -ItemType Directory -Path $PayloadDir, $PyDst, $DistDir -Force | Out-Null

Write-Host "=== [2/6] Generate multi-size app.ico ==="
$icoScript = @"
from PIL import Image
im = Image.open(r'$IconSrc').convert('RGBA')
w, h = im.size
side = min(w, h)
left = (w - side) // 2
top = (h - side) // 2
sq = im.crop((left, top, left + side, top + side))
sizes = [(16,16),(32,32),(48,48),(64,64),(128,128),(256,256)]
sq.save(r'$IconOut', format='ICO', sizes=sizes)
print('ICO_OK', sq.size, len(sizes))
"@
& $RuntimePy -c $icoScript
if ($LASTEXITCODE -ne 0) { throw "Failed to generate app.ico" }

Write-Host "=== [3/6] Stage trimmed Python 3.10 + SDK + audio ==="
# Root Python binaries
$rootFiles = @(
    "python.exe",
    "pythonw.exe",
    "python3.dll",
    "python310.dll",
    "vcruntime140.dll",
    "vcruntime140_1.dll"
)
foreach ($f in $rootFiles) {
    Copy-Item (Join-Path $PySrc $f) (Join-Path $PyDst $f) -Force
}

# DLLs (exclude Tk/Tcl/SQLite/icons/test modules)
$dllSrc = Join-Path $PySrc "DLLs"
$dllDst = Join-Path $PyDst "DLLs"
New-Item -ItemType Directory -Path $dllDst -Force | Out-Null
$dllExclude = @(
    "tcl86t.dll", "tk86t.dll", "_tkinter.pyd",
    "sqlite3.dll", "_sqlite3.pyd",
    "_ctypes_test.pyd", "_msi.pyd"
)
Get-ChildItem $dllSrc -File | ForEach-Object {
    $n = $_.Name
    if ($dllExclude -contains $n) { return }
    if ($n -like "*.ico") { return }
    if ($n -like "_test*.pyd") { return }
    Copy-Item $_.FullName (Join-Path $dllDst $n) -Force
}

# Lib (exclude heavy/unused stdlib dirs and site-packages)
$libSrc = Join-Path $PySrc "Lib"
$libDst = Join-Path $PyDst "Lib"
New-Item -ItemType Directory -Path $libDst -Force | Out-Null
$libExcludeDirs = @(
    "site-packages", "test", "ensurepip", "idlelib", "tkinter",
    "turtledemo", "lib2to3", "pydoc_data", "unittest", "venv",
    "distutils", "__pycache__"
)
Get-ChildItem $libSrc -File | ForEach-Object {
    Copy-Item $_.FullName (Join-Path $libDst $_.Name) -Force
}
function Copy-DirClean {
    param(
        [string]$Source,
        [string]$Dest,
        [string[]]$SkipDirNames = @("__pycache__")
    )
    New-Item -ItemType Directory -Path $Dest -Force | Out-Null
    Get-ChildItem $Source -Force | ForEach-Object {
        if ($_.PSIsContainer) {
            if ($SkipDirNames -contains $_.Name) { return }
            Copy-DirClean -Source $_.FullName -Dest (Join-Path $Dest $_.Name) -SkipDirNames $SkipDirNames
        } else {
            Copy-Item $_.FullName (Join-Path $Dest $_.Name) -Force
        }
    }
}
Get-ChildItem $libSrc -Directory | ForEach-Object {
    if ($libExcludeDirs -contains $_.Name) { return }
    Copy-DirClean -Source $_.FullName -Dest (Join-Path $libDst $_.Name) -SkipDirNames @("__pycache__")
}

# site-packages: ONLY cyclonedds, cyclonedds.libs, unitree_sdk2py, typing_extensions.py (+ dist-info)
$spSrc = Join-Path $libSrc "site-packages"
$spDst = Join-Path $libDst "site-packages"
New-Item -ItemType Directory -Path $spDst -Force | Out-Null

Copy-DirClean -Source (Join-Path $spSrc "cyclonedds") -Dest (Join-Path $spDst "cyclonedds") -SkipDirNames @("__pycache__", "tools")
Copy-DirClean -Source (Join-Path $spSrc "cyclonedds.libs") -Dest (Join-Path $spDst "cyclonedds.libs") -SkipDirNames @("__pycache__")
Copy-DirClean -Source (Join-Path $spSrc "cyclonedds-0.10.2.dist-info") -Dest (Join-Path $spDst "cyclonedds-0.10.2.dist-info") -SkipDirNames @("__pycache__")
Copy-DirClean -Source (Join-Path $spSrc "unitree_sdk2py") -Dest (Join-Path $spDst "unitree_sdk2py") -SkipDirNames @("__pycache__")
Copy-DirClean -Source (Join-Path $spSrc "unitree_sdk2py-1.0.1.dist-info") -Dest (Join-Path $spDst "unitree_sdk2py-1.0.1.dist-info") -SkipDirNames @("__pycache__")
Copy-Item (Join-Path $spSrc "typing_extensions.py") (Join-Path $spDst "typing_extensions.py") -Force

# App scripts, config, and WAV
$cfgDst = Join-Path $PayloadDir "config"
New-Item -ItemType Directory -Path $cfgDst -Force | Out-Null
Copy-Item (Join-Path $Root "激光雷达_交接包_2026-12-22\config\cyclonedds_wifi.xml") (Join-Path $cfgDst "cyclonedds_wifi.xml") -Force
Copy-Item (Join-Path $Root "shiqian_v9\g1_netcfg.py") (Join-Path $PayloadDir "g1_netcfg.py") -Force
Copy-Item (Join-Path $SrcDir "play_song.py") (Join-Path $PayloadDir "play_song.py") -Force
Copy-Item (Join-Path $Root "时迁主控台_1.1.0\music\阳光总在风雨后.wav") (Join-Path $PayloadDir "阳光总在风雨后.wav") -Force

$payloadBytes = (Get-ChildItem $PayloadDir -Recurse -File | Measure-Object Length -Sum).Sum
Write-Host ("Staged payload size: {0:N2} MB" -f ($payloadBytes / 1MB))

Write-Host "=== [4/6] Smoke-test staged isolated Python ==="
$stagedPy = Join-Path $PyDst "python.exe"
$stagedScript = Join-Path $PayloadDir "play_song.py"

$chkOut = & $stagedPy -I -u $stagedScript --check-only 2>&1
$chkCode = $LASTEXITCODE
$chkOut | ForEach-Object { Write-Host "  [check] $_" }
if ($chkCode -ne 0) { throw "Staged --check-only failed with code $chkCode" }
if (-not ($chkOut -match "CHECK_OK")) { throw "Missing CHECK_OK in staged check output" }

$mockOut = & $stagedPy -I -u $stagedScript --mock-test 2>&1
$mockCode = $LASTEXITCODE
$mockOut | ForEach-Object { Write-Host "  [mock]  $_" }
if ($mockCode -ne 0) { throw "Staged --mock-test failed with code $mockCode" }
foreach ($tok in @("PLAYING ", "PROGRESS ", "BUFFERED", "DONE ", "STOPPED ", "MOCK_OK")) {
    if (-not ($mockOut -match $tok)) { throw "Missing token '$tok' in mock output" }
}

Write-Host "=== [5/6] Pack payload.zip & compile single-file EXE ==="
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem
if (Test-Path $PayloadZip) { Remove-Item $PayloadZip -Force }
[System.IO.Compression.ZipFile]::CreateFromDirectory(
    $PayloadDir,
    $PayloadZip,
    [System.IO.Compression.CompressionLevel]::Optimal,
    $false
)
$pzSize = (Get-Item $PayloadZip).Length
Write-Host ("payload.zip size: {0:N2} MB" -f ($pzSize / 1MB))

$sha = (Get-FileHash -Path $PayloadZip -Algorithm SHA256).Hash.ToLower().Substring(0, 12)
$verContent = @"
namespace ShiqianSongConnector
{
    internal static class PayloadVersion
    {
        public const string Hash = "$sha";
    }
}
"@
[System.IO.File]::WriteAllText($VersionCs, $verContent, [System.Text.UTF8Encoding]::new($false))
Write-Host "Payload hash: $sha"

$launcherCs = Join-Path $SrcDir "Launcher.cs"
& $CscExe /nologo /target:winexe /platform:x64 /optimize+ /utf8output `
    "/win32icon:$IconOut" `
    "/resource:$PayloadZip,payload.zip" `
    /r:System.dll `
    /r:System.Core.dll `
    /r:System.Drawing.dll `
    /r:System.Windows.Forms.dll `
    /r:System.IO.Compression.dll `
    /r:System.IO.Compression.FileSystem.dll `
    "/out:$ExeOut" `
    $launcherCs $VersionCs
if ($LASTEXITCODE -ne 0) { throw "csc.exe failed with code $LASTEXITCODE" }

$exeSize = (Get-Item $ExeOut).Length
Write-Host ("Compiled EXE size: {0:N2} MB -> {1}" -f ($exeSize / 1MB), $ExeOut)

Write-Host "=== [6/6] Create final distributable ZIP (single EXE only) ==="
if (Test-Path $FinalZip) { Remove-Item $FinalZip -Force }
$zip = [System.IO.Compression.ZipFile]::Open($FinalZip, [System.IO.Compression.ZipArchiveMode]::Create)
try {
    [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
        $zip,
        $ExeOut,
        $ExeName,
        [System.IO.Compression.CompressionLevel]::Optimal
    ) | Out-Null
} finally {
    $zip.Dispose()
}
$fzSize = (Get-Item $FinalZip).Length
Write-Host ("Final ZIP size: {0:N2} MB -> {1}" -f ($fzSize / 1MB), $FinalZip)
Write-Host "BUILD_OK"

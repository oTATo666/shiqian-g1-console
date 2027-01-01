$ErrorActionPreference = "Stop"

$Root = "D:\时迁主控台"
$SrcDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$OnboardDir = Join-Path $SrcDir "onboard"
$WinDir = Join-Path $SrcDir "win"
$BuildDir = Join-Path $SrcDir "build"
$CacheDir = Join-Path $BuildDir "cache"
$DistDir = Join-Path $SrcDir "dist"

$RuntimePy = Join-Path $Root "runtime\python.exe"
$BridgePy = Join-Path $Root "bridge_env\python.exe"
$CscExe = "C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe"

$IconSrc = Join-Path $Root "时迁主控台_1.1.0\static\avatars\shiqian_sakura\icon.png"
$IconOut = Join-Path $BuildDir "app.ico"
$VoskModelSrc = Join-Path $Root "shiqian_v9\models\vosk-model-small-cn-0.22"
$VoskDllSrc = Join-Path $Root "bridge_env\Lib\site-packages\vosk\libvosk.dll"
$WavSrc = Join-Path $Root "时迁主控台_1.1.0\music\阳光总在风雨后.wav"
$SdkSrc = Join-Path $Root "激光雷达_交接包_2026-12-22\unitree_sdk2_python\unitree_sdk2py"

$WhlUrl = "https://files.pythonhosted.org/packages/a4/23/3130a69fa0bf4f5566a52e415c18cd854bf561547bb6505666a6eb1bb625/vosk-0.3.45-py3-none-manylinux2014_aarch64.whl"
$WhlCache = Join-Path $CacheDir "vosk-0.3.45-py3-none-manylinux2014_aarch64.whl"
$LibVoskSo = Join-Path $BuildDir "libvosk.so"
$BundleTarGz = Join-Path $BuildDir "onboard_bundle.tar.gz"
$AskPassExe = Join-Path $BuildDir "sq_askpass.exe"
$ExeName = "一键下载到机器人_听歌跟唱手舞.exe"
$ExeOut = Join-Path $DistDir $ExeName
$FinalZip = Join-Path $Root "时迁机载下载器_听歌跟唱手舞.zip"

New-Item -ItemType Directory -Path $BuildDir, $CacheDir, $DistDir -Force | Out-Null

Write-Host "=== [1/6] 下载/校验 ARM64 libvosk.so ==="
$env:SQ_WHL_URL = $WhlUrl
$env:SQ_WHL_CACHE = $WhlCache
$env:SQ_LIBVOSK_SO = $LibVoskSo
& $RuntimePy -c @"
import os, struct, urllib.request, zipfile
url = os.environ['SQ_WHL_URL']
whl = os.environ['SQ_WHL_CACHE']
out_so = os.environ['SQ_LIBVOSK_SO']
if not os.path.isfile(whl) or os.path.getsize(whl) < 1000000:
    print('Downloading:', url)
    urllib.request.urlretrieve(url, whl)
print('WHL bytes:', os.path.getsize(whl))
with zipfile.ZipFile(whl, 'r') as z:
    target = [n for n in z.namelist() if n.endswith('/libvosk.so') or n == 'libvosk.so'][0]
    data = z.read(target)
assert data[:4] == b'\x7fELF', 'Not an ELF binary'
ei_class = data[4]
e_machine = struct.unpack('<H', data[18:20])[0]
assert ei_class == 2, f'Expected ELF64, got {ei_class}'
assert e_machine == 0xB7, f'Expected EM_AARCH64 (0xB7), got {hex(e_machine)}'
with open(out_so, 'wb') as f:
    f.write(data)
print(f'LIBVOSK_AARCH64_OK bytes={len(data)} ei_class={ei_class} e_machine=0x{e_machine:X}')
"@
if ($LASTEXITCODE -ne 0) { throw "Failed to download/verify ARM64 libvosk.so" }

Write-Host "=== [2/6] 生成多尺寸图标 app.ico ==="
$env:SQ_ICON_SRC = $IconSrc
$env:SQ_ICON_OUT = $IconOut
& $RuntimePy -c @"
import os
from PIL import Image
im = Image.open(os.environ['SQ_ICON_SRC']).convert('RGBA')
w, h = im.size
side = min(w, h)
left = (w - side) // 2
top = (h - side) // 2
sq = im.crop((left, top, left + side, top + side))
sizes = [(16,16),(32,32),(48,48),(64,64),(128,128),(256,256)]
sq.save(os.environ['SQ_ICON_OUT'], format='ICO', sizes=sizes)
print('ICO_OK', sq.size, len(sizes))
"@
if ($LASTEXITCODE -ne 0) { throw "Failed to generate app.ico" }

Write-Host "=== [3/6] 本地预打包自检（vosk_ctypes + 触发/安全不变量）==="
$tmpModel = Join-Path $env:TEMP "sq_vosk_test_model"
if (Test-Path $tmpModel) { Remove-Item $tmpModel -Recurse -Force }
Copy-Item $VoskModelSrc $tmpModel -Recurse -Force
try {
    $env:SQ_ONBOARD_DIR = $OnboardDir
    $env:SQ_VOSK_DLL = $VoskDllSrc
    $env:SQ_TMP_MODEL = $tmpModel
    $env:SQ_WAV_SRC = $WavSrc
    & $BridgePy -c @"
import json, os, sys, wave
sys.path.insert(0, os.environ['SQ_ONBOARD_DIR'])
import vosk_ctypes
vosk_ctypes.SetLogLevel(-1, lib_path=os.environ['SQ_VOSK_DLL'])
m = vosk_ctypes.Model(os.environ['SQ_TMP_MODEL'], lib_path=os.environ['SQ_VOSK_DLL'])
rec = vosk_ctypes.KaldiRecognizer(m, 16000.0)
with wave.open(os.environ['SQ_WAV_SRC'], 'rb') as w:
    pcm = w.readframes(16000 * 3)
rec.AcceptWaveform(pcm[:16000])
p = json.loads(rec.PartialResult())
assert isinstance(p, dict) and 'partial' in p
rec.AcceptWaveform(pcm[16000:])
f = json.loads(rec.FinalResult())
assert isinstance(f, dict) and 'text' in f
rec.Reset()
print('VOSK_CTYPES_WIN_OK partial=', repr(p.get('partial')), 'final=', repr(f.get('text')))
"@
    if ($LASTEXITCODE -ne 0) { throw "vosk_ctypes Windows smoke test failed" }
} finally {
    if (Test-Path $tmpModel) { Remove-Item $tmpModel -Recurse -Force }
}

$logicOut = & $BridgePy -u (Join-Path $OnboardDir "singalong_daemon.py") --self-test-logic 2>&1
$logicCode = $LASTEXITCODE
$logicOut | ForEach-Object { Write-Host "  [logic] $_" }
if ($logicCode -ne 0 -or -not ($logicOut -match "SELF_TEST_LOGIC_OK")) {
    throw "singalong_daemon.py --self-test-logic failed"
}

Write-Host "=== [4/6] 打包机载离线包 onboard_bundle.tar.gz（强制 LF 与 0755）==="
$env:SQ_ONBOARD_DIR = $OnboardDir
$env:SQ_LIBVOSK_SO = $LibVoskSo
$env:SQ_MODEL_SRC = $VoskModelSrc
$env:SQ_WAV_SRC = $WavSrc
$env:SQ_SDK_SRC = $SdkSrc
$env:SQ_BUNDLE_OUT = $BundleTarGz
& $RuntimePy -c @"
import io, os, tarfile

onboard_dir = os.environ['SQ_ONBOARD_DIR']
out_path = os.environ['SQ_BUNDLE_OUT']

def add_bytes(tf, arcname, data, mode=0o644):
    ti = tarfile.TarInfo(arcname)
    ti.size = len(data)
    ti.mode = mode
    ti.uid = 0
    ti.gid = 0
    ti.uname = 'root'
    ti.gname = 'root'
    tf.addfile(ti, io.BytesIO(data))

def add_file(tf, arcname, src, mode=0o644, force_lf=False):
    with open(src, 'rb') as f:
        data = f.read()
    if force_lf:
        data = data.replace(b'\r\n', b'\n').replace(b'\r', b'\n')
        if arcname.endswith('.sh'):
            assert b'\r' not in data, f'CR found in {arcname}'
    add_bytes(tf, arcname, data, mode=mode)

def add_tree(tf, src_root, arc_prefix, skip_dirs=('__pycache__',)):
    for root, dirs, files in os.walk(src_root):
        dirs[:] = sorted([d for d in dirs if d not in skip_dirs])
        for fn in sorted(files):
            if fn.endswith(('.pyc', '.pyo')):
                continue
            full = os.path.join(root, fn)
            rel = os.path.relpath(full, src_root).replace('\\\\', '/').replace('\\', '/')
            add_file(tf, f'{arc_prefix}/{rel}', full, mode=0o644, force_lf=False)

with tarfile.open(out_path, 'w:gz', format=tarfile.PAX_FORMAT, compresslevel=6) as tf:
    for fn in sorted(os.listdir(onboard_dir)):
        full = os.path.join(onboard_dir, fn)
        if not os.path.isfile(full):
            continue
        if fn.endswith('.sh'):
            add_file(tf, fn, full, mode=0o755, force_lf=True)
        elif fn.endswith(('.py', '.json')):
            add_file(tf, fn, full, mode=0o644, force_lf=True)
        else:
            add_file(tf, fn, full, mode=0o644, force_lf=False)

    add_file(tf, 'lib/libvosk.so', os.environ['SQ_LIBVOSK_SO'], mode=0o755, force_lf=False)
    add_file(tf, 'music/yangguang.wav', os.environ['SQ_WAV_SRC'], mode=0o644, force_lf=False)
    add_tree(tf, os.environ['SQ_MODEL_SRC'], 'models/vosk-model-small-cn-0.22')
    add_tree(tf, os.environ['SQ_SDK_SRC'], 'vendor/unitree_sdk2py')

print(f'BUNDLE_OK bytes={os.path.getsize(out_path)} ({os.path.getsize(out_path)/1048576:.2f} MB)')
"@
if ($LASTEXITCODE -ne 0) { throw "Failed to pack onboard_bundle.tar.gz" }

Write-Host "=== [5/6] 编译 AskPass 与单文件一键下载器 EXE ==="
& $CscExe /nologo /target:exe /platform:x64 /optimize+ "/out:$AskPassExe" (Join-Path $WinDir "AskPass.cs")
if ($LASTEXITCODE -ne 0) { throw "Failed to compile AskPass.cs" }

& $CscExe /nologo /target:winexe /platform:x64 /optimize+ /utf8output `
    "/win32icon:$IconOut" `
    "/resource:$BundleTarGz,onboard_bundle.tar.gz" `
    "/resource:$AskPassExe,sq_askpass.exe" `
    /r:System.dll `
    /r:System.Core.dll `
    /r:System.Drawing.dll `
    /r:System.Windows.Forms.dll `
    "/out:$ExeOut" `
    (Join-Path $WinDir "Deployer.cs")
if ($LASTEXITCODE -ne 0) { throw "Failed to compile Deployer.cs" }
$exeBytes = (Get-Item $ExeOut).Length
Write-Host ("Compiled EXE: {0:N2} MB -> {1}" -f ($exeBytes / 1MB), $ExeOut)

Write-Host "=== [6/6] 封入最终单文件压缩包 ==="
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem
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
$fzBytes = (Get-Item $FinalZip).Length
Write-Host ("Final ZIP: {0:N2} MB -> {1}" -f ($fzBytes / 1MB), $FinalZip)
Write-Host "BUILD_OK"

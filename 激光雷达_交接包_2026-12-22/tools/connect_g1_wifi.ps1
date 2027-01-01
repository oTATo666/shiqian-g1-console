param(
    [string]$AdapterName = "",
    [string]$StaticIP = "192.168.123.222",
    [int]$PrefixLength = 24,
    [switch]$SetStaticIP,
    [int]$DiagSeconds = 10
)

$ErrorActionPreference = "Continue"
$Root = Split-Path -Parent $PSScriptRoot
$XmlPath = Join-Path $Root "config\cyclonedds_wifi.xml"
$DiagPy = Join-Path $Root "scripts\g1_wifi_diag.py"

Write-Host "============================================================"
Write-Host "  G1 Wired / 5GHz Wi-Fi Bridge Connection & Link Check"
Write-Host "============================================================"

# 1) Auto-detect active 192.168.123.* adapter (supports G1_NET_IFACE override)
if (-not $AdapterName -and $env:G1_NET_IFACE) {
    $AdapterName = $env:G1_NET_IFACE
}

$activeIp = Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
    Where-Object { $_.IPAddress -like "192.168.123.*" } |
    Select-Object -First 1

if ($activeIp) {
    Write-Host "[OK] Detected 192.168.123.* adapter: $($activeIp.InterfaceAlias) -> $($activeIp.IPAddress)"
    $AdapterName = $activeIp.InterfaceAlias
} elseif ($SetStaticIP) {
    if (-not $AdapterName) {
        $cand = Get-NetAdapter -ErrorAction SilentlyContinue |
            Where-Object { $_.Status -eq "Up" -and ($_.Name -match "Wi-Fi|WLAN|Ethernet") } |
            Select-Object -First 1
        if ($cand) { $AdapterName = $cand.Name }
    }
    if ($AdapterName) {
        Write-Host "[INFO] Setting static IP $StaticIP/$PrefixLength on $AdapterName (requires Admin)..."
        netsh interface ip set address name="$AdapterName" static $StaticIP 255.255.255.0
    } else {
        Write-Host "[WARN] No active Wi-Fi/Ethernet adapter found. Please connect to G1 5GHz router or Ethernet first."
    }
} else {
    Write-Host "[WARN] No adapter currently has a 192.168.123.* IP."
    Write-Host "       Connect to G1 router / Ethernet, or re-run with -SetStaticIP as Administrator."
}

# 2) Export CycloneDDS unicast config
if (Test-Path $XmlPath) {
    $uri = "file:///" + ($XmlPath -replace "\\", "/")
    $env:CYCLONEDDS_URI = $uri
    Write-Host "[OK] CYCLONEDDS_URI=$uri"
}

# 3) Run read-only link diagnostics
$pyCandidates = @(
    "D:\时迁主控台\bridge_env\python.exe",
    (Join-Path $Root "python.exe"),
    "python"
)
$pyExe = $null
foreach ($c in $pyCandidates) {
    if ($c -eq "python" -or (Test-Path $c)) { $pyExe = $c; break }
}

if ($pyExe -and (Test-Path $DiagPy)) {
    Write-Host "[INFO] Running $DiagSeconds s read-only link diagnostic..."
    & $pyExe $DiagPy --seconds $DiagSeconds
} else {
    Write-Host "[INFO] Running basic ping test to 192.168.123.161..."
    ping -n 4 192.168.123.161
}

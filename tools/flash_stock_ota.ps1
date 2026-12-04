# Windows 免拆机原厂 OTA 刷写脚本（自动探测版本并写入大金备用槽 0x190000）
param(
    [string]$BinPath = "",
    [string]$Version = "",
    [string]$HostIp = "192.168.4.1"
)
$ErrorActionPreference = "Stop"
$env:PYTHONIOENCODING = "utf-8"
try { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8 } catch {}
$OutputEncoding = [System.Text.Encoding]::UTF8

$Root = Split-Path -Parent $PSScriptRoot
if (-not $BinPath) {
    $distBin = Join-Path $Root "dist\daikin_airm_ss006.bin"
    $buildBin = Join-Path $Root "build\daikin_airm_ss006.bin"
    $BinPath = if (Test-Path $distBin) { $distBin } else { $buildBin }
}
if (-not (Test-Path $BinPath)) {
    throw "未找到目标应用镜像，请先运行 .\tools\build_windows.ps1"
}

$OtaPy = Join-Path $Root "tools\daikin_stock_ota.py"
$sha = (Get-FileHash $BinPath -Algorithm SHA256).Hash.ToLower()
$idfPy = if ($env:IDF_PYTHON_ENV_PATH) { Join-Path $env:IDF_PYTHON_ENV_PATH "Scripts\python.exe" } else { $null }
if ($idfPy -and (Test-Path $idfPy)) {
    $py = $idfPy
    $pyArgs = @()
} elseif (Get-Command py -ErrorAction SilentlyContinue) {
    $py = "py"
    $pyArgs = @("-3")
} else {
    $py = "python"
    $pyArgs = @()
}

Write-Host "1) 离线预检固件: $BinPath" -ForegroundColor Cyan
& $py @pyArgs $OtaPy $BinPath --sha256 $sha --check-only
if ($LASTEXITCODE -ne 0) { throw "固件校验失败，请确认使用的是应用镜像而非 factory.bin" }

Write-Host "`n2) 请按以下步骤让大金传感器进入原厂 OTA 模式：" -ForegroundColor Yellow
Write-Host "   a. 接通大金 BRY88AB151K 电源并等待 15 秒启动完成。"
Write-Host "   b. 用卡针按背面 RESET 孔：按住 3 秒 -> 松开 0.5 秒（连续执行 3 次）。"
Write-Host "      注意：每次按压 2~5 秒、间隔小于 2 秒；进入后请勿断电。"
Write-Host "   c. 在 Windows Wi-Fi 中连接热点 daikin!xxxxxxxx，密码 12345678。"
Write-Host "   d. 建议暂时取消家里 Wi-Fi 的自动连接，确保网关为 $HostIp。"
Read-Host "`n确认电脑已连上 daikin! 热点后，按 Enter 开始探测与刷机"

if (-not $Version) {
    Write-Host "`n3) 正在向 $HostIp`:8555 探测可接受的原厂版本标签..." -ForegroundColor Cyan
    $probeOut = (& $py @pyArgs $OtaPy --host $HostIp --probe-versions SV.02.00.01.16 SV.02.00.01.40 2>&1 | Out-String)
    Write-Host $probeOut
    if ($probeOut -match '(SV\.\d{2}\.\d{2}\.\d{2}\.\d{2})\s+\.\.\.[ \t]*\r?\n[ \t]*accepted\b' -or
        $probeOut -match '首个接受标签：(SV\.\d{2}\.\d{2}\.\d{2}\.\d{2})') {
        $Version = $Matches[1]
        Write-Host "自动识别到首个接受版本标签: $Version" -ForegroundColor Green
    } else {
        throw "未能探测到可接受的版本标签，请检查 daikin! 热点连接或手动传入 -Version SV.02.00.01.xx"
    }
}

Write-Host "`n4) 开始上传树色固件 (期间切勿断电或切网)..." -ForegroundColor Cyan
& $py @pyArgs $OtaPy $BinPath --host $HostIp --sha256 $sha --version $Version
if ($LASTEXITCODE -ne 0) { throw "OTA 上传失败，请保持设备通电并检查日志" }

Write-Host "`n刷机完成！设备正在重启进入纯 BLE 树色固件（不再开启 daikin! 热点）。" -ForegroundColor Green
Write-Host "建议用卡针长按背面 RESET 孔 5 秒做一次保险清绑，然后打开官方米家 App -> + -> 添加「树色空气检测仪（BLE）」。"

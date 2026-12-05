# Windows 免拆机原厂 OTA 刷写脚本（自动探测版本并写入大金备用槽 0x190000）
param(
    [string]$BinPath = "",
    [string]$Version = "",
    [string]$HostIp = "192.168.4.1",
    [string]$StartVersion = "SV.02.00.01.00",
    [string]$EndVersion = "SV.02.00.09.99"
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

Write-Host "`n2) 请按以下实测细节进入大金原厂 OTA 模式（严格核对背面型号确认为 BRY88AB151K）：" -ForegroundColor Yellow
Write-Host "   a. 若前面多次失败过：请先拔电 5 秒 -> 重插通电等 20 秒（连续误按短按 <2s 会锁死 OTA 触发，必须断电复位）。"
Write-Host "   b. 先在 Windows 连上热点 daikin!xxxxxxxx（密码 12345678），并临时取消家里 Wi-Fi 自动连接。"
Write-Host "   c. 用手机打开秒表，卡针垂直抵住背面 RESET 按键（松手时不要拔出针，避免微动弹跳断触；有效窗口 2.00~4.99s、间隔 <1.99s）："
Write-Host "      推荐节奏：0~3.5s 按住 -> 3.5~4.3s 松开 -> 4.3~7.8s 按住 -> 7.8~8.6s 松开 -> 8.6~12s 按住 -> 松开。"
Write-Host "   d. 真正进 OTA 的唯一标志：第 3 次松开后原厂会停掉 Wi-Fi 擦除备用槽，导致 daikin! 热点短时断开 5~12 秒再重出！"
Write-Host "      若观察到热点重连，确认 Windows 仍连着 daikin!xxxxxxxx 且勿拔电（若出现自动重启，代表刚清除了旧配网，重通电等 20s 再按一次即可）。"
Read-Host "`n确认电脑已连上 daikin! 热点后，按 Enter 开始监听 8555 并刷机"

Write-Host "`n3) 本机网络诊断与源地址绑定检查..." -ForegroundColor Cyan
try {
    $ssidLine = (netsh wlan show interfaces 2>$null | Select-String -Pattern '^\s*SSID\s*:\s*(.+)$' | Select-Object -First 1)
    if ($ssidLine) {
        $ssid = $ssidLine.Matches[0].Groups[1].Value.Trim()
        Write-Host "   当前 Wi-Fi SSID: $ssid"
        if ($ssid -notlike 'daikin!*') {
            Write-Host "   [警告] 当前 Wi-Fi 似乎不是 daikin!xxxxxxxx 热点，请确认已切换！" -ForegroundColor Yellow
        }
    }
} catch {}

try {
    $tuns = Get-NetAdapter -ErrorAction SilentlyContinue | Where-Object {
        $_.Status -eq 'Up' -and ($_.Name -match 'Clash|Mihomo|SingBox|Wintun|Meta' -or
                                  $_.InterfaceDescription -match 'Clash|Mihomo|SingBox|Wintun|Meta')
    }
    if ($tuns) {
        Write-Host ("   [警告] 检测到活动 TUN/VPN 虚拟网卡 ({0})，可能劫持 192.168.4.1 流量，建议暂时关闭代理 TUN 模式！" -f (($tuns | ForEach-Object { $_.Name }) -join ', ')) -ForegroundColor Yellow
    }
} catch {}

$bindArgs = @()
if ($HostIp -like '192.168.4.*') {
    $localIp = $null
    try {
        $localIp = Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
            Where-Object { $_.IPAddress -like '192.168.4.*' -and $_.IPAddress -ne $HostIp } |
            Select-Object -First 1 -ExpandProperty IPAddress
    } catch {}
    if ($localIp) {
        Write-Host "   自动绑定本机源地址: $localIp -> $HostIp`:8555" -ForegroundColor Green
        $bindArgs = @("--bind", $localIp)
    } else {
        Write-Host "   [警告] 未检测到本机 192.168.4.x 网卡地址，电脑可能尚未连上 daikin! 热点。" -ForegroundColor Yellow
    }
}

$otaArgs = @($BinPath, "--host", $HostIp, "--sha256", $sha, "--wait-ota", "180") + $bindArgs
if ($Version) {
    Write-Host "`n4) 监听 $HostIp`:8555 就绪后使用版本标签 $Version 上传固件 (期间切勿断电)..." -ForegroundColor Cyan
    $otaArgs += @("--version", $Version)
} else {
    Write-Host "`n4) 监听 $HostIp`:8555 就绪后从 $StartVersion 起按 00~99 逐段顺序扫描到 $EndVersion，收到 ToDo 即同连接刷写 (切勿断电)..." -ForegroundColor Cyan
    $otaArgs += @("--auto-version", $StartVersion, $EndVersion)
}

$oldEAP = $ErrorActionPreference
$ErrorActionPreference = "Continue"
try {
    & $py @pyArgs $OtaPy @otaArgs
    $rc = $LASTEXITCODE
} finally {
    $ErrorActionPreference = $oldEAP
}
if ($rc -ne 0) { throw "OTA 探测或上传失败 (exit=$rc)，请保持设备通电并检查上方实时日志" }

Write-Host "`n固件已上传并被接受（OK）！原厂后台校验写盘并重启需等待好几分钟，期间切勿断电！" -ForegroundColor Green
Write-Host "当看到电脑上的 daikin!xxxxxxxx 热点自动消失（切换完成）后再继续："
Write-Host "建议用卡针长按背面 RESET 孔 5 秒做一次保险清绑，然后打开官方米家 App -> + -> 添加「树色空气检测仪（BLE）」。"

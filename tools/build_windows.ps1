# Windows 一键编译与校验脚本（生成可免拆刷入大金原厂 OTA 槽位的应用镜像）
$ErrorActionPreference = "Stop"
$env:PYTHONIOENCODING = "utf-8"
try { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8 } catch {}
$OutputEncoding = [System.Text.Encoding]::UTF8

$Root = Split-Path -Parent $PSScriptRoot
Set-Location $Root

function Ensure-IdfEnv {
    if (Get-Command idf.py -ErrorAction SilentlyContinue) { return }
    $candidates = @()
    if ($env:IDF_PATH) { $candidates += $env:IDF_PATH }
    foreach ($base in @("C:\.espressif", "D:\.espressif", "C:\Espressif\frameworks", "E:\ESP\.espressif", "$env:USERPROFILE\esp")) {
        if (Test-Path $base) {
            $candidates += (Get-ChildItem -Path $base -Directory -Filter "esp-idf*" -ErrorAction SilentlyContinue | Sort-Object Name -Descending | ForEach-Object { $_.FullName })
            $candidates += (Get-ChildItem -Path $base -Directory -Filter "v*" -ErrorAction SilentlyContinue | Sort-Object Name -Descending | ForEach-Object { Join-Path $_.FullName "esp-idf" })
        }
    }
    foreach ($idf in $candidates) {
        $exp = Join-Path $idf "export.ps1"
        if (Test-Path $exp) {
            Write-Host "正在加载 ESP-IDF 环境: $idf" -ForegroundColor Cyan
            . $exp
            return
        }
    }
    throw "未找到 ESP-IDF，请通过桌面 'ESP-IDF 6.0 PowerShell' 运行本脚本。"
}

Ensure-IdfEnv

$sdk = Join-Path $Root "sdkconfig"
if ((Test-Path $sdk) -and -not (Select-String -Path $sdk -Pattern 'CONFIG_IDF_TARGET="esp32"' -Quiet)) {
    Write-Host "检测到非 esp32 目标的旧 sdkconfig，正在清理重建..." -ForegroundColor Yellow
    Remove-Item -Force $sdk
}

idf.py build
if ($LASTEXITCODE -ne 0) {
    $errLog = Get-ChildItem -Path (Join-Path $Root "build\log") -Filter "idf_py_stderr_output_*" -ErrorAction SilentlyContinue |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($errLog) {
        Write-Host "`n--- 详细编译错误日志 ($($errLog.Name)) ---" -ForegroundColor Red
        Get-Content $errLog.FullName -Tail 60
    }
    throw "idf.py build 失败"
}

$bin = Join-Path $Root "build\daikin_airm_ss006.bin"
if (-not (Test-Path $bin)) { throw "未找到编译产物: $bin" }

$bytes = [System.IO.File]::ReadAllBytes($bin)
$maxBytes = 1572864
if ($bytes.Length -gt $maxBytes) {
    throw "镜像体积 $($bytes.Length) 字节超过原厂槽位上限 $maxBytes 字节 (1.5 MiB)！"
}
if ($bytes[0] -ne 0xE9) { throw "非法 ESP32 应用头（首字节不是 0xE9）" }
$appMagic = [System.BitConverter]::ToUInt32($bytes, 0x20)
$appMagicHex = "0x{0:X8}" -f $appMagic
if ($appMagicHex -ne "0xABCD5432") { throw "非法 ESP-IDF App 描述魔数: $appMagicHex" }

$sha = (Get-FileHash $bin -Algorithm SHA256).Hash.ToLower()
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
& $py @pyArgs (Join-Path $Root "tools\daikin_stock_ota.py") $bin --sha256 $sha --check-only
if ($LASTEXITCODE -ne 0) { throw "daikin_stock_ota.py --check-only 校验失败" }

$dist = Join-Path $Root "dist"
New-Item -ItemType Directory -Force -Path $dist | Out-Null
$outBin = Join-Path $dist "daikin_airm_ss006.bin"
Copy-Item -Force $bin $outBin
"$sha  daikin_airm_ss006.bin" | Set-Content -Encoding ASCII (Join-Path $dist "SHA256SUMS")

Write-Host "`n编译与校验全部通过！" -ForegroundColor Green
Write-Host "输出镜像: $outBin ($($bytes.Length) 字节 / 1,572,864 上限)"
Write-Host "SHA-256 : $sha"
Write-Host "下一步请运行: .\tools\flash_stock_ota.ps1" -ForegroundColor Cyan

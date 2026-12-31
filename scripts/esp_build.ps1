# Reproducible ESP32-C3 build of firmware/romeo_bridge (compile only, never flashes).
#
#   powershell -NoProfile -ExecutionPolicy Bypass -File scripts\esp_build.ps1 [-Clean]
#
# Uses the existing ESP-IDF v6.1 installation (EIM): activation script
# C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1, which sets IDF_PATH,
# IDF_TOOLS_PATH, PATH etc. for THIS PowerShell process only (no global changes).
# Build dir and sdkconfig live in build\esp\romeo_bridge (out of the source tree).
param([switch]$Clean, [switch]$NoMotor)
# -NoMotor : motors-disabled variant (PWM forced 0, relay off) for bench stages H02-H04
$ErrorActionPreference = "Continue"   # native tools write progress to stderr
# When started from Git Bash/MSYS, ESP-IDF refuses to run (MSYSTEM set). Clear MSYS markers
# and MSYS paths for THIS process only.
Remove-Item Env:MSYSTEM -ErrorAction SilentlyContinue
Remove-Item Env:MSYSTEM_PREFIX -ErrorAction SilentlyContinue
Remove-Item Env:MINGW_PREFIX -ErrorAction SilentlyContinue
$env:PATH = ($env:PATH -split ';' | Where-Object { $_ -notmatch 'msys64|\\mingw64|Git\\usr\\bin|Git\\mingw64' }) -join ';'
$root  = Split-Path -Parent $PSScriptRoot
$proj  = Join-Path $root "firmware\romeo_bridge"
$variant = $(if ($NoMotor) { "romeo_bridge_nomotor" } else { "romeo_bridge" })
$bdir  = Join-Path $root "build\esp\$variant"
$art   = Join-Path $root "artifacts\firmware"
$act   = "C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1"
New-Item -ItemType Directory -Force -Path $bdir, $art | Out-Null
if ($Clean -and (Test-Path $bdir)) { Remove-Item -Recurse -Force $bdir; New-Item -ItemType Directory -Force -Path $bdir | Out-Null }

. $act | Out-Null
$log = Join-Path $art "esp_build_log_$variant.txt"
"ESP32-C3 build of firmware/romeo_bridge  $(Get-Date -Format s)" | Set-Content $log
"IDF_PATH=$env:IDF_PATH" | Add-Content $log
& idf.py --version 2>&1 | Add-Content $log
Push-Location $proj
try {
    $common = @("-B", $bdir, "-D", "SDKCONFIG=$bdir\sdkconfig", "-D", "FTNM_MOTORS_ENABLED=$(if ($NoMotor) {0} else {1})")
    if (-not (Test-Path "$bdir\sdkconfig")) {
        & idf.py @common set-target esp32c3 2>&1 | Add-Content $log
        if ($LASTEXITCODE -ne 0) { throw "set-target failed" }
    }
    & idf.py @common build 2>&1 | Tee-Object -Variable out | Add-Content $log
    if ($LASTEXITCODE -ne 0) { throw "build failed (see $log)" }
    & idf.py @common size 2>&1 | Set-Content (Join-Path $art "esp_size_$variant.txt")
    & idf.py @common size-components 2>&1 | Set-Content (Join-Path $art "esp_size_components_$variant.txt")
    $bin = Join-Path $bdir "romeo_fpga_bridge.bin"
    $h = (Get-FileHash $bin -Algorithm SHA256).Hash.ToLower()
    $tc = (& riscv32-esp-elf-gcc --version | Select-Object -First 1)
    $cm = (& cmake --version | Select-Object -First 1)
    $nj = (& ninja --version)
    $py = (& python --version)
    @("idf: $(& idf.py --version)", "toolchain: $tc", "cmake: $cm", "ninja: $nj", "python: $py",
      "variant: $variant (FTNM_MOTORS_ENABLED=$(if ($NoMotor) {0} else {1}))", "app binary: build/esp/$variant/romeo_fpga_bridge.bin", "sha256: $h",
      "size bytes: $((Get-Item $bin).Length)") | Set-Content (Join-Path $art "esp_build_manifest_$variant.txt")
    "BUILD OK  sha256 $h" | Add-Content $log
    Write-Output "BUILD OK  sha256 $h"
} finally { Pop-Location }

# Run a Windows development build of SDR++ from the build folder.
# - creates root_dev from root (first run only)
# - lists every built module DLL in root_dev/config.json
# - copies HackRF/libusb/pthreads runtime DLLs next to sdrpp.exe
param(
    [string]$Config = "Release",
    [string]$DepsDir = "C:\dev\sdr-deps",
    [switch]$NoLaunch
)
$ErrorActionPreference = "Stop"
$repo = $PSScriptRoot
$bin = Join-Path $repo "build\$Config"
$rootDev = Join-Path $repo "root_dev"

if (-not (Test-Path (Join-Path $bin "sdrpp.exe"))) { throw "sdrpp.exe not found in $bin - build first." }

if (-not (Test-Path $rootDev)) {
    Copy-Item (Join-Path $repo "root") $rootDev -Recurse
}

# Runtime DLLs for the HackRF source
foreach ($dll in "hackrf.dll", "libusb-1.0.dll", "pthreadVC3.dll") {
    $src = Join-Path $DepsDir "bin\$dll"
    if (Test-Path $src) { Copy-Item $src $bin -Force }
}
# Runtime DLL for the RTL-SDR source (vcpkg install rtlsdr:x64-windows)
$rtl = "C:\dev\vcpkg\installed\x64-windows\bin\rtlsdr.dll"
if (Test-Path $rtl) { Copy-Item $rtl $bin -Force }

# Every module DLL built for this configuration
$modules = Get-ChildItem (Join-Path $repo "build") -Recurse -Filter *.dll |
    Where-Object { $_.Directory.Name -eq $Config -and $_.FullName -match '\\(source|sink|decoder|misc)_modules\\' -and $_.BaseName -eq $_.Directory.Parent.Name } |
    ForEach-Object { $_.FullName -replace '\\', '/' }

# Module folders also hold their own copies of dependency DLLs (rtaudio etc.)
Get-ChildItem (Join-Path $repo "build") -Recurse -Filter rtaudio.dll |
    Where-Object { $_.Directory.Name -eq $Config -and $_.DirectoryName -ne $bin } | Select-Object -First 1 |
    ForEach-Object { Copy-Item $_.FullName $bin -Force }

$cfgPath = Join-Path $rootDev "config.json"
if (Test-Path $cfgPath) {
    $cfg = Get-Content $cfgPath -Raw | ConvertFrom-Json
    $cfg.modules = @($modules)
} else {
    # SDR++ fills in every other key with its defaults on first start
    $cfg = [pscustomobject]@{ modules = @($modules) }
}
# Make sure this fork's own modules have an instance in older configs
$forkModules = @{ "ACARS Decoder" = "acars_decoder"; "Signal Identifier" = "signal_identifier"; "TETRA Decoder" = "tetra_decoder"; "ADS-B Decoder" = "adsb_decoder"; "NOAA APT Decoder" = "apt_decoder"; "ISM Sensor Decoder" = "ism_decoder"; "DMR Decoder" = "dmr_decoder"; "Radiosonde Decoder" = "radiosonde_decoder"; "APRS Decoder" = "aprs_decoder"; "AIS Decoder" = "ais_decoder"; "Text Decoder" = "text_decoder"; "SSTV / Fax Decoder" = "image_decoder"; "DSC Decoder" = "dsc_decoder"; "VDL2 Decoder" = "vdl2_decoder"; "406 MHz Beacon Decoder" = "beacon406_decoder" }
if ($cfg.PSObject.Properties.Name -contains "moduleInstances") {
    foreach ($inst in $forkModules.Keys) {
        if (-not ($cfg.moduleInstances.PSObject.Properties.Name -contains $inst)) {
            $cfg.moduleInstances | Add-Member -NotePropertyName $inst -NotePropertyValue ([pscustomobject]@{ module = $forkModules[$inst]; enabled = $false })
        }
    }
    # Sources are enabled so they appear in the Source list
    if (-not ($cfg.moduleInstances.PSObject.Properties.Name -contains "RTL-SDR Source")) {
        $cfg.moduleInstances | Add-Member -NotePropertyName "RTL-SDR Source" -NotePropertyValue ([pscustomobject]@{ module = "rtl_sdr_source"; enabled = $true })
    }
}

$resDir = (Join-Path $rootDev "res") -replace '\\', '/'
$cfg | Add-Member -NotePropertyName resourcesDirectory -NotePropertyValue $resDir -Force
$json = $cfg | ConvertTo-Json -Depth 32
[System.IO.File]::WriteAllText($cfgPath, $json, (New-Object System.Text.UTF8Encoding $false))
Write-Host "Configured $($modules.Count) modules in $cfgPath"

if (-not $NoLaunch) {
    Push-Location $bin
    try { & .\sdrpp.exe -r $rootDev -c } finally { Pop-Location }
}

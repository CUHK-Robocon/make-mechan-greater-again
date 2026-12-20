param(
    [string]$Version = "",
    [ValidateSet("", "patch", "minor", "major")]
    [string]$Bump = ""
)

$ErrorActionPreference = "Stop"

$AppName     = "MechKit"
$RootDir     = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$VersionFile = Join-Path $RootDir "VERSION"

if (Test-Path $VersionFile) {
    $AppVersion = (Get-Content $VersionFile -Raw).Trim()
} else {
    $AppVersion = "0.0.3"
}

if ($Version -ne "") {
    if ($Version -notmatch '^\d+\.\d+\.\d+$') {
        throw "Invalid -Version '$Version'. Expected semantic version like 0.0.3."
    }
    $AppVersion = $Version
    [System.IO.File]::WriteAllText($VersionFile, "$AppVersion`n")
} elseif ($Bump -ne "") {
    $parts = $AppVersion.Split('.')
    if ($parts.Count -lt 3) { throw "VERSION file '$AppVersion' is not X.Y.Z" }
    $maj = [int]$parts[0]; $min = [int]$parts[1]; $pat = [int]$parts[2]
    if ($Bump -eq "major") { $maj++; $min = 0; $pat = 0 }
    elseif ($Bump -eq "minor") { $min++; $pat = 0 }
    else { $pat++ }
    $AppVersion = "$maj.$min.$pat"
    [System.IO.File]::WriteAllText($VersionFile, "$AppVersion`n")
    Write-Host "Updated VERSION -> $AppVersion ($Bump bump)" -ForegroundColor Cyan
}

$BuildDir   = Join-Path $RootDir "build"
$DistDir    = Join-Path $RootDir "dist"
$StageDir   = Join-Path $DistDir "$AppName-$AppVersion-win64"
$SetupExe   = Join-Path $DistDir "$AppName-$AppVersion-win64-setup.exe"
$ZipFile    = Join-Path $DistDir "$AppName-$AppVersion-win64-portable.zip"
$IconPath   = Join-Path $RootDir "resources\mechkit.ico"
$MsysBin    = "C:\msys64\ucrt64\bin"
$MsysUsrBin = "C:\msys64\usr\bin"

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  Building $AppName v$AppVersion Windows Installer Package" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan

# 1. Ensure NSIS is installed (installs in a few seconds via MSYS2 pacman if absent)
$Makensis = Join-Path $MsysBin "makensis.exe"
if (-not (Test-Path $Makensis)) {
    $AltNsis = "${env:ProgramFiles(x86)}\NSIS\makensis.exe"
    if (Test-Path $AltNsis) {
        $Makensis = $AltNsis
    } else {
        Write-Host "`n[1/6] Installing NSIS via MSYS2 pacman..." -ForegroundColor Yellow
        & (Join-Path $MsysUsrBin "pacman.exe") -S --needed --noconfirm mingw-w64-ucrt-x86_64-nsis
        if ($LASTEXITCODE -ne 0) { throw "Failed to install NSIS via pacman." }
    }
}
Write-Host "[1/6] NSIS ready: $Makensis" -ForegroundColor Green

# 2. Build resources\mechkit.ico from the checked-in master artwork (resources\mechkit_icon.png)
Write-Host "`n[2/6] Building $AppName application icon from resources\mechkit_icon.png..." -ForegroundColor Yellow
Add-Type -AssemblyName System.Drawing

$MasterIconPng = Join-Path $RootDir "resources\mechkit_icon.png"
if (-not (Test-Path $MasterIconPng)) {
    throw "Missing master icon artwork: $MasterIconPng"
}

$srcImg = [System.Drawing.Bitmap]::FromFile($MasterIconPng)
$sizes = @(16, 32, 48, 64, 256)
$pngList = @()
foreach ($sz in $sizes) {
    $bmp = New-Object System.Drawing.Bitmap($sz, $sz, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::HighQuality
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
    $g.PixelOffsetMode = [System.Drawing.Drawing2D.PixelOffsetMode]::HighQuality
    $g.CompositingQuality = [System.Drawing.Drawing2D.CompositingQuality]::HighQuality
    $g.Clear([System.Drawing.Color]::Transparent)
    # Trim the 2% outer margin on tiny sizes (16/32px) so the silhouette stays crisp on the taskbar
    if ($sz -le 32) {
        $srcCrop = New-Object System.Drawing.Rectangle(10, 10, ($srcImg.Width - 20), ($srcImg.Height - 20))
        $g.DrawImage($srcImg, (New-Object System.Drawing.Rectangle(0, 0, $sz, $sz)), $srcCrop, [System.Drawing.GraphicsUnit]::Pixel)
    } else {
        $g.DrawImage($srcImg, 0, 0, $sz, $sz)
    }
    $ms = New-Object System.IO.MemoryStream
    $bmp.Save($ms, [System.Drawing.Imaging.ImageFormat]::Png)
    $pngList += ,($ms.ToArray())
    $ms.Dispose(); $g.Dispose(); $bmp.Dispose()
}
$srcImg.Dispose()

New-Item -ItemType Directory -Force -Path (Split-Path $IconPath) | Out-Null
$fs = [System.IO.File]::Create($IconPath)
$bw = New-Object System.IO.BinaryWriter($fs)
$bw.Write([uint16]0) # reserved
$bw.Write([uint16]1) # ICO type
$bw.Write([uint16]$sizes.Count)

$offset = 6 + 16 * $sizes.Count
for ($i = 0; $i -lt $sizes.Count; $i++) {
    $sz = $sizes[$i]
    $b  = $pngList[$i]
    $dimByte = [byte]0
    if ($sz -ne 256) { $dimByte = [byte]$sz }
    $bw.Write($dimByte)
    $bw.Write($dimByte)
    $bw.Write([byte]0)
    $bw.Write([byte]0)
    $bw.Write([uint16]1)
    $bw.Write([uint16]32)
    $bw.Write([uint32]$b.Length)
    $bw.Write([uint32]$offset)
    $offset += $b.Length
}
foreach ($b in $pngList) { $bw.Write($b) }
$bw.Close(); $fs.Close()
Write-Host "  Icon written: $IconPath" -ForegroundColor Green

# 3. Clean Release Build of MechKit.exe & mechkit_cli.exe
Write-Host "`n[3/6] Configuring and compiling $AppName v$AppVersion (Release)..." -ForegroundColor Yellow
$env:PATH = "$MsysBin;$env:PATH"

# Remove stale build cache if directory was moved/renamed
$CacheFile = Join-Path $BuildDir "CMakeCache.txt"
if (Test-Path $CacheFile) {
    $cacheContent = Get-Content $CacheFile -Raw
    if ($cacheContent -notmatch [regex]::Escape($RootDir.Replace('\', '/'))) {
        Write-Host "  Detected moved workspace path; performing clean CMake reconfigure..." -ForegroundColor Yellow
        Remove-Item -Recurse -Force $BuildDir
    }
}

& (Join-Path $MsysBin "cmake.exe") -S $RootDir -B $BuildDir -G Ninja -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed." }

& (Join-Path $MsysBin "cmake.exe") --build $BuildDir -j 8
if ($LASTEXITCODE -ne 0) { throw "CMake build failed." }

$GuiExe = Join-Path $BuildDir "MechKit.exe"
$CliExe = Join-Path $BuildDir "mechkit_cli.exe"
if (-not (Test-Path $GuiExe)) { throw "Missing built executable: $GuiExe" }
Write-Host "  Built MechKit.exe & mechkit_cli.exe successfully." -ForegroundColor Green

# 4. Stage Standalone Folder + Bundle All Required Runtime DLLs
Write-Host "`n[4/6] Staging standalone directory and bundling runtime DLLs..." -ForegroundColor Yellow
if (Test-Path $StageDir) { Remove-Item -Recurse -Force $StageDir }
New-Item -ItemType Directory -Force -Path $StageDir | Out-Null

Copy-Item $GuiExe $StageDir
Copy-Item $CliExe $StageDir

# Discover every MSYS2 UCRT64 DLL transitively referenced by MechKit.exe and mechkit_cli.exe
$LddExe = Join-Path $MsysUsrBin "ldd.exe"
$dllSet = New-Object System.Collections.Generic.HashSet[string]([System.StringComparer]::OrdinalIgnoreCase)

foreach ($bin in @($GuiExe, $CliExe)) {
    $lines = & $LddExe $bin
    foreach ($line in $lines) {
        if ($line -match '=>\s+([^\s]+\.dll)') {
            $dllName = Split-Path $Matches[1] -Leaf
            $winPath = Join-Path $MsysBin $dllName
            if (Test-Path $winPath) {
                [void]$dllSet.Add($winPath)
            }
        }
    }
}

foreach ($dll in $dllSet) {
    Copy-Item $dll $StageDir
}
Write-Host "  Bundled $($dllSet.Count) runtime DLLs into $StageDir" -ForegroundColor Green

# Write user README inside install folder
@"
MechKit v$AppVersion — CAD Automation & Fabrication Suite
======================================================

Quick Start:
  1. Launch MechKit.exe (from Desktop or Start Menu).
  2. Click 'Import .SLDPRT / .SLDASM / .STEP...' to load and classify bodies (Board / Tube / Shaft / Other).
  3. Inspect/hide bodies in the 3D viewport, then choose Board TopOpt or Auto-Fabricate.
  4. Export Optimized .SLDPRT, STEP, DXF, STL, and A4 Tube PDF drawings into MechKit_Export/<part>/.

Note:
  - Direct .SLDPRT/.SLDASM reading and native SolidWorks Cut-Extrude export require
    SolidWorks to be installed on the Windows machine.
  - .STEP import and .DXF / .STEP / .STL / .PDF export work standalone without SolidWorks.
"@ | Set-Content -Path (Join-Path $StageDir "README.txt") -Encoding UTF8

# 5. Isolated Standalone Verification (strip MSYS2 from PATH to verify zero missing DLLs!)
Write-Host "`n[5/6] Running isolated standalone verification (no MSYS2 on PATH)..." -ForegroundColor Yellow
$savedPath = $env:PATH
try {
    $env:PATH = "C:\Windows\System32;C:\Windows;C:\Windows\System32\Wbem"
    & (Join-Path $StageDir "mechkit_cli.exe") --self-test
    if ($LASTEXITCODE -ne 0) { throw "Standalone self-test failed (exit $LASTEXITCODE)!" }
    & (Join-Path $StageDir "mechkit_cli.exe") --test-opt
    if ($LASTEXITCODE -ne 0) { throw "Standalone optimization benchmark failed (exit $LASTEXITCODE)!" }
    & (Join-Path $StageDir "mechkit_cli.exe") --test-export
    if ($LASTEXITCODE -ne 0) { throw "Standalone export test failed (exit $LASTEXITCODE)!" }
    & (Join-Path $StageDir "mechkit_cli.exe") --test-tube-pdf
    if ($LASTEXITCODE -ne 0) { throw "Standalone tube PDF test failed (exit $LASTEXITCODE)!" }
    & (Join-Path $StageDir "mechkit_cli.exe") --test-import-merge
    if ($LASTEXITCODE -ne 0) { throw "Standalone import merge test failed (exit $LASTEXITCODE)!" }
    Write-Host "  Isolated standalone tests PASSED with zero missing DLLs!" -ForegroundColor Green
} finally {
    $env:PATH = $savedPath
}

# 6. Build NSIS Setup Installer (.exe) + Portable ZIP (.zip) + Release Manifest
Write-Host "`n[6/6] Building NSIS installer & portable ZIP..." -ForegroundColor Yellow
$NsiScript = Join-Path $PSScriptRoot "mechkit.nsi"
if (Test-Path $SetupExe) { Remove-Item -Force $SetupExe }
if (Test-Path $ZipFile)  { Remove-Item -Force $ZipFile }

& $Makensis "/DAPP_VERSION=$AppVersion" "/DSTAGE_DIR=$StageDir" "/DOUT_FILE=$SetupExe" "/DAPP_ICON=$IconPath" $NsiScript
if ($LASTEXITCODE -ne 0) { throw "NSIS build failed." }

Compress-Archive -Path "$StageDir\*" -DestinationPath $ZipFile -CompressionLevel Optimal

$setupHash = (Get-FileHash -Path $SetupExe -Algorithm SHA256).Hash
$ManifestPath = Join-Path $DistDir "latest.json"
$ManifestObj = @{
    version       = $AppVersion
    releasedAt    = (Get-Date).ToString("yyyy-MM-ddTHH:mm:ssK")
    installerFile = (Split-Path $SetupExe -Leaf)
    portableFile  = (Split-Path $ZipFile -Leaf)
    sha256        = $setupHash
    notes         = "Async I/O, SolidWorks multi-version & .x_t export, Simple/Advanced Step 3 UI + Quick Demo, Auto-SIMP"
}
$ManifestObj | ConvertTo-Json | Set-Content -Path $ManifestPath -Encoding UTF8

$setupSizeMB = [Math]::Round((Get-Item $SetupExe).Length / 1MB, 1)
$zipSizeMB   = [Math]::Round((Get-Item $ZipFile).Length / 1MB, 1)

Write-Host "`n============================================================" -ForegroundColor Green
Write-Host "  MechKit v$AppVersion Packaging Complete!" -ForegroundColor Green
Write-Host "  Installer : $SetupExe ($setupSizeMB MB)" -ForegroundColor Green
Write-Host "  Portable  : $ZipFile ($zipSizeMB MB)" -ForegroundColor Green
Write-Host "  Manifest  : $ManifestPath (SHA256: $setupHash)" -ForegroundColor Green
Write-Host "============================================================" -ForegroundColor Green

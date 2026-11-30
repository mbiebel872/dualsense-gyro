[CmdletBinding()]
param([switch]$Plan)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version 3.0

$pythonVersion = '3.14.10'
$pythonUrl = "https://www.python.org/ftp/python/$pythonVersion/python-$pythonVersion-embed-amd64.zip"
$pythonHash = '90905E64A840557D8C1BC4F5B74DB3D7EE85E3FFB217611CAC1C7813ACEA4159'
$vjoyUrl = 'https://github.com/BrunnerInnovation/vJoy/releases/download/v2.2.2.0/vJoySetup_v2.2.2.0_Win10_Win11.exe'
$vjoySize = 5302312

function Find-VJoyDll {
    $paths = @(foreach ($folder in @($env:ProgramW6432, $env:ProgramFiles, ${env:ProgramFiles(x86)})) {
        if ($folder) { Join-Path $folder 'vJoy\x64\vJoyInterface.dll' }
    })
    $registryPaths = @(
        'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall\*',
        'HKLM:\SOFTWARE\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall\*'
    )
    $paths += @(Get-ItemProperty -Path $registryPaths -Name DllX64Location -ErrorAction SilentlyContinue |
        Where-Object DllX64Location |
        ForEach-Object { Join-Path $_.DllX64Location 'vJoyInterface.dll' })
    $paths | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
}

function Get-VJoyLayout {
    param([string]$Dll)
    $json = & $python $utility --check-vjoy --unified --vjoy-dll $Dll
    if ($LASTEXITCODE -ne 0) {
        throw 'Could not read the vJoy driver. If you just installed it, restart Windows and run setup again.'
    }
    # Windows PowerShell 5.1 can emit a decoded JSON array as one pipeline item.
    $devices = ConvertFrom-Json -InputObject ($json -join "`n")
    foreach ($device in $devices) { $device }
}

function Get-SetupFile {
    param([uri]$Url, [string]$Destination)
    Write-Host "Downloading $($Url.Segments[-1])..."
    Invoke-WebRequest -Uri $Url -OutFile $Destination -UseBasicParsing -TimeoutSec 180
}

if ($Plan) {
    Write-Output @(
        "Private x64 Python runtime: $pythonVersion"
        "Signed vJoy setup: $vjoyUrl"
        'vJoy profile: 8 axes, 14 buttons, 1 continuous POV'
        'Install location: %LOCALAPPDATA%\DualSenseGyro'
        'App: DualSense Gyro with Start, Stop, and live stats'
    )
    return
}

$arch = if ($env:PROCESSOR_ARCHITEW6432) { $env:PROCESSOR_ARCHITEW6432 } else { $env:PROCESSOR_ARCHITECTURE }
if ($arch -ne 'AMD64' -or [Environment]::OSVersion.Version.Major -lt 10) {
    throw 'DualSense Gyro setup requires x64 Windows 10 or 11.'
}

$utility = Join-Path $PSScriptRoot 'DualSenseGyro.py'
$appSource = Join-Path $PSScriptRoot 'DualSenseGyroApp.cs'
if (!(Test-Path -LiteralPath $utility -PathType Leaf) -or !(Test-Path -LiteralPath $appSource -PathType Leaf)) {
    throw 'Extract all setup files before running Install.cmd.'
}

$app = [IO.Path]::GetFullPath((Join-Path $env:LOCALAPPDATA 'DualSenseGyro'))
$runtime = Join-Path $app "python-$pythonVersion"
$installedPython = Join-Path $runtime 'python.exe'
$freshDriverMarker = Join-Path $app 'finish-vjoy-setup'
$appRoot = $app.TrimEnd('\') + '\'
$stage = Join-Path $app ('DualSenseGyro-setup-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $app -Force | Out-Null
New-Item -ItemType Directory -Path $stage | Out-Null

try {
    $compiler = Join-Path $env:windir 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
    if (!(Test-Path -LiteralPath $compiler -PathType Leaf)) { throw 'The Windows .NET Framework compiler was not found.' }
    $stagedApp = Join-Path $stage 'DualSenseGyro.exe'
    & $compiler /nologo /target:winexe /optimize+ /reference:System.Windows.Forms.dll,System.Drawing.dll "/out:$stagedApp" $appSource
    if ($LASTEXITCODE -ne 0) { throw 'Could not build the DualSense Gyro desktop app.' }

    # Windows PowerShell 5.1 can inherit TLS defaults from older .NET settings.
    if ($PSVersionTable.PSVersion.Major -lt 6) {
        [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
    }

    $python = $installedPython
    $installRuntime = !(Test-Path -LiteralPath $python -PathType Leaf)
    if ($installRuntime) {
        $archive = Join-Path $stage 'python.zip'
        Get-SetupFile $pythonUrl $archive
        if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne $pythonHash) {
            throw 'The Python archive checksum did not match the official release.'
        }
        $stagedRuntime = Join-Path $stage 'python'
        Expand-Archive -LiteralPath $archive -DestinationPath $stagedRuntime
        $python = Join-Path $stagedRuntime 'python.exe'
    }
    & $python $utility --self-test
    if ($LASTEXITCODE -ne 0) { throw 'The DualSense Gyro self-test failed.' }
    if ($installRuntime) {
        # Both paths are fixed children of directories created by this run.
        $sourcePath = [IO.Path]::GetFullPath($stagedRuntime)
        $targetPath = [IO.Path]::GetFullPath($runtime)
        if (!$sourcePath.StartsWith($stage + '\', [StringComparison]::OrdinalIgnoreCase) -or
            !$targetPath.StartsWith($appRoot, [StringComparison]::OrdinalIgnoreCase)) {
            throw 'Could not verify the Python runtime installation paths.'
        }
        if (!(Test-Path -LiteralPath $targetPath)) {
            [IO.Directory]::Move($sourcePath, $targetPath)
        }
        if (!(Test-Path -LiteralPath $installedPython -PathType Leaf)) {
            throw "The runtime directory already exists without python.exe. Rename $runtime and run setup again."
        }
        $python = $installedPython
    }

    $dll = Find-VJoyDll
    if (!$dll) {
        $installer = Join-Path $stage 'vJoySetup.exe'
        Get-SetupFile $vjoyUrl $installer
        if ((Get-Item -LiteralPath $installer).Length -ne $vjoySize -or
            (Get-AuthenticodeSignature -LiteralPath $installer).Status -ne 'Valid') {
            throw 'Windows could not verify the signature of the vJoy installer.'
        }
        Write-Host 'Follow the vJoy setup prompts. Keep the vJoy configuration utility selected.'
        $setup = Start-Process -FilePath $installer -ArgumentList @('/NORESTART', '/RESTARTEXITCODE=3010', '/COMPONENTS=Apps,Apps\vJoyConf') -Wait -PassThru
        if ($setup.ExitCode -in (0, 3010)) { New-Item -ItemType File -Path $freshDriverMarker -Force | Out-Null }
        if ($setup.ExitCode -eq 3010) { throw 'Restart Windows to finish installing vJoy, then run setup again.' }
        if ($setup.ExitCode -ne 0) { throw "vJoy setup exited with code $($setup.ExitCode)." }
        $dll = Find-VJoyDll
        if (!$dll) { throw 'Setup could not find the installed x64 vJoy interface DLL.' }
    }

    $layout = @(Get-VJoyLayout -Dll $dll)
    $compatible = @($layout | Where-Object ready)
    $device = $compatible | Where-Object { $_.status -eq 1 } | Select-Object -First 1
    if (!$device) {
        if ($compatible.Count) { throw 'A compatible vJoy device is in use. Close the app feeding it, then run setup again.' }
        $device = $layout | Where-Object { $_.status -eq 3 } | Select-Object -First 1
        $deviceArgs = @()
        if (Test-Path -LiteralPath $freshDriverMarker -PathType Leaf) {
            # vJoy creates a default device on a clean install. Configure that device in place.
            $cleanDefault = $layout | Where-Object { $_.device -eq 1 -and $_.status -eq 1 } | Select-Object -First 1
            if ($cleanDefault) {
                $device = $cleanDefault
                $deviceArgs = @('-f')
            }
        }
        if (!$device) { throw 'The existing vJoy profiles fill all device slots. Free a slot in Configure vJoy and rerun setup.' }
        $config = Join-Path (Split-Path -Parent $dll) 'vJoyConfig.exe'
        if (!(Test-Path -LiteralPath $config -PathType Leaf)) { throw 'Install the vJoy Configuration application from the vJoy setup and run this installer again.' }
        $deviceId = $device.device
        $deviceArgs = @("$deviceId") + $deviceArgs + @('-a','x','y','z','rx','ry','rz','sl0','sl1','-b','14','-p','1')
        Write-Host "Configuring vJoy device $deviceId for unified controls..."
        $result = Start-Process -FilePath $config -ArgumentList $deviceArgs -Verb RunAs -WindowStyle Hidden -Wait -PassThru
        if ($result.ExitCode -ne 0) { throw "vJoy configuration exited with code $($result.ExitCode)." }
        $device = Get-VJoyLayout -Dll $dll | Where-Object { $_.device -eq $deviceId -and $_.ready -and $_.status -eq 1 } | Select-Object -First 1
        if (!$device) { throw 'The configured vJoy device is unavailable. Restart Windows and run setup again.' }
    }

    if (Test-Path -LiteralPath $freshDriverMarker -PathType Leaf) { Remove-Item -LiteralPath $freshDriverMarker }
    $installedUtility = Join-Path $app 'DualSenseGyro.py'
    Copy-Item -LiteralPath $utility -Destination $installedUtility -Force
    $installedApp = Join-Path $app 'DualSenseGyro.exe'
    Copy-Item -LiteralPath $stagedApp -Destination $installedApp -Force
    [IO.File]::WriteAllLines((Join-Path $app 'device.txt'), @("python-$pythonVersion", [string]$device.device, $dll))

    $programs = [Environment]::GetFolderPath('Programs')
    $shell = New-Object -ComObject WScript.Shell
    $shortcut = $shell.CreateShortcut((Join-Path $programs 'DualSense Gyro.lnk'))
    $shortcut.TargetPath = $installedApp
    $shortcut.WorkingDirectory = $app
    $shortcut.Save()
    Write-Host "Setup complete. Plug in your DualSense by USB and open DualSense Gyro from Start. It uses vJoy device $($device.device)."
}
finally {
    $cleanupPath = [IO.Path]::GetFullPath($stage)
    if ($cleanupPath.StartsWith($appRoot, [StringComparison]::OrdinalIgnoreCase) -and
        [IO.Path]::GetFileName($cleanupPath) -match '^DualSenseGyro-setup-[0-9a-f]{32}$') {
        Remove-Item -LiteralPath $cleanupPath -Recurse -Force -ErrorAction SilentlyContinue
    }
}

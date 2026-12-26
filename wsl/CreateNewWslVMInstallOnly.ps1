[CmdletBinding(SupportsShouldProcess = $true)]
param(
	[Parameter(Mandatory = $true)]
	[string] $Distro = "Ubuntu-22.04",
	[string] $NamePrefix,
	[switch] $SkipGpuSoftware
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

function Get-InstalledDistros {
	$distros = & wsl.exe --list --quiet 2>$null
	if ($LASTEXITCODE -ne 0) {
		throw "Failed to query installed WSL distros. Ensure WSL is installed and available."
	}

	return $distros |
		ForEach-Object { $_.Trim() } |
		Where-Object { $_ -ne "" }
}

function Get-UniqueDistroName {
	param(
		[Parameter(Mandatory = $true)]
		[string] $BaseName,
		[Parameter(Mandatory = $true)]
		[string[]] $ExistingNames
	)

	if ($ExistingNames -notcontains $BaseName) {
		return $BaseName
	}

	$index = 1
	while ($true) {
		$candidate = "{0}-{1:00}" -f $BaseName, $index
		if ($ExistingNames -notcontains $candidate) {
			return $candidate
		}
		$index++
	}
}

function Test-InstallNameSupport {
	$installHelp = & wsl.exe --install --help 2>$null
	if ($LASTEXITCODE -ne 0) {
		return $false
	}

	return $installHelp -match "--name"
}

function Get-HostRtxStatus {
	try {
		$videoControllers = @(Get-CimInstance -ClassName Win32_VideoController -ErrorAction Stop)
	}
	catch {
		return [pscustomobject]@{
			Detected = $false
			Name = "Unknown"
			DriverVersion = $null
			Error = $_.Exception.Message
		}
	}

	$rtxController = $videoControllers |
		Where-Object {
			$_.Name -match "NVIDIA" -and
			($_.Name -match "RTX" -or $_.Name -match "GeForce RTX" -or $_.Name -match "Quadro RTX")
		} |
		Select-Object -First 1

	if ($null -eq $rtxController) {
		return [pscustomobject]@{
			Detected = $false
			Name = "No NVIDIA RTX adapter detected"
			DriverVersion = $null
			Error = $null
		}
	}

	return [pscustomobject]@{
		Detected = -not [string]::IsNullOrWhiteSpace([string] $rtxController.DriverVersion)
		Name = [string] $rtxController.Name
		DriverVersion = [string] $rtxController.DriverVersion
		Error = $null
	}
}

function Install-GpuSoftware {
	param(
		[Parameter(Mandatory = $true)]
		[string] $TargetName
	)

	$guestScript = @'
set -e

if ! command -v apt-get >/dev/null 2>&1; then
    echo "GPU software setup requires an apt-based WSL distribution."
    exit 2
fi

if ! command -v nvidia-smi >/dev/null 2>&1; then
    echo "nvidia-smi is not available in WSL. Verify that the Windows NVIDIA driver supports WSL and that the distro has WSL 2 enabled."
    exit 3
fi

apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y nvidia-cuda-toolkit mesa-utils

if ! command -v nvcc >/dev/null 2>&1; then
    echo "CUDA toolkit installed, but nvcc was not found."
    exit 4
fi


nvidia-smi
'@

	Write-Host "Installing NVIDIA CUDA toolkit in WSL distro '$TargetName'..."
	$guestScript = $guestScript -replace "`r", ""
	$guestScriptBytes = [System.Text.Encoding]::UTF8.GetBytes($guestScript)
	$guestScriptBase64 = [Convert]::ToBase64String($guestScriptBytes)
	& wsl.exe -d $TargetName -u root -- bash -lc "printf '%s' '$guestScriptBase64' | base64 --decode | bash -s --"
	if ($LASTEXITCODE -ne 0) {
		throw "GPU software installation failed for WSL distro '$TargetName'."
	}

	Write-Host "!!!Set GALLIUM_DRIVER to d3d12 in .bashrc"
	Write-Host "export GALLIUM_DRIVER=d3d12"
}

if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
	throw "wsl.exe not found. Run this script on Windows with WSL installed."
}

$existingDistros = @(Get-InstalledDistros)

if ([string]::IsNullOrWhiteSpace($NamePrefix)) {
	$NamePrefix = "$Distro-vm"
}

$targetName = Get-UniqueDistroName -BaseName $NamePrefix -ExistingNames $existingDistros
#$hasNameSupport = Test-InstallNameSupport
$hasNameSupport = $True

$hostRtx = Get-HostRtxStatus
if ($hostRtx.Error) {
	Write-Warning "Could not query host video adapters: $($hostRtx.Error)"
}
elseif (-not $hostRtx.Detected) {
	Write-Host "No NVIDIA RTX adapter with a Windows driver was detected. GPU software will not be installed."
}
else {
	Write-Host "Detected NVIDIA RTX host adapter: $($hostRtx.Name) (driver $($hostRtx.DriverVersion))."
}

if ($hasNameSupport) {
	if ($PSCmdlet.ShouldProcess($targetName, "Install distro '$Distro' using wsl --install --name")) {
		Write-Host "Installing '$Distro' as '$targetName'..."
		& wsl.exe --install --distribution $Distro --name $targetName
		if ($LASTEXITCODE -ne 0) {
			throw "Install failed for distro '$Distro' as '$targetName'."
		}

		$updatedDistros = @(Get-InstalledDistros)
		if ($updatedDistros -notcontains $targetName) {
			throw "Install completed but '$targetName' was not found in installed distros."
		}

		Write-Host "Created WSL VM '$targetName' from distro '$Distro' using install-only flow."
		if ($hostRtx.Detected -and -not $SkipGpuSoftware) {
			if ($PSCmdlet.ShouldProcess($targetName, "Install NVIDIA CUDA toolkit")) {
				Install-GpuSoftware -TargetName $targetName
			}
		}
		Write-Host "Start it with: wsl -d $targetName"
	}
}
else {
	if ($existingDistros -contains $Distro) {
		throw "This WSL version does not support '--name' on install and distro '$Distro' is already installed."
	}

	if ($PSCmdlet.ShouldProcess($Distro, "Install distro using wsl --install")) {
		Write-Host "Installing '$Distro' with wsl --install..."
		& wsl.exe --install --distribution $Distro
		if ($LASTEXITCODE -ne 0) {
			throw "Install failed for distro '$Distro'."
		}

		$updatedDistros = @(Get-InstalledDistros)
		if ($updatedDistros -notcontains $Distro) {
			throw "Install completed but '$Distro' was not found in installed distros."
		}

		Write-Warning "Install succeeded, but this WSL version cannot set a custom name during install."
		Write-Host "Created WSL VM '$Distro' from distro '$Distro' using install-only flow."
		if ($hostRtx.Detected -and -not $SkipGpuSoftware) {
			if ($PSCmdlet.ShouldProcess($Distro, "Install NVIDIA CUDA toolkit")) {
				Install-GpuSoftware -TargetName $Distro
			}
		}
		Write-Host "Start it with: wsl -d $Distro"
	}
}

[CmdletBinding(SupportsShouldProcess = $true)]
param(
	[Parameter(Mandatory = $true, Position = 0)]
	[Alias("Distro")]
	[string] $DistributionName,
	[Parameter(Position = 1)]
	[Alias("Path")]
	[string] $ScriptPath = (Join-Path $PSScriptRoot "..\provisioning\hello-world.sh"),
	[Alias("User")]
	[string] $UserName = "root",
	[string[]] $ScriptArguments = @()
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
	throw "wsl.exe not found. Run this script on Windows with WSL installed."
}

if (-not (Test-Path -LiteralPath $ScriptPath -PathType Leaf)) {
	throw "Bash script '$ScriptPath' does not exist or is not a file."
}

$resolvedScriptPath = (Resolve-Path -LiteralPath $ScriptPath).ProviderPath
$installedDistros = @(
	& wsl.exe --list --quiet 2>$null |
		ForEach-Object { ($_ -replace "`0", "").Trim() } |
		Where-Object { $_ -ne "" }
)

if ($LASTEXITCODE -ne 0) {
	throw "Failed to query installed WSL distributions."
}

if ($installedDistros -notcontains $DistributionName) {
	throw "WSL distribution '$DistributionName' is not installed."
}

$wslScriptPath = (
	& wsl.exe --distribution $DistributionName --exec wslpath -u $resolvedScriptPath
) -join [Environment]::NewLine

if ($LASTEXITCODE -ne 0) {
	throw "Failed to convert host path '$resolvedScriptPath' to a path in WSL distribution '$DistributionName'."
}

$wslScriptPath = ($wslScriptPath -replace "`0", "").Trim()
if ([string]::IsNullOrWhiteSpace($wslScriptPath)) {
	throw "WSL path conversion returned an empty path for '$resolvedScriptPath'."
}

if ($PSCmdlet.ShouldProcess(
	"${DistributionName}:$wslScriptPath",
	"Execute Bash script as WSL user '$UserName'"
)) {
	Write-Host "Running '$resolvedScriptPath' as '$UserName' in WSL distribution '$DistributionName'..."

	$guestScript = Get-Content -LiteralPath $resolvedScriptPath -Raw
	$guestScript = $guestScript -replace "`r", ""
	$guestScriptBytes = [System.Text.Encoding]::UTF8.GetBytes($guestScript)
	$guestScriptBase64 = [Convert]::ToBase64String($guestScriptBytes)
	$guestCommand = "printf '%s' '$guestScriptBase64' | base64 --decode | bash -s -- `"`$@`""
	& wsl.exe -d $DistributionName -u $UserName -- bash -lc $guestCommand _ @ScriptArguments

	$scriptExitCode = $LASTEXITCODE

	if ($scriptExitCode -ne 0) {
		throw "Bash script '$resolvedScriptPath' failed as WSL user '$UserName' in distribution '$DistributionName' with exit code $scriptExitCode."
	}
}

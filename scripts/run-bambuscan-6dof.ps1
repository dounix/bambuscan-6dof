[CmdletBinding()]
param(
    [switch]$Launch,
    [switch]$Attach,
    [switch]$Unload,
    [switch]$SelfTest,
    [switch]$Status,
    [string]$Exe = '',
    [string]$Target = 'Bambu Scan.exe'
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$loader = Join-Path $root 'build\bambuscan_6dof.exe'
$dll = Join-Path $root 'build\bambuscan_6dof.dll'

if (-not (Test-Path -LiteralPath $loader)) {
    throw "Loader not found at $loader. Run .\scripts\build.ps1 first."
}

$exeArgs = @()
if ($Exe -ne '') {
    $exeArgs = @('--exe', $Exe)
}

if ($Status) {
    & $loader --status $Target --dll $dll
} elseif ($Unload) {
    & $loader --unload $Target --dll $dll
} elseif ($SelfTest) {
    & $loader --selftest $Target
} elseif ($Attach) {
    & $loader --attach $Target --dll $dll
} elseif ($Launch) {
    & $loader --launch @exeArgs --dll $dll
} else {
    & $loader --auto $Target @exeArgs --dll $dll
}
exit $LASTEXITCODE

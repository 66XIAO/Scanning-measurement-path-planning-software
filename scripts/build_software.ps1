param(
    [switch]$CheckOnly,
    [switch]$InstallTools,
    [switch]$Console,
    [string]$Version = 'dev'
)

$ErrorActionPreference = 'Stop'
$ProjectRoot = Split-Path -Parent $PSScriptRoot
$LocalConfig = Join-Path $ProjectRoot 'config\local_environment.ps1'
if (Test-Path -LiteralPath $LocalConfig) { . $LocalConfig }
$BuildScript = Join-Path $PSScriptRoot 'build_software.py'
$BuildArguments = @($BuildScript, '--version', $Version)
if ($CheckOnly) { $BuildArguments += '--check' }
if ($InstallTools) { $BuildArguments += '--install-tools' }
if ($Console) { $BuildArguments += '--console' }

Set-Location -LiteralPath $ProjectRoot
if ($env:SCANNING_APP_PYTHON_EXE) {
    $PythonPath = (Resolve-Path -LiteralPath $env:SCANNING_APP_PYTHON_EXE).Path
    $PythonPrefix = Split-Path -Parent $PythonPath
    $env:PATH = "$PythonPrefix;$(Join-Path $PythonPrefix 'Library\bin');$(Join-Path $PythonPrefix 'Scripts');$env:PATH"
    $env:CONDA_PREFIX = $PythonPrefix
    & $PythonPath @BuildArguments
} else {
    $CondaCommand = Get-Command conda -ErrorAction SilentlyContinue
    if (-not $CondaCommand) {
        throw 'Configure config/local_environment.ps1 or activate a Conda environment first.'
    }
    $CondaEnvironment = if ($env:SCANNING_APP_CONDA_ENV) { $env:SCANNING_APP_CONDA_ENV } else { 'base' }
    & $CondaCommand.Source run --no-capture-output -n $CondaEnvironment python @BuildArguments
}
exit $LASTEXITCODE

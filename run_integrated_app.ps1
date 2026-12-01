param(
    [switch]$CheckOnly,
    [string]$ValidateModel,
    [int]$GridU = 5,
    [int]$GridV = 7
)

$ErrorActionPreference = 'Stop'
$Bootstrap = Join-Path $PSScriptRoot 'app_bootstrap.py'
$LocalConfig = Join-Path $PSScriptRoot 'config\local_environment.ps1'
if (Test-Path -LiteralPath $LocalConfig) {
    . $LocalConfig
}
if (-not (Test-Path -LiteralPath $Bootstrap)) {
    throw "Application bootstrap not found: $Bootstrap"
}

if ($CheckOnly -and $ValidateModel) {
    throw 'CheckOnly and ValidateModel cannot be used together.'
}
if ($env:SCANNING_APP_PYTHON_EXE) {
    $PythonPath = $env:SCANNING_APP_PYTHON_EXE
    if (-not (Test-Path -LiteralPath $PythonPath -PathType Leaf)) {
        throw "Configured Python interpreter not found: $PythonPath"
    }
    $PythonPath = (Resolve-Path -LiteralPath $PythonPath).Path
    $PythonPrefix = Split-Path -Parent $PythonPath
    $env:PATH = "$PythonPrefix;$(Join-Path $PythonPrefix 'Library\bin');$(Join-Path $PythonPrefix 'Scripts');$env:PATH"
    $env:CONDA_PREFIX = $PythonPrefix
    $RuntimeCommand = $PythonPath
    $BaseArguments = @('-X', 'faulthandler', $Bootstrap)
    Write-Host "Using Python interpreter: $PythonPath"
} else {
    $CondaEnvironment = if ($env:SCANNING_APP_CONDA_ENV) {
        $env:SCANNING_APP_CONDA_ENV
    } else { 'base' }
    $CondaCommand = Get-Command conda -ErrorAction SilentlyContinue
    if (-not $CondaCommand) {
        throw 'Conda was not found on PATH. Configure SCANNING_APP_PYTHON_EXE or activate Conda.'
    }
    $RuntimeCommand = $CondaCommand.Source
    $BaseArguments = @('run', '--no-capture-output', '-n', $CondaEnvironment,
                       'python', '-X', 'faulthandler', $Bootstrap)
    Write-Host "Using Conda environment: $CondaEnvironment"
}
$LaunchArguments = $BaseArguments
if ($CheckOnly) {
    $LaunchArguments += '--check'
} elseif ($ValidateModel) {
    $LaunchArguments += @('--check-model', $ValidateModel, '--u', $GridU, '--v', $GridV)
}

$PreflightMarker = $null
try {
    if (-not $CheckOnly) {
        # Preflight shares the application process. Keep retries limited to that phase.
        $PreflightMarker = [System.IO.Path]::GetTempFileName()
        $LaunchArguments += @('--preflight-marker', $PreflightMarker)
    }

    & $RuntimeCommand @LaunchArguments
    $AppExitCode = $LASTEXITCODE
    if ($AppExitCode -eq -1 -and
            ($CheckOnly -or (Get-Item -LiteralPath $PreflightMarker).Length -eq 0)) {
        Write-Warning 'Native CAD/GUI dependency preflight exited unexpectedly; retrying once.'
        & $RuntimeCommand @LaunchArguments
        $AppExitCode = $LASTEXITCODE
    }
    if ($AppExitCode -ne 0) {
        if ($CheckOnly -or (Get-Item -LiteralPath $PreflightMarker).Length -eq 0) {
            throw "Application environment preflight failed with exit code $AppExitCode."
        }
        throw "Application start/runtime failed with exit code $AppExitCode."
    }
} finally {
    if ($PreflightMarker) {
        Remove-Item -LiteralPath $PreflightMarker -ErrorAction SilentlyContinue
    }
}

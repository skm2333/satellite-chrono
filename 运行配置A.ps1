param([switch]$TestOnly)
$ErrorActionPreference='Stop'
$prefix=Join-Path $PSScriptRoot '.conda'
$python=Join-Path $prefix 'python.exe'
if (!(Test-Path -LiteralPath $python)) {throw 'Missing .conda. See README.md for the installation command.'}
$oldPath=$env:PATH
$oldPrefix=$env:CONDA_PREFIX
Push-Location -LiteralPath $PSScriptRoot
try {
    $env:CONDA_PREFIX=$prefix
    $env:PATH="$prefix;$prefix\Library\mingw-w64\bin;$prefix\Library\usr\bin;$prefix\Library\bin;$prefix\Scripts;$oldPath"
    & $python -B -E -s -X utf8 -m unittest discover -s tests/config_a -v
    if ($LASTEXITCODE -ne 0) {throw 'Unit tests failed'}
    if (!$TestOnly) {
        & $python -B -E -s -X utf8 -m config_a.phase1
        if ($LASTEXITCODE -ne 0) {throw 'Phase 1 verification failed'}
    }
}
finally {
    Pop-Location
    $env:PATH=$oldPath
    $env:CONDA_PREFIX=$oldPrefix
}

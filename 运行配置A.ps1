param(
    [ValidateSet(1,2,3)][int]$Phase=3,
    [switch]$TestOnly,
    [switch]$RefreshReference
)
if ($RefreshReference -and ($TestOnly -or $Phase -eq 1)) {throw 'Use -RefreshReference with phase 2 or 3.'}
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
        & $python -B -E -s -X utf8 -m "config_a.phase$Phase"
        if ($LASTEXITCODE -ne 0) {throw "Phase $Phase calculation failed"}
        if ($Phase -ge 2) {
            $exporter = if ($Phase -eq 2) {'tools/reference_a2.py'} else {'tools/reference_capture.py'}
            $comparator = if ($Phase -eq 2) {'config_a.compare'} else {'config_a.compare_capture'}
            if ($RefreshReference) {
                $ref=Join-Path $PSScriptRoot '..\satellite-collision-simulator\.venv\Scripts\python.exe'
                if (!(Test-Path -LiteralPath $ref)) {throw 'Reference interpreter missing.'}
                $chronoPath=$env:PATH
                $env:PATH=$oldPath
                $env:CONDA_PREFIX=$oldPrefix
                & $ref -B -E -s -X utf8 $exporter
                if ($LASTEXITCODE -ne 0) {throw 'Reference calculation failed'}
                $env:PATH=$chronoPath
                $env:CONDA_PREFIX=$prefix
            }
            & $python -B -E -s -X utf8 -m $comparator
            if ($LASTEXITCODE -ne 0) {throw "Phase $Phase verification failed"}
        }
    }
}
finally {
    Pop-Location
    $env:PATH=$oldPath
    $env:CONDA_PREFIX=$oldPrefix
}

param(
    [ValidateSet(1,2,3,4,5,6)][int]$Phase=6,
    [switch]$TestOnly,
    [switch]$RefreshReference
)
if ($RefreshReference -and ($TestOnly -or $Phase -eq 1 -or $Phase -eq 6)) {throw 'Use -RefreshReference with phase 2 to 5.'}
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
        if ($Phase -ge 2 -and $Phase -le 5) {
            $exporters = @{2=@('a2'); 3=@('capture'); 4=@('spatial'); 5=@('limits','probes')}
            $comparator = @{2='config_a.compare'; 3='config_a.compare_capture'; 4='config_a.compare_spatial'; 5='config_a.compare_limits'}[$Phase]
            if ($RefreshReference) {
                $ref=Join-Path $PSScriptRoot '..\satellite-collision-simulator\.venv\Scripts\python.exe'
                if (!(Test-Path -LiteralPath $ref)) {throw 'Reference interpreter missing.'}
                $chronoPath=$env:PATH
                $env:PATH=$oldPath
                $env:CONDA_PREFIX=$oldPrefix
                foreach ($name in $exporters[$Phase]) {
                    & $ref -B -E -s -X utf8 "tools/reference_$name.py"
                    if ($LASTEXITCODE -ne 0) {throw "Reference calculation failed for $name"}
                }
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

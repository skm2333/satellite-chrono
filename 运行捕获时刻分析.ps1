$ErrorActionPreference = 'Stop'
$prefix = Join-Path $PSScriptRoot '.conda'
$engine = Join-Path $prefix 'python.exe'
$reference = Join-Path $PSScriptRoot '..\satellite-collision-simulator\.venv\Scripts\python.exe'
foreach ($program in @($engine,$reference)) {
    if (!(Test-Path -LiteralPath $program)) { throw "Missing interpreter $program" }
}
$originalPath = $env:PATH
$originalPrefix = $env:CONDA_PREFIX
try {
    $env:CONDA_PREFIX = $prefix
    $env:PATH = "$prefix;$prefix\Library\mingw-w64\bin;$prefix\Library\usr\bin;$prefix\Library\bin;$prefix\Scripts;$originalPath"
    & $engine -B -E -s -X utf8 (Join-Path $PSScriptRoot 'timing_chrono.py')
    if ($LASTEXITCODE -ne 0) { throw 'Chrono timing experiment failed.' }
}
finally {
    $env:PATH = $originalPath
    $env:CONDA_PREFIX = $originalPrefix
}
& $reference -B -E -s -X utf8 (Join-Path $PSScriptRoot 'timing_reference.py')
if ($LASTEXITCODE -ne 0) { throw 'Reference experiment failed.' }
& $reference -B -E -s -X utf8 (Join-Path $PSScriptRoot 'timing_report.py')
if ($LASTEXITCODE -ne 0) { throw 'Timing checks failed.' }

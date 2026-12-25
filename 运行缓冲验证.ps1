$ErrorActionPreference = 'Stop'
$prefix = Join-Path $PSScriptRoot '.conda'
$python = Join-Path $prefix 'python.exe'
if (!(Test-Path -LiteralPath $python)) {
    throw 'Missing local environment. Run conda create --prefix .\.conda --file .\conda-win-64.lock first.'
}
$originalPath = $env:PATH
$originalPrefix = $env:CONDA_PREFIX
try {
    $env:CONDA_PREFIX = $prefix
    $env:PATH = "$prefix;$prefix\Library\mingw-w64\bin;$prefix\Library\usr\bin;$prefix\Library\bin;$prefix\Scripts;$originalPath"
    & $python -E -s -X utf8 (Join-Path $PSScriptRoot 'buffer_verify.py')
    if ($LASTEXITCODE -ne 0) { throw "Buffer checks failed. Python exit code: $LASTEXITCODE" }
}
finally {
    $env:PATH = $originalPath
    $env:CONDA_PREFIX = $originalPrefix
}

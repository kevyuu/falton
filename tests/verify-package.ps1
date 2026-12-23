# Run from the repository root after CPack.
$ErrorActionPreference = 'Stop'
$archive = Get-Item -LiteralPath 'build/dist/Falton-Windows-x64.zip'
$destination = Join-Path $archive.DirectoryName ('check-' + [guid]::NewGuid())
Expand-Archive -LiteralPath $archive.FullName -DestinationPath $destination
$root = Join-Path $destination $archive.BaseName

foreach ($file in 'Phyvis.exe', 'msvcp140.dll', 'vcruntime140.dll', 'vcruntime140_1.dll',
                  'LICENSE', 'THIRD_PARTY.md', 'START-HERE.txt', 'demo/SliderCrank.pvs') {
    $item = Get-Item -LiteralPath (Join-Path $root $file)
    if ($item.Length -eq 0) { throw "Empty package file: $file" }
}

foreach ($scene in Get-ChildItem -Path 'demo/*.pvs') {
    $copy = Join-Path $root "demo/$($scene.Name)"
    if ((Get-FileHash -LiteralPath $copy).Hash -ne (Get-FileHash -LiteralPath $scene.FullName).Hash) {
        throw "Packaged scene differs from original: $($scene.Name)"
    }
}

Write-Host "Verified $($archive.Name) in $root"

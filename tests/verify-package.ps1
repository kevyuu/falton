# Run from the repository root after CPack.
$ErrorActionPreference = 'Stop'
$archive = Get-Item -LiteralPath 'build/dist/Falton-Windows-x64.zip'
$destination = Join-Path $archive.DirectoryName ('check-' + [guid]::NewGuid())
Expand-Archive -LiteralPath $archive.FullName -DestinationPath $destination
$root = Join-Path $destination $archive.BaseName

foreach ($file in 'Phyvis.exe', 'msvcp140.dll', 'vcruntime140.dll', 'vcruntime140_1.dll',
                  'LICENSE', 'THIRD_PARTY.md', 'START-HERE.txt', 'demo/BoxStack.pvs') {
    $item = Get-Item -LiteralPath (Join-Path $root $file)
    if ($item.Length -eq 0) { throw "Empty package file: $file" }
}

$starters = 'Dominos.pvs', 'TheoJansen.pvs', 'SliderCrank.pvs'
$exe = [IO.File]::ReadAllBytes((Join-Path $root 'Phyvis.exe'))
$binary = [Text.Encoding]::ASCII.GetString($exe).Replace("`r`n", "`n")
foreach ($scene in Get-ChildItem -Path 'demo/*.pvs') {
    $copy = Join-Path $root "demo/$($scene.Name)"
    if ($scene.Name -in $starters) {
        if (Test-Path -LiteralPath $copy) { throw "Duplicate starter file: $($scene.Name)" }
        $data = [IO.File]::ReadAllText($scene.FullName).Replace("`r`n", "`n")
        if (!$data -or !$binary.Contains($data)) { throw "Missing embedded starter: $($scene.Name)" }
        continue
    }
    if ((Get-FileHash -LiteralPath $copy).Hash -ne (Get-FileHash -LiteralPath $scene.FullName).Hash) {
        throw "Packaged scene differs from original: $($scene.Name)"
    }
}

Write-Host "Verified $($archive.Name) in $root"

# Stage a local realityos-shadow 0.1.0 directory from binaries already built
# in this clone. This does not publish a release.
$ErrorActionPreference = "Stop"
$root = Resolve-Path (Join-Path $PSScriptRoot "..\..")
$version = "0.1.0"
$windows = Join-Path $root "target\release\realityos-shadow.exe"
$linux = Join-Path $root "artifacts\external\realityos-shadow-linux"
if (-not (Test-Path $windows)) {
    throw "missing $windows. Build it with: cargo build --release -p realityos-verify --bin realityos-shadow"
}
$dist = Join-Path $root "dist\realityos-shadow-$version"
New-Item -ItemType Directory -Force -Path $dist | Out-Null
Copy-Item $windows (Join-Path $dist "realityos-shadow.exe") -Force
Copy-Item (Join-Path $root "LICENSE") (Join-Path $dist "LICENSE") -Force
$linuxPresent = Test-Path $linux
if ($linuxPresent) {
    Copy-Item $linux (Join-Path $dist "realityos-shadow-linux") -Force
}

$install = @"
realityos-shadow $version local package

This directory is a copy of a local build. It is not a published release.

Windows
  .\realityos-shadow.exe version
  .\realityos-shadow.exe inspect RECORDING.mcap --out OUT

Linux musl
  chmod +x realityos-shadow-linux
  ./realityos-shadow-linux version

The Linux file, when present, is the x86_64 musl binary built in this clone.
It is not a glibc package. On a glibc machine, build from this repository:

  cargo build --release -p realityos-verify --bin realityos-shadow
  ./target/release/realityos-shadow version

The tool reads recordings. It does not command a robot or certify a safety function.
The executable license is LICENSE (MIT). Recordings keep their own licenses.
"@
Set-Content -Path (Join-Path $dist "INSTALL.txt") -Value $install -Encoding utf8

$status = @"
public_release: false
version: $version
windows_binary: realityos-shadow.exe
linux_musl_binary: $(if ($linuxPresent) { "realityos-shadow-linux" } else { "absent" })
glibc_binary: absent
"@
Set-Content -Path (Join-Path $dist "RELEASE_STATUS.txt") -Value $status -Encoding utf8

$sums = Get-ChildItem $dist -File | Where-Object { $_.Name -ne "SHA256SUMS.txt" } | Sort-Object Name | ForEach-Object {
    $hash = (Get-FileHash $_.FullName -Algorithm SHA256).Hash.ToLower()
    "{0}  {1}" -f $hash, $_.Name
}
Set-Content -Path (Join-Path $dist "SHA256SUMS.txt") -Value ($sums -join "`n") -Encoding ascii
Write-Output $dist
Get-Content (Join-Path $dist "SHA256SUMS.txt")

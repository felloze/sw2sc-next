# Builds the importer plugin and its installable zip (plugin/sw2sc-next.zip) with all CPU cores.
# The version comes from the VERSION file at the top of the repository.
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
# Keep build-machine paths out of panic locations in the shipped component.
$remap = "--remap-path-prefix=$env:USERPROFILE\.cargo=/cargo --remap-path-prefix=$PSScriptRoot=sw2sc-next"
$env:RUSTFLAGS = if ($env:RUSTFLAGS) { "$env:RUSTFLAGS $remap" } else { $remap }
python stamp_version.py
cargo build -j $env:NUMBER_OF_PROCESSORS --release --target wasm32-unknown-unknown -p sw2sc-plugin
wasm-tools component new target/wasm32-unknown-unknown/release/sw2sc_plugin.wasm -o package/sw2sc-next/sw2sc-next.wasm
if (Test-Path sw2sc-next.zip) { Remove-Item sw2sc-next.zip }
Compress-Archive -Path package/sw2sc-next/plugin.json, package/sw2sc-next/sw2sc-next.wasm -DestinationPath sw2sc-next.zip
$cli = "D:\Program Files\SolidCraft\solidcraft-cli.EXE"
if (-not (Test-Path $cli)) { $cli = "C:\Program Files\SolidCraft\solidcraft-cli.exe" }
if (Test-Path $cli) { & $cli plugin check sw2sc-next.zip }

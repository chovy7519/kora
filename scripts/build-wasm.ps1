param(
    [string]$OutDir = "d:\00-AI\1-工具开发\UDS\src\prototype\kora\pkg"
)
$ErrorActionPreference = "Stop"
$env:PATH = "$env:USERPROFILE\.cargo\bin;$env:PATH"
$env:CARGO_TARGET_DIR = "$env:LOCALAPPDATA\kora-target"

Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    cargo build -p kora-wasm --target wasm32-unknown-unknown --release
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    $wasm = "$env:CARGO_TARGET_DIR\wasm32-unknown-unknown\release\kora_wasm.wasm"
    New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
    wasm-bindgen --target web --out-dir $OutDir $wasm
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    Get-ChildItem $OutDir | Select-Object Name, Length | Format-Table -AutoSize
} finally {
    Pop-Location
}

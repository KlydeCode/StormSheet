# Builds the app, then the installer that embeds it: dist/StormSheet-<version>-setup.exe
$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot -Parent
Push-Location $root
try {
    cargo build --release -p stormsheet
    if ($LASTEXITCODE) { throw "build de l'application échoué" }
    cargo build --release --manifest-path installer/Cargo.toml
    if ($LASTEXITCODE) { throw "build de l'installateur échoué" }
    $v = (Select-String -Path crates/app/Cargo.toml -Pattern '^version = "(.+)"').Matches[0].Groups[1].Value
    New-Item -ItemType Directory -Force dist | Out-Null
    Copy-Item installer/target/release/stormsheet-setup.exe "dist/StormSheet-$v-setup.exe" -Force
    Copy-Item target/release/stormsheet.exe "dist/StormSheet-$v-portable.exe" -Force
    Get-ChildItem dist
} finally { Pop-Location }

$ErrorActionPreference = "Stop"
$SdkRoot = "C:\MSFS 2024 SDK"
$ClangCl = Join-Path $SdkRoot "WASM\llvm\bin\clang-cl.exe"
$WasmLd = Join-Path $SdkRoot "WASM\llvm\bin\wasm-ld.exe"
$Sysroot = Join-Path $SdkRoot "WASM\wasi-sysroot"
$RepoRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$OutDir = Join-Path $RepoRoot "msfs\package\modules"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

function Build-MeridianWasm([string]$Name) {
    $ObjFile = Join-Path $PSScriptRoot "$Name.o"
    $OutWasm = Join-Path $OutDir "$Name.wasm"
    $SourceFile = Join-Path $PSScriptRoot "$Name.cpp"

    & $ClangCl `
        --target=wasm32-wasi `
        "-D_MSFS_WASM" `
        "/clang:--sysroot=$Sysroot" `
        "/clang:-fms-extensions" `
        "/clang:-std=c++17" `
        "/clang:-O2" `
        "/clang:-Wno-deprecated-declarations" `
        "/I$Sysroot\include\c++\v1" `
        "/I$Sysroot\include" `
        "/I$SdkRoot\WASM\include" `
        "/I$SdkRoot\SimConnect SDK\include" `
        /EHs-c- /GR- /c `
        "/Fo$ObjFile" `
        "$SourceFile"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    & $WasmLd `
        "--no-entry" `
        "--export-dynamic" `
        "--allow-undefined" `
        "-L$Sysroot\lib\wasm32-wasi" `
        "$ObjFile" `
        "-lc" "-lc++" "-lc++abi" `
        "-o" "$OutWasm"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Remove-Item -Force -ErrorAction SilentlyContinue $ObjFile
    Write-Host "Built $OutWasm ($((Get-Item $OutWasm).Length) bytes)"
}

Build-MeridianWasm "MeridianATC"
Build-MeridianWasm "MeridianATCRoute"

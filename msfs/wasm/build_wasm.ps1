$ErrorActionPreference = "Stop"
$SdkRoot = "C:\MSFS 2024 SDK"
$ClangCl = Join-Path $SdkRoot "WASM\llvm\bin\clang-cl.exe"
$WasmLd = Join-Path $SdkRoot "WASM\llvm\bin\wasm-ld.exe"
$Sysroot = Join-Path $SdkRoot "WASM\wasi-sysroot"
$WasmVersions = Join-Path $SdkRoot "WASM\WasmVersions\MSFS_WasmVersions.a"
$Builtins = Join-Path $Sysroot "lib\wasm32-wasi\libclang_rt.builtins-wasm32.a"
$RepoRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$OutDir = Join-Path $RepoRoot "msfs\package\modules"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

foreach ($Required in @($ClangCl, $WasmLd, $Sysroot, $WasmVersions, $Builtins)) {
    if (-not (Test-Path -LiteralPath $Required)) {
        throw "MSFS 2024 SDK WASM toolchain file not found: $Required"
    }
}

function Build-MeridianWasm([string]$Name) {
    $ObjFile = Join-Path $PSScriptRoot "$Name.o"
    $OutWasm = Join-Path $OutDir "$Name.wasm"
    $SourceFile = Join-Path $PSScriptRoot "$Name.cpp"

    # Flags follow the MSFS 2024 SDK WASM project defaults:
    # https://docs.flightsimulator.com/msfs2024/flighting/programming-apis/wasm/wasm-building/
    # The module must link MSFS_WasmVersions.a and export its version queries;
    # without them MSFS 2024 loads it as a legacy MSFS 2020 module (and the
    # 2024-only Planned Route imports are unavailable).
    & $ClangCl `
        --target=wasm32-unknown-wasi `
        /nologo /c `
        "/D__wasi__" `
        "/D_STRING_H_CPLUSPLUS_98_CONFORMANCE_" `
        "/D_WCHAR_H_CPLUSPLUS_98_CONFORMANCE_" `
        "/D_LIBCPP_HAS_NO_THREADS" `
        "/D_WINDLL" `
        "/D_MBCS" `
        "/D_MSFS_WASM" `
        /MD /GS- /fp:precise /EHs-c- /GR- `
        "/clang:-std=c++17" `
        "/clang:-O2" `
        "/clang:-fvisibility=hidden" `
        "/clang:-ffunction-sections" `
        "/clang:-fdata-sections" `
        "/clang:-fno-stack-protector" `
        "/clang:-fms-extensions" `
        "/clang:-Wno-deprecated-declarations" `
        "/clang:-Wno-invalid-offsetof" `
        "/clang:--sysroot=$Sysroot" `
        "/I$Sysroot\include\c++\v1" `
        "/I$Sysroot\include" `
        "/I$SdkRoot\WASM\include" `
        "/I$SdkRoot\SimConnect SDK\include" `
        "/Fo$ObjFile" `
        "$SourceFile"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    & $WasmLd `
        "--no-entry" `
        "--allow-undefined" `
        "--export-dynamic" `
        "--export=malloc" "--export=free" `
        "--export=__wasm_call_ctors" "--export-table" `
        "--export=GetSimConnectVersion" `
        "--export=GetExtensionVersion" `
        "--export=GetExtensionVersionBuffer" `
        "--gc-sections" "-O3" `
        "-L$Sysroot\lib\wasm32-wasi" `
        "$ObjFile" `
        "-lc++" "-lc++abi" "-lc" `
        "$Builtins" `
        "$WasmVersions" `
        "-o" "$OutWasm"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    Remove-Item -Force -ErrorAction SilentlyContinue $ObjFile
    Write-Host "Built $OutWasm ($((Get-Item $OutWasm).Length) bytes)"
}

Build-MeridianWasm "MeridianATC"
Build-MeridianWasm "MeridianATCRoute"

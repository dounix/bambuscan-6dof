$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$sdk = 'E:\temp\spacemouse\3DxWareSDK'
$image = 'bambuscan-6dof-build'

if (-not (Test-Path -LiteralPath $sdk)) {
    throw "3DxWare SDK not found at $sdk"
}

Write-Host "Building container image '$image' (toolchain only; host is not modified)..."
podman build -t $image -f (Join-Path $root 'container\Dockerfile') (Join-Path $root 'container')
if ($LASTEXITCODE -ne 0) { throw "podman build failed" }

Write-Host "Compiling and running unit tests inside container..."
podman run --rm `
    -v "${root}:/src" `
    -v "${sdk}:/sdk:ro" `
    $image bash /src/scripts/container-build.sh
if ($LASTEXITCODE -ne 0) { throw "container build failed" }

Write-Host ""
Write-Host "Build complete: $root\build"

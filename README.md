# Bambu Scan Native 6-DoF SpaceMouse Bridge

Native 3Dconnexion 3DxWare NavLib (`CNavigation3D` / `TDxNavLib.dll`) injector for **Bambu Scan** (`C:\Program Files\Bambu Scan\Bambu Scan`), enabling true **simultaneous 6-DoF navigation** (orbit yaw/pitch/roll + camera-relative pan X/Y + zoom) directly on Bambu Scan's renderer camera without mouse emulation.

---

## Features

- **True simultaneous 6-DoF**: Combine orbit (yaw/pitch/roll), pan (left/right/up/down), and zoom in a single fluid motion.
- **Native 3DxWare NavLib integration**: Connects to `TDxNavLib.dll` with profile `"Bambu Scan"`, so 3Dconnexion Properties (axis speeds, inversions, Horizon Lock, dominant mode, Fit button) work natively.
- **Direct render-thread camera control**: Hooks `sr::Viewer::Frame()` on both `sr::QtGlRenderer` and Bambu Scan's `DpiAwareQtGlRenderer` subclass, mutating `sr::OrthographicCamera` / `sr::PerspectiveCamera` atomically on the render thread and waking idle viewports via `QtGlRenderer::Refresh`.
- **Single-click launcher**: `bambuscan_6dof.exe` automatically attaches if Bambu Scan is already running, or launches it and injects at startup if not.
- **Clean unload**: Unload the DLL at any time without closing Bambu Scan (`bambuscan_6dof.exe --unload`).
- **Zero external runtime DLLs**: Statically linked MinGW-w64 x64 binaries importing only `KERNEL32.dll`, `msvcrt.dll`, and `USER32.dll`.

---

## Requirements

- Windows 10/11 (x64)
- **Bambu Scan** installed at `C:\Program Files\Bambu Scan\Bambu Scan\Bambu Scan.exe` (or pass `--exe <path>`)
- **3Dconnexion 3DxWare** driver installed (provides `TDxNavLib.dll` at runtime)

---

## Quick Start

Extract the release zip (`bambuscan_6dof.exe`, `bambuscan_6dof.dll`, `bambuscan_6dof.ini`) to a folder, then run:

```powershell
# Auto mode: attaches if Bambu Scan is running, otherwise launches it with the bridge injected
.\bambuscan_6dof.exe
```

### CLI Options

```powershell
.\bambuscan_6dof.exe                                   # Attach if running, else launch
.\bambuscan_6dof.exe --launch [--exe <path>]           # Launch suspended, inject, resume
.\bambuscan_6dof.exe --attach [pid|name]               # Attach to a running Bambu Scan
.\bambuscan_6dof.exe --status [pid|name]               # Check whether DLL is loaded (exit 0/3)
.\bambuscan_6dof.exe --selftest [pid|name]             # Run live simultaneous 6-DoF self-test
.\bambuscan_6dof.exe --unload [pid|name]               # Unload cleanly without closing Bambu Scan
```

### Runtime Configuration (`bambuscan_6dof.ini`)

Place `bambuscan_6dof.ini` next to `bambuscan_6dof.dll`:

```ini
[bambuscan_6dof]
enabled=1
allow_roll=1
selftest=0
log_level=info
profile=Bambu Scan
```

Runtime logs are written to `bambuscan_6dof.log` next to the DLL.

---

## Building Locally (Podman Container)

The build runs entirely inside a Debian `bookworm-slim` MinGW-w64 container so no compilers or toolchains are installed on your Windows host.

Prerequisites:
- **Podman**
- **3DxWare SDK** extracted locally (default path `E:\temp\spacemouse\3DxWareSDK`, override with `-SdkDir`)

```powershell
cd E:\temp\spacemouse\bambuscan-6dof
.\scripts\build.ps1
```

This builds the container image (`bambuscan-6dof-build`), cross-compiles `build\bambuscan_6dof.dll` and `build\bambuscan_6dof.exe`, copies `build\bambuscan_6dof.ini`, runs the `test_camera_math` unit test suite, and audits PE imports to ensure zero MinGW runtime DLL dependencies.

---

## CI/CD, Supply-Chain Security & Releases

### Supply-Chain Protections
- **DepsGuard (`arnica/depsguard`)**: Both [ci.yml](.github/workflows/ci.yml) and [release.yml](.github/workflows/release.yml) run `depsguard scan` on every build and release to audit supply-chain and package-manager hygiene.
- **Pinned GitHub Actions**: Every `uses:` reference in `.github/workflows/` is pinned to an immutable 40-character commit SHA and enforced in CI.
- **Dependabot with Cooldown**: [.github/dependabot.yml](.github/dependabot.yml) monitors `github-actions` and `docker` dependencies with a 7-day release cooldown.
- **Least-Privilege Permissions & Checksums**: Workflows default to `contents: read` (elevating to `contents: write` only on the release publish job), verify zero forbidden MinGW DLL imports, and publish `SHA256SUMS.txt`.

### Configuring the 3DxWare SDK Secret for GitHub Actions

Because the 3Dconnexion 3DxWare SDK is proprietary and not redistributed in this repository, provide the minimal SDK files (`inc/` and `lib/x64/TDxNavLib.lib`) as a base64-encoded zip in the repository secret **`TDXWARE_SDK_ZIP_B64`**:

```powershell
# Package only inc/ and lib/x64/TDxNavLib.lib into a minimal zip and copy base64 to clipboard
$stage = Join-Path $env:TEMP "tdx_sdk_stage"
Remove-Item $stage -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Path "$stage\lib\x64" -Force | Out-Null
Copy-Item "E:\temp\spacemouse\3DxWareSDK\inc" "$stage\inc" -Recurse
Copy-Item "E:\temp\spacemouse\3DxWareSDK\lib\x64\TDxNavLib.lib" "$stage\lib\x64\"
Compress-Archive -Path "$stage\*" -DestinationPath "$env:TEMP\tdxware_sdk.zip" -Force
[Convert]::ToBase64String([IO.File]::ReadAllBytes("$env:TEMP\tdxware_sdk.zip")) | Set-Clipboard
```

Then add `TDXWARE_SDK_ZIP_B64` under **Settings -> Secrets and variables -> Actions -> New repository secret**. (Without this secret, CI still runs `depsguard` and `test_camera_math` on every push/PR.)

### Semantic Versioning & Releases (starting at `0.0.1`)

- Current version is tracked in [VERSION](VERSION) (`0.0.1`).
- **Automatic release on tag push**:
  ```bash
  git tag -a v0.0.1 -m "Release v0.0.1"
  git push origin v0.0.1
  ```
- **Manual release via GitHub Actions (`workflow_dispatch`)**: Run the **Release** workflow from the Actions tab and choose `patch`, `minor`, or `major`. If no `v*.*.*` tag exists yet, it automatically releases **`v0.0.1`**, updates `VERSION`, tags the commit, and publishes `bambuscan_6dof-v0.0.1-win64.zip` + `SHA256SUMS.txt`.

---

## Project Layout

- `src/dll_main.cpp` — Loader-lock-safe `DllMain`, worker thread, config loader, focus monitor, and unload/selftest events.
- `src/renderer_bridge.{h,cpp}` — `SceneRenderer.dll` / `QtGlRenderer.dll` / `userinterface_b.dll` symbol resolution, `Viewer::Frame` vtable & IAT hooks, `DpiAwareQtGlRenderer` support, and atomic render-thread camera application.
- `src/navlib_controller.{h,cpp}` — `TDx::SpaceMouse::Navigation3D::CNavigation3D` implementation, free-camera 6-DoF transaction commit, and live self-test.
- `src/camera_math.{h,cpp}` — Quaternion/basis conversion matching `SceneRenderer.dll`, ortho/perspective <-> NavLib transforms, and ray-AABB hit-testing.
- `src/loader/loader.cpp` — `bambuscan_6dof.exe` injector/lifecycle CLI (`--auto`, `--launch`, `--attach`, `--unload`, `--selftest`, `--status`).
- `tests/test_camera_math.cpp` — Standalone C++17 unit tests for camera math and 6-DoF round-trips.
- `container/Dockerfile` & `scripts/` — Isolated MinGW-w64 cross-compilation container and helper scripts.

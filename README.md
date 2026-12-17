# Bambu Scan 6-DoF SpaceMouse Bridge

Native 3Dconnexion 3DxWare (`TDxNavLib.dll`) injector for **Bambu Scan**, adding true simultaneous 6-DoF navigation (orbit, camera-relative pan, and zoom) directly on the renderer camera without mouse emulation.

> Only tested with object mode, I don't use fly/camera mode.

## Requirements

- Windows 10/11 (x64)
- **Bambu Scan** installed
- **3Dconnexion 3DxWare** driver installed (`TDxNavLib.dll`)

## Quick Start

Extract the release zip and run `bambuscan_6dof.exe` — it attaches if Bambu Scan is already running, or launches and injects it if not.

```powershell
.\bambuscan_6dof.exe                         # Attach if running, else launch
.\bambuscan_6dof.exe --launch [--exe <path>] # Launch suspended, inject, resume
.\bambuscan_6dof.exe --attach [pid|name]     # Attach to a running instance
.\bambuscan_6dof.exe --status [pid|name]     # Check if DLL is loaded
.\bambuscan_6dof.exe --selftest [pid|name]   # Run live 6-DoF self-test
.\bambuscan_6dof.exe --unload [pid|name]     # Unload cleanly without closing app
```

## Configuration

Place `bambuscan_6dof.ini` next to the executable — see [config/bambuscan_6dof.ini](config/bambuscan_6dof.ini) for an example.

To override the Bambu Scan executable path (in priority order):
1. `--exe "<path>"`
2. `BAMBUSCAN_EXE` environment variable
3. `exe_path` in `bambuscan_6dof.ini`
4. Default: `C:\Program Files\Bambu Scan\Bambu Scan\Bambu Scan.exe`

Logs are written to `bambuscan_6dof.log` next to the DLL.

## Building Locally

Requires **Podman** (or Docker); no 3DxWare SDK is needed at build time.

```powershell
.\scripts\build.ps1
```

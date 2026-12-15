# Bambu Scan Native 6DOF SpaceMouse Bridge

Native 3DxWare NavLib (`CNavigation3D` / `TDxNavLib.dll`) injector for
**Bambu Scan** (`C:\Program Files\Bambu Scan\Bambu Scan`), providing true
simultaneous 6-DoF navigation (orbit yaw/pitch/roll + pan X/Y + zoom) directly
on Bambu Scan's `SceneRenderer.dll` / `QtGlRenderer.dll` camera without mouse
message emulation.

## Build (Podman container only, no host toolchain changes)

```powershell
cd E:\temp\spacemouse\bambuscan-6dof
.\scripts\build.ps1
```

Outputs in `build\`:
- `bambuscan_6dof.dll` — injected NavLib + renderer camera bridge
- `bambuscan_loader.exe` — launch / attach / unload / selftest / status CLI
- `bambuscan_6dof.ini` — optional runtime config

## Usage

Attach to a running Bambu Scan instance:

```powershell
.\build\bambuscan_loader.exe --attach
```

Or launch Bambu Scan suspended, inject, and resume:

```powershell
.\build\bambuscan_loader.exe --launch
```

Run live simultaneous 6DOF self-test on a loaded project:

```powershell
.\build\bambuscan_loader.exe --selftest
```

Unload cleanly without closing Bambu Scan:

```powershell
.\build\bambuscan_loader.exe --unload
```

## 3Dconnexion Settings

Because the bridge connects through `TDxNavLib.dll` with profile hint
`"Bambu Scan"`, all per-axis speed sliders, axis inversions, Horizon Lock,
dominant mode, and Fit button mappings in **3Dconnexion Properties** apply
natively.

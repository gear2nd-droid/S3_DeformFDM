# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Implementation of **S³-Slicer** (SIGGRAPH Asia 2022): a general slicing framework for multi-axis 3D printing. The system computes a rotation-driven deformation of an input tetrahedral mesh to satisfy fabrication objectives (support-free, strength-reinforcement, surface-quality, and hybrids), maps the deformed height field back to a scalar field, and extracts curved printing layers, supports, toolpaths, and multi-axis G-code from it. It is a Windows + Qt desktop GUI research application, not a library.

## Build

There is no test suite, linter, or CI — this is a GUI app driven interactively. "Building" is the only automated check.

- **Toolchain (from README):** Visual Studio + Qt VS Tools + Qt 5.12 (`msvc2017_64`) + Intel oneAPI MKL. OpenMP, `/bigobj`, and Console subsystem must be enabled; MKL must be on the `PATH`. The full one-time setup steps are in `README.md`.
- **Project generation:** open `ShapeLab.pro` with the Qt VS Tools extension to (re)generate the VS projects, or open the committed `ShapeLab.sln` directly.
- **Command-line build (verified):**
  ```
  "C:/Program Files/Microsoft Visual Studio/2022/Community/MSBuild/Current/Bin/MSBuild.exe" \
    ShapeLab.sln -t:Build -p:Configuration=Debug -p:Platform=x64 -m
  ```
  Use `-t:Rebuild` for a clean build. The output is `ShapeLab/debug/ShapeLab.exe`.
- **MKL note:** `ShapeLab.vcxproj` links MKL explicitly (`mkl_rt.lib`) and copies MKL runtime DLLs via a PostBuildEvent, with hardcoded `C:\Program Files (x86)\Intel\oneAPI\...` paths. Adjust these if oneAPI is installed elsewhere.

## Solution layout (3 projects, bottom-up)

`ShapeLab.sln` builds three projects; `ShapeLab` is the executable and depends on the two static libraries.

- **`GLKLib/`** — geometry/math kernel. Object lists + iterators (`GLKObList` / `GLKPOSITION`, the iteration idiom used everywhere), dense/sparse linear algebra and solvers (`GLKMatrixLib`, `GLKSparseMatrix*`), graph (`GLKGraph`), spatial queries (`GLKNearestNeighbor`, `GLKHeap`), and OpenGL viewport/rendering + camera (`GLKLib`, `GLKCameraTool`, `InteractiveTool`).
- **`QMeshLib/`** — the mesh data model. `PolygenMesh` is a typed container (see the mesh-type enum, e.g. `TET_MODEL`) holding one or more `QMeshPatch` objects; a `QMeshPatch` owns lists of `QMeshNode` / `QMeshEdge` / `QMeshFace` / `QMeshTetra`. Almost all algorithms traverse these via `GLKPOSITION` cursors over the patch's lists. Per-element algorithm state (flags, fields, quaternions, etc.) lives as members on these mesh classes.
- **`ShapeLab/`** — the Qt GUI app and all pipeline algorithms (see below). `dirent.h` here is vendored third-party; do not treat it as project code.
- **`ThirdPartyDependence/`** — vendored `eigen3` (linear algebra, used pervasively), `glut`, `PQPLib`, `QHullLib`. `eigen3/debug/` holds Eigen's debugger visualizers (not build output); `glut/*.Lib` are prebuilt dependency libs — both are intentionally tracked.

## Architecture: the pipeline

`MainWindow` is the orchestrator, not an algorithm. Its constructor wires UI buttons via `connect(... SLOT(...))` to slots; each slot instantiates a pipeline operator, configures it from UI spin-boxes, runs it on the current `PolygenMesh`, and refreshes the GLK viewport. To understand a feature, start from the slot in `MainWindow.cpp` and follow into the operator class. The stages roughly follow the paper and the README "Usage" steps:

1. **Deformation — `DeformTet`** (the core, by far the largest class). ASAP-style rotation-driven optimization of the tet mesh. The fabrication objective is selected by the `S_type` enum (`SUPPORT_LESS`, `STRENGTH_REINFORCEMENT`, `SURFACE_QUALITY`, and `HYBRID_*`); each has a `preProcess_*` and a `runASAP_*` method. The inner loop computes per-tetra local rotation matrices (`_cal_rotationMatrix_*`) and then applies global quaternion smoothing (`_globalQuaternionSmooth*`). Eigen + MKL solve the linear systems.
2. **Scalar/height fields — `heatMethod` / `heatMethodField`** (heat-method boundary kernel) and **`PrincipleStressField`** (stress field for the strength-reinforcement objective).
3. **Curved layers — `IsoLayerGeneration`** extracts iso-surfaces of the scalar field as printing layers.
4. **Supports — `SupportGeneration`** builds curved support structures (tree skeleton, envelope hull, support-space field transfer).
5. **Toolpaths — `toolpathGeneration`** generates boundary/zigzag toolpaths on each curved layer.
6. **G-code — `GcodeGeneration`** produces multi-axis (B/C) G-code and drives a Qt-timer-based print simulation in the viewport.

Supporting classes: `Fabrication` (fabrication-side geometry helpers, collision), `FileIO` (read `.tet`/`.obj` models, write layers/toolpaths/G-code under `DataSet/`), `Graph`. Several stages depend on external preprocessing/postprocessing: input `.tet` and stress-field files must be generated beforehand (see `Pre_processing.pdf`), and curved-layer remeshing is done by a MeshLab `.bat` between slicing and toolpath generation (see README Steps 4–6).

## Repo conventions / gotchas

- **Source encoding & line endings:** the `.cpp`/`.h` files are stored with **LF** line endings and contain **non-UTF-8 (Latin-1) bytes** (e.g. degree signs, author notes). `core.autocrlf=true` is set, so the working tree is checked out as CRLF. When bulk-editing programmatically, read/write as `latin-1` and normalize output to **LF** before committing, or the diff will show spurious whole-file rewrites and characters will be corrupted.
- **Build artifacts are gitignored** (`.vs/`, each module's `debug/` `release/` `x64/` `GeneratedFiles/`, `eigen3/out/`). Do not re-add them. `DataSet/**/*.obj` are 3D model *data* (kept tracked), not C++ objects.
- **`DataSet/`** holds input models, intermediate layers, and outputs the app reads/writes at runtime (`remesh_operation/`, `CURVED_LAYER/`, `TOOL_PATH/`, etc.); paths are often hardcoded relative to the working directory.
- Branching: `main` is the default; remotes are `origin` (the gear2nd-droid fork) and `upstream` (zhangty019, the original repo).

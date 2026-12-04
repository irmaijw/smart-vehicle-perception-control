# Phase 0 feasibility

_Public archival copy. Machine-local details and nonpublic artifacts are withheld. Follow-up proposals describe the decision at that phase._

Autonomous Vehicle Perception, Sensor Fusion & Control System
Snapshot taken on 2026-12-02 at 05:32:40 Taipei time. The JSON report (local evidence) records UTC and the raw measurements.

**Ready for a Phase 1 setup and smoke test after approval.** The proposed versions have compatible Windows x64 artifacts. The immediate operational constraint is 3.11 GiB of available system RAM at capture time. The combined CARLA and YOLO workload still needs to be measured.

## Verified observations

| Item | Observation |
| --- | --- |
| Project directory | `[local path]`. The current directory matched the script's project root. Git reported that the directory was outside a repository, and the project root had no `.git` entry. |
| Machine | ASUS ROG Strix G16 G614PM. The firmware model string is `ROG Strix G16 G614PM_G614PM`. |
| OS | Windows 11 Home 64-bit, version 26H2, build 26300.9974. The Windows edition ID is `Core`. |
| CPU | AMD Ryzen 9 8940HX with Radeon Graphics, 16 physical cores and 32 logical processors. |
| System RAM | 15.21 GiB usable, 3.11 GiB available at capture. |
| NVIDIA GPU | GeForce RTX 5060 Laptop GPU, compute capability 12.0, driver 596.13. |
| VRAM | 8,151 MiB total, 6,420 MiB free at capture. |
| CUDA | The driver reports compatibility through CUDA 13.2. The standalone Toolkit probe checked for `nvcc.exe` on PATH, the `CUDA_PATH` variable, and the default Toolkit directory. All three checks were negative. Custom installation paths were outside the probe. |
| Storage | C: 514.30 GiB available. D: 54.82 GiB available. |
| Developer tools | Conda 26.3.2, Conda base CPython 3.13.14 (64-bit), Git 2.53.0.windows.2, VS Code 1.148.0. |
| Conda base packages | PyTorch 2.12.1 and torchvision 0.27.1 were found in distribution metadata and module discovery. CARLA and Ultralytics were absent from the inspected base site-packages. Package imports, CUDA initialization, and other Conda environments were outside this check. |
| Proposed C: locations | `[local path]` and `[local path]` were absent at the checked paths. |

## Documented compatibility

- CARLA publishes a Windows 0.9.16 server archive and a CPython 3.11 x86-64 Windows API wheel for that release. Windows 11 is a documented platform. The current base Python 3.13 is outside the release's Python 3.10–3.12 wheel range. Use the proposed 64-bit Python 3.11 in the future `smart_vehicle` environment and keep the API and server on 0.9.16. [CARLA release](https://carla.org/2025/09/16/release-0.9.16/) · [Windows archive listing](https://github.com/carla-simulator/carla/releases/tag/0.9.16) · [CARLA API wheels](https://pypi.org/project/carla/0.9.16/#files) · [CARLA quick start](https://carla.readthedocs.io/en/0.9.16/start_quickstart/)
- PyTorch publishes the proposed 2.7.1 and torchvision 0.22.1 CUDA 12.8 wheels for CPython 3.11 on Windows x64. NVIDIA lists CUDA 12.8 as the first toolkit version supporting Blackwell compute capability 12.0 and documents driver backward compatibility. The observed driver is therefore expected to support the proposed wheels. The prebuilt wheels supply the CUDA runtime dependencies for ordinary inference. A standalone Toolkit is relevant if a later task needs to compile CUDA code. [PyTorch version matrix](https://pytorch.org/get-started/previous-versions/) · [torch wheel index](https://download.pytorch.org/whl/cu128/torch/) · [torchvision wheel index](https://download.pytorch.org/whl/cu128/torchvision/) · [NVIDIA compatibility matrix](https://docs.nvidia.com/datacenter/tesla/drivers/latest/cuda-toolkit-driver-and-architecture-matrix.html)
- Ultralytics documents `yolo11n.pt` as a pretrained object detection model for PyTorch inference. The Ultralytics package version remains to be selected, and the exact dependency set and model execution remain unverified. [Ultralytics YOLO11 documentation](https://docs.ultralytics.com/models/yolo11/)
- The GPU has approximately 8 GiB of dedicated VRAM, near CARLA's published recommendation. CARLA rendering and CUDA inference will share that capacity. C: has substantial headroom relative to CARLA's published approximately 20 GB footprint. Keep source on D: and use the proposed C: locations for CARLA and future large recordings. Recording capacity depends on sensor count, resolution, frame rate, encoding, and duration. [CARLA quick start](https://carla.readthedocs.io/en/0.9.16/start_quickstart/)

## Pending runtime checks

1. After approval and setup, launch the Windows package, connect with the matching Python client on the configured ports, and load a map.
2. Verify PyTorch CUDA initialization and a GPU tensor operation, then run a YOLO11n inference on the RTX 5060.
3. Run CARLA and inference together with a small sensor workload. Measure frame rate, inference latency, sensor delivery and synchronization, peak RAM and VRAM, and stability before adding sensors or increasing resolution.
4. Verify that the planned recording path is writable and measure write rate and space consumption with representative sensor output. The Phase 0 inspection only checked path presence.

## Commands and validation

- Checked the directory with `Get-Location`, `Get-ChildItem`, and `git status --short`. Initial `Get-CimInstance` CPU, OS and machine queries returned access denied. The final script collects those fields from the registry and Windows APIs exposed through the existing Python interpreter.
- Executed `& .\scripts\check_environment.ps1` directly under the existing effective `RemoteSigned` policy. The script emits JSON to standard output. The caller saved it to the report path as UTF-8.
- The script uses `Resolve-Path`, registry reads, Windows processor and memory APIs, .NET drive information, `conda --version`, an isolated Python metadata probe, `git --version`, Code.exe product version metadata, `nvidia-smi --version`, and `nvidia-smi --query-gpu=name,driver_version,compute_cap,memory.total,memory.free --format=csv,noheader,nounits`. It uses command discovery and path checks for the Toolkit and planned storage.
- The saved report passed PowerShell `ConvertFrom-Json` and `python -I -S -B -m json.tool`. Validation checked the schema version, timestamp, project directory, probe status, CPU counts, RAM and VRAM bounds, drive entries, and Python bitness. The report contains zero probe issues. The before and after `Get-ExecutionPolicy -List` outputs matched.

Phase 0 ends with the inspection and documentation. Phase 1 remains pending approval.

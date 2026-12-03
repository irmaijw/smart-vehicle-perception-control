# Reproduction guide

## Install a separate environment

The recorded stack used Python 3.11.18 x64, PyTorch 2.7.1+cu128, torchvision 0.22.1+cu128 and Ultralytics 8.4.225. Use a compatible NVIDIA driver and the official CUDA wheel channel. The following commands are for a fresh installation. On the validated machine, reuse the existing environment.

```powershell
conda create -n smart_vehicle python=3.11.18 pip
conda activate smart_vehicle
python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128
python -m pip install -r requirements.txt ultralytics==8.4.225
python -m pip check
python -c "import torch, carla, torchvision, ultralytics, tkinter; assert torch.cuda.is_available(); print(torch.__version__, torch.ones(1, device='cuda').sum().item())"
```

Use the remaining pinned libraries in [requirements.txt](../requirements.txt). This pins direct dependencies, while transitive dependency resolution can vary. See [official PyTorch wheel instructions](https://pytorch.org/get-started/previous-versions/#v271). Obtain [CARLA 0.9.16](https://github.com/carla-simulator/carla/releases/tag/0.9.16) separately.

## Model and corpus

Obtain the [official YOLO11n v8.3.0 release asset](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) under its applicable terms. Place it at `weights\yolo11n.pt`. The validated asset was 5,613,764 bytes and SHA-256 was `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`. Verify with `Get-FileHash -Algorithm SHA256 weights\yolo11n.pt`.

A new showcase capture uses the installed simulator and model and requires no archived raw recordings. Exact historical replay requires the original manifest and synchronized corpus at the locations recorded in the historical manifests (the validation machine used an external smart_vehicle_data folder). A new recording is a different experiment. The public reports and telemetry explain the findings without the private corpus.

## Simulator and showcase

Set the process-local CARLA_ROOT variable to your extracted CARLA 0.9.16 folder. Start one server from that installation folder. The measured Phase 6B low-resource recovery used the default renderer and the following launch profile. CARLA 0.9.16 may boot to another map.

```powershell
Set-Location -LiteralPath $env:CARLA_ROOT
.\CarlaUE4.exe -quality-level=Low -windowed -ResX=640 -ResY=480 -carla-rpc-port=2000
```

From the project root, use the read-only first command to inspect the connected server. If this is your idle instance and the map differs, use the explicit transition in the second command. The transition changes the live world and must only be performed against an idle instance you control. The demo runner independently checks idle, asynchronous Town01 and absence of dynamic actors.

```powershell
conda run -n smart_vehicle python -B -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(8); w=c.get_world(); print(c.get_server_version(), w.get_map().name, w.get_settings().synchronous_mode)"
conda run -n smart_vehicle python -B -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(20); w=c.get_world(); assert not w.get_settings().synchronous_mode and not any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()); c.load_world('Town01', reset_settings=False)"
```

Use the exact command in the [README](../README.md). It starts a 120 simulated-second full-screen run with the chase view and a 5 Hz dashboard refresh cap. The front camera still acquires at 640 × 480. Playback is paced and wall duration varies. No application should use the same port concurrently. If the server times out or rendering becomes unstable, retain the partial evidence. See the [measured recovery record](../reports/phase_6b_validation.json).

## Verify and navigate

Run `conda run -n smart_vehicle --no-capture-output python -B -m pytest -q -p no:cacheprovider` from the project root. This does not require a running simulator. For read-only Phase 7D evidence verification with the original recordings, see its [final report](../reports/phase_7d_validation.json).

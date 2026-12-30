# ZABOF

Zenith Adaptive Bot Operation Framework is a local experimental robot application manager. One simulated mobile base can switch between environmental surveys, vision, and approved person following. Developers can install read-only sensor applications without editing the controller. This repository contains research software for simulation only.

![Architecture of the local controller](docs/architecture.png)

## Release v1.0.0

Application sources, examples and tests are in [src](src). Run Python commands from that directory after installing the dependencies in the repository root. The original pilot traces reside in [evidence](evidence). See [release notes](CHANGELOG.md).

## Start with the CPU tests

Use Python 3.11 in a fresh virtual environment. From this directory run

```sh
python -m pip install -r requirements.txt
cd src
python test_hub.py
python test_avatar.py
python test_modules.py
python test_extension.py
python evaluate_reuse.py
python benchmark.py transitions --full --suites switch
```

Keep Python assertions enabled. Tests use generated frames and temporary module registries. The last command runs a 1,000-call CPU microbenchmark, records each transition in research/transitions/switch.csv and reports handler latency. The benchmark's hardware manifest uses nvidia-smi, so that last command requires NVIDIA drivers. The five preceding checks work without Isaac Sim or camera hardware.

## Try the dashboard

Run `python hub.py` then open http://127.0.0.1:8765/modules on the same PC. Preview and import [Clearance Watch](src/Clearance.zabof), install it and activate it. See the [developer guide](src/DEVELOPERS.md) and [module lifecycle](docs/modules.md). The module manager works without a simulator. Live readings need the bridge. Vision controls return no detections unless vision is enabled. Use only on a trusted local machine. A local client can control the simulation. The pairing UI models approval and does not authenticate a physical identity.

## Isaac Sim

The reference setup uses Windows, Isaac Sim 5.0 and an NVIDIA RTX 4060 Laptop GPU. Install Isaac Sim separately. The normal Python environment above hosts the dashboard. In a separate terminal, start the bridge from the src directory with the Isaac Sim interpreter and its own OpenCV installation.

```powershell
C:\isaacsim\python.bat bridge.py
```

Select Environment and click an open map location. Position comes from the simulator. The scene uses synthetic climate fields and illustrative geographic coordinates. A missing scan can terminate a route. No motor driver is included.

For an isolated experiment, close the live station to release GPU memory. Run from the host environment with NVIDIA drivers on Windows. Set ISAAC_PYTHON to the full path of the simulator's python.bat if installed elsewhere.

```powershell
python benchmark.py example --suites navigation pallet dynamic survey noise switch
python benchmark.py example --report
```

Use --plan for schedule validation, --full for larger runs and --seed to change the seeded schedule. Create an empty STOP file in research/example to stop after a mission. Rename STOP and repeat the identical command to resume. Each committed mission includes a JSON result and a CSV trace. PNG and PDF figures are generated after the run. Avoid simultaneous runners in the same folder.

## Optional vision experiments

Third-party software, weights, COCO images and annotations are excluded. Follow requires separately authorized local inputs. Install a suitable CUDA-enabled PyTorch and Ultralytics environment under their terms, supply yolo11n.pt locally and run `python hub.py --vision`. For simulated actors supply actors.json with keys "510" and "536", each containing a COCO-format bbox [x,y,width,height] and segmentation list of polygon coordinate arrays. Supply the corresponding images as coco128/images/train2017/000000000510.jpg and 000000000536.jpg. The renderer extrudes neither a person nor a physical obstacle. It displays planar proxies. Without those files use the non-vision suites listed above. The follow benchmark uses the optional detector directly.

## Evidence and scope

[evidence](evidence) includes simulated traces, outcomes and aggregate metrics from the original study. The pilot includes 18 missions. The warmup folder contains two diagnostic repeats on the same seeds. The switches folder holds the separate 1,000-transition test. Keep these samples separate. The release makes vision optional, omits private runtime information and uses the revised actor initialization. It is not a byte-identical archive of the original pilot environment.

[evaluate_reuse.py](src/evaluate_reuse.py) tests 120 follow interruptions with stale approvals and calculates four survey estimators on two traces. Arrays are ordered as temperature in °C, relative humidity in percentage points and PM2.5 in µg/m³. Each is a mean of per-survey RMSE values. See [architecture and evidence notes](docs/modules.md).

## License status

ZABOF original code is licensed under the [GNU Affero General Public License version 3 only](LICENSE) (SPDX AGPL-3.0-only). LICENSE.txt is an identical journal-compatible copy. Copyright 2026 ZABOF Research Team. This grant does not cover third-party software, model weights, image datasets or the Isaac Sim runtime. Third-party dependencies have separate terms. Use GitHub Issues for questions. Do not upload session keys, credentials, private camera data or model files.



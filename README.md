# Everywhere, but Not Everyone
### From Accurate to Trustworthy Cooperative Localization

Interactive dashboard of an **integrity-guided adaptive stacked EKF** for heterogeneous cooperative localization
(UrbanIng-V2X, two cooperating vehicles, roadside infrastructure).

- **Sensor-agnostic & heterogeneous** — GNSS/IMU, infrastructure LiDAR, on-board LiDAR on a voxel map, and camera, LiDAR or fused camera–LiDAR 3D boxes from every agent.
- **Data-agnostic** — absolute position, object boxes, point cloud ↔ map and shared dynamic landmarks (cars, pedestrians, cyclists) all become the same pose measurement z = [x, y, ψ] with its covariance R.
- **Communication-agnostic** — V2I, V2V or V2X: the cooperative measurement adapts to whoever is in range.
- **Four independent bricks** — GNSS/IMU, V2I-Pose, V2I-NDT, V2X (Camera & LiDAR).
- **Integrity monitor** — every brick is judged *before* it enters the stacked EKF; a faulty brick is excluded (z, H and R shrink).
- **Shown on the map** — ground truth, the 4 bricks, stacked EKF **without** and **with** monitor.

**Live dashboard:** https://islem156.github.io/Cooperative-Localization-Pipeline/

## Content
| Path | Role |
|---|---|
| `index.html` | the dashboard (single file, no build step) |
| `background.jpg` | landing background |
| `data/manifest.json` | list of the runs (10 sequences × 4 noise configurations) |
| `data/<sequence>__noise_<config>.json` | one run: map, infrastructure, ground truth, 4 bricks + 2 fused trajectories, dynamic landmarks, per-frame integrity monitor |
| `tools/construire_donnees_dashboard.py` | builds `data/` from the pipeline outputs |

## Rebuild the data
```bash
python3 tools/construire_donnees_dashboard.py \
  --json_dir <folder with the coop-loc/v3 JSON files> \
  --csv_dir  "<Moniteur Pipline COmplet>" \
  --out      data
```

## Run locally
```bash
python3 -m http.server 8000   # then open http://localhost:8000
```

Ahmed Rafik Islem BELHADEF — ESTACA Paris-Saclay × Institut VEDECOM

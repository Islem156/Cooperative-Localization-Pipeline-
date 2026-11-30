# Cooperative Localization Pipeline
### Everywhere, but Not Everyone — From Accurate to Trustworthy Cooperative Localization

Interactive dashboard of an **integrity-guided adaptive stacked EKF** for heterogeneous cooperative localization
(UrbanIng-V2X, two cooperating vehicles, roadside infrastructure).

- **Sensor-agnostic** — no dependence on a single sensor type: whatever sensor is present is used.
- **Data-agnostic** — raw, semi-processed or processed data all become the same pose measurement.
- **Communication-agnostic** — V2I, V2V or V2X: the pipeline adapts to whoever is in range.
- **Four independent bricks** — GNSS/IMU, V2I-Pose, V2I-NDT Map, V2X (Camera & LiDAR).
- **Integrity monitor** — every brick is judged *before* it enters the stacked EKF; a faulty brick is excluded (z, H and R shrink).
- **Shown on the map** — ground truth, the 4 bricks, stacked EKF **without** and **with** integrity monitor.

**Live dashboard:** https://islem156.github.io/Cooperative-Localization-Pipeline/

## Content
| File | Role |
|---|---|
| `index.html` | the dashboard (single file, no build step) |
| `background.jpg` | landing background |
| `manifest.json` | list of the 40 runs (10 sequences × 4 noise configurations) |
| `<sequence>__noise_<config>.json` | one run: map, infrastructure, ground truth, 4 bricks + 2 fused trajectories, dynamic landmarks, per-frame integrity monitor |
| `construire_donnees_dashboard.py` | builds the run files from the pipeline outputs |

## Noise configurations
| GNSS (σ normal / σ degraded) | Infrastructure boxes (σ position / σ heading) |
|---|---|
| 2 m / 8 m | 0.2 m / 0.2° |
| 2 m / 8 m | 0.6 m / 1° |
| 5 m / 15 m | 0.2 m / 0.2° |
| 5 m / 15 m | 0.6 m / 1° |

## Rebuild the data
```bash
python3 construire_donnees_dashboard.py \
  --json_dir <folder with the coop-loc JSON files> \
  --csv_dir  <folder with the integrity results> \
  --out      .
```

## Run locally
```bash
python3 -m http.server 8000   # then open http://localhost:8000
```

Ahmed Rafik Islem BELHADEF — ESTACA Paris-Saclay × Institut VEDECOM

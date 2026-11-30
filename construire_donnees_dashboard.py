#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Construit les données du dashboard
  « Everywhere, but Not Everyone: From Accurate to Trustworthy Cooperative Localization »

Entrées (sur ta machine) :
  --json_dir : dossier des JSON de ton dashboard actuel (schéma coop-loc/v3),
               ex. 20241126_0001_crossing2_00__noise_2_8__0.2_0.2.json
               -> on y prend : carte OSM, infrastructures, LiDAR, détections,
                  et les AMERS UTILISÉS par la brique V2X (méthode P_V2X).
  --csv_dir  : dossier « Moniteur Pipline COmplet » qui contient les 4 sous-dossiers
               « 2-8 | 0.2-0.2 », « 2-8 | 0.6 - 1 », « 5-15 | 0.2-0.2 », « 5-15 | 0.6 - 1 »
               (lus récursivement ; sortie de Moniteur-Integrite-Fusion-4-briques-V2X-Perception-Manuel.py)
               -> positions_erreurs_INTEGRITE_EN_LIGNE_V2X-PERCEPTION_<séq>_GNSS<a>-<b>_BBox<c>-<d>deg.csv
               -> on y prend : vérité terrain, 4 briques, 2 fusions (sans / avec moniteur), moniteur (frame par frame).
Sortie :
  --out      : dossier data/ du dashboard (un JSON par séquence x configuration + manifest.json)

Utilisation :
  python3 construire_donnees_dashboard.py \
      --json_dir ~/Desktop/Heterogeneous-V2X-Cooperative-Localization \
      --csv_dir  "~/Desktop/Métode/Dev-Méthode/Fusion-Brique-1-2-3-Imeen.py/Moniteur Pipline COmplet" \
      --out      ~/Desktop/Everywhere-but-Not-Everyone/data
"""
import argparse, json, math, re, sys
from pathlib import Path
import numpy as np
import pandas as pd

METHODE_AMERS = "P_V2X"     # brique V2X = perception (LiDAR / caméra / fusion) + WBF INFRA+V1+V2
TOL_ALIGNEMENT_M = 0.05     # la vérité terrain du CSV et du JSON doivent coïncider

CONFIGS = {  # tag JSON -> suffixe des CSV, libellé
    "2_8__0.2_0.2": ("GNSS2-8_BBox0.2-0.2deg",  2.0,  8.0, 0.2, 0.2),
    "2_8__0.6_1":   ("GNSS2-8_BBox0.6-1deg",    2.0,  8.0, 0.6, 1.0),
    "5_15__0.2_0.2":("GNSS5-15_BBox0.2-0.2deg", 5.0, 15.0, 0.2, 0.2),
    "5_15__0.6_1":  ("GNSS5-15_BBox0.6-1deg",   5.0, 15.0, 0.6, 1.0),
}
BRIQUES = ["GNSS", "V2I_Pose", "V2I_NDT", "V2X_Perception"]
TRAJ = {  # clé dashboard -> préfixe des colonnes CSV
    "gnss":  "brique_GNSS",
    "pose":  "brique_V2I_Pose",
    "ndt":   "brique_V2I_NDT",
    "v2x":   "brique_V2X_Perception",
    "fsans": "Fusion_sans_integrite",
    "favec": "Fusion_avec_integrite",
}


def r3(a):   # liste arrondie, NaN -> None
    return [None if (v is None or (isinstance(v, float) and math.isnan(v))) else round(float(v), 3) for v in a]

def r2(a):
    return [None if (v is None or (isinstance(v, float) and math.isnan(v))) else round(float(v), 2) for v in a]

def chaine01(a):  # tableau d'entiers 0..9 -> chaîne compacte
    return "".join(str(int(v)) for v in a)

def rmse(x, y, gx, gy, m):
    ok = m & ~np.isnan(x)
    if ok.sum() < 2:
        return None
    return float(np.sqrt(np.mean((x[ok] - gx[ok]) ** 2 + (y[ok] - gy[ok]) ** 2)))


def construire_vehicule(df, jv, nom_v):
    """df : lignes du CSV pour ce véhicule ; jv : bloc vehicleX du JSON coop-loc/v3."""
    df = df.sort_values("k").reset_index(drop=True)
    N = len(df)
    gx, gy = df.gt_x_m.to_numpy(float), df.gt_y_m.to_numpy(float)
    eval_m = df.frame_RMSE.to_numpy(int) == 1
    collab = df.zone_collaboration.to_numpy(int) == 1

    out = {
        "N": N,
        "t": r3(df.t_s),
        "ts0_ms": jv.get("ts0_ms", 0) if jv else 0,
        "gt_x": r3(gx), "gt_y": r3(gy), "gt_yaw": r3(df.gt_yaw_rad),
        "zone_infra": chaine01(df.zone_infra), "zone_collab": chaine01(df.zone_collaboration),
        "frame_rmse": chaine01(df.frame_RMSE),
        "tr": {}, "rmse": {},
    }
    if jv and "vv_gt" in jv and len(jv["vv_gt"]) == N:
        out["v"] = r2(jv["vv_gt"])

    for cle, pre in TRAJ.items():
        x = df[f"{pre}_x_m"].to_numpy(float); y = df[f"{pre}_y_m"].to_numpy(float)
        out["tr"][cle] = {"x": r3(x), "y": r3(y)}
        out["rmse"][cle] = rmse(x, y, gx, gy, eval_m)

    # ── moniteur ──
    fa = df.brique_fautive_idx.to_numpy(int)
    out["mon"] = {
        "alerte": chaine01(df.alerte.fillna(0)),
        "fautif": "".join("-" if v < 0 else str(v) for v in fa),
        # 1 = entre dans la fusion, 0 = exclue / indisponible, 2 = GNSS cap seul
        "entre_avec": {b: chaine01(df[f"entre_AVEC_{b}"].fillna(0)) for b in BRIQUES},
        "dispo": {b: chaine01(df[f"mesure_{b}_dispo"].fillna(0)) for b in BRIQUES},
        "Ep_x": r2(df.Ep_x.where(collab)), "Ep_y": r2(df.Ep_y.where(collab)),
        "evalue": chaine01(df.moniteur_evalue.fillna(0)),
        "dim_sans": [int(v) for v in df.dim_mesures_SANS.fillna(0)],
        "dim_avec": [int(v) for v in df.dim_mesures_AVEC.fillna(0)],
    }
    stats = {
        "alertes": int(df.alerte.fillna(0).sum()),
        "exclusions": {b: int((fa == i).sum()) for i, b in enumerate(BRIQUES)},
        "t_sans_ms": float(np.nanmean(df.temps_ms_fusion_SANS.where(collab))) if collab.any() else None,
        "t_avec_ms": float(np.nanmean(df.temps_ms_fusion_AVEC.where(collab))) if collab.any() else None,
        "t_mon_ms": float(np.nanmean(df.temps_ms_moniteur.where(collab))) if collab.any() else None,
        "dim_sans": float(df.dim_mesures_SANS[collab].mean()) if collab.any() else None,
        "dim_avec": float(df.dim_mesures_AVEC[collab].mean()) if collab.any() else None,
        "n_eval": int(eval_m.sum()),
    }
    # erreur moyenne de chaque brique seule (zone de collaboration) : pour savoir qui est vraiment en panne
    stats["err_brique"] = {b: (float(df[f"brique_{b}_err_xy_m"][collab].mean()) if collab.any() else None) for b in BRIQUES}
    out["stats"] = stats

    # ── amers utilisés par la brique V2X (depuis le JSON coop-loc/v3) ──
    out["lm"] = []
    if jv:
        jgx = np.array(jv["pos_x_gt"], float); jgy = np.array(jv["pos_y_gt"], float)
        if len(jgx) == N and np.nanmax(np.hypot(jgx - gx, jgy - gy)) < TOL_ALIGNEMENT_M:
            m = (jv.get("methods") or {}).get(METHODE_AMERS)
            if m and m.get("lm"):
                out["lm"] = m["lm"]
        else:
            print(f"      ⚠ {nom_v} : vérité terrain CSV ≠ JSON -> amers/détections ignorés")
            out["_desaligne"] = True
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json_dir", required=True)
    ap.add_argument("--csv_dir", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    jdir, cdir, odir = Path(a.json_dir).expanduser(), Path(a.csv_dir).expanduser(), Path(a.out).expanduser()
    odir.mkdir(parents=True, exist_ok=True)

    csvs = sorted(cdir.rglob("positions_erreurs_INTEGRITE_EN_LIGNE_V2X-PERCEPTION_*.csv"))
    if not csvs:
        sys.exit(f"Aucun fichier positions_erreurs_INTEGRITE_EN_LIGNE_V2X-PERCEPTION_*.csv sous {cdir}")
    print(f"{len(csvs)} fichiers CSV trouvés sous {cdir}")
    manifest = {"title": "Everywhere, but Not Everyone",
                "subtitle": "From Accurate to Trustworthy Cooperative Localization",
                "dataset": "UrbanIng-V2X", "institution": "ESTACA · VEDECOM",
                "author": "Ahmed Rafik Islem BELHADEF", "schema": "trust-loc/v1",
                "landmark_method": METHODE_AMERS,
                "noise_configs": [{"tag": t, "gnss_out": c[1], "gnss_zone": c[2], "bbox_xy": c[3],
                                   "bbox_yaw_deg": c[4],
                                   "label": f"GNSS {c[1]:g}–{c[2]:g} m · BBox {c[3]:g} m / {c[4]:g}°"}
                                  for t, c in CONFIGS.items()],
                "sequences": []}

    for f in csvs:
        m = re.match(r"positions_erreurs_INTEGRITE_EN_LIGNE_V2X-PERCEPTION_(\d{8}_\d{4}_crossing(\d)_\d\d)_(GNSS.+deg)\.csv", f.name)
        if not m:
            print(f"  ⚠ nom non reconnu, ignoré : {f.name}")
            continue
        seq, inter, suffixe = m.group(1), int(m.group(2)), m.group(3)
        tag = next((t for t, c in CONFIGS.items() if c[0] == suffixe), None)
        if tag is None:
            print(f"  ⚠ configuration de bruit inconnue ({suffixe}), ignoré : {f.name}")
            continue
        cfg = CONFIGS[tag]
        print(f"  {seq}  {tag}")
        jf = jdir / f"{seq}__noise_{tag}.json"
        J = json.load(open(jf, encoding="utf-8")) if jf.exists() else None
        if J is None:
            print(f"      ⚠ {jf.name} introuvable -> pas de carte / amers / détections")
        df = pd.read_csv(f)

        data = {"schema": "trust-loc/v1", "sequence": seq, "intersection": inter,
                "noise_tag": tag, "noise_label": f"GNSS {cfg[1]:g}–{cfg[2]:g} m · BBox {cfg[3]:g} m / {cfg[4]:g}°",
                "noise": {"gnss_out": cfg[1], "gnss_zone": cfg[2], "bbox_xy": cfg[3], "bbox_yaw_deg": cfg[4]},
                "landmark_method": METHODE_AMERS}
        if J:
            for k in ("carte_osm", "infrastructures", "lidars_infra", "ndt_maps", "v2x_zone_ms", "parametres"):
                if k in J:
                    data[k] = J[k]
        for nv in ("vehicle1", "vehicle2"):
            data[nv] = construire_vehicule(df[df.vehicle == nv], J.get(nv) if J else None, nv)
        # détections (boîtes) : infrastructure + Fusion-P des deux véhicules, si bien alignées
        if J and "detections" in J and not any(data[v].get("_desaligne") for v in ("vehicle1", "vehicle2")):
            D = J["detections"]; mod = METHODE_AMERS.split("_")[0]
            data["detections"] = {"tol_ms": D.get("tol_ms", 60), "infra": D.get("infra"),
                                  "V1": (D.get("V1") or {}).get(mod), "V2": (D.get("V2") or {}).get(mod)}
        nom = f"{seq}__noise_{tag}.json"
        with open(odir / nom, "w", encoding="utf-8") as fh:
            json.dump(data, fh, separators=(",", ":"), ensure_ascii=False)

        manifest["sequences"].append({
            "sequence": seq, "intersection": inter, "noise_tag": tag, "noise_label": data["noise_label"], "file": nom,
            "rmse": {v: {k: data[nv]["rmse"][k] for k in TRAJ} for v, nv in (("v1", "vehicle1"), ("v2", "vehicle2"))},
            "alertes": {v: data[nv]["stats"]["alertes"] for v, nv in (("v1", "vehicle1"), ("v2", "vehicle2"))},
        })

    manifest["sequences"].sort(key=lambda s: (s["noise_tag"], s["sequence"]))
    with open(odir / "manifest.json", "w", encoding="utf-8") as fh:
        json.dump(manifest, fh, indent=1, ensure_ascii=False)
    print(f"\n{len(manifest['sequences'])} fichiers écrits dans {odir}")


if __name__ == "__main__":
    main()

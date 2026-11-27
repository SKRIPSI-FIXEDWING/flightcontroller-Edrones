#!/usr/bin/env python3
"""Rekap gabungan kejadian keluar toleransi uji utama November 2026 (R100 dan R80, L1 tetap vs L1 + fuzzy).

Masukan: kejadian_toleransi.csv dan rekap_per_penerbangan.csv hasil analyze_kejadian_toleransi.py, serta
respons_gangguan.csv tiap segmen (simpangan roll setiap pulsa). Tidak membaca log mentah.
Tetap per kejadian (tanpa rata-rata/RMS/% waktu): setiap titik pada grafik = satu kejadian overshoot.

Keluaran (folder -o, default rekap_kejadian_2026-11):
  rekap_kelompok.csv        satu baris per kelompok (radius x metode)
  uji_statistik.csv         Mann-Whitney, Fisher, Spearman
  pulsa_per_kelompok.csv    simpangan roll, kecepatan, dan galat sebelum pulsa (median, min, maks)
  kejadian_per_titik.png    puncak dan waktu pemulihan setiap overshoot per kelompok
  puncak_vs_roll.png        puncak overshoot terhadap perintah roll saat puncak

Pemakaian: python3 rekap_kejadian_gabungan.py
"""
import argparse, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import stats

B = os.path.dirname(os.path.abspath(__file__))
KEL = ["R100 L1 tetap", "R100 L1 + fuzzy", "R80 L1 tetap", "R80 L1 + fuzzy"]
WARNA = {"L1 tetap": "#1f77b4", "L1 + fuzzy": "#ff7f0e"}
# segmen -> berkas respons_gangguan.csv
PULSA = {
    "R100 L1 tetap": ["flight_2026-11-14/terbang_12-22-15", "flight_2026-11-14/terbang_14-21-31",
                      "flight_2026-11-14/terbang_15-03-50", "flight_2026-11-16/terbang_10-44-59"],
    "R100 L1 + fuzzy": ["flight_2026-11-16/terbang_10-51-03/auto%d" % i for i in (1, 2, 3)]
                       + ["flight_2026-11-16/terbang_11-03-36/auto%d" % i for i in (1, 2)],
    "R80 L1 tetap": ["flight_2026-11-16/terbang_14-07-25/auto2"]
                    + ["flight_2026-11-17/terbang_09-03-03/auto%d" % i for i in (1, 2, 3, 4)],
    "R80 L1 + fuzzy": ["flight_2026-11-17/terbang_09-20-26/auto%d" % i for i in (1, 2, 3, 4, 5)],
}


def kelompok(s):
    if s.startswith("BEBAS") or s == "N14_14-29-40":   # putaran tanpa gangguan; arus udara naik
        return None
    if s.startswith("N14") or s == "T2":
        return "R100 L1 tetap"
    if s.startswith("T"):
        return "R100 L1 + fuzzy"
    if s.startswith("N16") or s.startswith("N17_09-03"):
        return "R80 L1 tetap"
    return "R80 L1 + fuzzy"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", default=os.path.join(B, "rekap_kejadian_2026-11"))
    a = ap.parse_args()
    os.makedirs(a.o, exist_ok=True)
    d1, d2 = "kejadian_toleransi_2026-11", "flight_2026-11-17/kejadian_toleransi_R80"
    k = pd.concat([pd.read_csv(os.path.join(B, d, "kejadian_toleransi.csv")) for d in (d1, d2)])
    r = pd.concat([pd.read_csv(os.path.join(B, d, "rekap_per_penerbangan.csv")) for d in (d1, d2)])
    k["kel"], r["kel"] = k.segmen.map(kelompok), r.segmen.map(kelompok)
    k, r = k[k.kel.notna()], r[r.kel.notna()]

    baris, O = [], {}
    for g in KEL:
        e, rr = k[k.kel == g], r[r.kel == g]
        o, u = e[e.jenis == "overshoot"], e[e.jenis == "undershoot"]
        R = float(rr.R_m.iloc[0])
        n_p = int(rr.pulsa_di_stabil.sum())
        op = o[o.pulsa_no.notna() & (o.pulsa_sesudah_mulai != "ya")]
        n_po = op.groupby(["segmen", "pulsa_no"]).ngroups
        O[g] = (e, o, n_p, n_po)
        baris.append(dict(
            kelompok=g, penerbangan=len(rr), putaran_stabil=round(rr.putaran_stabil.sum(), 1), pulsa=n_p,
            kejadian=len(e), overshoot=len(o), undershoot=len(u),
            pulsa_diikuti_overshoot=n_po, pulsa_diikuti_overshoot_pct=round(100 * n_po / n_p),
            puncak_o_median_m=round(o.puncak_m.median(), 1), puncak_o_min_m=o.puncak_m.min(),
            puncak_o_maks_m=o.puncak_m.max(), overshoot_di_atas_20m=int((o.puncak_m > 20).sum()),
            radius_terbesar_m=R + o.puncak_m.max(),
            radius_terkecil_m=(R + u.puncak_m.min()) if len(u) else "",
            pemulihan_o_median_s=round(o.durasi_s.median(), 1), pemulihan_o_min_s=o.durasi_s.min(),
            pemulihan_o_maks_s=o.durasi_s.max(), overshoot_lebih_5s=int((o.durasi_s > 5).sum()),
            roll_jenuh_saat_puncak=int((o.roll_jenuh_saat_puncak == "ya").sum()),
            overshoot_dengan_roll_jenuh=int((o.roll_jenuh_pct > 0).sum()),
            overshoot_roll_jenuh_min40pct=int((o.roll_jenuh_pct >= 40).sum()),
            nav_roll_puncak_median_deg=round(o.nav_roll_puncak_deg.median(), 1),
            nav_roll_puncak_min_deg=o.nav_roll_puncak_deg.min(), nav_roll_puncak_maks_deg=o.nav_roll_puncak_deg.max(),
            roll_aktual_maks_deg=o.roll_puncak_deg.abs().max(),
            gs_puncak_median_mps=round(o.gs_puncak_mps.median(), 1), gs_puncak_min_mps=o.gs_puncak_mps.min(),
            gs_puncak_maks_mps=o.gs_puncak_mps.max(),
            period_puncak_median_s=round(o.period_puncak_s.median(), 1),
            period_mencapai_12s=int((o.period_min_s <= 12.05).sum()),
        ))
    pd.DataFrame(baris).to_csv(os.path.join(a.o, "rekap_kelompok.csv"), index=False)

    uji = []
    for R in ("R100", "R80"):
        (e1, o1, n1, p1), (e2, o2, n2, p2) = O[R + " L1 tetap"], O[R + " L1 + fuzzy"]
        for nm, x, y in (("Mann-Whitney puncak overshoot", o1.puncak_m, o2.puncak_m),
                         ("Mann-Whitney pemulihan overshoot", o1.durasi_s, o2.durasi_s),
                         ("Mann-Whitney pemulihan semua kejadian", e1.durasi_s, e2.durasi_s)):
            uji.append(dict(radius=R, uji=nm, n1=len(x), n2=len(y), nilai="",
                            p=stats.mannwhitneyu(x, y, alternative="two-sided").pvalue))
        uji.append(dict(radius=R, uji="Fisher pulsa diikuti overshoot", n1=n1, n2=n2, nilai="%d vs %d" % (p1, p2),
                        p=stats.fisher_exact([[p1, n1 - p1], [p2, n2 - p2]])[1]))
        a5, b5 = int((o1.durasi_s > 5).sum()), int((o2.durasi_s > 5).sum())
        uji.append(dict(radius=R, uji="Fisher overshoot pemulihan > 5 s", n1=len(o1), n2=len(o2),
                        nilai="%d vs %d" % (a5, b5),
                        p=stats.fisher_exact([[a5, len(o1) - a5], [b5, len(o2) - b5]])[1]))
        gab = pd.concat([o1, o2])
        for nm, kol in (("kecepatan tanah saat puncak", "gs_puncak_mps"), ("perintah roll saat puncak", "nav_roll_puncak_deg"),
                        ("waktu pemulihan", "durasi_s")):
            rho, p = stats.spearmanr(gab[kol], gab.puncak_m)
            uji.append(dict(radius=R, uji="Spearman puncak vs " + nm, n1=len(gab), n2="", nilai=round(rho, 2), p=p))
    pd.DataFrame(uji).to_csv(os.path.join(a.o, "uji_statistik.csv"), index=False)

    pb = []
    for g in KEL:
        d = pd.concat([pd.read_csv(os.path.join(B, f, "gangguan", "respons_gangguan.csv")) for f in PULSA[g]])
        d = d[d.fase == "steady"]
        row = dict(kelompok=g, pulsa=len(d))
        for kol in ("roll_dev_maks_deg", "gs_mps", "airspeed_mps", "e_sebelum_m"):
            row.update({kol + "_median": round(d[kol].median(), 1), kol + "_min": d[kol].min(), kol + "_maks": d[kol].max()})
        pb.append(row)
    pd.DataFrame(pb).to_csv(os.path.join(a.o, "pulsa_per_kelompok.csv"), index=False)

    # Gambar 1: setiap titik = satu overshoot
    rng = np.random.default_rng(1)
    fig, ax = plt.subplots(1, 2, figsize=(10, 4.2))
    for j, (kol, yl) in enumerate((("puncak_m", "Puncak overshoot (m)"), ("durasi_s", "Waktu pemulihan ke dalam toleransi (s)"))):
        for i, g in enumerate(KEL):
            o = O[g][1]
            met = g.split(" ", 1)[1]
            x = i + rng.uniform(-0.18, 0.18, len(o))
            jenuh = (o.roll_jenuh_pct >= 40).values
            ax[j].scatter(x[~jenuh], o[kol].values[~jenuh], s=34, facecolors="none", edgecolors=WARNA[met], linewidths=1.3)
            ax[j].scatter(x[jenuh], o[kol].values[jenuh], s=34, color=WARNA[met])
            ax[j].hlines(o[kol].median(), i - 0.3, i + 0.3, color="k", lw=2)
        ax[j].set_xticks(range(4)); ax[j].set_xticklabels([g.replace(" L1", "\nL1") for g in KEL])
        ax[j].set_ylabel(yl); ax[j].grid(axis="y", alpha=0.3)
        ax[j].axvline(1.5, color="0.6", lw=0.8)
    ax[0].axhline(10, color="k", ls="--", lw=1); ax[0].text(3.45, 10.3, "toleransi 10 m", ha="right", fontsize=8)
    ax[0].set_ylim(8, 33)
    h = [plt.Line2D([], [], marker="o", ls="", mfc="none", mec="0.3", label="roll jenuh < 40% durasi"),
         plt.Line2D([], [], marker="o", ls="", color="0.3", label="roll jenuh ≥ 40% durasi"),
         plt.Line2D([], [], color="k", lw=2, label="median")]
    ax[1].legend(handles=h, fontsize=8, loc="upper left")
    fig.suptitle("Setiap kejadian overshoot pada loiter fase stabil (NAVL1_PERIOD 14 s, gangguan −300 µs × 2 s)", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(a.o, "kejadian_per_titik.png"), dpi=200); plt.close(fig)

    # Gambar 2: puncak vs perintah roll saat puncak
    fig, ax = plt.subplots(1, 2, figsize=(10, 4.2), sharey=True)
    for j, R in enumerate(("R100", "R80")):
        for met in ("L1 tetap", "L1 + fuzzy"):
            o = O[R + " " + met][1]
            ax[j].scatter(o.nav_roll_puncak_deg, o.puncak_m, s=36, color=WARNA[met], alpha=0.85,
                          label="%s (n = %d)" % (met, len(o)))
        gab = pd.concat([O[R + " L1 tetap"][1], O[R + " L1 + fuzzy"][1]])
        rho, p = stats.spearmanr(gab.nav_roll_puncak_deg, gab.puncak_m)
        ax[j].axvline(45, color="k", ls="--", lw=1); ax[j].text(44.6, 31.5, "batas kemiringan 45°", ha="right", fontsize=8)
        ax[j].axhline(10, color="k", ls=":", lw=1)
        ax[j].set_title(("Radius %s m (Spearman ρ = %.2f)" % (R[1:], rho)).replace(".", ","), fontsize=10)
        ax[j].set_xlabel("Perintah roll saat puncak (°)"); ax[j].grid(alpha=0.3); ax[j].legend(fontsize=8, loc="upper left")
        ax[j].set_xlim(20, 47); ax[j].set_ylim(8, 33)
    ax[0].set_ylabel("Puncak overshoot (m)")
    fig.tight_layout(); fig.savefig(os.path.join(a.o, "puncak_vs_roll.png"), dpi=200); plt.close(fig)
    print("selesai:", a.o)


if __name__ == "__main__":
    main()

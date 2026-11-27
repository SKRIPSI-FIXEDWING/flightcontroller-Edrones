#!/usr/bin/env python3
"""Rekap versi rata-rata (mean ± SD) dan distribusi normal loiter fase stabil, uji utama November 2026.

Permintaan penguji (sidang/semhas): selain analisis per kejadian (median, min-maks; rekap_kejadian_gabungan.py),
tampilkan juga rata-rata dan standar deviasi beserta distribusi normalnya. Kelompok dan penerbangan yang dipakai
sama persis dengan rekap_kejadian_gabungan.py (fungsi kelompok: tanpa BEBAS_* dan tanpa 14-29-40).

Masukan (tidak membaca log mentah):
  <dir>/kejadian_toleransi.csv  kejadian keluar toleransi (analyze_kejadian_toleransi.py)
  <dir>/galat_sampel.csv        galat radius fase stabil 10 Hz per segmen (analyze_kejadian_toleransi.py)
  untuk dir = kejadian_toleransi_2026-11 (R100 + R80 16 Nov) dan flight_2026-11-17/kejadian_toleransi_R80

Keluaran (folder -o, default rata_rata_2026-11):
  rata_rata_kejadian.csv   per kelompok: overshoot puncak dan waktu pemulihan (n, mean, SD, median, min, maks,
                           Shapiro-Wilk p), juga |puncak| semua kejadian
  rata_rata_galat.csv      per kelompok: galat bertanda (mean, SD), |galat| rata-rata dan RMS dari semua sampel,
                           serta mean ± SD antarpenerbangan dari |galat| rata-rata dan RMS tiap segmen
  galat_per_segmen.csv     satu baris per segmen (mean, SD, |galat| rata-rata, RMS, maks luar/dalam)
  uji_rata_rata.csv        uji t Welch L1 tetap vs L1 + fuzzy per radius
  distribusi_galat.png     histogram galat + kurva normal N(mean, SD), garis mean, ±1 SD, ±2 SD, toleransi
  distribusi_overshoot.png histogram puncak overshoot dan waktu pemulihan + kurva normal per metode
  rata_rata.md             ringkasan tabel (bahan Bab 5)

Catatan statistik: sampel galat 10 Hz saling berkorelasi (autokorelasi), jadi uji beda galat memakai nilai per
segmen (satu segmen = satu sampel), bukan per sampel 10 Hz. Distribusi kejadian umumnya miring ke kanan, jadi
mean ± SD dilaporkan berdampingan dengan median; Shapiro-Wilk p < 0,05 berarti tidak normal.

Pemakaian (dari tools/flight_analysis):
    python3 rekap_rata_rata.py
"""
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import signal, stats

from rekap_kejadian_gabungan import KEL, WARNA, kelompok

B = os.path.dirname(os.path.abspath(__file__))
DIRS = ("kejadian_toleransi_2026-11", "flight_2026-11-17/kejadian_toleransi_R80")
TOL = 10.0          # toleransi galat loiter [m]
BATAS_PULIH = 6.0   # batas waktu pemulihan [s] = pemulihan terlama L1 period tetap R100 (data mentah)
FS_HZ = 10.0        # laju cuplik galat_sampel.csv
FC_HZ = 0.5         # frekuensi potong lowpass default [Hz]
GABUNG_S = 1.0      # dua rentang di luar toleransi berjarak < 1 s = satu kejadian
PERIOD_TEKS = {"L1 tetap": "NAVL1_PERIOD 14 s", "L1 + fuzzy": "NAVL1_PERIOD 14 s, fuzzy 12–16 s"}


def ringkas(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    n = len(x)
    sw = stats.shapiro(x).pvalue if n >= 3 else np.nan
    return dict(n=n, mean=x.mean() if n else np.nan, sd=x.std(ddof=1) if n > 1 else np.nan,
                median=np.median(x) if n else np.nan, min=x.min() if n else np.nan, maks=x.max() if n else np.nan,
                shapiro_p=sw)


def welch(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    if len(a) < 2 or len(b) < 2:
        return np.nan, np.nan
    r = stats.ttest_ind(a, b, equal_var=False)
    return float(r.statistic), float(r.pvalue)


def fmt(v, d=1):
    return "–" if v is None or not np.isfinite(v) else f"{v:.{d}f}".replace(".", ",")


def lowpass(x, fc, fs=FS_HZ):
    """Butterworth orde 2, fase nol (filtfilt), frekuensi potong fc yang sama untuk semua segmen."""
    b, a_ = signal.butter(2, fc / (fs / 2))
    return signal.filtfilt(b, a_, x) if len(x) > 3 * max(len(a_), len(b)) else x


def kejadian_dari_sampel(s):
    """Kejadian keluar toleransi dari galat (terfilter) 10 Hz per segmen; jeda < GABUNG_S digabung."""
    rows = []
    for (g, seg), x in s.groupby(["kel", "segmen"], sort=False):
        t, e = x.t_s.to_numpy(), x.galat_m.to_numpy()
        idx = np.flatnonzero(np.abs(e) > TOL)
        if not len(idx):
            continue
        runs, a0, prev = [], idx[0], idx[0]
        for i in idx[1:]:
            if t[i] - t[prev] > GABUNG_S:
                runs.append((a0, prev)); a0 = i
            prev = i
        runs.append((a0, prev))
        for a0, b0 in runs:
            sl = slice(a0, b0 + 1)
            ip = a0 + int(np.argmax(np.abs(e[sl])))
            rows.append(dict(kel=g, segmen=seg, jenis="overshoot" if e[ip] > 0 else "undershoot",
                             t_mulai_s=t[a0], puncak_m=round(float(e[ip]), 2),
                             durasi_s=round(float(t[min(b0 + 1, len(t) - 1)] - t[a0]), 1),
                             berakhir_di_luar=b0 + 1 >= len(t)))
    return pd.DataFrame(rows)


def fmt_p(p, awalan=True):
    if np.isfinite(p) and p < 0.001:
        return "p < 0,001" if awalan else "< 0,001"
    return ("p = " if awalan else "") + fmt(p, 3)


def kurva_normal(ax, x, warna, label, ls="-"):
    mu, sd = np.mean(x), np.std(x, ddof=1)
    g = np.linspace(mu - 4 * sd, mu + 4 * sd, 300)
    ax.plot(g, stats.norm.pdf(g, mu, sd), color=warna, ls=ls, lw=2, label=label)
    return mu, sd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", default=os.path.join(B, "rata_rata_2026-11"))
    ap.add_argument("--fc", type=float, default=FC_HZ,
                    help="frekuensi potong lowpass [Hz], sama untuk semua data; 0 = tanpa filter")
    a = ap.parse_args()
    os.makedirs(a.o, exist_ok=True)

    s = pd.concat([pd.read_csv(os.path.join(B, d, "galat_sampel.csv")) for d in DIRS])
    rp = pd.concat([pd.read_csv(os.path.join(B, d, "rekap_per_penerbangan.csv")) for d in DIRS])
    s["kel"], rp["kel"] = s.segmen.map(kelompok), rp.segmen.map(kelompok)
    s, rp = s[s.kel.notna()].copy(), rp[rp.kel.notna()]
    s["galat_mentah_m"] = s.galat_m
    if a.fc > 0:
        s["galat_m"] = np.concatenate([lowpass(x.galat_m.to_numpy(), a.fc) for _, x in s.groupby("segmen", sort=False)])
    k = kejadian_dari_sampel(s)
    k.to_csv(os.path.join(a.o, "kejadian_terfilter.csv"), index=False)
    o = k[k.jenis == "overshoot"]
    pulsa = rp.groupby("kel").pulsa_di_stabil.sum()

    # ---- kejadian ----
    rk = []
    for g in KEL:
        for nama, x in (("puncak_overshoot_m", o[o.kel == g].puncak_m),
                        ("pemulihan_overshoot_s", o[o.kel == g].durasi_s),
                        ("puncak_abs_semua_kejadian_m", k[k.kel == g].puncak_m.abs()),
                        ("durasi_semua_kejadian_s", k[k.kel == g].durasi_s)):
            rk.append(dict(kelompok=g, besaran=nama, **{q: round(v, 3) for q, v in ringkas(x).items()}))
    rk = pd.DataFrame(rk)
    rk.to_csv(os.path.join(a.o, "rata_rata_kejadian.csv"), index=False)

    # ---- galat sampel ----
    seg = (s.groupby(["kel", "segmen"]).galat_m
           .agg(n="size", mean="mean", sd=lambda v: v.std(ddof=1),
                abs_mean=lambda v: v.abs().mean(), rms=lambda v: np.sqrt((v ** 2).mean()),
                maks_luar="max", maks_dalam="min").reset_index())
    seg["durasi_s"] = seg.n / 10.0
    seg.round(2).to_csv(os.path.join(a.o, "galat_per_segmen.csv"), index=False)
    rg = []
    for g in KEL:
        e = s[s.kel == g].galat_m.to_numpy()
        sg = seg[seg.kel == g]
        rg.append(dict(kelompok=g, segmen=len(sg), sampel_10hz=len(e), durasi_s=len(e) / 10.0,
                       galat_mean_m=e.mean(), galat_sd_m=e.std(ddof=1), skewness=stats.skew(e),
                       abs_galat_mean_m=np.abs(e).mean(), rms_m=np.sqrt((e ** 2).mean()),
                       abs_mean_antarsegmen_mean=sg.abs_mean.mean(), abs_mean_antarsegmen_sd=sg.abs_mean.std(ddof=1),
                       rms_antarsegmen_mean=sg.rms.mean(), rms_antarsegmen_sd=sg.rms.std(ddof=1),
                       sd_antarsegmen_mean=sg.sd.mean(), sd_antarsegmen_sd=sg.sd.std(ddof=1)))
    rg = pd.DataFrame(rg)
    rg.round(3).to_csv(os.path.join(a.o, "rata_rata_galat.csv"), index=False)

    # ---- uji Welch ----
    uji = []
    for R in ("R100", "R80"):
        L, F = R + " L1 tetap", R + " L1 + fuzzy"
        pas = [("puncak overshoot [m]", o[o.kel == L].puncak_m, o[o.kel == F].puncak_m),
               ("pemulihan overshoot [s]", o[o.kel == L].durasi_s, o[o.kel == F].durasi_s),
               ("|galat| rata-rata per segmen [m]", seg[seg.kel == L].abs_mean, seg[seg.kel == F].abs_mean),
               ("RMS galat per segmen [m]", seg[seg.kel == L].rms, seg[seg.kel == F].rms),
               ("SD galat per segmen [m]", seg[seg.kel == L].sd, seg[seg.kel == F].sd)]
        for nama, x, y in pas:
            t, p = welch(x, y)
            uji.append(dict(radius=R, besaran=nama, n_l1=len(x), mean_l1=x.mean(), sd_l1=x.std(ddof=1),
                            n_fuzzy=len(y), mean_fuzzy=y.mean(), sd_fuzzy=y.std(ddof=1), t_welch=t, p=p))
    uji = pd.DataFrame(uji)
    uji.round(4).to_csv(os.path.join(a.o, "uji_rata_rata.csv"), index=False)

    # ---- ringkasan per kelompok (bahan tabel utama Bab 5) ----
    rs = []
    for g in KEL:
        e, oo, sg = k[k.kel == g], o[o.kel == g], seg[seg.kel == g]
        rs.append(dict(kelompok=g, penerbangan=len(sg), durasi_stabil_s=sg.durasi_s.sum(), pulsa=int(pulsa.get(g, 0)),
                       kejadian=len(e), overshoot=len(oo), undershoot=int((e.jenis == "undershoot").sum()),
                       abs_galat_mean=sg.abs_mean.mean(), abs_galat_sd=sg.abs_mean.std(ddof=1),
                       rms_mean=sg.rms.mean(), rms_sd=sg.rms.std(ddof=1),
                       puncak_o_mean=oo.puncak_m.mean(), puncak_o_sd=oo.puncak_m.std(ddof=1),
                       pulih_o_mean=oo.durasi_s.mean(), pulih_o_sd=oo.durasi_s.std(ddof=1),
                       pulih_o_maks=oo.durasi_s.max(), pulih_o_memenuhi=int((oo.durasi_s <= BATAS_PULIH).sum())))
    pd.DataFrame(rs).round(2).to_csv(os.path.join(a.o, "ringkasan_kelompok.csv"), index=False)

    # ---- gambar ringkas mean ± SD (gambar utama Bab 5) ----
    fig, axs = plt.subplots(1, 3, figsize=(12, 4))
    panel = (("|CTE| rata-rata per penerbangan [m]", lambda g: seg[seg.kel == g].abs_mean, None),
             ("puncak overshoot [m]", lambda g: o[o.kel == g].puncak_m, (TOL, "toleransi 10 m")),
             ("waktu pemulihan overshoot [s]", lambda g: o[o.kel == g].durasi_s, (BATAS_PULIH, "batas 6 s")))
    for ax, (judul, ambil, garis) in zip(axs, panel):
        for i, g in enumerate(KEL):
            met = g.split(" ", 1)[1]
            x = ambil(g).to_numpy()
            xp = i + (i // 2) * 0.6
            ax.bar(xp, x.mean(), 0.7, color=WARNA[met], alpha=0.8, label=met if i < 2 else None)
            ax.errorbar(xp, x.mean(), yerr=x.std(ddof=1), color="k", capsize=5, lw=1.2)
            ax.text(xp, x.mean() + x.std(ddof=1) + 0.3, f"{fmt(x.mean())}\n±{fmt(x.std(ddof=1))}", ha="center",
                    va="bottom", fontsize=8)
        if garis:
            ax.axhline(garis[0], color="k", ls="--", lw=1.2, label=garis[1])
        ax.set_xticks([0.5, 3.1]); ax.set_xticklabels(["R 100 m", "R 80 m"])
        ax.set_title(judul, fontsize=10); ax.grid(axis="y", alpha=0.3)
        ax.set_ylim(0, ax.get_ylim()[1] * 1.45)
        ax.legend(fontsize=8, loc="upper left", ncol=3)
    fig.suptitle(f"Rata-rata ± SD loiter fase stabil (galat lowpass {fmt(a.fc, 1)} Hz, NAVL1_PERIOD 14 s, "
                 "gangguan −300 µs / 2 s)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(a.o, "ringkas_mean_sd.png"), dpi=200)
    plt.close(fig)

    # ---- gambar distribusi galat ----
    lim = np.ceil(max(abs(s.galat_m.min()), abs(s.galat_m.max())) / 5) * 5
    bins = np.arange(-lim, lim + 1, 1.0)
    fig, axs = plt.subplots(2, 2, figsize=(12, 8), sharex=True)
    for ax, g in zip(axs.flat, KEL):
        e = s[s.kel == g].galat_m.to_numpy()
        met = g.split(" ", 1)[1]
        ax.hist(e, bins=bins, density=True, color=WARNA[met], alpha=0.35, edgecolor="white", label="data (10 Hz)")
        mu, sd = kurva_normal(ax, e, WARNA[met], "normal N(μ, σ)")
        ax.axvline(0, color="red", lw=1.5, label="setpoint (galat 0)")
        for v in (-TOL, TOL):
            ax.axvline(v, color="k", ls="--", lw=1, label="toleransi ±10 m" if v < 0 else None)
        ax.axvline(mu, color=WARNA[met], lw=1.5)
        for kk, ls in ((1, ":"), (2, "-.")):
            for sg_ in (-1, 1):
                ax.axvline(mu + sg_ * kk * sd, color="dimgray", ls=ls, lw=1,
                           label=(f"μ ± {kk}σ" if sg_ < 0 else None))
        ax.text(0.02, 0.97, f"μ = {fmt(mu, 2)} m\nσ = {fmt(sd, 2)} m\n|galat| rata-rata = {fmt(np.abs(e).mean(), 2)} m\n"
                            f"RMS = {fmt(np.sqrt((e ** 2).mean()), 2)} m\nn = {len(e)} sampel ({fmt(len(e) / 10, 0)} s)\n"
                            f"skewness = {fmt(stats.skew(e), 2)}",
                transform=ax.transAxes, va="top", fontsize=9, bbox=dict(fc="white", ec="0.7", alpha=0.9))
        ax.set_title(f"{g}  ({PERIOD_TEKS[met]})", fontsize=10)
        ax.set_ylabel("kerapatan peluang")
        ax.grid(alpha=0.3)
    for ax in axs[1]:
        ax.set_xlabel("galat radius [m]  (+ = di luar orbit)")
    axs[0, 0].legend(fontsize=8, loc="upper right")
    fig.suptitle("Distribusi galat radius loiter fase stabil dengan gangguan −300 µs / 2 s (uji utama November 2026)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.o, "distribusi_galat.png"), dpi=150)
    plt.close(fig)

    # ---- gambar distribusi overshoot ----
    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    for j, R in enumerate(("R100", "R80")):
        for i, (col, sat, batas) in enumerate((("puncak_m", "puncak overshoot [m]", TOL),
                                               ("durasi_s", "waktu pemulihan [s]", BATAS_PULIH))):
            ax = axs[i, j]
            vals = o[o.kel.str.startswith(R + " ")][col]
            bins = np.linspace(0, vals.max() * 1.1, 14)
            teks = []
            for met in ("L1 tetap", "L1 + fuzzy"):
                x = o[o.kel == f"{R} {met}"][col].to_numpy()
                ax.hist(x, bins=bins, density=True, color=WARNA[met], alpha=0.35, edgecolor="white")
                mu, sd = kurva_normal(ax, x, WARNA[met], f"{met}: μ = {fmt(mu := x.mean())}, σ = {fmt(x.std(ddof=1))}")
                ax.axvline(mu, color=WARNA[met], lw=1.5)
                for sg_ in (-1, 1):
                    ax.axvline(mu + sg_ * sd, color=WARNA[met], ls=":", lw=1)
                teks.append(f"{met}: n = {len(x)}, median = {fmt(np.median(x))}, Shapiro p = {fmt(stats.shapiro(x).pvalue, 3)}")
            ax.axvline(batas, color="k", ls="--", lw=1,
                       label=("toleransi 10 m" if i == 0 else "batas pemulihan 5 s"))
            t, p = welch(o[o.kel == f"{R} L1 tetap"][col], o[o.kel == f"{R} L1 + fuzzy"][col])
            ax.set_ylim(0, ax.get_ylim()[1] * 1.75)
            ax.text(0.98, 0.76, "\n".join(teks) + f"\nuji t Welch {fmt_p(p)}", transform=ax.transAxes,
                    ha="right", va="top", fontsize=8, bbox=dict(fc="white", ec="0.7", alpha=0.9))
            ax.set_title(f"Radius {R[1:]} m: {sat}", fontsize=10)
            ax.set_xlabel(sat)
            ax.set_ylabel("kerapatan peluang")
            ax.legend(fontsize=8, loc="upper right")
            ax.grid(alpha=0.3)
    fig.suptitle("Distribusi kejadian overshoot loiter fase stabil (garis tebal = μ, titik-titik = μ ± σ)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.o, "distribusi_overshoot.png"), dpi=150)
    plt.close(fig)

    # ---- markdown ----
    with open(os.path.join(a.o, "rata_rata.md"), "w") as f:
        f.write("# Rekap rata-rata (mean ± SD), loiter fase stabil, uji utama November 2026\n\n"
                "Dibuat oleh `rekap_rata_rata.py`. Kelompok sama dengan `rekap_kejadian_gabungan.py`. "
                "Angka pakai koma desimal.\n\n## Kejadian overshoot\n\n"
                "| Kelompok | n | Puncak mean ± SD (m) | Median | Pemulihan mean ± SD (s) | Median | Shapiro p (puncak / pemulihan) |\n"
                "|---|---|---|---|---|---|---|\n")
        for g in KEL:
            pk = rk[(rk.kelompok == g) & (rk.besaran == "puncak_overshoot_m")].iloc[0]
            du = rk[(rk.kelompok == g) & (rk.besaran == "pemulihan_overshoot_s")].iloc[0]
            f.write(f"| {g} | {int(pk.n)} | {fmt(pk['mean'])} ± {fmt(pk.sd)} | {fmt(pk['median'])} | "
                    f"{fmt(du['mean'])} ± {fmt(du.sd)} | {fmt(du['median'])} | {fmt(pk.shapiro_p, 3)} / {fmt(du.shapiro_p, 3)} |\n")
        f.write("\n## Galat radius (semua sampel fase stabil, 10 Hz)\n\n"
                "| Kelompok | Segmen | Durasi | Galat μ ± σ (m) | \\|galat\\| rata-rata (m) | RMS (m) | "
                "\\|galat\\| antarsegmen (m) | RMS antarsegmen (m) |\n|---|---|---|---|---|---|---|---|\n")
        for _, r in rg.iterrows():
            f.write(f"| {r.kelompok} | {r.segmen} | {fmt(r.durasi_s, 0)} s | {fmt(r.galat_mean_m, 2)} ± {fmt(r.galat_sd_m, 2)} | "
                    f"{fmt(r.abs_galat_mean_m, 2)} | {fmt(r.rms_m, 2)} | {fmt(r.abs_mean_antarsegmen_mean, 2)} ± "
                    f"{fmt(r.abs_mean_antarsegmen_sd, 2)} | {fmt(r.rms_antarsegmen_mean, 2)} ± {fmt(r.rms_antarsegmen_sd, 2)} |\n")
        f.write("\n## Uji t Welch (L1 tetap vs L1 + fuzzy)\n\n| Radius | Besaran | L1 tetap | L1 + fuzzy | p |\n|---|---|---|---|---|\n")
        for _, r in uji.iterrows():
            f.write(f"| {r.radius} | {r.besaran.replace('|', chr(92) + '|')} | {fmt(r.mean_l1, 2)} ± {fmt(r.sd_l1, 2)} (n={r.n_l1}) | "
                    f"{fmt(r.mean_fuzzy, 2)} ± {fmt(r.sd_fuzzy, 2)} (n={r.n_fuzzy}) | {fmt_p(r.p, awalan=False)} |\n")
        f.write("\nUji galat memakai nilai per segmen karena sampel 10 Hz saling berkorelasi. "
                "Shapiro p < 0,05 = distribusi tidak normal, sehingga median tetap dilaporkan.\n")
    print(open(os.path.join(a.o, "rata_rata.md")).read())


if __name__ == "__main__":
    main()

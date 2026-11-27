#!/usr/bin/env python3
"""Flowchart untuk revisi penguji (27 Nov 2026), gaya hitam-putih seperti gambar Bab 3.

  flowchart_pemilihan_mf.png   alur pemilihan titik patah fungsi keanggotaan fuzzy dari data uji awal 26 Okt
  flowchart_analisis_hasil.png alur analisis hasil uji utama (lowpass, kejadian, mean ± SD, uji t Welch)

    python3 gambar_flowchart_revisi.py [-o folder]
"""
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman", "Times", "DejaVu Serif"]


def kotak(ax, x, y, w, h, teks, bentuk="kotak", fs=9.5):
    if bentuk == "terminal":
        p = FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=%.2f" % (h / 2),
                           fc="white", ec="k", lw=1.2)
    elif bentuk == "data":  # jajaran genjang
        d = 0.25
        p = plt.Polygon([(x - w / 2 + d, y + h / 2), (x + w / 2 + d, y + h / 2), (x + w / 2 - d, y - h / 2),
                         (x - w / 2 - d, y - h / 2)], closed=True, fc="white", ec="k", lw=1.2)
    else:
        p = plt.Rectangle((x - w / 2, y - h / 2), w, h, fc="white", ec="k", lw=1.2)
    ax.add_patch(p)
    ax.text(x, y, teks, ha="center", va="center", fontsize=fs, wrap=True)


def panah(ax, x0, y0, x1, y1):
    ax.annotate("", xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle="-|>", color="k", lw=1.1))


def garis(ax, xs, ys):
    ax.plot(xs, ys, color="k", lw=1.1)


def flow_mf(path):
    fig, ax = plt.subplots(figsize=(7.2, 9.6))
    ax.set_xlim(0, 10); ax.set_ylim(0, 13.4); ax.axis("off")
    W, H = 6.4, 0.78
    y = [12.9, 11.8, 10.6, 9.4, 8.2]
    kotak(ax, 5, y[0], 2.4, 0.6, "Mulai", "terminal")
    kotak(ax, 5, y[1], W, H, "Data tlog lima penerbangan L1 period tetap\n12, 13, 14, 15, 16 s (26 Oktober 2026)", "data")
    kotak(ax, 5, y[2], W, H, "Penyaringan: buang 2 sampel awal tiap segmen, interval di luar\n0,1–0,5 s, dan |Δe| > 30 m/s")
    kotak(ax, 5, y[3], W, H, "Hitung |e| dan Δe setiap sampel\n(loiter dan lintasan lurus)")
    kotak(ax, 5, y[4], W, H, "Kelompokkan: |e| ≤ 10 m (di dalam toleransi)\ndan |e| > 10 m (di luar toleransi)")
    for a, b in zip(y[:-1], y[1:]):
        panah(ax, 5, a - (0.3 if a == y[0] else H / 2), 5, b + H / 2)
    # tiga cabang
    xs, yb, wb, hb = [1.75, 5, 8.25], 6.55, 3.0, 1.55
    teks = ["|e|:\nKecil = median |e| ≤ 10 m\n(3,23 → 3 m)\nSedang = puncak di 10 m\nBesar = median |e| > 10 m\n(30,49 → 30 m)",
            "Δe (loiter, |e| ≤ 10 m):\nNol = P75 |Δe|\n(1,20 → 1,25 m/s)\nNegatif/Positif = P90 |Δe|\n(2,22 → 2,25 m/s)",
            "ΔT:\nTurun/Tetap/Naik\n= −2 / 0 / +2 s\n(period 12–16 s,\nrentang yang\nsudah diuji)"]
    garis(ax, [5, 5], [y[4] - H / 2, 7.55]); garis(ax, [xs[0], xs[2]], [7.55, 7.55])
    for x, t in zip(xs, teks):
        panah(ax, x, 7.55, x, yb + hb / 2)
        kotak(ax, x, yb, wb, hb, t, fs=8.6)
    garis(ax, [xs[0], xs[2]], [5.45, 5.45])
    for x in xs:
        garis(ax, [x, x], [yb - hb / 2, 5.45])
    y2 = [4.75, 3.55, 2.35, 1.15]
    panah(ax, 5, 5.45, 5, y2[0] + H / 2)
    kotak(ax, 5, y2[0], W, H, "Bulatkan titik patah, bentuk fungsi trapesium (a, b, c, d);\nsegitiga = trapesium dengan b = c")
    kotak(ax, 5, y2[1], W, H, "Uji keluaran pada sembilan sel aturan\ndan daerah transisi")
    kotak(ax, 5, y2[2], W, H, "Titik patah ditanam ke firmware\n(FuzzyL1TunerConfig)")
    kotak(ax, 5, y2[3], 2.4, 0.6, "Selesai", "terminal")
    for a, b in zip(y2[:-1], y2[1:]):
        panah(ax, 5, a - H / 2, 5, b + (0.3 if b == y2[-1] else H / 2))
    fig.tight_layout(); fig.savefig(path, dpi=200); plt.close(fig)


def flow_analisis(path):
    fig, ax = plt.subplots(figsize=(7.2, 9.0))
    ax.set_xlim(0, 10); ax.set_ylim(0.3, 12.6); ax.axis("off")
    W, H = 6.8, 0.82
    langkah = [
        ("Mulai", "terminal"),
        ("Log microSD / tlog setiap penerbangan uji utama", "data"),
        ("Ambil fase loiter stabil (mulai putaran kedua);\nCTE loiter e = jarak ke pusat − radius perintah", None),
        ("Cuplik ulang 10 Hz, lalu lowpass Butterworth orde 2 fase nol\nfc = 0,5 Hz (sama untuk semua penerbangan)", None),
        ("Kejadian keluar toleransi: |e| > 10 m (jeda < 1 s digabung);\novershoot bila puncak e > 0, undershoot bila e < 0", None),
        ("Hitung per penerbangan: rata-rata |CTE| dan RMS;\nper kejadian: puncak dan waktu pemulihan", None),
        ("Rata-rata ± SD per kelompok (radius × metode);\nwaktu pemulihan dibandingkan dengan batas 6 s", None),
        ("Uji t Welch L1 period tetap vs L1 + fuzzy per radius", None),
        ("Selesai", "terminal"),
    ]
    ys = [12.1 - i * 1.4 for i in range(len(langkah))]
    for i, ((t, b), yy) in enumerate(zip(langkah, ys)):
        w, h = (2.4, 0.6) if b == "terminal" else (W, H)
        kotak(ax, 5, yy, w, h, t, b)
        if i:
            hp = 0.3 if langkah[i - 1][1] == "terminal" else H / 2
            hn = 0.3 if b == "terminal" else H / 2
            panah(ax, 5, ys[i - 1] - hp, 5, yy + hn)
    fig.tight_layout(); fig.savefig(path, dpi=200); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "gambar_revisi_penguji"))
    a = ap.parse_args()
    os.makedirs(a.o, exist_ok=True)
    flow_mf(os.path.join(a.o, "flowchart_pemilihan_mf.png"))
    flow_analisis(os.path.join(a.o, "flowchart_analisis_hasil.png"))
    print("->", a.o)


if __name__ == "__main__":
    main()

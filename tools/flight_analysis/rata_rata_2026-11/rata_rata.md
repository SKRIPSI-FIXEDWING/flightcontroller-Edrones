# Rekap rata-rata (mean ± SD), loiter fase stabil, uji utama November 2026

Dibuat oleh `rekap_rata_rata.py`. Kelompok sama dengan `rekap_kejadian_gabungan.py`. Angka pakai koma desimal.

## Kejadian overshoot

| Kelompok | n | Puncak mean ± SD (m) | Median | Pemulihan mean ± SD (s) | Median | Shapiro p (puncak / pemulihan) |
|---|---|---|---|---|---|---|
| R100 L1 tetap | 7 | 19,4 ± 7,2 | 17,1 | 4,1 ± 1,7 | 4,2 | 0,406 / 0,153 |
| R100 L1 + fuzzy | 14 | 14,3 ± 3,5 | 12,9 | 2,1 ± 1,3 | 1,8 | 0,166 / 0,448 |
| R80 L1 tetap | 28 | 14,4 ± 2,1 | 14,2 | 2,5 ± 0,7 | 2,5 | 0,488 / 0,679 |
| R80 L1 + fuzzy | 17 | 20,8 ± 5,0 | 22,3 | 4,7 ± 1,7 | 5,2 | 0,448 / 0,104 |

## Galat radius (semua sampel fase stabil, 10 Hz)

| Kelompok | Segmen | Durasi | Galat μ ± σ (m) | \|galat\| rata-rata (m) | RMS (m) | \|galat\| antarsegmen (m) | RMS antarsegmen (m) |
|---|---|---|---|---|---|---|---|
| R100 L1 tetap | 4 | 203 s | 1,12 ± 8,80 | 7,00 | 8,86 | 6,93 ± 1,24 | 8,62 ± 1,96 |
| R100 L1 + fuzzy | 5 | 336 s | 2,00 ± 5,99 | 4,91 | 6,31 | 4,85 ± 1,04 | 6,15 ± 1,20 |
| R80 L1 tetap | 5 | 272 s | 5,24 ± 5,71 | 5,92 | 7,75 | 6,00 ± 0,76 | 7,80 ± 0,80 |
| R80 L1 + fuzzy | 5 | 348 s | 5,58 ± 8,31 | 7,76 | 10,00 | 7,83 ± 0,79 | 10,04 ± 1,11 |

## Uji t Welch (L1 tetap vs L1 + fuzzy)

| Radius | Besaran | L1 tetap | L1 + fuzzy | p |
|---|---|---|---|---|
| R100 | puncak overshoot [m] | 19,41 ± 7,17 (n=7) | 14,29 ± 3,46 (n=14) | 0,114 |
| R100 | pemulihan overshoot [s] | 4,10 ± 1,67 (n=7) | 2,13 ± 1,30 (n=14) | 0,021 |
| R100 | \|galat\| rata-rata per segmen [m] | 6,93 ± 1,24 (n=4) | 4,85 ± 1,04 (n=5) | 0,037 |
| R100 | RMS galat per segmen [m] | 8,62 ± 1,96 (n=4) | 6,15 ± 1,20 (n=5) | 0,081 |
| R100 | SD galat per segmen [m] | 8,39 ± 2,01 (n=4) | 5,77 ± 1,27 (n=5) | 0,074 |
| R80 | puncak overshoot [m] | 14,45 ± 2,10 (n=28) | 20,83 ± 5,04 (n=17) | < 0,001 |
| R80 | pemulihan overshoot [s] | 2,48 ± 0,72 (n=28) | 4,66 ± 1,67 (n=17) | < 0,001 |
| R80 | \|galat\| rata-rata per segmen [m] | 6,00 ± 0,76 (n=5) | 7,83 ± 0,79 (n=5) | 0,006 |
| R80 | RMS galat per segmen [m] | 7,80 ± 0,80 (n=5) | 10,04 ± 1,11 (n=5) | 0,008 |
| R80 | SD galat per segmen [m] | 5,59 ± 0,46 (n=5) | 8,17 ± 1,00 (n=5) | 0,002 |

Uji galat memakai nilai per segmen karena sampel 10 Hz saling berkorelasi. Shapiro p < 0,05 = distribusi tidak normal, sehingga median tetap dilaporkan.

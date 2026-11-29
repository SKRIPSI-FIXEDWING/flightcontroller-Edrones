# Fuzzy Mamdani untuk periode L1 (`fc::fuzzyMamdaniL1`)

Ditambahkan 2026-11-17. Pilihan kedua di samping fuzzy Sugeno
(`docs/navigasi/fuzzy-sugeno-l1.md`) untuk menyetel **periode L1** selama mode AUTO dari
jarak ke garis lintasan (\|e\|) dan laju perubahannya (d\|e\|/dt). Fuzzy tidak
menggantikan L1: L1 tetap menghitung perintah belok, fuzzy hanya memilih
periodenya.

Latar: hasil terbang 16–17/11/2026 dengan Sugeno belum memperlihatkan beda yang
jelas terhadap L1 tetap, sehingga metode inferensi kedua ditambahkan untuk
dibandingkan. Mamdani memakai **masukan, himpunan masukan, dan rule base yang
sama persis** dengan Sugeno (Tabel 3.6 proposal). Yang berbeda hanya bentuk
konsekuen dan cara defuzzifikasi.

## 1. Cara pakai

Param `FUZZY_ENABLE` (Mission Planner, berlaku langsung tanpa reboot, tersimpan
di EEPROM):

| Nilai | Mode |
|---|---|
| 0 (bawaan) | L1 konvensional, periode tetap `NAVL1_PERIOD` |
| 1 | L1 + fuzzy **Sugeno** (periode 11–19 s) |
| 2 | L1 + fuzzy **Mamdani** (periode 11–19 s) |

Di luar AUTO dan sesudah misi selesai, periode selalu `NAVL1_PERIOD` (sama
dengan Sugeno). Cek nilai `FUZZY_ENABLE` di Mission Planner sebelum setiap
terbang.

**Log SD** (`docs/komunikasi/flight-log-csv.md`): sejak 28/11/2026 (tag
`EXP_V8_LOG_METODE_FUZZY_20261128`) kolom `fuzzy_on` mencatat metode per sampel:
0 = L1 tetap, 1 = Sugeno, 2 = Mamdani. Pergantian `FUZZY_ENABLE` di tengah terbang
langsung terlihat di kolom ini. Log sebelum tanggal itu bernilai 1 untuk Sugeno
**dan** Mamdani; bedakan lewat baris `# EFFECTIVE ... fuzzy_enable=` (1 atau 2). Kolom `l1_period_s` dan `fuzzy_z` (periode = 15 + 4·`fuzzy_z`)
berlaku sama.

## 2. Apa yang sama dan apa yang beda dengan Sugeno

| Langkah | Sugeno | Mamdani |
|---|---|---|
| 0. Normalisasi | e_fn = clip(\|e\|/20, 0, 1); de_fn = clip(d\|e\|/dt / 13, −1, 1) | sama |
| 1. Fuzzifikasi | Kecil/Sedang/Besar dan Negatif/Zero/Positif | sama |
| 2. Rule base | Tabel 3.6 | sama (tabel `kRuleC` yang sama) |
| 3. Inferensi | α = min(μ_e, μ_de) | α = min(μ_e, μ_de) |
| Konsekuen | konstanta c (+1/0/−1) | himpunan fuzzy segitiga pada sumbu z |
| Implikasi | tidak ada | potong himpunan keluaran setinggi α (min) |
| Agregasi | tidak ada | max per himpunan keluaran |
| 4. Defuzzifikasi | z = Σα·c / Σα | z = centroid daerah hasil agregasi |
| Periode | 15 + 4·z | 15 + 4·z |

## 3. Himpunan keluaran

Sumbu z berjangkauan −2…+2. Tiga himpunan segitiga, setengah lebar 1,
puncaknya di konstanta c milik Sugeno:

```
Agresif : puncak z = −1  (kaki −2 dan 0)   -> periode 11 s
Sedang  : puncak z =  0  (kaki −1 dan 1)   -> periode 15 s
Halus   : puncak z = +1  (kaki  0 dan 2)   -> periode 19 s
```

Semesta sengaja dilebarkan ke −2…2. Dengan semesta −1…1, himpunan di tepi
terpotong sehingga centroid hasil penuh hanya −2/3 atau +2/3 (periode 12,3 atau
17,7 s, bukan 11 atau 19 s). Dengan semesta −2…2 centroid satu himpunan penuh
tepat di puncaknya, jadi sembilan sel Tabel 3.6 di titik pusat himpunan masukan
tetap memberi 19 / 15 / 11 s seperti Sugeno.

## 4. Rule base (Tabel 3.6)

Baris = \|e\|, kolom = d\|e\|/dt (Negatif = mendekati garis, Positif = menjauhi):

| \|e\| \ d\|e\|/dt | Negatif | Zero | Positif |
|---|---|---|---|
| Kecil | Halus | Halus | Sedang |
| Sedang | Sedang | Sedang | Agresif |
| Besar | Sedang | Agresif | Agresif |

Indeks himpunan keluaran tiap aturan diturunkan dari `kRuleC` (k = c + 1), jadi
Sugeno dan Mamdani tidak pernah memakai tabel yang berbeda. Agregasi per
himpunan keluaran:

```
Halus   = max(α_KecilNegatif, α_KecilZero)
Sedang  = max(α_KecilPositif, α_SedangNegatif, α_SedangZero, α_BesarNegatif)
Agresif = max(α_SedangPositif, α_BesarZero, α_BesarPositif)
```

## 5. Defuzzifikasi (centroid diskret)

Kurva keluaran di titik x pada sumbu z:

```
mu(x) = max_k( min( agg[k], tri_k(x) ) ),   tri_k(x) = max(0, 1 − |x − (k−1)|)
```

dihitung di 81 titik (langkah 0,05 dari −2 sampai 2):

```
z = Σ mu(x)·x / Σ mu(x)      (dibatasi −1…1)
periode = 15 + 4·z
```

Biaya per siklus: 81 × 3 evaluasi segitiga, kecil untuk Teensy 4.1. Tanpa
alokasi memori dan tanpa library.

## 6. Kode dan alur

| File | Isi |
|---|---|
| `include/navigation/FuzzySugenoL1.h` | deklarasi `fuzzyMamdaniL1()`, kelas `FuzzySugenoL1` (juga memilih metode) |
| `src/navigation/FuzzySugenoL1.cpp` | `fuzzyMamdaniL1()` dan `FuzzySugenoL1::update()` |
| `src/storage/Params.cpp`, `include/storage/Params.h` | `FUZZY_ENABLE` bertambah rentang 0…2 |
| `test/host/test_fuzzy_sugeno_l1.cpp` | uji Mamdani (bagian 8) |

`FuzzySugenoL1::update()` memilih: `FUZZY_ENABLE >= 1,5` memanggil
`fuzzyMamdaniL1()`, `>= 0,5` memanggil `fuzzySugenoL1()`, selain itu periode
tetap. Alur di `ModeAuto::_update()` tidak berubah (fuzzy dipanggil sesudah
`navigate()`, periode terpakai siklus berikutnya).

Konstanta desain (`kEMax` 20 m, `kDeMax` 13 m/s, `kP0` 15 s, `kS` 4 s, `kRuleC`)
dipakai bersama oleh kedua metode.

## 7. Perilaku yang diharapkan

Perkiraan periode sepanjang gangguan 300 µs (nilai masukan diperkirakan dari
bentuk CTE di laporan 16/11; bukan hasil log SD):

| Fase | (e m, d\|e\|/dt m/s) | Sugeno | Mamdani |
|---|---|---|---|
| Tenang sebelum gangguan | 3, 0 | 19,00 | 19,00 |
| CTE naik | 6, +3 | 15,97 | 16,06 |
| | 8, +4 | 14,51 | 14,46 |
| | 13, +3 | 11,89 | 12,75 |
| Puncak | 17, +0,5 | 11,00 | 11,00 |
| Kembali ke garis | 15, −3 | 12,85 | 12,88 |
| | 10, −4 | 15,00 | 15,00 |
| | 6, −3 | 17,86 | 17,86 |
| Belok E2, menjauh | 25, +4 | 11,00 | 11,00 |
| Belok E2, kembali | 20, −4 | 13,46 | 13,37 |

Selisih maksimum \|Mamdani − Sugeno\| di seluruh semesta (\|e\| 0–50 m,
d\|e\|/dt −25…25 m/s) hanya **1,0 s**. Contoh B proposal (e = 11,75 m,
d\|e\|/dt = −5,08 m/s): Sugeno 14,39 s, Mamdani 13,89 s.

## 8. Pengujian

Uji di laptop (dari root repo), mencakup Sugeno dan Mamdani:

```bash
g++ -std=c++17 -Iinclude test/host/test_fuzzy_sugeno_l1.cpp src/navigation/FuzzySugenoL1.cpp -o test_fuzzy && ./test_fuzzy
```

Yang diuji untuk Mamdani:
1. Sembilan sel Tabel 3.6 di titik pusat memberi 19 / 15 / 11 s (toleransi 0,02 s).
2. Seluruh semesta: periode selalu 11–19 s, selisih terhadap Sugeno < 4 s
   (terukur 1,0 s).
3. Contoh B: 13,89 s (batas uji 13–15,5 s).
4. Saklar: `FUZZY_ENABLE` 2 = Mamdani, 1 = Sugeno, 0 = periode tetap.

Status (17/11/2026): uji laptop lulus dan `pio run` (Teensy 4.1) sukses.
**Belum** diuji bangku di hardware dan belum diterbangkan.

## 9. Hal yang perlu diperhatikan

1. **Rule base sama berarti hasilnya mirip Sugeno** (selisih ≤ 1 s). Bila
   masalah ada di rule base, Mamdani tidak akan memperbaikinya. Hasil terbang
   17/11 dengan Tabel 3.6 menunjukkan waktu menetap dan lewat sisi seberang di
   belok lebih buruk daripada L1 tetap di 3 dari 4 pasangan, dengan dugaan
   penyebab periode 19 s saat \|e\| kecil (belum dibuktikan karena `l1_period_s`
   belum dilampirkan). Itu bagian rule base, bukan metode inferensi.
2. **Perbandingan adil** antara L1 tetap, Sugeno, dan Mamdani membutuhkan
   minimal 3 terbang per metode pada gangguan 300 µs, kondisi awal serupa
   (\|CTE\| < 1 m, IAS 17–19 m/s), bergantian agar angin merata, dengan
   `LOGxxx.CSV` untuk membuktikan periode terukur. Variasi antar-terbang L1
   tetap sendiri sekitar 5 m, jauh lebih besar dari selisih periode Sugeno dan
   Mamdani.
3. **Tidak ada pembatas laju perubahan periode** (sama dengan Sugeno).
4. **Mengubah himpunan keluaran** (bentuk, lebar, semesta) mengubah jangkauan
   periode efektif. Bila semesta diperkecil, jangkauan ikut menyempit (bagian 3).
5. **Nilai `FUZZY_ENABLE` setelah flash** bisa terbawa dari EEPROM lama; selalu
   cek di Mission Planner. Build tag: `EXP_V7_MAMDANI_TABEL36_20261117`.

# Injeksi gangguan roll (`fc::DisturbanceInjector`)

Untuk eksperimen skripsi *path-following pada kondisi gangguan eksternal*
(proposal 1.3: gangguan diberikan manual lewat remote controller). Di branch
ini injektor hanya aktif di **AUTO** (branch ini belum punya mode LOITER).

- 2026-10-25: versi pertama, dipicu stick roll (dua level ±125/±250 µs, lama
  = selama stick ditahan, maks 3 s), hanya di AUTO.
- **2026-10-26: dipicu switch CH7, satu pulsa tetap per pemicu.** Dibawa ke
  branch ini 2026-11-14 (dari `coba-cek-mode-loiter`). Alasan: gangguan dari stick bergantung tangan pilot (besar dan
  lamanya tidak pernah persis sama antar run), padahal perbandingan L1 tetap
  vs L1 + fuzzy butuh gangguan yang identik.

Kode: `include/control/DisturbanceInjector.h`, `src/control/DisturbanceInjector.cpp`,
`Actuator::writeAttitude(..., aileron_disturbance_us)`, `ModeAuto::_update()`. Uji unit: `test/host/test_disturbance_injector.cpp`.

## Cara kerja

Selama `DIST_ENABLE = 1`, setiap perpindahan switch **CH7 (ch[6]) dari RENDAH
ke TINGGI** menyuntik **satu pulsa** gangguan:

| Param | Default | Arti |
|---|---|---|
| `DIST_ENABLE` | 0 | 1 = gangguan boleh dipicu |
| `DIST_US` | 250 | besar pulsa, µs, **bertanda** (+ = roll kanan, − = roll kiri), dibatasi ±400 |
| `DIST_MS` | 2000 | lama pulsa, ms, dibatasi 3000 |

- CH7 **RENDAH** = < 1300 µs, **TINGGI** = > 1700 µs (`kDistSwitchLowUs/HighUs`).
- Besar dan lama pulsa **dikunci saat pulsa mulai**, dan pulsa berjalan
  penuh selama `DIST_MS` walaupun switch dikembalikan. Jadi setiap pemicu
  menghasilkan gangguan yang sama persis.
- Offset ditambahkan ke perintah aileron **sesudah** kendali sikap dan
  **sebelum** cermin diferensial (sama seperti stick di mode manual). Di log,
  `ail_out_us − ail_cmd_us` bernilai negatif untuk `dist_us > 0`.
- Arah gangguan dinyatakan dengan tanda `DIST_US` (+ roll kanan, − roll kiri).
  Tetapkan urutan arah yang sama untuk run L1 tetap dan L1 + fuzzy.

## Aturan keselamatan (semuanya dipaksa di dalam kelas)

1. **Mati kecuali `DIST_ENABLE = 1`** (default 0, berlaku live). Set 0 dari
   Mission Planner menghentikan pulsa seketika.
2. **Hanya di AUTO, ARMED, sinyal RC hidup.** Salah satu hilang →
   pulsa berhenti pada siklus itu juga.
3. **CH7 harus RENDAH ≥ 300 ms** (`kDistSwitchLowHoldMs`) setelah masuk mode
   atau setelah pulsa selesai, baru perpindahan ke TINGGI dihitung. Switch
   yang sudah TINGGI saat mode aktif tidak melakukan apa-apa; menahan TINGGI
   tidak memicu ulang.
4. Kanal yang tidak dipasang ke switch mengambang di sekitar 1500
   (`Radio::decodeModeSwitch()`), jadi tidak pernah RENDAH maupun TINGGI dan
   tidak bisa memicu.
5. Pilot selalu bisa membatalkan dengan ganti mode (pulsa langsung berhenti).

## Log

- Kolom `dist_on`, `dist_us`, `ail_cmd_us`, `ail_out_us`; kanal CH7 di `ch7`.
- Event `#EVENT,<ms>,DIST_ON,+250` dan `#EVENT,<ms>,DIST_OFF`.
- `DIST_ENABLE`, `DIST_US`, `DIST_MS` tercatat di header `# PARAM`.

## Prosedur pakai

**Persiapan remote:** pasang switch 2 posisi ke CH7 (kanal ini TIDAK dipakai
untuk mode terbang; mode tetap dari CH6) (mis. SA/SD di radio
EdgeTX), pastikan nilainya < 1300 di bawah dan > 1700 di atas (lihat tab
Radio/Mission Planner atau kolom `ch7` di log).

**Uji darat (propeller dilepas, FC di-ARM, servo terlihat):**
1. `DIST_ENABLE = 1`, `DIST_US = 250`, `DIST_MS = 2000`, masuk AUTO
   (butuh misi valid dan GPS).
2. CH7 RENDAH ≥ 1 detik, lalu TINGGI: aileron harus bergeser ±250 µs selama
   2 detik lalu kembali sendiri. **Arah gerak permukaan harus sama dengan
   stick roll kanan di mode manual.** Jika terbalik, jangan terbang.
3. Kembalikan CH7 ke RENDAH di tengah pulsa: pulsa tetap selesai 2 detik.
4. Tahan CH7 TINGGI: tidak ada pulsa kedua. Ganti mode saat pulsa: langsung
   berhenti. `DIST_ENABLE = 0`: langsung berhenti.
5. Periksa log SD: event `DIST_ON/OFF`, `dist_us`, `ail_out_us − ail_cmd_us`.

**Saat terbang:** run tanpa gangguan → `DIST_ENABLE = 0`. Run gangguan →
`DIST_ENABLE = 1`, pilot memindah CH7 ke TINGGI pada titik uji yang disepakati
(sama untuk L1 tetap dan L1 + fuzzy), lalu kembali ke RENDAH sebelum pemicu
berikutnya.

## Mode otomatis (`DIST_ENABLE = 2`, 2026-11-15)

Untuk perbandingan L1 tetap vs L1 + fuzzy: **CH7 tidak dipakai**. Program
(`fc::DisturbanceScript`) menembak sendiri satu pulsa tiap kejadian di tempat
yang tetap pada rute, sehingga kedua metode menerima gangguan identik.

Skema dan gambar skenario terbaru: lihat bagian [Skenario gangguan otomatis](#skenario-gangguan-otomatis-versi-16-november-2026) di bawah.

Cara pakai: `DIST_ENABLE = 2`, `DIST_FLT = nomor penerbangan (1..5)`,
`DIST_MS = 2000`, lalu terbang AUTO seperti biasa. Urutan dimulai dari
kejadian 1 setiap masuk AUTO. Berhenti: ganti mode dari AUTO, DISARM, RC hilang,
atau `DIST_ENABLE` bukan 2. **Setelah terbang set `DIST_ENABLE = 0`** (kalau
tidak, setiap AUTO berikutnya akan menembak lagi).

Skenario dikenali dari jumlah item misi (`wp_sum`): 4 = Skenario 1 (3 WP),
7 = Skenario 2 (6 WP). Ukuran lain atau `DIST_FLT` di luar tabel: tidak ada gangguan.

Amplitudo urut (diubah 2026-11-16, sebelumnya 125/250 µs dengan campuran searah/berlawanan):
A1 = +150, A2 = −150, A3 = +300, A4 = −300, A5 = +300 µs.
- **Lurus:** tanda mutlak (+ roll kanan, − roll kiri), jadi ada gangguan kanan dan kiri.
- **Belok:** hanya besar |Ak| yang dipakai, arahnya **selalu berlawanan arah belok**
  (belok kiri → roll kanan, belok kanan → roll kiri); tidak ada gangguan searah belok.
  Arah belok dari `next_turn_angle_deg`.
- Durasi semua pulsa = `DIST_MS` = 2000 ms. `DIST_US` tidak dipakai di mode ini.

| Skenario | `DIST_FLT` | Urutan kejadian (belok selalu berlawanan, hanya besarnya dari Ak) |
|---|---|---|
| S1 | k = 1..5 | L1 lurus (Ak bertanda) di 90 m dari WP1; B2 belok saat WP2 diklaim (\|Ak\|) |
| S2 | 1 | L1 (A1 = +150) di 70 m; B3 (150) saat WP3 diklaim; B5 (150) saat WP5 diklaim |
| S2 | 2 | L1 (A2 = −150); B3 (300); B5 (300) |
| S2 | 3 | L1 (A3 = +300); B3 (300); L5 (A4 = −300) di 135 m dari WP5 |
| S2 | 4 | L1 (A5 = +300) |

Tabel S1 per terbang (3 WP, belok WP2 = kiri, jadi gangguan belok selalu +, roll kanan):

| `DIST_FLT` | Lurus L1 | Belok B2 |
|---|---|---|
| 1 | +150 | +150 |
| 2 | −150 | +150 |
| 3 | +300 | +300 |
| 4 | −300 | +300 |
| 5 | +300 | +300 |

Aturan tiap kejadian:

- **Lurus:** menembak bila pesawat di leg slot dan sudah menempuh >= posisi slot,
  **tanpa syarat tenang** (dihapus 2026-11-17). Bila slot sudah lewat (lebih dari batas akhir
  150 m, atau 190 m untuk L5) atau leg sudah lewat: dilewati (SKIP alasan 2), tidak dikejar.
- **Belok:** menembak saat WP diklaim (leg berganti), **tanpa syarat tenang** (dihapus 2026-11-16);
  hanya dilewati bila arah belok tidak diketahui (alasan 5) atau leg tidak berurutan (alasan 4).
- Pulsa dihentikan bila `|e|` > 45 m (lurus) atau > 60 m (belok); dicatat sebagai SKIP alasan 3.
  Angka 60 m untuk belok dipertahankan (2026-11-16). Ambang ini hanya mengatur
  gangguan (offset menjadi 0); kendali L1 dan attitude tidak terpengaruh.
- `along_m` (jarak di leg) dihitung dari posisi pesawat terhadap WP sebelumnya, bukan dari
  `distance_next_wp`. Dulu memakai `distance_next_wp` yang basi di siklus pertama setelah WP
  diklaim sehingga event lurus L1 selalu dilewati (SKIP alasan 1); lihat
  `../SKRIPSI/03_REVISI_SIDANG/arsip/catatan-perbaikan-gangguan-otomatis.md`.
- Konstanta: `kDistCalm*`, `kDistAbort*` di `FC_Config.h`; tabel di `src/control/DisturbanceScript.cpp`.

Log: `#EVENT,<ms>,DIST_ON,+150,E<id>` (id = urutan kejadian di tabel),
`DIST_OFF`, dan `#EVENT,<ms>,DIST_SKIP,E<id>,reason=<n>` (1 tidak dipakai lagi,
2 slot lewat, 3 dibatalkan |e| besar, 4 tidak ada pergantian leg, 5 arah belok tidak diketahui).
Kolom CSV tidak berubah.

Uji unit: `test/host/test_disturbance_script.cpp`.

## Skenario gangguan otomatis (versi 16 November 2026)

Dokumen ini menggantikan skema lama (125/250 µs, belok searah atau berlawanan). Aturan di sini sesuai kode saat ini (`src/control/DisturbanceScript.cpp`) dan sudah dipakai pada 5 terbang 16 Nov 2026.

### Aturan yang disepakati

| Item | Nilai |
|---|---|
| Besar gangguan | **150 µs** (ringan) dan **300 µs** (sedang) |
| Durasi tiap pulsa | **2000 ms** (`DIST_MS`) |
| Leg lurus | tanda mutlak: **+ = roll kanan, − = roll kiri** (ada gangguan ke kanan dan ke kiri) |
| Belok | hanya besar |A| yang dipakai; arah **selalu berlawanan arah belok** (belok kiri → roll kanan, belok kanan → roll kiri). Tidak ada gangguan searah belok |
| Param terbang | `DIST_ENABLE = 2`, `DIST_FLT` = nomor terbang, `DIST_MS = 2000` |
| Ambang batal | pulsa dihentikan bila \|CTE\| > 45 m (lurus) atau > 60 m (belok). Hanya memengaruhi gangguan, bukan kendali |
| Syarat mulai | **lurus:** menembak begitu pesawat menempuh posisi slot di leg itu. **Belok:** menembak saat WP diklaim. **Tidak ada syarat tenang** di keduanya (dihapus 16–17 Nov 2026) |

Amplitudo urut: A1 = +150, A2 = −150, A3 = +300, A4 = −300, A5 = +300 µs. Di belok hanya |A| yang dipakai, arahnya otomatis dari sudut belok.
Tiap masuk AUTO urutan dimulai dari kejadian 1. Keluar dari AUTO mereset skrip. `DIST_FLT` bisa diganti dari udara (berlaku langsung).

### Skenario 3 waypoint (HOME + WP1..WP3)

Dikenali dari jumlah item misi `wp_sum = 4`. Rute yang dipakai terbang: leg WP1→WP2 sepanjang 300 m, leg WP2→WP3 sepanjang 300 m, belok kiri 47° di WP2.

![Peta 3 WP](gambar-skenario-gangguan/s1_peta_3wp.png)

| Kejadian | Lokasi | Syarat tembak |
|---|---|---|
| E1 (lurus) | leg WP1→WP2, mulai 90 m dari WP1, batas akhir 150 m | di leg itu, sudah menempuh 90 m |
| E2 (belok) | saat WP2 diklaim | hanya klaim WP2 (tanpa syarat tenang) |

![Gangguan per terbang 3 WP](gambar-skenario-gangguan/s1_gangguan_per_terbang_3wp.png)

| `DIST_FLT` | E1 lurus (µs) | E2 belok (µs, belok kiri) |
|---|---|---|
| 1 | +150 (kanan) | +150 (roll kanan) |
| 2 | −150 (kiri) | +150 (roll kanan) |
| 3 | +300 (kanan) | +300 (roll kanan) |
| 4 | −300 (kiri) | +300 (roll kanan) |
| 5 | +300 (kanan), ulangan F3 | +300 (roll kanan) |

Catatan: karena belok WP2 ke kiri dan belok selalu berlawanan, E2 semua terbang bertanda +.

### Skenario 6 waypoint (HOME + WP1..WP6)

Dikenali dari `wp_sum = 7`. Geometri di gambar adalah lintasan 6 WP yang dipakai pada 30 Okt 2026 (leg 350 m dan 200 m bergantian, belok sekitar ±90°). Arah belok dihitung dari rute: WP2 kiri 91°, WP3 kiri 91°, WP4 kanan 88°, WP5 kanan 91°. Bila misi 6 WP yang dipakai nanti berbeda, tanda E2 tetap otomatis berlawanan belok, tetapi arah di gambar perlu disesuaikan.

![Peta 6 WP](gambar-skenario-gangguan/s2_peta_6wp.png)

| Kejadian | Lokasi | Arah belok → arah gangguan |
|---|---|---|
| L1 (lurus) | leg WP1→WP2, 70 m dari WP1 (batas 150 m) | tanda mutlak |
| B3 (belok) | saat WP3 diklaim | belok kiri → roll **kanan** (+) |
| B5 (belok) | saat WP5 diklaim | belok kanan → roll **kiri** (−) |
| L5 (lurus) | leg WP5→WP6, 135 m dari WP5 (batas 190 m) | tanda mutlak |

![Gangguan per terbang 6 WP](gambar-skenario-gangguan/s2_gangguan_per_terbang_6wp.png)

| `DIST_FLT` | L1 (µs) | B3 (µs) | B5 (µs) | L5 (µs) |
|---|---|---|---|---|
| 1 | +150 | +150 | −150 | – |
| 2 | −150 | +300 | −300 | – |
| 3 | +300 | +300 | – | −300 |
| 4 | +300 | – | – | – |

Tanda B3 dan B5 adalah hasil, bukan angka yang diprogram: besar diambil dari A, arah dari belok (|A| = 150 untuk F1, 300 untuk F2 dan F3). `DIST_FLT = 5` tidak didefinisikan di skenario 6 WP (tidak ada gangguan).

### Logika skrip

![Logika skrip](gambar-skenario-gangguan/logika_skrip_gangguan.png)

Kode alasan lewati (`DIST_SKIP,E<id>,reason=n` di CSV SD): 1 tidak dipakai lagi (syarat tenang dihapus), 2 slot lewat, 3 dibatalkan karena \|CTE\| besar, 4 tidak ada pergantian leg, 5 arah belok tidak diketahui.

### Status dan catatan

- **Terbang 16 Nov 2026 (3 WP, L1 tetap 15 s):** semua E1 dan E2 menembak kecuali E2 di F4, yang dilewati karena tidak tenang (CTE 5,3–7,4 m saat WP2 diklaim). Lihat `../SKRIPSI/05_ANALISIS/hasil/2026-11-16/2_L1tetap_dengan_gangguan/laporan-5-terbang-gangguan-16-nov.md`.
- **Diubah 16 Nov 2026 setelah terbang tadi:** syarat tenang untuk gangguan belok (E2, B3, B5) dihapus. Gangguan belok menembak setiap WP diklaim, jadi pemicunya sama untuk L1 tetap dan L1 + fuzzy. Data terbang tadi tetap sah (F1, F2, F3, F5 sudah tenang saat klaim; F4 tidak mendapat E2).
- **Diubah 17 Nov 2026:** syarat tenang untuk gangguan lurus (E1, L1, L5) juga dihapus, setelah terbang 6 WP pertama (log 2026-11-17 11-08-24): L1 dilewati karena CTE 5,1–9,0 m sepanjang leg (0 dari 110 sampel dalam ±5 m). Sekarang gangguan lurus menembak begitu posisi slot tercapai.
- Skenario 6 WP dengan aturan baru sudah diterbangkan: L1 tetap (17 dan 25 Nov 2026), L1 + fuzzy Sugeno (25 Nov 2026), L1 + fuzzy Mamdani (28 Nov 2026). Data di `../SKRIPSI/04_DATA_TERBANG/`.
- Gambar lama di `../SKRIPSI/05_ANALISIS/hasil/2026-11-15_gangguan/flight_2026-11-15_gangguan_5x/` (`30_skema_dist_flt.png`, `31_logika_skrip.png`) memakai aturan lama dan sudah usang.
- Gambar ada di `gambar-skenario-gangguan/` (di sebelah dokumen ini); dibuat dengan skrip sementara, bukan bagian repo.

## Batasan

- Besar gangguan dinyatakan dalam µs servo; efek aerodinamikanya (derajat
  permukaan ≈ µs ÷ 11,4) bergantung kecepatan. Laporkan kecepatan tiap run.
- Gangguan hanya pada aileron (roll); tidak ada pada GUIDED/FBWA/RTL.
- Belum diuji di hardware (lihat prosedur di atas).

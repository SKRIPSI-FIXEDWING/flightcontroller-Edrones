# Dokumentasi firmware flight controller Edrones

Satu dokumen per modul. Skrip analisis, hasil terbang, dan tulisan skripsi ada di
luar repo, di `../SKRIPSI` (lihat `../SKRIPSI/README.md`).

## Sistem

| Dokumen | Isi | Kode |
|---|---|---|
| [main-integration.md](sistem/main-integration.md) | Urutan setup/loop, penjadwalan task | `src/main.cpp` |
| [modes.md](sistem/modes.md) | Mode terbang fixed-wing | `src/modes/` |
| [params.md](sistem/params.md) | Parameter EEPROM, daftar nama param | `src/storage/Params.cpp` |
| [buzzer.md](sistem/buzzer.md) | Buzzer | `src/vehicle/Buzzer.cpp` |

## Sensor

| Dokumen | Isi | Kode |
|---|---|---|
| [imu-bno055.md](sensor/imu-bno055.md) | IMU BNO055 | `src/drivers/Imu.cpp` |
| [barometer-ms5611.md](sensor/barometer-ms5611.md) | Barometer MS5611 | `src/drivers/Barometer.cpp` |
| [airspeed-ms5525dso.md](sensor/airspeed-ms5525dso.md) | Airspeed MS5525DSO | `src/drivers/Airspeed.cpp` |
| [gnss-here4-dronecan.md](sensor/gnss-here4-dronecan.md) | GNSS Here4 lewat DroneCAN | `src/drivers/GnssHere4Can.cpp` |
| [gnss-nmea-se100.md](sensor/gnss-nmea-se100.md) | GNSS NMEA (Radiolink SE100) | `src/drivers/GnssNmea.cpp` |
| [gnss-ubx-m10.md](sensor/gnss-ubx-m10.md) | GNSS UBX (u-blox M10) | `src/drivers/GnssUbx.cpp` |
| [battery.md](sensor/battery.md) | Sensor tegangan baterai | `src/vehicle/Battery.cpp` |

## Estimasi

| Dokumen | Isi | Kode |
|---|---|---|
| [ahrs.md](estimasi/ahrs.md) | AHRS: posisi dan kecepatan | `src/estimation/Ahrs.cpp` |
| [altitude-fusion.md](estimasi/altitude-fusion.md) | Fusi altitude baro + akselerometer + GPS | `src/estimation/AltitudeFusion.cpp` |
| [altitude-complementary-filter.md](estimasi/altitude-complementary-filter.md) | Complementary filter altitude (opsi 2) | `src/estimation/AltitudeComplementaryFilter.cpp` |
| [attitude-mahony-filter.md](estimasi/attitude-mahony-filter.md) | Mahony AHRS (opsi 2, jalan paralel) | `src/estimation/AttitudeMahonyFilter.cpp` |

## Kendali

| Dokumen | Isi | Kode |
|---|---|---|
| [attitude-khageswara.md](kendali/attitude-khageswara.md) | Kendali attitude FBWA & AUTO dan alur AUTO | `src/control/FbwaKhageswaraController.cpp` |
| [attitude-lqr.md](kendali/attitude-lqr.md) | Kendali attitude LQR per sumbu | `src/control/AttitudeController.cpp`, `LqrAxisController.cpp` |
| [tecs.md](kendali/tecs.md) | TECS (ketinggian dan kecepatan) | `src/navigation/Tecs.cpp` |
| [actuator.md](kendali/actuator.md) | Keluaran servo dan motor | `src/vehicle/Actuator.cpp` |

## Navigasi

| Dokumen | Isi | Kode |
|---|---|---|
| [l1-controller.md](navigasi/l1-controller.md) | Pengendali L1 | `src/navigation/L1Controller.cpp` |
| [fuzzy-sugeno-l1.md](navigasi/fuzzy-sugeno-l1.md) | Fuzzy Sugeno penyetel periode L1 (`FUZZY_ENABLE` = 1) | `src/navigation/FuzzySugenoL1.cpp` |
| [fuzzy-mamdani-l1.md](navigasi/fuzzy-mamdani-l1.md) | Fuzzy Mamdani penyetel periode L1 (`FUZZY_ENABLE` = 2) | `src/navigation/FuzzySugenoL1.cpp` |
| [navigation.md](navigasi/navigation.md) | Orkestrasi AUTO/GUIDED | `src/navigation/Navigation.cpp` |
| [waypoints.md](navigasi/waypoints.md) | Penyimpanan waypoint di EEPROM | `src/storage/Waypoints.cpp` |

## Eksperimen

| Dokumen | Isi | Kode |
|---|---|---|
| [disturbance-injection.md](eksperimen/disturbance-injection.md) | Injeksi gangguan roll, manual (CH7) dan otomatis (`DIST_ENABLE` = 2), skenario 3 WP dan 6 WP | `src/control/DisturbanceInjector.cpp`, `DisturbanceScript.cpp` |

## Komunikasi dan logging

| Dokumen | Isi | Kode |
|---|---|---|
| [radio.md](komunikasi/radio.md) | RC input ELRS/CRSF atau SBUS | `src/vehicle/Radio.cpp` |
| [mavlink.md](komunikasi/mavlink.md) | Telemetri MAVLink | `src/communication/Mavlink.cpp` |
| [flight-log-csv.md](komunikasi/flight-log-csv.md) | Format log CSV kartu SD | `src/communication/FlightLog.cpp` |
| [sd-logger-mtp.md](komunikasi/sd-logger-mtp.md) | Logging SD dan akses MTP | `src/communication/SdLogger.cpp` |
| [data-logger-usb.md](komunikasi/data-logger-usb.md) | Logging IMU/altitude lewat USB serial | `src/communication/DataLogger.cpp` |

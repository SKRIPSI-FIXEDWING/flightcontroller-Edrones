// Host-side unit test for fc::fuzzySugenoL1 / fc::FuzzySugenoL1 (pure logic, no Arduino).
// Build + run from the repo root (one line):
//   g++ -std=c++17 -Iinclude test/host/test_fuzzy_sugeno_l1.cpp src/navigation/FuzzySugenoL1.cpp -o test_fuzzy && ./test_fuzzy
//
// Rule base mengikuti Tabel 3.6 proposal (Halus 19 s, Sedang 15 s, Agresif 11 s).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "navigation/FuzzySugenoL1.h"

static int g_failures = 0;
#define CHECK(cond)                                                                   \
    do {                                                                              \
        if (!(cond)) {                                                                \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond);                       \
            ++g_failures;                                                             \
        }                                                                             \
    } while (0)

static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

using fc::FuzzyL1Output;
using fc::FuzzySugenoL1;
using fc::fuzzySugenoL1;

int main()
{
    // 1. Tabel 3.6: sembilan sel di titik pusat himpunan (keanggotaan murni).
    //    |e| = 0 / 10 / 20 m (Kecil / Sedang / Besar), d|e|/dt = -13 / 0 / +13 m/s.
    {
        const float e_m[3] = {0.0f, 10.0f, 20.0f};
        const float de_mps[3] = {-13.0f, 0.0f, 13.0f};
        const float expect_s[3][3] = {
            {19.0f, 19.0f, 15.0f},  // Kecil:  Halus, Halus, Sedang
            {15.0f, 15.0f, 11.0f},  // Sedang: Sedang, Sedang, Agresif
            {15.0f, 11.0f, 11.0f},  // Besar:  Sedang, Agresif, Agresif
        };
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                const FuzzyL1Output o = fuzzySugenoL1(e_m[i], de_mps[j]);
                CHECK(near(o.period_s, expect_s[i][j], 1e-4f));
            }
        }
    }

    // 2. Contoh A: tunak dekat garis, hampir Zero -> Halus 19 s.
    {
        const FuzzyL1Output o = fuzzySugenoL1(1.97f, -0.49f);
        CHECK(near(o.mu_e[0], 1.0f, 1e-4f));
        CHECK(near(o.alpha[0][1], 0.925f, 2e-3f));
        CHECK(near(o.period_s, 19.0f, 1e-3f));
    }

    // 3. Contoh B: error sedang kembali ke garis (campuran Sedang/Besar, Negatif/Zero).
    //    sum_alpha 1,436; hanya sel Besar-Zero (c = -1) yang bukan 0 -> z = -0,152.
    {
        const FuzzyL1Output o = fuzzySugenoL1(11.75f, -5.08f);
        CHECK(near(o.e_fn, 0.5875f, 1e-4f));
        CHECK(near(o.mu_e[1], 0.650f, 1e-3f));
        CHECK(near(o.mu_e[2], 0.350f, 1e-3f));
        CHECK(near(o.mu_de[0], 0.782f, 1e-3f));
        CHECK(near(o.sum_alpha, 1.436f, 2e-3f));
        CHECK(near(o.z, -0.152f, 2e-3f));
        CHECK(near(o.period_s, 14.39f, 1e-2f));
    }

    // 4. Contoh C: awal leg, error besar mendekat cepat (masukan dipotong) -> Sedang 15 s.
    {
        const FuzzyL1Output o = fuzzySugenoL1(31.01f, -17.83f);
        CHECK(near(o.e_fn, 1.0f, 1e-6f));
        CHECK(near(o.de_fn, -1.0f, 1e-6f));
        CHECK(near(o.period_s, 15.0f, 1e-4f));
    }

    // 5. Seluruh semesta: mu tiap variabel berjumlah 1, sum_alpha > 0,
    //    periode selalu di 11..19 s.
    for (float e = 0.0f; e <= 50.0f; e += 0.25f) {
        for (float de = -25.0f; de <= 25.0f; de += 0.25f) {
            const FuzzyL1Output o = fuzzySugenoL1(e, de);
            CHECK(near(o.mu_e[0] + o.mu_e[1] + o.mu_e[2], 1.0f, 1e-5f));
            CHECK(near(o.mu_de[0] + o.mu_de[1] + o.mu_de[2], 1.0f, 1e-5f));
            CHECK(o.sum_alpha > 0.0f);
            CHECK(o.period_s >= 11.0f - 1e-4f && o.period_s <= 19.0f + 1e-4f);
        }
    }

    // 6. Saklar: FUZZY_ENABLE = 0 atau allowed = false -> periode tetap NAVL1_PERIOD.
    //    Dipakai kasus Besar-Positif (fuzzy = 11 s) agar beda dari periode tetap 15 s.
    {
        float enable = 0.0f;
        float fixed_period = 15.0f;
        FuzzySugenoL1 fuzzy(enable, fixed_period);
        CHECK(near(fuzzy.update(true, 30.0f, 15.0f), 15.0f, 1e-6f));
        CHECK(!fuzzy.active());
        CHECK(fuzzy.method() == 0);

        enable = 1.0f;  // berlaku langsung tanpa membuat objek baru
        CHECK(near(fuzzy.update(true, 30.0f, 15.0f), 11.0f, 1e-4f));
        CHECK(fuzzy.active());
        CHECK(fuzzy.method() == 1);  // kolom log fuzzy_on = 1 (Sugeno)

        enable = 2.0f;  // Mamdani, juga berlaku langsung
        fuzzy.update(true, 30.0f, 15.0f);
        CHECK(fuzzy.active());
        CHECK(fuzzy.method() == 2);  // kolom log fuzzy_on = 2 (Mamdani)

        CHECK(near(fuzzy.update(false, 30.0f, 15.0f), 15.0f, 1e-6f));  // misi selesai / keluar AUTO
        CHECK(!fuzzy.active());
        CHECK(fuzzy.method() == 0);
        enable = 1.0f;

        fixed_period = 13.0f;  // NAVL1_PERIOD diubah dari GCS
        enable = 0.0f;
        CHECK(near(fuzzy.update(true, 0.0f, 0.0f), 13.0f, 1e-6f));
    }

    // 7. Tanda d|e|/dt: cte < 0 (kiri garis) dan d(cte)/dt > 0 = mendekati garis;
    //    harus sama dengan sisi kanan yang mendekat. Menjauh juga simetris.
    {
        float enable = 1.0f, fixed_period = 15.0f;
        FuzzySugenoL1 fuzzy(enable, fixed_period);
        const float left_in = fuzzy.update(true, -20.0f, +10.0f);
        CHECK(fuzzy.last().de_fn < 0.0f);
        const float right_in = fuzzy.update(true, +20.0f, -10.0f);
        CHECK(near(left_in, right_in, 1e-6f));
        CHECK(near(left_in, 15.0f, 0.5f));  // Besar & Negatif -> Sedang

        const float left_out = fuzzy.update(true, -20.0f, -10.0f);
        CHECK(fuzzy.last().de_fn > 0.0f);
        const float right_out = fuzzy.update(true, +20.0f, +10.0f);
        CHECK(near(left_out, right_out, 1e-6f));
        CHECK(near(left_out, 11.0f, 0.5f));  // Besar & Positif -> Agresif
    }

    // 8. Mamdani: sembilan sel di titik pusat = sama dengan Sugeno (19/15/11 s).
    {
        const float e_m[3] = {0.0f, 10.0f, 20.0f};
        const float de_mps[3] = {-13.0f, 0.0f, 13.0f};
        const float expect_s[3][3] = {
            {19.0f, 19.0f, 15.0f},
            {15.0f, 15.0f, 11.0f},
            {15.0f, 11.0f, 11.0f},
        };
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                CHECK(near(fc::fuzzyMamdaniL1(e_m[i], de_mps[j]).period_s, expect_s[i][j], 0.02f));
            }
        }
    }

    // 9. Mamdani di seluruh semesta: periode 11..19 s, dan selisih terhadap Sugeno
    //    terbatas (keduanya dari rule base yang sama).
    {
        float max_diff = 0.0f;
        for (float e = 0.0f; e <= 50.0f; e += 0.25f) {
            for (float de = -25.0f; de <= 25.0f; de += 0.25f) {
                const FuzzyL1Output m = fc::fuzzyMamdaniL1(e, de);
                const FuzzyL1Output s = fuzzySugenoL1(e, de);
                CHECK(m.period_s >= 11.0f - 1e-4f && m.period_s <= 19.0f + 1e-4f);
                const float d = std::fabs(m.period_s - s.period_s);
                if (d > max_diff) max_diff = d;
            }
        }
        std::printf("selisih maks |Mamdani - Sugeno| = %.3f s\n", max_diff);
        CHECK(max_diff < 4.0f);
    }

    // 10. Mamdani: contoh B (e = 11,75 m, de = -5,08 m/s). Sugeno 14,39 s.
    {
        const FuzzyL1Output m = fc::fuzzyMamdaniL1(11.75f, -5.08f);
        std::printf("contoh B: Sugeno 14.39 s, Mamdani %.3f s\n", static_cast<double>(m.period_s));
        CHECK(m.period_s > 13.0f && m.period_s < 15.5f);
    }

    // 11. Saklar: FUZZY_ENABLE = 2 memilih Mamdani, 1 Sugeno, 0 periode tetap.
    {
        float enable = 2.0f, fixed_period = 15.0f;
        FuzzySugenoL1 fuzzy(enable, fixed_period);
        const float mam = fuzzy.update(true, 11.75f, -5.08f);
        CHECK(near(mam, fc::fuzzyMamdaniL1(11.75f, -5.08f).period_s, 1e-6f));
        enable = 1.0f;
        CHECK(near(fuzzy.update(true, 11.75f, -5.08f), fuzzySugenoL1(11.75f, -5.08f).period_s, 1e-6f));
        enable = 0.0f;
        CHECK(near(fuzzy.update(true, 11.75f, -5.08f), 15.0f, 1e-6f));
    }

    if (g_failures == 0) {
        std::printf("OK: semua uji fuzzy Sugeno + Mamdani L1 lulus\n");
        return 0;
    }
    std::printf("%d uji GAGAL\n", g_failures);
    return 1;
}

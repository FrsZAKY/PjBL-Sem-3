# Pendulum Lab V9.2 — C1 Research Workbench
PjBL Semester 3 | Teknologi Rekayasa Otomasi ITS | Firmware target: V9.6 SysID

## 1. Instalasi Ubuntu
Pertahankan folder V8 sebagai backup. Ekstrak seluruh ZIP ini ke satu folder, jangan hanya menyalin pendulum_lab.py. File logo dan modul Python lain dibutuhkan.

```bash
sudo apt update
sudo apt install python3-tk python3-numpy python3-matplotlib python3-pil python3-pil.imagetk python3-serial
cd ~/Downloads/Pendulum_Lab_V9_Research
python3 pendulum_lab.py --self-test
python3 pendulum_lab.py --demo
# Setelah Demo ditutup:
python3 pendulum_lab.py
```
Jika folder ekstrak berbeda, sesuaikan perintah `cd`. Alternatif environment virtual: `sudo apt install python3-tk python3-venv`, `python3 -m venv .venv`, `source .venv/bin/activate`, `pip install -r requirements.txt`. Untuk port serial permission, cek `ls -l /dev/ttyUSB0`; jika grup dialout diperlukan, `sudo usermod -aG dialout "$USER"`, logout/login. Jangan gunakan sudo untuk menjalankan GUI. Tutup Serial Monitor/PlatformIO dan V8 sebelum Connect. Port default /dev/ttyUSB0, baud 921600.

## 2. Bagian utama
1. Dashboard: posisi, sudut, angular speed, PWM, energy, status, animasi skematik.
2. Control Charts: angle/target, posisi, omega, PWM. 3. PWM & Encoder: reconstructed HIGH/LOW waveform, duty cycle, applied PWM history, ADC, raw angle, encoder and cart speed.
4. Demo Akhir PjBL: rubrik, analisis historis, tabel pengujian; evaluasi penguji tetap manual.
5. System ID: fitur V8 (marker, STEP/TOG arm & ekspor) dipertahankan. Memerlukan firmware V9.6 sesuai protokol. Bukan fitur uji otomatis tanpa pengawasan.
6. PID Lab: Parameter ESP32, Simulasi PID, Optimasi, Analisis CSV, Plant/sensor.
Sidebar kanan: PID/Filter/Friction, PRBS, Serial events, STOP/EXC OFF. STOP software bukan emergency interlock. Gunakan STOP fisik dan pemutus daya motor.

## 3. Parameter hardware (RAM / NVS)
Klik Connect lalu GET. Nilai Active berasal dari balasan `P,` firmware, bukan angka model. Panel kanan menyediakan 12 parameter yang sering diubah. Pada PID Lab > Parameter ESP32 terdapat 30 parameter sesuai tabel firmware yang kita gunakan, dikelompokkan berdasarkan fungsi, dengan rentang dan deskripsi:
- Inner: KP, KI, KD.
- Outer: PKP, PKI, PKD, PTILT, PRATE.
- Filter: AHZ, WHZ, VHZ (Hz).
- Gesekan: FRIC, FRICW, FRICHZ.
- Swing: SEEK, SKE, SEREF, SKX, SKV, SPMAX, SPMIN, SKICK, SCAPD, SCAPW, SCAPKD, SSOFT, SLIM, SL.
- ZOFF: offset sudut internal; jangan ubah hanya untuk tampilan 180°. EXC: nonzero melalui panel PRBS yang memiliki guard V8 (1–30), editor umum hanya mengizinkan 0.

Parameter yang tidak muncul dalam GET tidak dianggap didukung. Pin, periode sampling firmware, PWM hardware, batas proteksi fisik, kalibrasi NVS, dan konstanta compile-time tidak dibuka sebagai parameter runtime. SSOFT harus lebih kecil daripada SLIM. Rentang editor bukan rekomendasi gain aman.

Motor OFF pada MENU/CONFIRM/LIVE, EXC 0, GET terbaru. Isi New satu parameter, klik SET di baris itu (atau Apply SET di sidebar). Konfirmasi, perhatikan nilai Active dan pesan balasan. Editor lengkap memeriksa balasan P baru; timeout tidak dianggap sukses. Jangan mengirim SET saat motor berjalan. Jangan simpan gain eksperimen. SAVE NVS hanya setelah persetujuan penguji dan validasi fisik. Simulasi tidak pernah memanggil SET/SAVE. Pemilihan kandidat mengubah model offline saja. Export JSON menyimpan snapshot parameter (cache balasan P), bukan flash. Parameter hardware aktual tidak berubah setelah menginstal V9.

## 4. Konvensi sudut
Dashboard dan grafik live memakai (theta_internal + 180) mod 360. 0° = bawah, 180° = tegak; arah positif mengikuti firmware (verifikasi tanda fisik). Simulasi dekat tegak menampilkan 180° + theta. CSV asli, flag, guard PRBS, System ID, standar deviasi dan kontrol tetap dalam konvensi internal 0° = tegak. Grafik rubrik historis diberi label internal. Jika pendulum menggantung mendekati nol, angka 359.9° berarti -0.1° dalam konvensi lingkaran. Grafik live memutus garis saat wrap. Telemetri raw tidak diubah. Konversi ini tidak memperbaiki noise dan tidak mengubah gain.

## 5. Simulasi PID offline
Matikan suplai motor, STOP fisik dan Disconnect sebelum menjalankan simulasi / optimasi / analisis CSV. Tidak perlu ESP32 atau MATLAB. Tab PID Lab > Simulasi PID:
- Kandidat C: KP300 KI0 KD25 PKP0.0325 PKI0 PKD0.045 FRIC200, filter 30/15/8 Hz. Baseline: KP300 KI0 KD10 PKP0.05 PKI0.012 PKD0.025, FRIC200. Salin Active → Model hanya menyalin cache GET.
- Pilih profil 2 ms/2 ms PWM1023 (pendekatan firmware) atau 5 ms/25 ms PWM980 (pendekatan panduan). Durasi 5–30 s (default 10 s).
- Pilih kasus Step ±50 mm (step posisi virtual pada t=1 s), initial ±5°, impulse ±20°/s pada t=3 s, motor lemah ±50 mm (Kv ×0.8, tau ×1.2, static threshold minimum 250 PWM).
- Run atau vs Baseline untuk overlay dengan gain baseline pada kondisi model yang sama. Grafik respons cart/sudut/PWM, Metrik, P/I/D & noise. Export CSV/PNG/JSON menyimpan konfigurasi, kurva, dan hasil metrik.
- Plant/sensor: ubah gain, tau, deadband, panjang efektif, redaman, resolusi, noise Gaussian, bias arah PWM. Reset identified plant untuk nilai asli. Noise default 0; tombol Contoh noise menetapkan σ=0.1° dan beda arah 1.6° sebagai asumsi skenario (bukan noise aktual yang teridentifikasi lengkap).

## 6. Optimasi WHZ dan KD
Pilih Kandidat C pada Simulasi, pilih Plant default. Pada Optimasi, WHZ=15,10,8,5 dan KD=16,20,25 sudah terisi. Grid Search mengevaluasi kombinasi 12 pada skenario/profil yang dipilih. Centang semua 8 skenario pada kedua profil untuk evaluasi 192 run. Batas 60 kombinasi dan 256 total run per batch agar beban terkontrol. Robustness 16 menjalankan hanya parameter model aktif. Ranking memprioritaskan jumlah PASS, rata-rata |ΔPWM| tiap sampel, lalu worst RMS posisi. Ranking ini berbeda dari kriteria pemilihan Kandidat C dalam MATLAB sebelumnya yang memprioritaskan RMS posisi. Klik baris lalu Detail untuk hasil per skenario, Load ke model untuk menyalin kandidat ke model offline, Export untuk ranking CSV dan detail JSON. Cancel menghentikan perhitungan model, bukan motor.

## 7. Analisis data getaran
Analisis CSV > Open CSV (1–2). Pilih contoh `examples/KD25_KI0.csv` dan `examples/KD28_KI0001.csv` (rekaman hardware 15 Desember 2026; event log disertakan). Algoritma memilih interval Balance valid kontinu terpanjang, memisahkan reset dan gap. Track default 555 mm; sesuaikan jika diubah. Statistik: durasi, sigma theta, min/max cart, RMS PWM, mean |ΔPWM|, sign reversal/s, saturasi, RMS omega, spektrum FFT resampling median dt, ADC satu sampel sesudah PWM positif/negatif, median perubahan ADC satu sampel setelah reversal positif→negatif dengan encoder tetap. Hubungan ini tidak membuktikan sebab gangguan listrik. Perubahan arah perintah bukan kecepatan rotor. Grafik cuplikan 150 ms dan spektrum; Replay WHZ menghitung D dari theta terfilter terekam dan LPF ulang, KD yang sama untuk dua file; hanya evaluasi sinyal, bukan closed-loop. Export metrik CSV/JSON, replay JSON dan PNG. Cek event log untuk alasan STOP/FAULT; CSV bukan bukti tanpa fault.

## 8. Model, data, dan definisi kriteria
Model Grey-Box dari penelitian C1:
- motor gain +0.00113617848 / -0.00123983790 m/s/PWM (gain magnitudo positif untuk masing-masing arah); tau +0.0463409025 / -0.0492799782 s; offset kinetik 79.8689475 / 116.762436 PWM. Fit pulsa ±300 dan ±400 (6 rekaman), bukan kurva steady-state lengkap.
- Pendulum le 0.26226487 m, b 0.02872524 1/s, Coulomb 0.12464394 rad/s²; dari free swing. L fisik 380 mm. Encoder 4121 counts / 555 mm, quantization sudut 0.1° asumsi. Static PWM 120 asumsi. Model motor orde satu arah berbeda, friction compensation tanh, deadband kinetik halus, integrasi Euler semi-implicit; θdd=(g sinθ−xdd cosθ)/le−bω−c tanh(ω/0.02). Coupling motor→pendulum saja.
- LPF α=1−exp(−2πfc dt), derivative dari beda sudut terfilter, LPF omega, encoder kuantisasi dan LPF velocity. Outer loop memberi target tilt dibatasi/rate-limit, auto trim PKI pendekatan firmware, inner PID integral clamp 50 + conditional anti-windup. Model tidak menginjeksikan PRBS, tidak mensimulasikan Swing Up, homing, stall/edge prediction, brake/coast, backlash, DMA, jitter, dan semua nonlinier fisik. Noise bisa ditambahkan secara hipotesis, bukan identifikasi EMI. ZOFF model adalah bias penambahan ke pengukuran, bukan replika lengkap transformasi kalibrasi firmware.
- Proteksi virtual 170 mm / 25° dan ambang saturasi >=979.75, longest ≤50 ms; berbeda dari proteksi V9.6 aktual. Step: OS ≤30%, RT 10–90 ≤2 s, error mean absolut tail 2 s ≤2 mm, max |theta|<5°. Recovery: sesudah initial/impulse, waktu terakhir keluar |theta|≤1° & |x|≤20 mm plus satu sampel ≤2 s, tail RMS angle <1°. Fault virtual FAIL. Ini bukan bukti kelulusan fisik 60 s, ±20 mm, gangguan 5°, maupun izin departemen.
- Perubahan numerik dibanding Simulink: implementasi Python independen, algoritma quantization/pembaruan state dan pengukuran metrik dapat berbeda. Tidak menggantikan file .slx atau menjanjikan hasil identik. Hasil contoh `examples/python_robustness.json` berasal dari engine Python V9, bukan log MATLAB. Default WHZ15 KD25 PASS 15/16, WHZ10 PASS 16/16 pada noise=0. Dengan contoh noise σ=.1° bias 1.6° masing-masing 8/16 dan 12/16; noise hipotesis. Lakukan tuning offline dan pemeriksaan hardware sensor/ground dengan suplai motor mati sebelum uji fisik di bawah pengawasan.

## 9. Verifikasi versi ini
- `py_compile` dan self-test parser, wrap counter, gap, CSV logging, demo mode, flag validity, angle conversion, model: PASS.
- GUI pada Linux Xvfb: startup, Demo, simulasi overlay, Grid Search 12, Robustness16, analisis kedua CSV aktual: PASS. Screenshot contoh hasil GUI disertakan.
- Belum ada ESP32 fisik atau pyserial dalam lingkungan pengujian; komunikasi nyata, persistence NVS, respon motor, kompatibilitas seluruh perubahan lokal Anda belum diverifikasi. Paket berdasarkan V8 dalam Pendulum_V96_SysID.zip yang pernah diberikan, bukan akses langsung ke project lokal terbaru. Simpan V8 sebagai backup.
- Firmware ESP32 tidak disertakan dan tidak perlu diganti untuk fungsi yang sudah ada. Tidak ada auto-apply dari simulasi, tidak ada auto-run hardware baru. Jika firmware menolak perintah, lihat Serial events; jangan bypass proteksi.

## 10. Revisi dosen — V9.1 GUI (18 Desember 2026)
Firmware target tetap V9.6; tidak ada perubahan firmware, nilai gain, logika kontrol, format paket serial atau format CSV.
- Tab **03 PWM & Encoder** menampilkan `pwm` (PWM yang dilaporkan firmware telah diterapkan, skala logis bertanda -1023…+1023), `count` (encoder quadrature), kecepatan cart (mm/s), ADC dan sudut raw dengan sumbu waktu yang sama. Grafik PWM berupa tangga antar sampel, bukan bentuk gelombang 20 kHz.
- Tab **02 Control Charts** membedakan `pwm`, `u` (raw controller output) dan `exc` (eksitasi). `u` tidak selalu sama dengan output akhir driver.
- `pwm` merupakan pembacaan telemetri software yang dibulatkan ke bilangan bulat, bukan pengukuran tegangan atau duty cycle fisik; perkiraan magnitudo duty = abs(pwm)/1023 × 100%. Hardware memakai 11-bit/20 kHz, polaritas pin mengikuti MOTOR_SIGN. Encoder adalah sensor umpan balik, tidak menerima PWM.
- Encoder count hanya ditampilkan jika flag encoder valid; kecepatan memerlukan referensi posisi dan encoder valid. Skala mm/s menggunakan panjang rel nominal 555 mm. Grafik memutus garis pada gap; CSV asli tetap utuh. Gunakan osiloskop bila dosen meminta waveform atau duty fisik di pin driver.
- **Record CSV** tetap menyimpan semua kolom asli, termasuk `pwm`, `u`, `count`, `vel_pcts`, `t_us` dan `t_s`. Gunakan tombol Save pada toolbar grafik untuk menyimpan PNG live.
- Untuk grafik rekaman historis dengan PWM, encoder, kecepatan dan posisi pada sumbu waktu bersama, tanpa koneksi ESP32:

```bash
python3 plot_pwm_encoder.py examples/KD25_KI0.csv --duration 3 --output pwm_encoder.png
# Pilih --segment N, --start DETIK, --duration DETIK jika diperlukan.
```

Mode demo menggunakan data sintetis, bukan bukti uji fisik. Uji hardware revisi GUI belum dilakukan pada alat aktual.


## 11. V9.2 — PWM waveform & duty cycle (18 Desember 2026)

- Tab **03 PWM & Encoder** menambahkan gelombang kotak HIGH/LOW pada bagian atas, diikuti lima grafik historis sebelumnya.
- Frekuensi konfigurasi 20 kHz, periode 50 µs; ditampilkan empat periode (0–200 µs) dengan duty = abs(pwm)/1023 × 100%, t_HIGH = duty × periode / 100, t_LOW = periode − t_HIGH. Tanda PWM menandakan arah perintah, bukan level negatif sinyal.
- Grafik ini merupakan **rekonstruksi ideal** dari sampel telemetri PWM terbaru, bukan pengukuran pin atau capture osiloskop. Frekuensi, fase, tegangan, dead-time, kondisi H-bridge dan timing aktual tidak diukur. Gunakan osiloskop untuk verifikasi listrik.
- Saat telemetry terputus atau tidak segar, waveform dikosongkan (bukan menyatakan sinyal LOW). Freeze membekukan waveform dan grafik; CSV tetap merekam data asli. Mode Demo menggunakan data sintetis.
- Semua fungsi dan format CSV sebelumnya dipertahankan; tidak ada perubahan firmware ESP32, kontrol PID, proteksi, atau data yang dikirim ke motor.
- Bila V9.1 sudah terpasang, cukup ganti pendulum_lab.py dengan versi V9.2 (modul dan logo yang sudah ada tetap diperlukan). Jalankan python3 pendulum_lab.py --demo untuk mencoba.
- V9.2 diperiksa melalui self-test Python dan render grafik offline. Belum diuji ulang pada ESP32 fisik.

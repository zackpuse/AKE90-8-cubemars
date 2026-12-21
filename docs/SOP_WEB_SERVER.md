# SOP Penggunaan Web Server Kawalan Motor (Wi-Fi AP)

Panduan Standard Operating Procedure (SOP) bagi mengendalikan **2x CubeMars AKE90-8** dan **2x Magnetic Brake** melalui antaramuka web server terbina pada **Arduino Portenta H7 + Hat Carrier (`ake90_wifi_2motor.ino`)**.

---

## 1. Rajah Panduan Antaramuka Web (`AKE90-8 control (WiFi)`)

![SOP Bergambar Web Server AKE90-8](webserver_ui_sop.png)

### Penerangan Bahagian Bernombor
| No. | Elemen UI | Fungsi & Had Operasi |
| :---: | :--- | :--- |
| **1** | **Status Masa-Nyata** | Dikemas kini setiap `0.4 s`: memaparkan status (`Brake ON (idle)`, `Releasing brake`, `Moving`, `Brake engaging`), sudut semasa (`deg` atau `angle ?`), voltan bas (`V`), arus motor (`A`), atau `offline`. |
| **2** | **Kotak Sudut (`deg`) & `Go to`** | Menggerakkan motor ke sudut mutlak sasaran. Had sah: **`-180.0°` hingga `+180.0°`**. Nilai di luar had akan ditolak (`angle out of range`). |
| **3** | **Butang Jog (`-10`, `-1`, `+1`, `+10`)** | Menggerakkan motor secara relatif dari sudut semasa (`lastDeg + delta`). Memerlukan bacaan sudut sah (`posValid`) dan jumlah sudut akhir masih dalam `[-180°, +180°]`. |
| **4** | **`Stop motor 1` / `Stop motor 2`** | Menghentikan motor berkenaan serta-merta: brek dikunci (`LOW`) dahulu, kemudian arus motor dipadam (`0 A`). |
| **5** | **`Set Zero`** | Menyimpan kedudukan fizikal semasa motor sebagai titik asal **`0.00 deg`** kekal ke dalam pemacu (`COMM_SET_POS_ORIGIN`, `0x40`). Hanya dibenarkan ketika `Brake ON (idle)`. |
| **6** | **`Speed` & `Accel` + `Set`** | Menetapkan kelajuan (`200..10000 ERPM`, lalai `1200`) dan pecutan (`200..20000 ERPM/s`, lalai `2000`) bagi setiap motor secara berasingan. |
| **7** | **Kad Kawalan Motor 2** | Kawalan penuh untuk Motor 2 (`Serial3`, `Brake 2 = PG_10`) dengan turutan butang dan had keselamatan yang sama seperti Motor 1. |
| **8** | **`STOP ALL (brake on, motors off)`** | **Butang Henti Kecemasan:** Mengunci **kedua-dua brek** serta-merta dan menetapkan arus kedua-dua motor ke `0 A`, sentiasa aktif walaupun motor sedang bergerak. |

---

## 2. Aliran Kerja Operasi Standard

```mermaid
flowchart TD
    A[1. Semak pendawaian UART & Brek] --> B[2. Hidupkan kuasa 48V motor & 24V brek]
    B --> C[3. Portenta boot: kedua-dua brek terkunci LOW]
    C --> D[4. Sambung Wi-Fi: AKE90-Robot1 / robot1234]
    D --> E[5. Buka http://192.168.3.1/ pada pelayar web]
    E --> F{Status paparan online & V > 0?}
    F -- Tidak / offline --> G[Semak TX/RX silang, GND & kuasa 48V]
    F -- Ya --> H[6. Tetapkan Speed & Accel selamat cth 1200 / 2000]
    H --> I{Perlu tetapkan asal 0 deg?}
    I -- Ya --> J[Gerak ke posisi asal & tekan Set Zero]
    I -- Tidak --> K[7. Masukkan sudut -180..+180 & tekan Go to]
    J --> K
    K --> L[Motor lepas brek -> gerak -> kunci brek -> arus 0A]
    L --> M[8. Selesai / Kecemasan: tekan STOP ALL]
```

---

## 3. Langkah Persediaan & Sambungan (Sebelum Gerak)

1. **Pastikan Persekitaran Selamat:**
   * Pastikan laluan putaran motor/sendi **bebas daripada halangan** dan pastikan had mekanikal tidak melebihi **`±180°`** daripada titik zero.
   * Pastikan pin brek mempunyai perintang pull-down `10 kΩ` supaya brek kekal terkunci semasa kuasa mula dihidupkan.
2. **Muat Naik Firmware:**
   * Flash [`ake90_wifi_2motor.ino`](../ake90_wifi_2motor/ake90_wifi_2motor.ino) ke **Arduino Portenta H7 (M7 core)**.
3. **Sambung ke Wi-Fi Portenta AP:**
   * Pada telefon atau komputer riba, sambung ke rangkaian Wi-Fi:
     * **SSID:** `AKE90-Robot1`
     * **Kata laluan:** `robot1234`
4. **Buka Alamat Web Server:**
   * Buka **`http://192.168.3.1/`** menggunakan pelayar web (Chrome/Edge/Safari).
   * *(Pilihan)* Jika disambung melalui USB, anda juga boleh mengesahkan baris `Open http://192.168.3.1` dalam **Arduino Serial Monitor (`115200` baud)** selepas boot (`delay 2s`).

---

## 4. Tatacara Kawalan Operasi

### A. Pengesahan Status Awal
1. Pastikan baris status di bawah **Motor 1** dan **Motor 2** memaparkan:
   * Status: `Brake ON (idle)`
   * Voltan: bacaan positif (contoh: `43.5V 0.00A`) dan **bukan** `offline`.
2. Jika paparan menunjukkan `offline`, **jangan** tekan `Go to`; semak pendawaian UART `TX/RX` bersilang (`J5 Pin 32/29` untuk Motor 1, `Pin 8/10` untuk Motor 2), `GND` sepunya, serta bekalan kuasa motor.

### B. Menetapkan `Speed` & `Accel`
1. Masukkan nilai dalam kotak **Speed** (`200` hingga `10000` ERPM; nilai awal lalai `1200` sesuai untuk ujian perlahan).
2. Tekan **`Set`** di sebelah Speed dan pastikan mesej bawah memaparkan `speed set`.
3. Ulang langkah sama untuk **Accel** (`200` hingga `20000` ERPM/s; lalai `2000`) → mesej `accel set`.

### C. Menetapkan Titik Asal (`Set Zero`) — Jika Perlu
1. Gerakkan sendi ke posisi rujukan `0°` yang dikehendaki (gunakan `Go to` atau jog kecil).
2. Tunggu sehingga status kembali ke **`Brake ON (idle)`**.
3. Tekan **`Set Zero`**. Mesej akan memaparkan `zero origin saved` dan bacaan sudut akan diset semula ke **`0.00 deg`** secara kekal dalam pemacu motor.

### D. Menggerakkan Motor (`Go to` & Jog Relatif)
1. **Pergerakan Sudut Mutlak (`Go to`):**
   * Masukkan sudut sasaran dalam kotak **`deg`** di antara **`-180` hingga `+180`**.
   * Tekan butang biru **`Go to`**.
   * Urutan automatik berlaku: `Releasing brake` (120 ms) → `Moving` → setelah tiba dalam julat `< 0.6°` dan `< 35 ERPM` → `Brake engaging` (kunci brek + tunggu 120 ms + arus `0 A`) → kembali ke `Brake ON (idle)`.
2. **Pergerakan Inkremental (`-10`, `-1`, `+1`, `+10`):**
   * Tekan mana-mana butang jog untuk menambah atau menolak sudut semasa.
   * *Nota:* Jika paparan masih menunjukkan `angle ?`, buat satu gerakan `Go to` atau pastikan motor `online` terlebih dahulu sebelum menggunakan butang jog.

---

## 5. Prosedur Henti & Kecemasan

* **Henti Satu Motor:** Tekan **`Stop motor 1`** atau **`Stop motor 2`** pada bila-bila masa untuk mengunci brek motor tersebut dan mematikan arus serta-merta.
* **Henti Kecemasan Keseluruhan:** Tekan butang merah **`STOP ALL (brake on, motors off)`** di bahagian paling bawah halaman. Kedua-dua brek dikunci serta-merta (`LOW`) dan arus kedua-dua motor diturunkan ke `0 A`.

---

## 6. Jadual Mesej Status & Penyelesaian Masalah

| Mesej di Bahagian Bawah UI | Punca | Tindakan |
| :--- | :--- | :--- |
| `moving` | Arahan gerak sah diterima | Tunggu sehingga status kembali `Brake ON (idle)`. |
| `angle out of range` | Sudut sasaran `< -180°` atau `> +180°` | Masukkan nilai sudut dalam julat `-180` hingga `180`. |
| `speed out of range` | Nilai Speed di luar `200..10000` | Masukkan Speed antara `200` hingga `10000` ERPM. |
| `accel out of range` | Nilai Accel di luar `200..20000` | Masukkan Accel antara `200` hingga `20000` ERPM/s. |
| `motor busy` | Arahan baharu ditekan semasa motor sedang bergerak | Tunggu sehingga `Brake ON (idle)` atau tekan `Stop`. |
| `position unknown: do a Go to move first` | Tekan jog (`-10/+10`) sebelum sudut semasa diketahui | Buat `Go to` ke sudut selamat dahulu (contoh `0` atau `5`). |
| `No connection` | Peranti terputus daripada Wi-Fi `AKE90-Robot1` | Sambung semula ke Wi-Fi `AKE90-Robot1` dan refresh halaman. |
| Status kekal `offline` | Tiada balasan UART daripada pemacu motor | Semak `TX↔RX` silang, `GND` sepunya, dan kuasa 48V motor. |

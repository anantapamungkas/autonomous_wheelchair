# Base Controller Kursi Roda (Teensy 4.1)

## Peringatan keselamatan (baca sebelum menyalakan)
- **E-stop software bukan pengaman utama.** Pasang E-stop fisik yang memutus **daya motor** (kontaktor/relay). MOSFET BTS7960 bisa rusak dalam keadaan tersambung.
- `EN = LOW` membuat motor *coast*. Di tanjakan kursi roda **akan menggelinding** bila tidak ada rem elektromagnetik / gearbox yang menahan.
- Pasang **pull-down 10k** pada `MOTOR_EN_PIN` agar motor mati saat MCU boot/reset.
- **Pin Teensy 4.1 tidak toleran 5 V.** Encoder Omron open-collector: pull-up ke 3.3 V. Tipe push-pull/voltage output/line driver: pakai level shifter/receiver. Cek datasheet tipe Anda.
- Modul BTS7960 (IBT-2) umumnya punya buffer 74HC244. Jika VCC modul 5 V, sinyal 3.3 V marginal; beri VCC logika modul 3.3 V atau pakai level shifter.
- Semua pengujian awal: **roda terangkat, tanpa penumpang**.

## Wiring ringkas
| Fungsi | Pin Teensy |
|---|---|
| RPWM/LPWM kiri | 2 / 3 |
| RPWM/LPWM kanan | 4 / 5 |
| R_EN + L_EN (4 pin digabung) | 6 |
| Encoder kiri A/B | 20 / 21 |
| Encoder kanan A/B | 22 / 23 |
| BNO080 SDA / SCL / INT | 18 / 19 / 17 |
| E-stop (kontak NC ke GND) | 9 |

Tanpa tombol E-stop, motor **tidak akan aktif**. Untuk uji di meja, jumper pin 9 ke GND.

## Perilaku safety
| State (`/base/status` data[0]) | Arti |
|---|---|
| 0 DISABLED | EN LOW, menunggu perintah |
| 1 ACTIVE | closed-loop berjalan |
| 2 STOPPING | `cmd_vel` hilang >500 ms: ramp ke 0, lalu EN LOW (maks. 2 s) |
| 3 ESTOP | EN LOW seketika |
| 4 FAULT | terkunci; data[1]: 1 stall/encoder putus, 2 arah salah, 3 overspeed |

- Setelah boot/E-stop/fault, kirim `cmd_vel` **nol** dulu baru bisa bergerak.
- Reset FAULT: perbaiki penyebab, tekan lalu lepas E-stop.
- Loop macet >0.5 s: watchdog hardware me-reset MCU.
- Menahan posisi di tanjakan dengan effort besar >0.7 s akan dianggap stall.

## Tahap 1: encoder
```
pio run -e bringup -t upload && pio device monitor -e bringup
```
(aktifkan "send on enter" / gunakan `monitor_filters = send_on_enter, echo` bila perlu)

1. Ketik `m`, lalu `z`. Putar roda kiri **maju** dengan tangan: `tickL` harus naik. Ulangi untuk kanan. Bila turun, balik `*_ENCODER_SIGN`.
2. Tandai roda, putar tepat 10 putaran: tick harus ≈ `10 * COUNTS_PER_WHEEL_REV` (default 40000). Bila tidak, koreksi `ENCODER_PPR` / `GEAR_RATIO`.
3. Putar rangka CCW (dilihat dari atas): `yaw` harus naik. Bila turun, ubah `IMU_YAW_SIGN`.

## Tahap 2: motor open-loop (roda terangkat)
1. `o 0.1 0` lalu `o 0 0.1`: roda yang benar berputar **maju**. Bila mundur, balik `*_MOTOR_SIGN`.
2. Uji mundur dengan nilai negatif. Ukur dengan multimeter/osiloskop bahwa RPWM dan LPWM tidak pernah aktif bersamaan.
3. Cari effort terkecil yang memutar roda, sesuaikan `PWM_DEADBAND` (set 0 dulu saat mengukur; duty = effort x `PWM_MAX_DUTY`).
4. Tekan E-stop saat berputar: harus langsung mati.

## Tahap 3: tuning PID
Perintah `v 0.2 0.2` mencetak CSV (bisa diplot). Ubah gain tanpa flash ulang: `p kp ki kd kff`.
1. `p 0 0 0 0.8`: atur **kff** sampai kecepatan akhir mendekati target.
2. Naikkan **kp** sampai respons cepat tanpa osilasi, lalu kurangi ~30%.
3. Naikkan **ki** sampai error tunak hilang tanpa overshoot besar.
4. **kd** biasanya tetap 0.
5. Ulangi di lantai dengan beban pemberat (bukan orang), salin hasil ke `config.h`. Mode bringup memakai gain yang sama untuk kedua roda; untuk gain berbeda, isi `LEFT_PID`/`RIGHT_PID`.

Mode bringup tidak memakai ramp setpoint maupun deteksi stall, jadi selalu siaga di E-stop.

## Tahap 4: ROS Noetic
```
pio run -e teensy41 -t upload
sudo apt install ros-noetic-rosserial-python
roscore
rosrun rosserial_python serial_node.py _port:=/dev/ttyACM0 _baud:=115200
rostopic hz /odom            # ~50 Hz
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{}'      # nol dulu, lalu Ctrl+C
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.1}}'
```
Saat Ctrl+C atau USB dicabut, roda harus melambat lalu EN LOW.

## Kalibrasi odometri
- Jalan lurus 5 m, ukur jarak nyata: `radius_baru = radius * nyata / odom`.
- Track width (matikan IMU sementara): putar 10 kali di tempat, `track_baru = track * sudut_odom / sudut_nyata`.

## Sebelum RPLIDAR / SLAM
- Tambahkan TF statis `base_link -> laser` dan `base_link -> imu_link` sesuai posisi nyata.
- Bila memakai `robot_localization`: set `PUBLISH_TF = false`, gunakan `/odom` (vx) dan `/imu/data` (yaw rate). Yaw pada `/odom` **sudah** mengandung IMU, jadi jangan fusikan yaw keduanya.

## Catatan
- `/wheel_ticks` adalah `Int32MultiArray [kiri, kanan]` kumulatif.
- ROS Noetic sudah EOL (Mei 2025) dan rosserial tidak dilanjutkan di ROS 2. Lapisan ROS diisolasi di `RosInterface` agar mudah diganti (mis. micro-ROS).

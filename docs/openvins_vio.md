# OpenVINS (VIO) na OAK-D Pro w symulacji PX4

Stereo VIO (OpenVINS `ov_msckf`) z modelu OAK-D Pro w gz-sim, wynik podawany do EKF2 PX4 jako external vision.
Przetestowane: zawis bez GNSS (GPS wylaczony w locie), wysokosc z baro.

## Pliki

| Sciezka | Co to |
|---|---|
| `src/openvins_cfg/oak_d_sim/estimator_config.yaml` | glowny config OpenVINS (stereo, ZUPT, kalibracja online wylaczona) |
| `src/openvins_cfg/oak_d_sim/kalibr_imucam_chain.yaml` | intrinsics + `T_imu_cam` kamer (z SDF modelu) |
| `src/openvins_cfg/oak_d_sim/kalibr_imu_chain.yaml` | szumy IMU przeliczone z SDF (`sigma_c = sigma_d / sqrt(250)`) |
| `src/openvins_cfg/gz_bridge.yaml` | bridge gz -> ROS2: stereo, `/imu`, `/clock`, `/ground_truth/odom` |
| `src/openvins_cfg/vio_to_px4.py` | node `/ov_msckf/odomimu` -> `/fmu/in/vehicle_visual_odometry` (FLU -> FRD) |
| `src/openvins_cfg/COLCON_IGNORE` | zeby colcon nie skanowal katalogu |
| `scripts/optional/run_px4_sim_oak_vio.sh` | odpala PX4 SITL + Gazebo + bridge + OpenVINS |

Poza tym repo (fork PX4 / submodul modeli gz):
- modele `oak_d` i `x500_oak_d` w `Tools/simulation/gz/models/` (`model.sdf` + `model.config`),
- airframe `ROMFS/px4fmu_common/init.d-posix/airframes/4050_gz_x500_oak_d` (oparty o `4001_gz_x500`) + wpis w `CMakeLists.txt` obok.

## Wymagania (jednorazowo)

OpenVINS zbudowany w kontenerze `knr_drone_px4` (u nas w `/root/ov_ws`, skrypt `scripts/install_openvins.sh` buduje do `/root/ros_ws`):

```bash
docker exec -it knr_drone_px4 bash -c "cd /root/ov_ws && source /opt/ros/jazzy/setup.bash && MAKEFLAGS=-j2 colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release"
docker exec -it knr_drone_px4 bash -c "echo 'source /root/ov_ws/install/setup.bash' >> ~/.bashrc"
docker exec -it knr_drone_px4 bash -ic 'ros2 pkg prefix ov_msckf'
```

Warningi Eigena (`-Wmaybe-uninitialized`) i CMake (`CMP0148`, `< 3.5`) przy buildzie sa nieszkodliwe.
Jak build pada z `Killed signal terminated program cc1plus` - brak RAM w WSL, zostaw `-j2` + `--executor sequential`.

`px4_msgs` musi byc zbudowane w `/root/ros_ws` (submodul `src/px4_msgs`) i agent XRCE musi chodzic:

```bash
docker exec -it knr_drone_px4 bash -ic "source /root/ros_ws/install/setup.bash && ros2 interface show px4_msgs/msg/VehicleOdometry | grep POSE_FRAME_FRD; pgrep -af MicroXRCEAgent"
```

## Odpalenie

### 1. Symulacja + bridge + OpenVINS

```bash
~/Dron_symulacja/scripts/optional/run_px4_sim_oak_vio.sh              # z GUI Gazebo
~/Dron_symulacja/scripts/optional/run_px4_sim_oak_vio.sh --headless   # bez GUI (lepszy RTF)
OV=0 ~/Dron_symulacja/scripts/optional/run_px4_sim_oak_vio.sh         # bez OpenVINS
```

Logi w kontenerze: `/tmp/gz_bridge.log`, `/tmp/openvins.log`.

**Nie odpalaj recznie drugiego bridge'a ani OpenVINS-a obok skryptu** - patrz [Znane problemy](#znane-problemy).

### 2. Node VIO -> PX4

```bash
docker exec -it knr_drone_px4 bash -ic "source /root/ros_ws/install/setup.bash && python3 /root/ros_ws/src/openvins_cfg/vio_to_px4.py"
```

Na ziemi wypisuje `czekam na /ov_msckf/odomimu (in=0 ...)` - to normalne, OpenVINS publikuje dopiero po ruszeniu drona (ZUPT).

### 3. Komendy PX4 z hosta (bez wchodzenia w `pxh>`)

```bash
px4c() { docker exec knr_drone_px4 /root/KNR_Drone_PX4_Autopilot/build/px4_sitl_default/bin/px4-"$1" "${@:2}"; }

px4c commander takeoff
px4c listener vehicle_visual_odometry
px4c listener estimator_status_flags
px4c param show "EKF2_EV*"
```

### 4. Parametry EV w EKF2

```bash
docker exec knr_drone_px4 bash -c '
B=/root/KNR_Drone_PX4_Autopilot/build/px4_sitl_default/bin
for kv in "EKF2_EV_CTRL 5" "EKF2_EV_DELAY 0" "EKF2_EV_POS_X 0.12" "EKF2_EV_POS_Y 0" "EKF2_EV_POS_Z 0" "EKF2_EV_NOISE_MD 0"; do $B/px4-param set $kv; done
$B/px4-param show "EKF2_EV*"'
```

`EKF2_EV_CTRL 5` = pozycja pozioma + predkosc z VIO; wysokosc z baro, yaw z magnetometru.
`EKF2_EV_POS_X 0.12` = ramie OAK-a wzgledem `base_link`.

### 5. Procedura testu "utrata GPS w locie"

```bash
px4c commander takeoff
sleep 15
px4c listener vehicle_visual_odometry                                   # timestamp swiezy (ms ago)
px4c listener estimator_status_flags | grep -E "cs_gnss_pos|cs_ev_pos|cs_ev_vel"   # wszystko True

px4c param set EKF2_GPS_CTRL 0                                          # "utrata" GPS
px4c listener estimator_status_flags | grep -E "cs_gnss_pos|cs_ev_pos"  # gnss False, ev True
```

Pomiar dryfu wzgledem prawdy z Gazebo (co 5 s przez minute) - odpal **przed** wylaczeniem GPS, zeby widziec ewentualny skok przy przelaczeniu:

```bash
docker exec -it knr_drone_px4 bash -ic 'for i in $(seq 12); do ros2 topic echo /ground_truth/odom --once --field pose.pose.position | head -3 | tr "\n" " "; echo; sleep 5; done'
```

Porownanie VIO vs ground truth:

```bash
docker exec -it knr_drone_px4 bash -ic 'for i in $(seq 4); do echo "GT : $(ros2 topic echo /ground_truth/odom --once --field pose.pose.position | head -3 | tr "\n" " ")"; echo "VIO: $(ros2 topic echo /ov_msckf/odomimu --once --field pose.pose.position | head -3 | tr "\n" " ")"; sleep 3; done'
```

## Wylaczanie / wlaczanie zrodel w EKF2 (symulacja)

Zmiana w locie przez `px4c param set <PARAM> <wartosc>`. **Parametry w SITL zapisuja sie na stale** - po tescie przywroc (`param reset`).

| Co | Wylacz | Przywroc |
|---|---|---|
| GPS (pozycja/predkosc/wysokosc) | `param set EKF2_GPS_CTRL 0` | `param reset EKF2_GPS_CTRL` (domyslnie 7) |
| Fuzja VIO calkiem | `param set EKF2_EV_CTRL 0` | `param set EKF2_EV_CTRL 5` |
| Barometr | `param set EKF2_BARO_CTRL 0` | `param reset EKF2_BARO_CTRL` |
| Referencja wysokosci | `param set EKF2_HGT_REF <0 baro / 1 GNSS / 2 range / 3 vision>` | `param reset EKF2_HGT_REF` |

Bity `EKF2_EV_CTRL` (sumujesz): `1` pozycja pozioma, `2` pozycja pionowa, `4` predkosc, `8` yaw.

Przywrocenie wszystkiego naraz:

```bash
P=/root/KNR_Drone_PX4_Autopilot/build/px4_sitl_default/bin
docker exec knr_drone_px4 bash -c "
$P/px4-param reset EKF2_GPS_CTRL
$P/px4-param reset EKF2_HGT_REF
$P/px4-param reset EKF2_BARO_CTRL
$P/px4-param set EKF2_EV_CTRL 0"
```

Co EKF faktycznie fuzjonuje: `px4c listener estimator_status_flags` - flagi `cs_gnss_pos`, `cs_gnss_vel`, `cs_baro_hgt`, `cs_gps_hgt`, `cs_ev_pos`, `cs_ev_hgt`, `cs_ev_vel`, `cs_ev_yaw`
(w PX4 1.16 nie ma juz `cs_gps`, jest `cs_gnss_pos`).

## Wyniki (zawis, ERC_test, GPS wylaczony w locie, `EKF2_EV_CTRL 5`)

- dron trzyma pozycje, dryf poziomy ok. **0.25 m/min** (sym: idealna kalibracja, IMU bez biasu - na sprzecie bedzie gorzej),
- wysokosc rosnie ok. **0.5 m/min** - dryf baro, nie VIO (pionowa pozycja z VIO nie jest fuzjonowana),
- `EKF2_EV_CTRL 7` / wysokosc z VIO bez baro: **dron ucieka ~1-2 m/s** - nierozwiazane, nie uzywac.

## Znane problemy

- **Podwojny bridge / OpenVINS** (reczny + ze skryptu): kazda wiadomosc `/imu` dochodzi 2x, w logu spam `Zero DT between IMU reading`, potem stan OpenVINS = `nan` (sticky, tylko restart). Sprawdzenie:
  ```bash
  docker exec knr_drone_px4 pgrep -af "/parameter_bridge|run_subscribe_msckf"
  docker exec -it knr_drone_px4 bash -ic "ros2 topic info /imu | grep 'Publisher count'"   # ma byc 1
  ```
  Uwaga: `pkill -f parameter_bridge` zabije tez skrypt (ma to slowo w cmdline) - ubijaj po PID.
- **Brak estymaty przed startem**: z `try_zupt: true` OpenVINS inicjalizuje sie na stojacym dronie, ale `/ov_msckf/odomimu` i `poseimu` nie sa publikowane, dopoki dziala ZUPT (do pierwszego ruchu). EKF2 nie dostaje EV przed uzbrojeniem -> lot bez GNSS od startu nie przejdzie. Wymaga patcha w `ROS2Visualizer` albo innego sposobu inicjalizacji.
- **Skok pozycji przy wylaczeniu GPS**: w jednym tescie po `EKF2_GPS_CTRL 0` dron wisial ~1.8 m od punktu startu - niepotwierdzone, czy skok byl przy przelaczeniu. Mierz ground truth przed i po.
- **RTF**: dwie kamery 640x400 + GUI na WSLg sa ciezkie. Pomaga `--headless`, `<visualize>false</visualize>` w kamerach, kamery na 20 Hz (wtedy `track_frequency: 21.0`). Sprawdz renderer:
  ```bash
  docker exec knr_drone_px4 bash -c "LD_LIBRARY_PATH=/usr/lib/wsl/lib GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA glxinfo -B | grep -i 'renderer string'"
  ```
  `llvmpipe` = render na CPU.
- **Malo cech** (~60/200 na ERC_test): przy jednolitej podlodze VIO dryfuje; kamera patrzy do przodu, przy obrocie w miejscu gubi wszystkie cechy.
- **Yaw ~90° w `vehicle_visual_odometry`** to nie blad: statyczny init OpenVINS ustawia yaw dowolnie, PX4 przy `POSE_FRAME_FRD` sam liczy przesuniecie headingu.

## Ramki (dla `vio_to_px4.py`)

- OpenVINS global: grawitacja wzdluz z (w gore), yaw z chwili inicjalizacji.
- IMU OAK-a = `oak_d_link` = `base_link` (FLU, montaz bez rotacji).
- Do PX4: `S = diag(1,-1,-1)`, `p' = S p`, `q' = (w, x, -y, -z)`, predkosc z twista (ramka IMU) jako `VELOCITY_FRAME_BODY_FRD`.
- Kamery w gz patrza wzdluz +X linku; ramka optyczna (z do przodu, x w prawo, y w dol): `R_CtoI = [[0,0,1],[-1,0,0],[0,-1,0]]`, `p_CinI = (0.012, +-0.0375, 0)`.

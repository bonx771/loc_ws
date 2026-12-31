# map_localization

Định vị Warthog ở vị trí bất kỳ trên bản đồ SLAM 3D (`.ply`), không cần vị trí đoán trước.

**Đầu vào mặc định: LiDAR 3D và IMU.** Không dùng GPS hay RTK. Encoder là tùy chọn, mặc định tắt (`robot/use_wheels: false`).

## Cách hoạt động

1. **Tìm trên toàn bản đồ.** Gom scan trong khoảng 3 s, dò mọi chỗ xe đứng được và mọi hướng, rồi khớp tinh. Chỉ nhận khi vị trí tốt nhất hơn hẳn vị trí thứ nhì, tia không đi xuyên tường, và 5 scan tiếp theo đều khớp.
2. **Bám.** Cửa sổ trượt 3 s (GTSAM) ghép: scan với bản đồ, scan với vài scan gần nhất, góc xoay và độ nghiêng từ IMU.
3. **Mất vị trí thì tự tìm lại.** Trạng thái: `INITIALIZING`, `TRACKING`, `DEGRADED`, `LOST`.

IMU chỉ được dùng phần orientation. Driver hiện tại giải mã sai gyro và gia tốc thô, nên chưa dùng được `window/imu: preintegration`.

## Giao tiếp ROS

| Tên | Kiểu | Ghi chú |
|---|---|---|
| `/rslidar_points` | vào | cần trường `timestamp` cho từng điểm |
| `/imu/data_new` | vào | |
| `/warthog_velocity_controller/odom` | vào | chỉ khi `use_wheels: true` |
| `/initialpose` | vào, tùy chọn | chỉ thu hẹp vùng tìm |
| TF `map → odom` | ra, 50 Hz | x, y, z, yaw |
| `~status`, `~pose` | ra | trạng thái; vị trí kèm hiệp phương sai |
| `~relocalize` | service | tìm lại từ đầu |

TF `odom → base_link` vẫn do EKF có sẵn của xe phát. Node này chỉ đọc nó để tính `map → odom`, không coi là số đo. Giữa hai scan, vị trí trên TF đi theo EKF đó; `~pose` thì không phụ thuộc EKF.

Không chạy cùng lúc với nguồn `map → odom` khác (TF tĩnh hoặc `lidar_localization`).

## Build

```bash
~/loc_ws/b.sh          # không in gì là không có lỗi
~/loc_ws/heavy.sh ~/loc_ws/tests.sh
```

`heavy.sh` chỉ chạy khi hệ của xe đang tắt và tự dừng khi xe được bật.

## Công cụ, không cần ROS master

| Lệnh | Việc |
|---|---|
| `build_map` | tạo cache từ `.ply` |
| `eval_global` | thử tìm vị trí với scan giả lập |
| `eval_drive` | lái giả lập trên bản đồ thật, LiDAR + IMU |
| `run_bag` | chạy bộ định vị trên rosbag, ghi `.tum` và `.csv` |
| `run_baseline` | chạy phương pháp cũ trên rosbag để so sánh |
| `map_from_bag` | dựng bản đồ tạm từ rosbag, chỉ LiDAR + IMU, để thử nghiệm |

Chạy không tham số để xem cách dùng. Đường dẫn hay dùng nằm trong `~/loc_ws/env.sh`.

## Chạy trên xe

Không cần source gì: `~/.bashrc` gọi `~/loc_ws/tu_nap.sh`, nên `roslaunch` và `rosrun` tự nạp `~/loc_ws/moi_truong.sh` khi gọi package của `~/loc_ws` hay `~/autonomous_exploration_development_environment`. Package khác chạy như cũ. Trong script `.sh` vẫn phải `source ~/loc_ws/moi_truong.sh`; không dùng `devel/setup.bash`: file đó đổi theo terminal đã build `~/loc_ws`.

```bash
roslaunch map_localization map_localization_observe.launch
python3 ~/loc_ws/xem_vi_tri.py      # tùy chọn, terminal khác: xem tọa độ
```

### Bản đồ được dùng

Launch luôn lấy lần quét mới nhất: `velicle_outdoor/maps/latest`, là liên kết mà
`helios_slam` trỏ vào thư mục vừa lưu mỗi khi quét xong. Bản đồ 3D, bản đồ 2D và cache
(`localization.bin`, tự tạo ở lần chạy đầu) nằm cùng thư mục đó. Dòng
`mapLocalization: map ...` lúc khởi động cho biết đang dùng lần quét nào.

Waypoint trung gian được chấm ở các góc cua theo bản đồ 2D, xem `waypoint_mission/README.md`.

```bash
MAPS=$(rospack find velicle_outdoor)/maps
# chạy một lần với lần quét khác
roslaunch map_localization map_localization_observe.launch map_dir:=$MAPS/helios_<ngày>_<giờ>
# đổi hẳn "mới nhất" sang lần quét khác
ln -sfn helios_<ngày>_<giờ> $MAPS/latest
# bản đồ A-LOAM cũ: phải đổi cả ba, vì 3D, 2D và cache nằm ở ba chỗ
roslaunch map_localization map_localization_observe.launch map_file:=$MAPS/pointcloud.ply \
  map_2D_file:=$MAPS/map_2D/map_2D.yaml map_cache:=$HOME/loc_ws/maps/campus_010.bin
```

### Cho xe chạy

1. Đặt xe đứng yên trong vùng đã quét rồi chạy launch như trên. Lệnh vận tốc được bật sẵn.
2. Chờ dòng `Localization INITIALIZING -> TRACKING` trong chính terminal đó.
3. Trong RViz, kiểm tra tường LiDAR trùng với tường của bản đồ.
4. `W` rồi chấm waypoint, `R` chạy, `P` tạm dừng, `S` dừng hẳn. Chưa bấm `R` thì xe đứng yên.

`xem_vi_tri.py` không bắt buộc, chỉ để xem tọa độ mỗi giây. Muốn chỉ quan sát, không cho xe
chạy: thêm `command_output_enabled:=false`.

**Mất vị trí (`LOST`) không tự làm xe dừng:** `map → odom` vẫn được phát với giá trị cuối
và chưa có node nào đọc `~status`. Terminal của launch in `Localization ... -> LOST`; khi thấy
thì bấm `P` hoặc nút dừng khẩn cấp.

Launch này kết nối phần cứng nên phải được người vận hành đồng ý trước mỗi lần chạy.

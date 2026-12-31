# `lidar_localization`: định vị Warthog trên bản đồ có sẵn

```text
/registered_scan ──> lidarLocalization ──> TF map → odom ──> outdoorSensorInterface
                          ▲                                       │
        pointcloud.ply ───┘                                       └──> /state_estimation, /registered_scan
```

Node khớp mỗi scan LiDAR với bản đồ đã quét (A-LOAM) và chỉnh `map → odom`, để sai số
của bánh xe không tích lũy. Đây là **định vị trên bản đồ cố định**, không phải SLAM
trực tuyến: node không vẽ thêm bản đồ. Quét bản đồ vẫn dùng A-LOAM.

Hướng dẫn triển khai và thử nghiệm: [HUONG_DAN_DINH_VI_VA_GLOBAL_PLANNER.md](../route_planner/HUONG_DAN_DINH_VI_VA_GLOBAL_PLANNER.md).

## Cách hoạt động

1. Lấy `/registered_scan` (đã khử méo, đã bỏ thân xe), gỡ `map → odom` ra khỏi nó.
2. ICP điểm–mặt phẳng tìm x, y, z, yaw. Roll và pitch lấy từ IMU.
3. Hướng nào thiếu cấu trúc (ví dụ dọc hành lang) thì giữ theo odometry, không đoán.
4. Kết quả bị loại nếu khớp kém, chưa hội tụ hoặc nhảy quá xa.
5. `map → odom` dịch dần về kết quả mới (tối đa 0,3 m/s) để pathFollower không giật.

## Trạng thái

| Trạng thái | Ý nghĩa | Cho chạy tự hành |
|---|---|---|
| `INITIALIZING` | Đang tìm vị trí quanh điểm dự đoán | Không |
| `TRACKING` | Scan khớp bản đồ | Có |
| `DEGRADED` | Khớp kém, đang dựa vào odometry; tối đa 15 m hoặc 60 s | Có |
| `LOST` | Không tin được vị trí; phải đặt lại bằng *2D Pose Estimate* | Không |

`routePlanner` gửi PAUSE khi trạng thái không cho chạy. Nếu node treo, TF hết hạn sau
0,2 s, `/state_estimation` ngừng và xe dừng.

## Giao diện

| | Tên | Kiểu |
|---|---|---|
| Nhận | `/registered_scan` | sensor_msgs/PointCloud2, frame `map` |
| Nhận | `/initialpose` | geometry_msgs/PoseWithCovarianceStamped (RViz *2D Pose Estimate*) |
| Phát | TF `map → odom` | 50 Hz, ghi trước 0,2 s |
| Phát | `/lidarLocalization/status` | lidar_localization/LocalizationStatus |
| Phát | `/lidarLocalization/aligned_scan` | sensor_msgs/PointCloud2, chỉ khi có người nghe |
| Phát | `/map_clearing` | std_msgs/Float32, một lần sau khi tìm được vị trí |

Không chạy cùng `publish_map_to_odom_static:=true`: hai node sẽ tranh nhau `map → odom`.

## Chỉnh tham số

Tất cả ở [config/localization.yaml](config/localization.yaml). Xem `inlier_ratio` và `rms`
khi chạy trên đường quen, rồi mới sửa:

| Hiện tượng | Sửa |
|---|---|
| `inlier_ratio` thường xuyên 0,4–0,5 dù `aligned_scan` trùng bản đồ | Bản đồ cũ hoặc nhiều cây: hạ `min_inlier_ratio` từng 0,05, không dưới 0,35 |
| Không tìm được vị trí đầu, báo `ambiguous` | Đặt điểm dự đoán sát hơn; chưa nên hạ `init_margin` |
| `Matching takes ... ms` | Tăng `scan_voxel` lên 0,5 hoặc hạ `max_scan_points` xuống 3000 |
| `rms` > 0,1 m khi đứng yên | Kiểm tra góc lắp LiDAR và chất lượng bản đồ trước, chưa tăng `max_rms` |

## Kiểm thử

`test/localization_test.cpp` (17 test, không cần ROS master). Test cả hệ thống nằm ở
`route_planner`.

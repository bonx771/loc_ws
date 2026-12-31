# Định vị Warthog trên bản đồ SLAM 3D

Ngày 30/12/2026. Đầu vào: **LiDAR 3D và IMU**. Không dùng GPS, RTK. Encoder tắt.

## Kết luận

- **VERIFIED (mô phỏng và bag):** hệ tự tìm được vị trí không cần đoán trước, bám được khi xe chạy, và chưa lần nào nhận sai chỗ trong các lượt thử cuối.
- **NEED VERIFICATION:** độ chính xác trên bản đồ `pointcloud.ply` với dữ liệu thật. Các bag `final_3D` hiện có đều nằm ngoài vùng bản đồ này.
- **Chưa đủ điều kiện để thử tự hành.** Cần bag trong vùng bản đồ và mốc đo trên mặt đất trước.

## Số đo

### Tìm vị trí từ con số không

| Dữ liệu | Số lần | Đúng | Sai | Từ chối |
|---|---|---|---|---|
| Scan giả lập trong `pointcloud.ply` | 76 | 74 (97%) | 0 | 2 |
| Scan thật ở ngoài `pointcloud.ply` | 40 | – | 0 lần nhận | 40 |
| Scan thật, trên bản đồ tạm dựng từ bag | 15 | 10 (67%) | 0 | 5 |

Mục tiêu là đúng ≥ 95% và không nhận sai. Scan giả lập đạt, sai số trung vị 4,0 cm, lớn nhất 9,0 cm. Trên bản đồ tạm chưa đạt; bản đồ này dựng từ scan 2 Hz nên thưa hơn nhiều so với `pointcloud.ply`.

### Bám khi xe chạy

| Dữ liệu | Trung vị | 95% | Lớn nhất |
|---|---|---|---|
| Lái giả lập trên `pointcloud.ply`, 4 đoạn 40 s | 1,3 cm | 3,3 cm | 11,9 cm (1) |
| Scan thật chưa có trong bản đồ tạm, phần a (2) | 1,7 cm | 4,8 cm | 6,3 cm |
| Scan thật chưa có trong bản đồ tạm, phần b (2) | 1,8 cm | 6,7 cm | 18,3 cm |

Mục tiêu ngang: trung vị ≤ 5 cm, 95% ≤ 10 cm. Sai số hướng 95% khoảng 0,1° (mục tiêu 0,5°).

1. Lúc xe giả lập quay 110° trong 0,2 s, xe thật không làm được.
2. So với quỹ đạo LiDAR + IMU của chính bag đó, **không phải mốc độc lập**. Số này chứng minh hệ chạy ổn với cảm biến thật, không chứng minh độ chính xác tuyệt đối. Phần a chỉ gồm các scan xử lý được trong 75 s.

Scan giả lập lấy từ chính bản đồ nên kết quả lạc quan.

### Node ROS (master riêng, phát lại bag)

- `map → odom` đều 50 Hz, khoảng trống dài nhất 0,023 s.
- `~pose` lệch trung vị 1,1 cm, lớn nhất 2,8 cm; TF `map → base_link` trung vị 2,5 cm, lớn nhất 7,3 cm.
- 72 ms mỗi scan, lớn nhất 86 ms. Đủ cho 10 Hz.
- Nhận vị trí sau 12,9 s: lần tìm đầu bị từ chối, lần hai nhận.

### Test tự động

20 test: 19 đạt, 1 bỏ qua có chủ ý (dừng rồi chạy, chế độ có encoder: encoder giả lập chỉ chạy tốc độ đều).

## Thuật toán

1. Dò toàn bản đồ theo x, y, hướng trên lưới khoảng cách; khớp tinh điểm–mặt phẳng; kiểm tra tỉ lệ khớp, độ duy nhất, tia xuyên tường; xác nhận bằng 5 scan.
2. Cửa sổ trượt 3 s (GTSAM): scan với bản đồ, scan với 8 scan mốc gần nhất, góc xoay và độ nghiêng từ IMU.

Lý do chọn kiểu khớp giữa các scan, đo trên bag thật (226 m và 200 m theo bánh xe, bánh xe chỉ để chẩn đoán):

| Cách khớp | Số lần đứt | Quãng đường đo được |
|---|---|---|
| **Điểm–mặt phẳng, 8 scan** | 0 | 222 / 196 m |
| GICP, 8 scan | 5 | 399 / 268 m |
| GICP, 1 scan | 2 | 371 / 193 m |

## Lỗi tìm ra khi thử với scan thật

- Ma trận xoay không được chuẩn hóa làm phần tự đo chuyển động hỏng sau khoảng 18 s. Đã sửa, có test chặn quay lại.
- Ngưỡng tia xuyên tường cố định 12% chặn oan khi có cây và nhiễu. Giờ nới theo tỉ lệ khớp.
- Một scan thiếu cấu trúc lúc xác nhận làm phải tìm lại từ đầu. Giờ cho thêm thời gian, 3 scan mâu thuẫn mới bỏ.

## Còn mở

- Chưa so với phương pháp cũ (`lidar_localization`) trên cùng bag trong vùng bản đồ.
- Driver IMU giải mã sai gyro và gia tốc thô, nên chỉ dùng orientation. Cần tài liệu giao thức của hãng.
- Bản driver IMU đã sửa để ở `~/loc_ws/imu_pkg_chua_thu`, ngoài workspace, **chưa thử trên phần cứng**.
- `odom → base_link` vẫn do EKF của xe phát. Khi EKF nhảy, TF có thể lệch trong chốc lát; `~pose` không bị ảnh hưởng.
- Chưa làm camera. Quyết định sau khi có số đo thật.

## Quay lại như cũ

Mở terminal mới, không source `~/loc_ws`, chạy `system_campus_outdoor.launch` như trước. Không có file nào trong các workspace cũ bị sửa, trừ `PROMPT_JETSON_DINH_VI_LIDAR.md` theo yêu cầu.

## Đề xuất cập nhật `claude_rule` (chờ đồng ý)

- KI-02: dao động timestamp IMU đo được 21 ms.
- KI-04: thêm các lần nhảy EKF 0,52 m, 24,51 m và 7,02 m ngày 30/12.
- Mục mới: gyro và gia tốc thô của `/imu/data_new` không dùng được.

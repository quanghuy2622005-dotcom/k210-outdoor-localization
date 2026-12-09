# Tự định vị tầm xa ngoài trời từ ba mốc bản đồ vệ tinh với IMU và Tiny-YOLO trên K210

Mã nguồn, mô hình và kết quả của bài báo *"Tự định vị tuyệt đối tầm xa ngoài trời từ ba mốc bản đồ vệ tinh với hướng trọng lực IMU và bộ phát hiện Tiny-YOLO lượng tử hóa trên vi xử lý biên K210"*.

## Cấu trúc

| Thư mục | Nội dung |
|---|---|
| `newdata_proc/` | Xử lý dữ liệu trên máy tính: đồng bộ camera–IMU, bám mốc, hiệu chuẩn, bộ giải bốn ẩn, Snellius–Pothenot, P3P, Monte Carlo, thống kê, đánh giá YOLO. `d212_*` là đợt 1 (02/12/2026), `d412_*` là đợt 2 (04/12/2026). |
| `newdata_proc/d212/`, `newdata_proc/d412/` | IMU (phyphox), điểm mốc đã bám, tọa độ mốc, hiệu chuẩn và kết quả (JSON/CSV). |
| `newdata_proc/yolo/` | Mô hình chậu cây: `run_all/` là mô hình dùng trong bài (`best.pt`, `planter.onnx`, `planter.kmodel`); `run_fold*/` là các mô hình kiểm định chéo. |
| `k210_tree_replay/` | Mã MicroPython chạy trên K210 (giải mã YOLO, liên kết mốc, bộ giải) và chương trình nạp/chạy thử nghiệm phần cứng trong vòng lặp. |
| `k210_tree_replay/planter/` | Huấn luyện mô hình, tạo dữ liệu phát lại, chạy trên bo mạch và phân tích log K210. |
| `k210_kpu_landmark_upgrade/` | Giao tiếp REPL qua cổng nối tiếp để nạp mô hình và dữ liệu vào K210. |
| `cam_imu/calib.json` | Hiệu chuẩn camera dùng cho dữ liệu huấn luyện. |
| `paper/` | Bản thảo (`paper.md`, `.docx`), mã vẽ hình và mã dựng tệp Word. |

## Môi trường

```
pip install -r requirements.txt
```

- Huấn luyện mô hình cần thêm PyTorch; biên dịch `kmodel` cần nncase.
- Bo mạch: Sipeed Maix Bit (Kendryte K210), firmware MaixPy v0.6.2.

## Dữ liệu video

Các video gốc (khoảng 1,3 GB, nhiều tệp lớn hơn 100 MB) không được đưa lên kho mã. Muốn chạy lại từ đầu, đặt video vào các thư mục cùng cấp với kho mã:

- `Data2_12/<chuỗi>/<chuỗi>.mp4`: đợt 1.
- `Data4_12/<chuỗi>/<chuỗi>.mp4`: đợt 2.
- `New data/data1..3/*.mp4`: video dùng để tạo dữ liệu huấn luyện.

Các kết quả trung gian (điểm mốc đã bám, IMU, kết quả định vị) đã có sẵn trong `newdata_proc/d212` và `newdata_proc/d412`. Vì vậy có thể chạy lại phần thống kê, Monte Carlo và vẽ các hình 1, 3–6 mà không cần video; riêng Hình 2b cần video D6T4-C để trích khung ảnh.

## Chạy lại các kết quả chính

```
cd newdata_proc
python d212_final_chess.py
python d212_snellius.py
python d212_stats.py
python d212_montecarlo.py
python full_frames_d212.py
python d412_final.py
python d412_stats.py
python full_frames_d412.py
cd ../paper
python make_figures.py
```

Chạy trên K210 (cần nối bo mạch qua USB). Tên chuỗi trong mã: `t3d6` = D6T3-C, `t4d6` = D6T4-C, `d8` = D8T4-C:

```
cd k210_tree_replay/planter
python make_replay_d212.py t3d6 t4d6 d8
python run_detect_d212.py t4d6 --port COM6
python run_detect_d212.py t3d6 --port COM6 --stream-imu
python run_detect_d212.py d8 --port COM6 --stream-imu
python analyze_d212.py
```

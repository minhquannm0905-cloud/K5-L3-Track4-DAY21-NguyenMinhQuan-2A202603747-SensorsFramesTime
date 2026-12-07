# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai extrinsics làm lệch ngay khi đứng yên. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp lệch làm dùng sai pose khi chuyển động. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Tịnh tiến gây lệch pixel tỷ lệ nghịch độ sâu Z; xoay gần như không đổi. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian gây độ dịch v nhân tau. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 quay nhanh tạo thay đổi pixel lớn nên nhạy với tau nhất. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder dự kiến tốt nhất; IMU tích phân bias hai lần, giữ GNSS không theo chuyển động. |

## 2. Cảm biến (CP1)

MSHV: 2A202603747. Các số dưới đây lấy từ results/ do run.py all sinh ra.

| Luồng | Tần số (Hz) | Khoảng mất mẫu (bắt đầu s, độ dài s) | Độ cũ p95 (ms) |
|---|---:|---|---:|
| camera | 29.9913 | (6.373771, 0.066234); (14.507095, 0.066175) | — |
| LiDAR | 9.9999 | Không | 98.2821 |
| odom | 100.0000 | Không | 9.8418 |
| GNSS | 10.0000 | (11.95, 3.10) | 2018.6793 |

Sau 30 s mất GNSS: sai số IMU 20.21499 m, encoder 0.24847 m, giữ GNSS cuối 45 m. Trung bình IMU và encoder vẫn sai 10.23173 m: không nên lấy trung bình đều hai nguồn có chất lượng khác nhau. Bias gia tốc b tích phân thành sai số vận tốc bt và vị trí bt²/2. Gyro bias ước lượng -0.00892743 rad/s; trôi yaw ngoại suy 60 s là -30.69025°.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử | Số đo | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| S0 lệch ngang -21.987 đến -17.984 px | Cả xoay và tịnh tiến extrinsics | Fit du=a+b/Z trên nhiều độ sâu | a=-16.99572 px; b=-28.77030 px m; sau refine θ=-1.215046°, d=-2.656288 cm; RMS 19.37638 → 0.07332 px | Xoay R và cộng d vào y của T_B_L; coi T_B_C đúng | starter/extrinsics.py, results/calib_corrected.json |
| Chạy S1 lệch 0.143558 m, S2 lệch 0.070913 m | LiDAR timestamp trễ | So độ dịch ở hai vận tốc và quét cost theo tau | τ=96 ms; tỷ số dịch S1/S2=2.02443 | t_point=scan_stamp−tau+t_rel, nội suy pose và chuyển về thời điểm ảnh | starter/timing.py |

Sau sửa thời gian, dịch S1/S2 còn -0.000336/-0.000957 m. Vận tốc đo được 1.500372/0.749570 m/s. Ước lượng tau từ độ dịch trước sửa là 95.68135/94.60433 ms.

![Lệch theo độ sâu](../results/fig_cp4_du_vs_Z.png)
![Cost theo thời gian](../results/fig_cp5_cost.png)

## 4. Đo được và không đo được

1. Tọa độ ảnh ràng buộc T_C_L = inv(T_B_C) @ T_B_L. Cùng biến đổi cả hai extrinsics trong body không đổi quan hệ tương đối, nên không thể quy toàn bộ lỗi cho từng cảm biến chỉ bằng quan sát này. Lab chọn cố định T_B_C và sửa T_B_L.
2. Trong curves.S0–S3 của results/cp5_time.json, miền min/max RMS lần lượt là S0 0.88723–1.00096, S1 0.95259–19.17813, S2 1.12842–1.67545, S3 1.00773–266.89811 px. S0 gần phẳng vì pose không đổi; biến thiên nhỏ do nhiễu/odom. S2 chậm nên nhạy thời gian yếu; S3 quay nhanh làm hướng nhìn đổi mạnh nên đáy rõ nhất. RMS S3 giảm 158.29420 → 1.00773 px khi sửa tau; S1 giảm 9.69308 → 0.95259 px.
3. Chỉ đứng yên xác định được extrinsics tương đối nhưng không xác định đáng tin tau. Cần đoạn đứng yên có cọc ở nhiều độ sâu, chạy thẳng ở ít nhất hai vận tốc, và quay để tăng khả năng quan sát độ lệch thời gian.
4. Calib ban đầu cho tau 110.5 ms; chênh so với calib sửa là +14.5 ms. Tối ưu thời gian có thể hấp thụ một phần lỗi hình học, nên cần sửa extrinsics trên S0 trước rồi mới tìm tau khi chuyển động.

## 5. Bốn lỗi cài sẵn

Không lưu được kết quả test trước sửa; bảng này ghi triệu chứng suy ra từ mã gốc, không giả lập thông báo kiểm thử.

| Lỗi | Triệu chứng | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 camera.normalize | Pixel tâm ảnh không ra (0,0) | Hoán đổi cx và cy | x=(u−cx)/fx; y=(v−cy)/fy |
| B2 frames.chain | Ghép xoay và dịch sai vị trí | Nhân ma trận đảo thứ tự | out=out@T |
| B3 frames.R_B_from_C | Optical x sang phải bị đổi thành body y sang trái | Sai dấu phần tử hàng 2 cột 1 | y_B=−x_C |
| B4 timing.camera_time | Ghép ảnh sai thời điểm pose | Dùng lúc nhận thay vì lúc đo | Trả t_meas |

## 6. Đối chiếu dự đoán

1. Phù hợp: sửa extrinsics giảm RMS S0 từ 19.37638 xuống 0.07332 px trên tâm cọc trung bình.
2. Phù hợp: tau=96 ms; sửa thời gian giảm dịch S1 từ 0.143558 xuống -0.000336 m.
3. Phù hợp gần đúng: du=a+b/Z có cả phần hằng và nghịch đảo độ sâu; refine phi tuyến cho d=-2.656288 cm, khác ước lượng tuyến tính -3.596288 cm vì mô hình gần đúng và hình học ngoài trục.
4. Phù hợp: vận tốc S1 gần gấp đôi S2 và tỷ số dịch đo được 2.02443.
5. Phù hợp: S3 có biến thiên cost lớn nhất (1.00773–266.89811 px), S0 gần phẳng; không được coi cực tiểu riêng ở S0 là đo tau chính xác.
6. Phù hợp trong mô phỏng: encoder sai 0.24847 m, thấp hơn IMU 20.21499 m và giữ GNSS 45 m.

## 7. Deskew

Trên 32 vòng quét S3, RMS tường trung vị giảm từ 0.140249 xuống 0.016693 m. Mỗi điểm được chuyển từ LiDAR sang body, tới world tại thời điểm riêng, rồi trở lại body ở đầu vòng quét. Deskew sửa méo do chuyển động trong scan; không tự sửa extrinsics, timestamp sai, nhiễu đo hoặc chuyển động riêng của vật thể.

![Deskew](../results/fig_cp5_deskew.png)
![Trôi IMU](../results/fig_cp1_drift.png)

## 8. Giới hạn và kiểm chứng

Mô phỏng có cọc tĩnh đã gán nhãn, bán kính biết trước và odometry coi như chuẩn. Robot thật có trượt bánh, bias thay đổi theo nhiệt độ, rung, rolling shutter, distortion, vật chuyển động và sai ghép cọc. Khi đó cần kiểm tra mô hình camera, clock và uncertainty của pose; encoder không luôn tốt nhất. Mô hình mặt đất chỉ áp dụng camera nằm ngang trên mặt phẳng. Nội suy yaw cần unwrap và không ngoại suy ngoài log.

Bài được hoàn thiện với Codex; sáu dự đoán ở mục 1 do trợ lý ghi trước khi viết mã. 51 test vượt qua, 3 test stretch không được chọn. Điểm máy công khai 70/70; chưa phải điểm chính thức hoặc điểm báo cáo của giảng viên. Không làm phần stretch tùy chọn.
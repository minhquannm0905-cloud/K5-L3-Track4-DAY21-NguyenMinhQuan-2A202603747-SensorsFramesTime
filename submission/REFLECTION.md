# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách phát hiện |
|---|---|---|
| OpenAI Codex | Đọc yêu cầu; ghi dự đoán trước khi triển khai; viết 21 hàm, sửa B1–B4; chạy test; tổng hợp số đo và soạn báo cáo | Lệnh chạy ban đầu thiếu UTF-8 gây UnicodeEncodeError trên Windows. Sửa bằng python -X utf8. Pytest dùng thư mục tạm hệ thống gặp PermissionError; đổi sang thư mục tạm riêng trong repo. Chưa phát hiện sai thuật toán trong bộ kiểm thử công khai. |

Đây là bản ghi công việc do trợ lý thực hiện, không khẳng định học viên đã tự kiểm chứng hoặc hiểu toàn bộ mã. Học viên cần đọc lại và tự giải thích trước vấn đáp.

Kết quả trợ lý đã kiểm chứng: pipeline CP1–CP5 đạt, 51 test qua, điểm D công khai 70/70. Kiểm chứng chéo tau: dịch S1/v xấp xỉ 95.68 ms và S2/v xấp xỉ 94.60 ms, gần 96 ms từ tối ưu pixel. Kết quả sinh từ log MSHV 2A202603747; không sửa tay results.

## Việc tốn nhiều thời gian nhất

Trong lượt thực hiện này, thiết lập môi trường Windows và tải numpy/matplotlib mất thời gian hơn chạy pipeline. Phần cần chú ý nhất về thuật toán là chuỗi biến đổi qua world giữa hai thời điểm, dấu trừ tau và quy ước optical/body.

## Một điều sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp là thời điểm đo hay thời điểm nhận, đơn vị thời gian và đồng bộ clock giữa cảm biến. Sau đó kiểm tra trục bằng một điểm đã biết, thu cả log đứng yên lẫn quay/chạy để phân biệt lỗi extrinsics với lỗi thời gian.
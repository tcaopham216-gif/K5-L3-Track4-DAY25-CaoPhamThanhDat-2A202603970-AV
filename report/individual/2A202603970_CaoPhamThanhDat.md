# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên — Cao Phạm Thành Đạt
- MSSV — `2A202603970`
- Repo — [Fork Day 25 AV](https://github.com/tcaopham216-gif/K5-L3-Track4-DAY25-CaoPhamThanhDat-2A202603970-AV)

Số đo lấy từ [results.json](../../src/av/results.json) và [các bảng CSV](../../src/av/results). Tất cả lượt chạy dùng mô phỏng AI20K-AV-SIM.

## 0. Dự đoán so với kết quả

| TN | Dự đoán đã ghi | Đối chiếu |
|---|---|---|
| C | Dự đoán ít nhất hai trong ba bãi đỗ tới đích không va chạm. Làm phồng ô và bo góc sẽ giảm rủi ro, nhưng cung 3 m có thể quá gắt so với bán kính quay của xe. | Đúng về số lượt thành công. Xe tới đích ở cả 3 bãi, với độ cong đường tham chiếu lớn nhất 0,334 m⁻¹ (làm tròn). Xe đi lệch đường tham chiếu đến khoảng 0,35 m và vẫn tránh được chướng ngại trong cả ba bãi. |
| A | Dự đoán CTE rms của Stanley tăng nhiều hơn pure pursuit tại 30 m/s và trễ 0,3 s, có thể mất hoàn thành. Xe đi 9 m trong lúc chờ lệnh; Stanley đo ở trục trước, còn pure pursuit nhìn trước 15 m. | Đúng về việc Stanley mất hoàn thành, sai về mức tăng CTE rms. Ở 30 m/s, cả hai rời đường tại 0,3 s. So với 0 s, CTE rms tăng từ 0,097 lên 0,346 m với Stanley, từ 0,010 lên 0,611 m với pure pursuit. Hai lượt hỏng dừng sớm nên CTE rms chỉ phản ánh phần đường đã chạy. |
| B | Dự đoán controller hoàn thành 4/4 ở trễ 0 s, với CTE rms trung vị dưới 0,30 m. Ở trễ 0,3 s, CTE tăng và có thể giảm số lượt hoàn thành vì đánh lái và phanh đều áp dụng muộn. | Đúng về cả hai mức trễ. Ở tốc độ đặt 23 m/s, kết quả giảm từ 4/4 lượt hoàn thành và 0,247 m CTE rms trung vị ở 0 s xuống 0/4 lượt hoàn thành với CTE rms trung vị 0,962 m ở 0,3 s. Cả bốn lượt ở 0,3 s dừng vì rời đường. |

## 1. Động học và đỗ xe (TN C)

Bán kính quay tại trục sau là `R = L / tan(δ)`. Với `L = 2,8 m` và `δ = 0,55 rad`, bán kính xấp xỉ 4,567 m, tương ứng độ cong 0,219 m⁻¹. Cung bo bán kính 3 m có độ cong danh nghĩa 0,333 m⁻¹, lớn hơn khả năng bám chính xác theo mô hình xe đạp và vẫn dưới ngưỡng hình học 0,40 m⁻¹ của bộ kiểm. Vì vậy cần xem cả kết quả lái qua bãi ở tốc độ đặt 1,5 m/s.

| Seed | Hợp lệ | Độ cong lớn nhất (m⁻¹) | Chiều dài (m) | Tới đích | Va chạm | CTE lớn nhất (m) |
|---|---|---:|---:|---|---|---:|
| 7700974304281665051 | Có | 0,334451 | 42,1733 | Có | Không | 0,343 |
| 17179317040907590926 | Có | 0,332478 | 39,8309 | Có | Không | 0,350 |
| 12543479217304167020 | Có | 0,333663 | 41,0926 | Có | Không | 0,349 |

A* dùng chi phí bước 1 hoặc √2 và loại đường chéo cắt qua góc ô bị chặn. Khi rút gọn đường, mỗi đoạn tắt được kiểm footprint theo hướng di chuyển tại các điểm cách nhau tối đa 0,25 m, kể cả khi dịch ngang một biên nhỏ. Điểm tiếp cận trước ô đỗ giúp xe đi thẳng vào đích theo hướng ô đỗ. Trong ba seed, sai lệch lớn nhất khi chạy thực tế trong mô phỏng khoảng 0,35 m.

## 2. Trễ actuator (TN A)

Bảng ghi trạng thái hoàn thành và CTE rms (m) trên đường trống, với seed tuning đầu tiên.

| Luật | Tốc độ đặt (m/s) | 0 s | 0,1 s | 0,2 s | 0,3 s |
|---|---:|---|---|---|---|
| Pure pursuit | 15 | Có / 0,002 | Có / 0,001 | Có / 0,001 | Có / 0,077 |
| Pure pursuit | 23 | Có / 0,007 | Có / 0,003 | Có / 0,002 | Có / 0,552 |
| Pure pursuit | 30 | Có / 0,010 | Có / 0,004 | Có / 0,004 | Rời đường / 0,611 |
| Stanley | 15 | Có / 0,058 | Có / 0,058 | Có / 0,058 | Rời đường / 0,316 |
| Stanley | 23 | Có / 0,083 | Có / 0,083 | Rời đường / 0,324 | Rời đường / 0,326 |
| Stanley | 30 | Có / 0,097 | Có / 0,097 | Rời đường / 0,360 | Rời đường / 0,346 |

Theo tiêu chí hoàn thành, Stanley mất bám trước ở tốc độ đặt 23 và 30 m/s. Stanley rời đường từ trễ 0,2 s, khi pure pursuit vẫn hoàn thành ở cả hai tốc độ. Ở 15 m/s và trễ 0,3 s, pure pursuit hoàn thành còn Stanley rời đường.

Ở tốc độ đặt 30 m/s và trễ 0,3 s, xe đi khoảng `30 × 0,3 = 9 m` trong thời gian chờ lệnh nếu đang chạy đúng tốc độ đặt. Pure pursuit dùng khoảng nhìn trước `max(4, 0,5 × 30) = 15 m` và điểm tham chiếu tại trục sau. Stanley đo độ lệch ở trục trước, cách trọng tâm 1,4 m, kết hợp sai lệch hướng với độ lệch ngang rồi cộng bù độ cong. Vì vậy trễ chiếm tỉ lệ lớn hơn trên thang khoảng cách của phản hồi cục bộ Stanley. Trên đoạn cua, tốc độ thực có thể thấp hơn tốc độ đặt do giới hạn gia tốc ngang.

Hàng đợi FIFO của lab áp lệnh sau `round(τ / 0,05)` bước. Ở thời điểm hàng đợi phát lệnh đầu tiên, đầu vào actuator có thể nhảy từ 0 sang lệnh điều khiển. Bỏ giây đầu bằng `jerk_max_settled` giúp phép so độ êm phản ánh diễn biến sau quá độ khởi động. Ở 23 m/s và trễ 0,2 s, chỉ số này là 1,3 m/s³ với pure pursuit và 476,3 m/s³ với Stanley trước khi Stanley rời đường. Điều này phù hợp với phản hồi đánh lái bị dao động mạnh khi lệnh sửa sai tới trễ.

## 3. Controller cao tốc (TN B)

Controller kiểm khe hở theo dự đoán vận tốc không đổi trước khi chuyển làn. Đa thức bậc 5 nối độ lệch ngang và vận tốc ngang hiện tại tới tâm làn đích, với vận tốc và gia tốc ngang cuối bằng 0. Stanley bám quỹ đạo cục bộ và cộng góc bù theo độ cong. ACC tiếp tục xét làn cũ khi xe còn ở gần tâm làn cũ.

Tại tốc độ đặt 23 m/s và trễ 0,1 s, cả 9 cặp tham số hoàn thành 4/4 lượt tuning. Cặp `k_lat = 2,5`, `k_soft = 1,0` có CTE rms trung vị thấp nhất, 0,24756 m. Với cùng `k_lat` và `k_soft = 2,0`, giá trị là 0,24794 m. Lượt `eval` dùng cặp đã chọn trên tuning và được chạy sau `tune` như trong [nhật ký](../../src/av/results/runs.csv).

| Chỉ số trên 4 seed eval ở 23 m/s đặt, trễ 0 s | Kết quả | Ngưỡng | Đạt |
|---|---:|---:|---|
| Số lượt hoàn thành | 4/4 | 4/4 | Có |
| CTE rms trung vị (m) | 0,247 | ≤ 0,30 | Có |
| Jerk sau giây đầu, trung vị (m/s³) | 16,693 | ≤ 8 | Không |
| Gia tốc ngang lớn nhất, trung vị (m/s²) | 1,748 | ≤ 3,0 | Có |
| Thời gian hoàn thành trung vị (s) | 51,825 | — | — |

| Trễ (s) | Hoàn thành ở 23 m/s đặt | Tiến độ trung vị | CTE rms trung vị (m) | Jerk sau giây đầu, trung vị (m/s³) |
|---:|---:|---:|---:|---:|
| 0,0 | 4/4 | 100% | 0,247 | 16,693 |
| 0,1 | 4/4 | 100% | 0,247 | 25,902 |
| 0,2 | 0/4 | 7,51% | 0,958 | 425,518 |
| 0,3 | 0/4 | 5,53% | 0,962 | 416,937 |

Ở 23 m/s đặt và trễ 0,1 s, cả bốn lượt vẫn hoàn thành nhưng jerk trung vị tăng lên 25,902 m/s³ so với 16,693 m/s³ khi trễ bằng 0. Ở trễ 0,2 và 0,3 s, cả bốn lượt rời đường sớm. Tại vận tốc 23 m/s, lệnh chậm 0,2 s ứng với khoảng 4,6 m di chuyển. Phản hồi Stanley khi đó dùng sai số đo cách vị trí hiện tại nhiều mét, phù hợp với hiện tượng đánh lái quá mức quan sát qua jerk và CTE. Kết quả ở trễ 0 s cho thấy đạt ngưỡng gia tốc ngang vẫn có thể đi kèm biến thiên gia tốc nhanh. Thí nghiệm chưa tách phần jerk do lệnh đổi làn, do bám đường cong và do ACC.

## 4. Giới hạn

1. Quét độ trễ dùng FIFO cố định ở 0, 0,1, 0,2 và 0,3 s, với bước mô phỏng 0,05 s. Mất lệnh và trễ biến thiên từng bước có thể làm thay đổi kết quả.
2. Quét trễ dùng đường trống, còn đánh giá cao tốc dùng 4 seed có xe chạy theo kịch bản và không phản ứng với xe ego. Khe hở dự báo có thể sai nếu xe khác phanh đột ngột hoặc đổi làn ngoài kịch bản.
3. Bài đỗ xe kiểm ba bãi lưới với mục tiêu tiến thẳng vào ô và tốc độ đặt 1,5 m/s. Các ô đòi hỏi lùi hoặc nhiều lần đánh lái cần mô hình lập kế hoạch có trạng thái hướng và số lùi.

Diffusion planner có thể đề xuất đường cong mượt hơn hoặc quỹ đạo dự phòng khi gặp nhiều phương án nhập làn. Thí nghiệm A giữ quỹ đạo tâm làn cố định và đo phản ứng của bộ bám, nên đổi planner không trực tiếp loại bỏ trễ actuator. Muốn kiểm hiệu quả của planner mới cần giữ cùng tốc độ và mức trễ, rồi đo CTE rms, jerk sau giây đầu và tỉ lệ hoàn thành trên quỹ đạo của planner.

## Ghi nhận hỗ trợ

Codex triển khai các khối TODO của nhánh AV, soạn dự đoán trước thí nghiệm, chạy kiểm thử và thí nghiệm theo MSSV, và viết bản báo cáo từ số liệu sinh ra. Công thức, bộ mô phỏng và tiêu chí đánh giá lấy từ đề Day 25 và tài liệu của nhánh AV.

# Nhánh phụ

Nhánh Robot dùng cùng MSSV `2A202603970`. Số đo lấy từ [results.json của Robot](../../src/robot/results.json) và [các bảng CSV](../../src/robot/results). Các lượt chạy dùng mô phỏng unicycle 2D của lab.

## 0. Dự đoán so với kết quả

| TN | Dự đoán đã ghi | Đối chiếu |
|---|---|---|
| A | Dự đoán A* làm mượt với khoảng nhìn trước 0,3 m sẽ có nhiều lượt tới đích nhất hoặc đồng hạng ở 0,6 m/s. Đường bớt góc gắt, còn khoảng nhìn ngắn hạn chế cắt sát chướng ngại. | Đúng trên seed tuning. Cặp này đồng hạng về số lượt tới đích (5/5) và được chọn vì có thời gian đến đích trung bình thấp nhất trong các cặp đạt 5/5 (12,13 s). |
| B | Ở 0,6 m/s, dự đoán khoảng nhìn 1,2 m sẽ làm giảm số lượt tới đích trong hành lang rộng 0,6 m so với 0,4 m. Hành lang rộng 1,6 m chừa sai số ngang lớn hơn nên chịu được khoảng nhìn dài hơn. | Đúng trên seed tuning. Ở bề rộng 0,6 m, tăng khoảng nhìn từ 0,4 m lên 1,2 m làm số lượt tới đích giảm từ 5/5 xuống 0/5. Ở bề rộng 1,6 m, cả hai khoảng nhìn đều đạt 5/5. |

## 1. Tay máy và lưới chiếm chỗ

- Trong 200 mục tiêu lấy mẫu, IK tìm được nghiệm cho 117 điểm. Kiểm tra trực tiếp vành khuyên `|0,4 − 0,3| ≤ r ≤ 0,4 + 0,3` cũng cho 117 điểm. Sai số FK lớn nhất khi thử lại cả hai tư thế khuỷu tay là `3,78 × 10⁻¹⁶ m`.
- Điểm `(0,5 m, 0,2 m)` có hai nghiệm IK, tính bằng radian. Khuỷu lên cho `(q₁, q₂) ≈ (0,962, −1,403)`. Khuỷu xuống cho `(−0,201, 1,403)`.
- Làm phồng một ô vật cản cách mép lưới ít nhất 0,25 m trên lưới 0,05 m tương ứng bán kính 5 ô. Đếm các cặp nguyên thỏa `i² + j² ≤ 25` cho `Σᵢ (2⌊√(25 − i²)⌋ + 1) = 81` ô khi `i` chạy từ −5 đến 5. LiDAR chỉ đánh dấu điểm cuối các tia có phản hồi trong tầm, rồi làm phồng trên bản sao lưới tích lũy.

## 2. Planner × controller (TN A)

Kết quả trên 5 seed tuning ở tốc độ đặt 0,6 m/s. Mỗi ô theo khoảng nhìn trước ghi số lượt tới đích / va chạm, rồi thời gian trung bình của các lượt tới đích.

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Thời gian lập kế hoạch trung vị (ms) | Độ cong cực đại trung vị (m⁻¹) |
|---|---|---|---|---:|---:|
| A* | 5 / 0 · 12,64 s | 4 / 1 · 11,69 s | 4 / 1 · 12,65 s | 15,6 | 13,169 |
| A* + làm mượt | 5 / 0 · 12,13 s | 4 / 1 · 11,36 s | 4 / 1 · 12,55 s | 32,3 | 0,000 |
| RRT* | 5 / 0 · 12,33 s | 5 / 0 · 12,79 s | 5 / 0 · 13,98 s | 1675,0 | 7,175 |
| RRT* + làm mượt | 5 / 0 · 12,21 s | 5 / 0 · 12,66 s | 5 / 0 · 13,86 s | 1713,5 | 0,000 |

**Eval.** A* làm mượt với `l_d = 0,3 m` được chọn trên tuning. Ở tốc độ đặt 0,6 m/s trên 5 seed eval, robot tới đích **5/5**, không va chạm. Thời gian tới đích trung bình là **13,260 s**, CTE rms trung vị **0,027 m** và khoảng hở nhỏ nhất **0,059 m**.

**Chi phí lập kế hoạch.** Trên 5 bản đồ tuning, A* không làm mượt mất trung vị 15,6 ms và mở rộng trung vị 619 ô. RRT* không làm mượt mất trung vị 1675,0 ms, có trung vị 936 nút và tiếp tục lấy mẫu cũng như thử nối lại sau khi tìm được đường. Hai bộ lập kế hoạch chạy một lần cho mỗi bản đồ, trước khi quét các mức `l_d`. Thời gian đo bằng đồng hồ của lượt chạy này phụ thuộc máy và tải hệ thống.

**Va chạm.** Cả bốn va chạm của ma trận tuning đều xảy ra ở seed `11439322728095581327` với A* hoặc A* làm mượt, tại `l_d = 0,6 m` hoặc 1,0 m và tốc độ đặt 0,6 m/s. Với A* làm mượt và `l_d = 1,0 m`, CTE cực đại là 0,446 m và khoảng hở nhỏ nhất là −0,021 m. Khoảng cách tối thiểu từ tâm tới vật cản suy ra là `0,200 − 0,021 = 0,179 m`, nhỏ hơn bán kính robot. Số đo phù hợp với việc bộ bám nhìn xa cắt qua góc của đường tham chiếu trên bản đồ đó.

## 3. Khoảng nhìn trước × bề rộng hành lang (TN B)

Đường tham chiếu là tâm hành lang, tốc độ đặt 0,6 m/s. Bảy cột khoảng nhìn trước là số lượt tới đích trên 5 seed tuning. Hai cột cuối ghi cấu hình đã chọn trên tuning và số lượt tới đích trên 5 seed eval.

| Bề rộng `W` (m) | 0,2 m | 0,4 m | 0,6 m | 0,8 m | 1,0 m | 1,2 m | 1,4 m | `l_d` chọn (m) | Eval |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 1 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 2 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Trên lưới tuning ở 0,6 m/s, từ `W = 0,6 m` đến `W = 1,2 m`, mức nhìn trước lớn nhất đạt 5/5 xấp xỉ `l_d = W − 0,2 m`. Ở ngay mức `l_d = W`, chỉ có 0/5 đến 3/5 lượt tới đích. Với `W = 1,4 m` hoặc 1,6 m, tất cả mức tới 1,4 m đều đạt 5/5, nên chưa thấy ranh giới trong dải đã quét.

Xét góc vuông lý tưởng và robot tròn bán kính 0,20 m. Trên đoạn thẳng, tâm robot lệch tối đa `W/2 − 0,20` trước khi thân chạm tường. Với `W = 0,60 m`, biên này chỉ 0,10 m. Nếu nối hai điểm trên hai nhánh tâm hành lang cách góc bằng nhau, trung điểm dây cung dài `l_d` cách nhánh tâm gần nhất `l_d/(2√2)`. Với `l_d = 1,20 m`, khoảng này khoảng 0,424 m, lớn hơn biên dọc đoạn thẳng. Trong hành lang rộng 1,60 m, biên dọc đoạn thẳng tăng lên 0,60 m. Đây là phép tính hình học minh họa xu hướng cắt góc. Bộ bám thực đi theo cung, điểm nhìn trước di chuyển mỗi 0,05 s và góc hành lang của lab thay đổi từ 60° đến 110°.

Quy tắc chọn ưu tiên số lượt tới đích, rồi ưu tiên thời gian trung bình của các lượt thành công. Ở `W = 0,6 m` và 0,6 m/s, `l_d = 0,2 m` và 0,4 m đều đạt 5/5 trên tuning, nhưng 0,4 m có thời gian tới đích 19,58 s so với 20,92 s. Ở `W = 1,6 m` và cùng tốc độ, 1,2 m được chọn với 19,30 s, còn 1,4 m mất 19,48 s dù cả hai đều đạt 5/5. Vì thế mức được chọn tăng từ 0,4 m lên 1,2 m rồi giữ nguyên ở hai bề rộng lớn nhất.

Quan hệ theo bề rộng có thể đổi khi robot chạy nhanh hơn hoặc khi hành lang có các góc liên tiếp gần nhau. Có thể chạy thêm `phase_map` với cùng seed và bề rộng nhưng `v_ref = 0,8 m/s`, rồi so số lượt tới đích, CTE rms và khoảng hở nhỏ nhất với phép quét 0,6 m/s.

## 4. Giới hạn

1. Mô phỏng chạy unicycle 20 Hz, robot bán kính 0,20 m và giới hạn vận tốc góc 2 rad/s. Mô hình bỏ qua trượt bánh và động lực học truyền động.
2. TN A dùng bản đồ đã biết, lưới 0,05 m và làm phồng 0,25 m. Sai số định vị và nhiễu LiDAR có thể làm thay đổi khoảng hở của đường đi trong triển khai thực.
3. TN B chỉ khảo sát các hành lang gấp khúc 60°–110° ở tốc độ đặt 0,6 m/s, với 5 seed tuning và 5 seed eval. Kết luận về khoảng nhìn trước phụ thuộc hình dạng đường tham chiếu và các mức đã quét.

Diffusion planner có thể đưa ra đường ít góc gắt hoặc chừa thêm khoảng hở, nên TN A có thể đổi cả CTE rms và số lượt tới đích dù giữ nguyên pure pursuit. TN B dùng tâm hành lang làm tham chiếu, nên thay planner không tác động lên phép đo đó nếu vẫn dùng cùng đường. Khi đổi sang đường do planner học sinh ra, cần quét lại cùng lưới bề rộng và khoảng nhìn trước.

## 5. So sánh với AV

Ở nhánh AV trên đường trống với pure pursuit và tốc độ đặt 23 m/s, tăng trễ actuator từ 0,1 s lên 0,3 s làm CTE rms tăng từ **0,003 m lên 0,552 m** dù cả hai lượt đều hoàn thành. Ở nhánh Robot trên seed tuning với tốc độ đặt 0,6 m/s và hành lang rộng 1,6 m, tăng nhìn trước từ 0,4 m lên 1,2 m làm CTE rms trung vị tăng từ **0,024 m lên 0,141 m**, nhưng cả hai cấu hình vẫn đạt 5/5. Cùng mức nhìn trước 1,2 m, thu hành lang từ 1,6 m xuống 0,6 m làm số lượt tới đích giảm từ 5/5 xuống 0/5 và khoảng hở nhỏ nhất giảm từ 0,174 m xuống −0,010 m. Trễ ở AV làm lệnh sửa sai đến sau khi xe đã đi thêm, còn khoảng nhìn trước dài ở Robot làm đường bám cắt góc và tiêu tốn biên hở. CTE rms của các lượt Robot dừng do va chạm chỉ mô tả quãng đường trước khi dừng.

## Ghi nhận hỗ trợ

Codex triển khai 7 TODO Robot, soạn dự đoán trước khi chạy, thực hiện kiểm thử và thí nghiệm, tổng hợp kết quả và đối chiếu hai nhánh trong cùng báo cáo. Mô hình 2D, lưới thí nghiệm và luật chọn tham số lấy từ đề Day 25.

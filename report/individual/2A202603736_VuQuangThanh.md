# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Vũ Quang Thanh  ·  MSSV: 2A202603736  ·  Ngày: 08/12/26

Số liệu lấy từ `results.json`, `results/*.csv` (và file bonus nếu có). Ghi số với 3–4 chữ số thập phân. Giữ sáu tiêu đề đánh số. Thay các ô <điền> bằng câu trả lời hoặc số đo.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503 m, `xyz_p95_m` = 0.6909 m (predictor `noisy`). Robot sai tối đa bao nhiêu mét với 95 % điểm? Vì sao phải nhân median khi chấm, và vì sao số sau median scaling không phải là độ chính xác khi chạy thật?

- **Sai số tối đa với 95 % điểm:** Với 95 % số điểm 3D hợp lệ (`69870` pixel), khoảng cách Euclid 3D giữa điểm dự đoán đã căn chỉnh và điểm thật không vượt quá **`0.6909` m** (`xyz_p95_m = 0.6909` m, lớn gấp hơn 4,5 lần sai số trung vị `xyz_median_m = 0.1503` m). Khi lập quỹ đạo tránh va chạm, robot phải cộng biên an toàn theo đuôi `p95` thay vì trung vị vì va chạm xảy ra ở nhóm điểm lệch mạnh nhất.
- **Vì sao phải nhân `median` khi chấm:** Từ một ảnh đơn (monocular), độ sâu bị nhập nhằng thang đo toàn cục (scale ambiguity). Predictor `noisy` bị lệch tỉ lệ toàn cục (`×0.8` kèm nhiễu 5 %), nên nếu chấm thẳng hàng `none` thì sai số rất lớn (`AbsRel = 0.2000`, `RMSE = 1.1610` m, `δ1 = 0.4993`). Nhân `scale = median(gt) / median(pred) = 1.2671` (xấp xỉ `1 / 0.8 = 1.25`) giúp tách lỗi thang đo toàn cục khỏi chất lượng hình học tương đối của bản đồ độ sâu (`AbsRel` giảm xuống `0.0419`, `RMSE` còn `0.2994` m, `δ1 = 1.0000` tức `0.999971`), đồng thời dùng trung vị (`median`) thay vì trung bình (`mean`) để bền vững trước điểm ngoại lai.
- **Vì sao số sau `median scaling` không phải độ chính xác khi chạy thật:** Hệ số `scale = 1.2671` là phép căn chỉnh kiểu "oracle" được tính từ toàn bộ ground-truth depth dày của chính khung hình đang xét — dữ liệu không tồn tại trên robot khi vận hành thực tế, và hệ số này còn trôi theo từng cảnh. Nếu robot không có cảm biến đo khoảng cách tuyệt đối đi kèm (như LiDAR thưa, stereo, ToF hoặc kích thước vật chuẩn) để neo lại tỉ lệ trực tuyến, sai số thực tế mà bộ điều khiển gánh chịu sẽ ở mức hàng `none` (`RMSE = 1.1610` m) chứ không phải `0.2994` m.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

Vì sao `lsq_disparity` tốt hơn? Mô hình metric cần căn chỉnh thế nào?

- **Vì sao `lsq_disparity` tốt hơn hẳn:** Các mô hình đơn ảnh tương đối (như MiDaS, Depth Anything V2 bản relative và predictor `relative` có dạng `d = a / z + b`) được huấn luyện với hàm mất mát bất biến theo tỉ lệ và độ dời (scale-and-shift invariant) trong **không gian nghịch đảo độ sâu (disparity `1/z`)**. Khi có độ dời `b ≠ 0`, phép nghịch đảo trực tiếp `1 / d = z / (a + b·z)` phụ thuộc **phi tuyến** vào độ sâu thật `z`: nhân một tỉ lệ `median` không khử được độ dời `b` (`AbsRel = 0.1222`, `δ1 = 0.9434`), còn `lsq_depth` dùng đường thẳng `s·(1/d) + t` để xấp xỉ hàm phân thức hữu tỉ nên vẫn để lại độ cong sai số hệ thống ở vùng gần và xa (`AbsRel = 0.0786`, `δ1` tụt xuống `0.9241`). Ngược lại, `lsq_disparity` khớp bình phương tối thiểu `s·d + t ≈ 1 / gt` trực tiếp trong không gian disparity (`s = 0.3297`, `t = -0.0635`) rồi mới nghịch đảo `1 / (s·d + t)`, khôi phục đúng dạng hàm sinh dữ liệu nên giảm `AbsRel` xuống `0.0397` (`RMSE = 0.2804` m, `xyz_p95_m = 0.6856` m) và nâng `δ1` lên `1.0000` (`0.999971`).
- **Mô hình metric cần căn chỉnh thế nào:** Mô hình metric đã dự đoán trực tiếp độ sâu theo đơn vị **mét** (không có độ dời trên inverse depth). Khi vận hành không có điểm neo, robot dùng trực tiếp đầu ra `none` (và khi chấm điểm cần báo cả hàng `none`). Nếu chuyển sang camera có tiêu cự `f` hoặc miền cảnh khác làm lệch thang đo hệ thống, chỉ cần nhân một hệ số tỉ lệ (`median scaling`) hoặc khớp tuyến tính trong không gian `depth` (`lsq_depth`) từ một tập điểm chuẩn, không cần căn trong không gian disparity (như với `noisy`, `median` đã đưa `AbsRel` về `0.0419`, sát mức `lsq_depth = 0.0405`).

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.9766% | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.5391% | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.7630% | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.8750% | 0.0399 | 0.6944 |

Mật độ thấp nhất chấp nhận được? Vì sao kết luận có thể không giữ trên dữ liệu thật?

- **Mật độ thấp nhất chấp nhận được:** Trong thí nghiệm này, mật độ thưa nhất được quét là **mỗi 24 hàng, mỗi 2 cột (`1.8750%` pixel, khoảng `1440` điểm neo/khung)** vẫn hoàn toàn chấp nhận được. Lý do là `fit_scale_shift` chỉ ước lượng **2 tham số toàn cục** `(s, t)` cho toàn khung hình; với ~`1440` điểm neo phân bố khắp dải độ sâu của cảnh, bài toán bình phương tối thiểu đã dư bậc tự do rất lớn và hội tụ chặt, khiến `AbsRel` chỉ tăng `0.0002` (`0.0397` lên `0.0399`) và `xyz_p95` chỉ chênh `0.0015` m (`0.6929` m lên `0.6944` m) so với dùng toàn bộ `gt_dense`.
- **Vì sao kết luận có thể không giữ trên dữ liệu thật:** Ở mô phỏng, quan hệ affine trên disparity là chính xác toàn ảnh, nhiễu 5 % độc lập từng pixel (i.i.d.) và các hàng mẫu trải đều từ trên xuống dưới. Trên robot thật: (1) **sai số của mạng học sâu có tương quan không gian mạnh** (lệch hệ thống trên cả mảng sàn bóng, kính, tường trơn hoặc vật lạ nên không tự triệt tiêu khi lấy ít điểm); (2) **tia LiDAR phân bố dồn cục** ở một dải góc ngẩng hẹp ngang thân robot (nếu các tia rơi gần cùng một mặt phẳng độ sâu thì hệ phương trình ước lượng đồng thời `s` và `t` bị suy biến); và (3) **lỗi ngoại hiệu chuẩn (extrinsic), thị sai mép vật (occlusion bleeding) và lệch thời gian chụp** giữa LiDAR với camera tạo ra nhiều điểm neo ngoại lai lớn làm chệch nghiệm bình phương tối thiểu khi số điểm neo quá ít.

## 3. Ngưỡng mặt đường

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

Nhận xét đánh đổi. Ngưỡng nào chấp nhận được cho robot phải tránh vật thấp?

- **Nhận xét đánh đổi:** Mặt đường tổng hợp có độ dốc, độ cong nhẹ dạng lòng chảo và nhiễu độ nhám (`σ ≈ 0.03` m), trong khi RANSAC chỉ xấp xỉ toàn cảnh bằng **một mặt phẳng duy nhất** dày `±threshold`:
  - Khi `threshold` nhỏ (`0.1` m), lát cắt phẳng mỏng nên bảo toàn rất tốt điểm vật thể (`object_points_lost = 0.0270`) và điểm chướng ngại thấp (`low_obstacle_points_lost = 0.2286`), nhưng bỏ sót `3.35 %` điểm mặt đường ở vùng xa bị cong lệch khỏi mặt phẳng (`ground_recall = 0.9665`). Lượng điểm đường sót lại này (~1.200 điểm/khung) bị DBSCAN gom thành hàng chục cụm giả (`34.0–82.2` box/khung trên seed 0–4), kéo `precision` xuống rất thấp (`0.0657–0.1412`).
  - Khi tăng `threshold` lên `0.2` m và `0.3` m, lát cắt phẳng ôm trọn mặt đường cong (`ground_recall` đạt `0.9957` và `0.9999`), triệt tiêu cụm giả trên mặt đường nhưng lại "ăn" vào phần chân của ô tô/người (`object_points_lost` tăng lên `0.0759` rồi `0.1291`) và **nuốt gần như trọn vẹn các chướng ngại thấp** (vốn chỉ cao `0.20–0.35` m), đẩy `low_obstacle_points_lost` lên `0.5866` ở `0.2` m và **`0.9798` (97,98 %)** ở `0.3` m.
- **Ngưỡng chấp nhận được cho robot phải tránh vật thấp:** Chỉ chấp nhận được **`threshold = 0.10` m hoặc tối đa `0.15` m**, trong đó **`0.15` m** là lựa chọn cân bằng tốt nhất (chọn `0.10` m nếu yêu cầu an toàn tuyệt đối và chấp nhận xử lý hậu kỳ cụm nhiễu). Ở `0.20` m và `0.30` m, từ `58.66 %` đến `97.98 %` điểm vật thấp bị xóa khiến các vật cao `0.20–0.35` m không còn đủ `min_points = 5` để tạo cụm, làm robot "mù" trước vật cản thấp trên sàn. Tại **`threshold = 0.15` m** (nhỏ hơn chiều cao tối thiểu `0.20` m của chướng ngại thấp), `ground_recall` đã đạt `0.9883` (giảm một nửa số box nhiễu so với `0.10` m, từ `82.2` xuống `41.8` box/khung ở `eps = 0.6`) mà vẫn giữ lại được **`56.10 %`** điểm chướng ngại thấp (`low_obstacle_points_lost = 0.4390`) để robot phát hiện và né tránh.

## 4. DBSCAN và box

Số box mỗi khung so với số box nhãn. Khi nào DBSCAN gộp hoặc tách vật? `eps` nên đổi theo khoảng cách thế nào?

- **Số box mỗi khung so với số box nhãn:** Số box dự đoán luôn lớn gấp nhiều lần số box nhãn. Trên tập giữ lại seed 5–9 với cấu hình mặc định (`threshold = 0.15, eps = 0.6`), pipeline sinh trung bình **`38.2000` box/khung** (`28–45` box) so với chỉ **`9.2000` box nhãn/khung** (`8–11` box; tổng `37` TP nhưng tới `154` FP); trên seed 0–4 là `41.8000` so với `7.6000` box nhãn (thậm chí `82.2000` box/khung ở `threshold = 0.1, eps = 0.6`). Ngay cả khi nâng lên `(0.3, 0.8)`, vẫn có `15.0000` box/khung so với `9.2000` box nhãn trên seed 5–9. Có 3 nguyên nhân chính: (1) **vật thể thật không có nhãn** — cảnh có cột, tường dài (`y = 18` m) và chướng ngại thấp nhưng nhãn chỉ đánh cho ô tô và người đi bộ, nên mọi cụm DBSCAN trên cột/tường/vật thấp đều thành FP; (2) **điểm mặt đường cong sót lại** sau RANSAC kết cụm thành nhiều box nhiễu; và (3) **hiện tượng tách vỡ cụm** trên tường dài hoặc thân xe ở xa. Ngoài ra, `cluster_boxes` chỉ tạo box thẳng trục (`yaw = 0`) ôm phần bề mặt hình chữ L mà LiDAR chiếu tới trên ô tô xoay, làm `mean_iou` chỉ đạt quanh `0.4851–0.4924`.
- **Khi nào DBSCAN gộp hoặc tách vật:**
  - *Gộp nhiều vật thành một box (under-segmentation):* Khi khoảng cách Euclid nhỏ nhất giữa bề mặt hai vật (hoặc giữa vật với tường, cột hay dải điểm đường sót lại đóng vai trò "cầu nối") **nhỏ hơn hoặc bằng `eps`** (ví dụ hai người đi bộ đứng cách nhau `< 0.8` m hoặc người đi sát thân ô tô). Box gộp bị phình kích thước làm BEV IoU tụt dưới ngưỡng `0.3`, vừa gây FP vừa làm mất TP (tăng FN).
  - *Tách một vật thành nhiều box (over-segmentation):* Khi khoảng cách giữa các điểm/vòng tia LiDAR liền kề trên **cùng một vật lớn hơn `eps`** (hoặc mật độ cục bộ dưới `min_points = 5` trong bán kính `eps`). Điều này xảy ra khi `eps` nhỏ (`0.4` m) đối với ô tô dài `3.9–4.8` m hoặc tường ở xa (nơi các vòng tia thưa ra), hoặc khi một vật ở gần che khuất phần giữa thân vật phía sau, chia đám mây điểm của vật đó thành hai mảnh rời nhau.
- **`eps` nên thay đổi theo khoảng cách thế nào:** Tia LiDAR quét theo bước góc cố định (`64` vòng góc ngẩng `Δφ`, bước góc phương vị `Δθ = 0.4°`), nên ở khoảng cách ngang `r = √(x² + y²)` khoảng cách không gian giữa hai điểm lân cận giãn ra **tuyến tính theo `r`** (`Δs_ngang ≈ r·Δθ`, `Δs_dọc ≈ r·Δφ`, và còn giãn mạnh hơn khi tia xiên góc nhỏ xuống mặt bên vật). Vì vậy `eps` không nên là hằng số mà cần **tăng tuyến tính theo khoảng cách `r`**, ví dụ `eps(r) = eps_0 + k·r` (hoặc `eps(r) = max(eps_min, α·r)`, hay gom cụm trực tiếp trên lưới góc–cự ly range image): ở gần (`5–10` m) giữ `eps` nhỏ (`~0.3–0.4` m) để tách rõ hai người đi cạnh nhau, còn ở xa (`30–40` m) mở rộng `eps` (`~0.8–1.2` m) để giữ các vòng tia thưa trên cùng một ô tô thuộc về một cụm duy nhất.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1455 / 0.1416 | 0.0917 / 0.0537 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

Vì sao ảnh không kết cấu hỏng? Vì sao RMSE và p95 xếp hạng `nearest`/`linear` ngược nhau, và robot nên tin chỉ số nào?

- **Lý do chọn cấu hình SGBM `(numDisparities = 32, blockSize = 7)` trên seed 0–4:** Trong các cấu hình thỏa độ phủ `≥ 0.80` trên seed 0–4, `(32, 7)` đạt `xyz_p95_m` thấp nhất là `0.6845` m (`độ phủ = 0.8922`, `AbsRel = 0.0435`). Với `f = 207.8461` px và `B = 0.12` m, `numDisparities = 16` bị giới hạn độ sâu gần nhất `z_min = f·B / 16 = 1.5588` m nên cắt mất vật gần ở `1.38` m (`xyz_p95` xấu `0.7913–0.9031` m); `numDisparities = 32` hạ `z_min` xuống `0.7794` m bao phủ trọn cảnh mà không làm rìa trái mất ảnh quá rộng như `numDisparities = 48` (`độ phủ` giảm còn `0.8456`); còn `blockSize = 7` đủ lớn để giảm nhiễu so khớp so với `3, 5` nhưng chưa làm bè mép vật (edge fattening) như `9`.
- **Vì sao ảnh không kết cấu hỏng:** SGBM tìm điểm tương ứng dọc dòng epipolar bằng chi phí so khớp cường độ sáng trong cửa sổ `blockSize × blockSize` cộng hàm phạt độ trơn `P1, P2`. Khi bề mặt vật và tường chỉ có màu phẳng đồng nhất (không có hoa văn/gradient không gian), mọi vị trí dịch chuyển `d` trong vùng đồng màu đều cho chi phí so khớp gần như bằng nhau (suy biến tương ứng). Hệ quả là bộ lọc `uniquenessRatio` và kiểm tra trái–phải `disp12MaxDiff` loại bỏ hàng loạt pixel (kéo độ phủ từ `0.8935` xuống `0.7721`), còn những pixel lọt qua lại bị thành phần làm trơn `P1, P2` kéo lan disparity sai từ biên vật vào giữa mảng phẳng, khiến `AbsRel` tăng gần 7 lần (từ `0.0428` lên `0.2884`) và `xyz_p95` vọt từ `0.6708` m lên **`4.7306` m**.
- **Vì sao `RMSE` và `xyz_p95` xếp hạng `nearest` / `linear` ngược nhau, và robot nên tin chỉ số nào:**
  - *Cơ chế ngược thứ tự:* Đa số diện tích khung hình TUM (~90–95 % pixel) nằm trên các mặt phẳng/mặt cong trơn (mặt bàn, sàn, tường), nơi độ sâu thay đổi liên tục; nội suy `linear` trên lưới tam giác Delaunay tái tạo đúng độ dốc bề mặt nên giảm sai số ở đại đa số pixel bên trong mặt (`xyz_median_m` của `linear` ở 5 % chỉ `0.0029` m so với `0.0051` m của `nearest`), nhờ đó kéo trung bình toàn ảnh **`RMSE`** của `linear` thấp hơn `nearest` ở cả 1 %, 5 % và 10 % (`0.1268 < 0.1455` m; `0.0811 < 0.0917` m; `0.0639 < 0.0718` m). Tuy nhiên, tại các **mép gián đoạn độ sâu** giữa vật tiền cảnh và nền hậu cảnh (chiếm tỉ lệ diện tích nhỏ nhưng rơi đúng vào đuôi 5 % sai số lớn nhất), `linear` nối tam giác bắc cầu qua mép vật và pha trộn tuyến tính hai độ sâu, tạo ra đám mây **"điểm bay" (flying pixels)** lơ lửng giữa không trung với sai số hàng chục cm. Ngược lại, `nearest` chỉ gán pixel về độ sâu thật của tiền cảnh hoặc hậu cảnh gần nhất mà không bịa ra giá trị trung gian, nên **`xyz_p95`** của `nearest` nhỏ hơn xấp xỉ một nửa so với `linear` ở mọi mật độ (`0.1416` vs `0.2621` m ở 1 %; `0.0537` vs `0.1179` m ở 5 %; `0.0329` vs `0.0718` m ở 10 %).
  - *Robot nên tin chỉ số nào:* Robot dựng bản đồ chiếm dụng 3D (voxel/costmap), tránh va chạm hoặc gắp vật cần tin vào **`xyz_p95` (và ưu tiên `nearest` hoặc bộ nội suy bảo toàn biên thay vì `linear` thuần)**. Một vài phần trăm "điểm bay" của `linear` đủ tạo chướng ngại ảo chắn kín lối đi trong không gian 3D khiến robot phanh/kẹt đường, hoặc làm nhòe biên vật thật gây va quệt, trong khi lợi thế vài milimét của `RMSE` trên mặt tường phẳng hầu như không mang lại thêm giá trị an toàn.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.3 | 0.8 | 0.4933 | 0.8043 | 0.6116 | 0.9237 |

Lý do chọn, và một rủi ro khi chuyển sang dữ liệu thật.

- **Lý do chọn và phân tích đánh đổi:**
  - Thiết lập được chọn hoàn toàn dựa trên lưới quét **seed tuning 0–4** rồi mới chấm một lần trên **seed giữ lại 5–9** để đảm bảo tính khách quan. Trên seed 0–4, cho bài toán phát hiện box đối tượng có nhãn (ô tô và người đi bộ), cấu hình **`(threshold = 0.3, eps = 0.8)`** đạt **F1 cao nhất** (`F1 = 0.5045`, `P = 0.3836`, `R = 0.7368`, kéo số box từ `41.8` ở mặc định xuống `14.6` box/khung): `threshold = 0.3` m nâng `ground_recall` lên `0.9999`, xóa sạch các cụm nhiễu từ mặt đường cong và phần lớn vật thấp không có nhãn (giúp `P` tăng hơn gấp đôi), còn `eps = 0.8` m giúp gom liền các vòng tia thưa trên thân xe ở xa thay vì xé lẻ như `eps = 0.4` (`R` tăng từ `0.6316` lên `0.7368`). Kiểm chứng trên tập giữ lại **seed 5–9**, `F1` tăng gần gấp đôi so với mặc định (`0.6116` so với `0.3122`), `P` tăng từ `0.1937` lên `0.4933` (FP giảm từ `154` xuống `38`) trong khi vẫn bảo toàn `R = 0.8043`.
  - **Đánh đổi cần lưu ý:** Cái giá rất rõ của `threshold = 0.3` m là `low_obstacle_points_lost` tăng từ `0.4547` lên **`0.9237`** trên seed 5–9 (`0.9798` trên seed 0–4) và `object_points_lost` tăng từ `0.0681` lên `0.1547`, vì dải mặt phẳng `±0.30` m nuốt gần hết các chướng ngại thấp cao `0.20–0.35` m. Do đó, `(0.3, 0.8)` chỉ nên dùng khi module LiDAR này chuyên trách phát hiện phương tiện/người đi bộ và robot đã có cảm biến tầm gần (như stereo/RGB-D hướng sàn) để canh vật thấp; nếu chính pipeline LiDAR này phải tự tránh vật thấp trên sàn, bắt buộc phải đánh đổi F1 để hạ `threshold` về `0.15` m (giữ `low lost = 0.4547`).
- **Một rủi ro lớn khi chuyển sang dữ liệu thật (KITTI / VinFast):** **Giả định mặt đường là một mặt phẳng toàn cục duy nhất của RANSAC bị vỡ trên địa hình đường phố thực** (kết hợp với `eps = 0.8` m cố định trong cảnh đông đúc). Đường thực có vỉa hè (cao `10–20` cm), dốc cầu/hầm, độ nghiêng thoát nước mặt đường và góc chúi/nghiêng (pitch/roll) của robot/xe khi phanh hoặc qua gờ giảm tốc: một mặt phẳng RANSAC trên toàn bán kính `40` m với `threshold = 0.3` m sẽ xóa mất hoàn toàn bờ vỉa hè ở gần (nguy cơ leo vỉa) đồng thời để sót cả mảng đường dốc ở xa thành "bức tường" vật cản giả (ngoài thực tế cần thay bằng tách mặt đường chia vùng cục bộ như Patchwork++). Bên cạnh đó, trong giao thông đô thị mật độ cao (nhiều xe máy/người đi bộ đi sát nhau `< 0.8` m như dữ liệu VinFast), `eps = 0.8` m cố định sẽ gộp cả cụm xe máy/người đi cạnh nhau hoặc xe đỗ sát tường thành một box lớn duy nhất, làm hỏng định vị từng đối tượng.

## Bonus (nếu làm)

Không thực hiện phần Bonus.

## Dùng AI

Có sử dụng trợ lý AI (Antigravity) để:
- Gỡ lỗi và sửa lại một số hàm TODO sau khi tự viết chưa qua test (`depth_metrics`, `fit_scale_shift` trong `src/robot/perc3d/metrics.py` và `ground_plane`, `evaluate_boxes` trong `src/robot/perc3d/lidar.py`), cũng như chạy `pytest` kiểm tra lại.
- Đối chiếu số liệu thực nghiệm (`depth.json`, `stereo_sweep.csv`, `tum.json`) với các mốc kiểm tra trong `CHECKPOINTS.md` và rà soát diễn giải cho báo cáo.

Mọi dòng code nộp, quy trình chạy thực nghiệm và số liệu trong báo cáo đều đã được kiểm tra lại và hiểu rõ.



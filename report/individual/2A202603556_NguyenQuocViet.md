# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Nguyễn Quốc Việt  ·  MSSV: 2A202603556  ·  Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, `src/robot/results/*.csv` và `src/robot/results/ground_choice.json`, sinh bằng `python run_all.py all` và `python run_all.py ground --seeds 5 6 7 8 9 --threshold 0.1 --eps 0.4 --out results/ground_choice.json`. Bảng depth ở câu 1–2 là ảnh render seed 0 (320 × 240, 69870 pixel hợp lệ). Bảng `sparse_align` và bảng sweep là trung bình trên seed tuning 0–4. Số cuối của LiDAR và stereo báo trên seed giữ lại 5–9. Kiểm tra chiếu ngược rồi chiếu xuôi (TODO 1–2) cho sai số lớn nhất `roundtrip_max_error_m` = 0.0 m.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503, `xyz_p95_m` = 0.6909 (predictor `noisy`, seed 0, sau khi khớp `lsq_depth` bằng toàn bộ GT).

**Robot sai tối đa bao nhiêu mét với 95 % điểm?** Ngay cả khi đã căn tỉ lệ bằng GT dày (trường hợp lý tưởng), 95 % điểm 3D sai dưới 0.69 m và một nửa số điểm sai dưới 0.15 m. Đuôi p95 lớn vì nhiễu của predictor là 5 % *theo tỉ lệ* của depth. Cùng 5 % đó chỉ là vài cm ở hộp gần (≈ 1.3 m) nhưng thành 0.5–0.9 m ở tường sau (≈ 9 m). Sai số còn được nhân với độ dài tia ở mép ảnh. Vì vậy p95 do các pixel xa và pixel ở rìa ảnh quyết định.

**Vì sao phải nhân median khi chấm?** Predictor `noisy` cho depth đúng hình dạng nhưng sai thang đo (×0.8). Ảnh đơn không chứa thông tin tỉ lệ tuyệt đối, nên giao thức KITTI/monodepth2 nhân `median(gt)/median(pred)` để tách lỗi *tỉ lệ toàn cục* khỏi lỗi *cấu trúc*. Scale tìm được là 1.2671, gần 1/0.8 = 1.25. Sau khi bù, AbsRel giảm từ 0.2000 xuống 0.0419 và δ1 từ 0.4993 lên 1.0000. Phần còn lại là nhiễu 5 % từng pixel.

**Vì sao số sau median scaling không phải độ chính xác khi chạy thật?** Hàng `median` dùng median của chính GT trong ảnh đang chấm. Robot không có GT dày khi chạy, nên không tính được scale này. Nếu không có nguồn thang đo khác (LiDAR, stereo, độ cao camera đã biết), robot chạy với số của hàng `none`: AbsRel 0.2000, RMSE 1.1610 m, chỉ 49.93 % pixel đạt δ1. Một vật cách 2 m sẽ bị đặt ở khoảng 1.6 m. Muốn có số median scaling ngoài thực tế thì phải ước scale từ cảm biến khác, như bước 2b.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

**Vì sao `lsq_disparity` tốt hơn?** Predictor `relative` trả inverse depth dạng `a/depth + b` (trong `predict.py`: a = 3, b = 0.2, cộng nhiễu 5 % trên depth), giống đầu ra của Depth Anything V2 relative hay MiDaS. Khi đổi về depth, `1/(a/z + b) = z/(a + b·z)` là hàm phi tuyến của `z`:

- `none` dùng thẳng `1/pred`, sai cả thang đo lẫn hình dạng: AbsRel 0.7454, δ1 = 0.
- `median` chỉ sửa một hệ số nhân, không bỏ được độ dời `b`. Vật xa bị nén lại nhiều hơn vật gần: AbsRel 0.1222.
- `lsq_depth` khớp `s·pred + t` trên depth. Phép affine trên depth không biểu diễn được `1/(s·d + t)`, nên vẫn còn sai số hệ thống: AbsRel 0.0786, δ1 còn thấp hơn `median` (0.9241).
- `lsq_disparity` khớp `s·pred + t ≈ 1/gt`, đúng mô hình đã sinh dữ liệu. Sau khi khớp chỉ còn nhiễu 5 %: AbsRel 0.0397, bằng đúng hàng `lsq_disparity` của predictor `noisy` (0.0397).

**Mô hình metric cần căn chỉnh thế nào?** Mô hình metric (ví dụ Depth Anything V2 Metric Indoor) đã trả mét. Nếu nó chỉ lệch thang đo thì một hệ số nhân (median scaling, hoặc một scale khớp từ vài điểm LiDAR) là đủ. Không nên khớp trong disparity vì đầu ra không phải inverse depth. Khi báo cáo phải ghi cả hàng `none`, vì đó là số dùng được khi robot không có GT.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 | 0.0399 | 0.6944 |

Giảm từ GT dày (90.98 % pixel) xuống 1.88 % pixel, AbsRel chỉ tăng từ 0.0397 lên 0.0399 và `xyz_p95_m` chỉ tăng khoảng 1.5 mm (0.6929 → 0.6944 m). Lý do: bài toán chỉ có hai ẩn `s`, `t`. Với predictor giả lập, nhiễu độc lập từng pixel và các hàng được lấy đều từ trên xuống dưới ảnh, phủ cả vùng gần lẫn vùng xa. Khoảng 1400 điểm neo ở mức 1.88 % là thừa để ước hai số.

**Mật độ thấp nhất chấp nhận được:** trên dữ liệu tổng hợp này là **1.88 %** (mỗi 24 hàng, mỗi 2 cột), vì sai lệch so với GT dày nhỏ hơn 0.001 AbsRel và vài mm ở p95. Khi lên robot thật, tôi sẽ không chấp nhận mức này ngay mà dùng 7.54 % (mỗi 6 hàng) làm mức an toàn cho tới khi đo lại trên dữ liệu thật.

**Vì sao kết luận có thể không giữ trên dữ liệu thật?**

- Lỗi của mô hình thật có tương quan không gian: sai cả một vật hay một vùng (kính, bề mặt bóng, vùng tối), không phải nhiễu độc lập. Ít điểm neo rơi vào đúng vùng sai sẽ kéo lệch `s`, `t` cho cả ảnh.
- LiDAR thật dồn điểm vào vài hàng và một khoảng độ sâu hẹp (thường là sàn gần robot), nên phép khớp ngoại suy kém ra vùng xa.
- Đầu ra mô hình thật không đúng hoàn toàn dạng affine trên disparity.
- Điểm LiDAR chiếu lên ảnh còn chịu sai extrinsic, lệch thời gian, và thị sai ở mép vật (LiDAR thấy nền sau nhưng camera thấy tiền cảnh). Các lỗi này tạo điểm neo sai. Cần khớp bền vững (RANSAC hoặc Huber) và đo lại mật độ trên dữ liệu thật như ở TUM.

## 3. Ngưỡng mặt đường

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

(Trung bình seed tuning 0–4 trong `sweep.table`. Ba cột này chỉ phụ thuộc `threshold`, không phụ thuộc `eps`.)

**Đánh đổi.** Mọi điểm nằm trong dải `|n·p + d| ≤ threshold` quanh mặt phẳng RANSAC bị gán là mặt đường và bị xoá trước khi gom cụm.

- **Tăng threshold:** dải dày hơn nên `ground_recall` tăng từ 0.9665 lên 0.9999. Đổi lại, phần thấp của vật cũng rơi vào dải. Chướng ngại thấp chỉ cao 0.2–0.35 m (`data.py`), nên ở threshold 0.3 gần như cả vật biến mất (`low_obstacle_points_lost` 0.9798). Ở 0.2 mất 0.5866. Ngay cả ô tô và người cũng mất phần chân (`object_points_lost` tăng từ 0.0270 lên 0.1291).
- **Giảm threshold:** giữ được vật thấp, nhưng mặt đường tổng hợp không phẳng. Nó có độ dốc ±0.01, một "lòng chảo" cong lên khi ra xa (cao thêm 0.09–0.18 m ở 30 m), độ nhám σ = 3 cm và nhiễu khoảng cách 2 cm. Một mặt phẳng duy nhất không ôm hết mặt đường xa, nên ở threshold 0.1 còn 3.35 % điểm mặt đường không bị xoá. Các điểm này thành các cụm giả ở xa (xem câu 4).

**Ngưỡng chấp nhận được cho robot phải tránh vật thấp: 0.1.** Đây là ngưỡng duy nhất trong lưới giữ được hơn 75 % điểm của chướng ngại thấp (chỉ mất 0.2286). Ở 0.15 robot đã mất 43.9 % điểm, vật thấp nhỏ hoặc ở xa có thể biến mất hoàn toàn. Cái giá là thêm box giả từ mặt đường xa. Với robot, box giả chỉ khiến nó dừng hoặc đi vòng không cần thiết. Mất một vật thấp thì có thể gây va chạm, nên tôi nghiêng về phía an toàn.

## 4. DBSCAN và box

**Số box mỗi khung so với số box nhãn.** Với thiết lập mặc định (0.15 / 0.6) trên seed 5–9, pipeline sinh 38.2 box/khung trong khi chỉ có 9.2 box nhãn/khung (tp 37, fp 154, fn 9 trên 5 khung). Tôi viết thêm một script chẩn đoán phụ, gán mỗi cụm theo nhãn điểm chiếm đa số. Số liệu của script này không nằm trong `results.json`. Trên seed 5–9 với 0.15 / 0.6, mỗi khung có trung bình:

- 19.2 cụm là mảnh mặt đường sót lại, tất cả ở xa hơn 20 m;
- 9.2 cụm thuộc ô tô;
- 3.2 cụm cột, 2.6 cụm người, 2.0 cụm chướng ngại thấp, 2.0 cụm tường.

Như vậy số box thừa đến từ ba nguồn:

1. **Vật không có nhãn:** cột, tường và chướng ngại thấp vẫn là vật thật nên DBSCAN gom thành cụm. Chấm theo nhãn thì chúng là FP.
2. **Mảnh mặt đường:** mặt phẳng không ôm hết mặt đường cong ở xa.
3. **Một vật bị tách thành nhiều cụm:** 27 % số ô tô bị tách thành hơn một cụm, trung bình 1.39 cụm/ô tô.

Box thẳng trục bao một ô tô xoay mà LiDAR chỉ thấy hình chữ L, nên IoU với box nhãn xoay cũng thấp (`mean_iou` 0.4851).

**Khi nào DBSCAN gộp hoặc tách?** DBSCAN nối các điểm lõi cách nhau ≤ `eps` thành chuỗi (kiểu single-link).

- **Gộp** khi hai vật có khoảng hở nhỏ hơn `eps`, hoặc một chuỗi điểm bắc cầu giữa chúng: người đứng sát ô tô, cột sát tường, hai xe đỗ sát nhau, hoặc vật nối với mảnh mặt đường sót.
- **Tách** khi khoảng cách giữa các điểm trên cùng vật lớn hơn `eps`, hoặc một đoạn không đủ `min_points` = 5 điểm lân cận: vật ở xa, bị che một phần (cột hoặc người đứng trước xe), mất điểm do dropout 8 %, hoặc chỉ thấy hai mặt của chữ L.

Script chẩn đoán cho thấy tỉ lệ ô tô bị tách giảm khi `eps` tăng: 36 % ở 0.4, 27 % ở 0.6, 15 % ở 0.8 (seed 5–9). Đổi lại, `eps` lớn dễ gộp vật hơn.

`eps` còn tương tác với mặt đường sót. Ở threshold 0.1 trên seed 0–4, số box là 34.0 / 82.2 / 64.6 khi `eps` = 0.4 / 0.6 / 0.8:

- Với `eps` 0.4, các vòng quét mặt đường xa quá thưa. Bước góc 0.4° ≈ 0.2 m giữa hai điểm ở 30 m, nên một điểm có ít hơn 5 lân cận, không thành điểm lõi và bị coi là nhiễu.
- Với `eps` 0.6, mỗi cung vòng quét đủ 5 lân cận và thành một cụm riêng: 64.4 cụm mặt đường/khung.
- Với `eps` 0.8, nhiều cung nối vào nhau nên còn 49.6 cụm.

**`eps` nên đổi theo khoảng cách thế nào?** Khoảng cách giữa hai điểm LiDAR kề nhau tăng tuyến tính theo khoảng cách `r`: khoảng `r·Δθ`, với Δθ ≈ 0.4° theo phương ngang và ≈ 0.43° giữa hai vòng, tức khoảng 0.007 rad. `eps` cố định thì hoặc tách vật xa, hoặc gộp vật gần. Nên cho `eps` tăng theo khoảng cách, ví dụ `eps(r) = max(0.3, k·r·Δθ)` với k ≈ 3: 0.3 m ở 10 m, khoảng 0.45 m ở 20 m, khoảng 0.9 m ở 40 m. Một cách khác là gom cụm trên ảnh range (lân cận theo góc thay vì theo mét). `min_points` cũng nên giảm theo khoảng cách vì vật xa có ít điểm hơn.

## 5. Stereo và ảnh thật

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

**Cấu hình SGBM và lý do.** Quy tắc chọn trên seed 0–4: lấy cấu hình có `xyz_p95_m` nhỏ nhất trong các cấu hình có độ phủ ≥ 0.8. Kết quả là `numDisparities` 32, `blockSize` 7 (trên seed 0–4: độ phủ 0.8922, AbsRel 0.0435, p95 0.6845 m). Trên seed giữ lại 5–9, cấu hình này giữ nguyên chất lượng: độ phủ 0.8935, AbsRel 0.0428, p95 0.6708 m.

- `numDisparities` là disparity lớn nhất, nên quyết định độ sâu gần nhất đo được: `z_min = f·B/numDisparities = 207.8 × 0.12 / 32 = 0.779 m`.
- Với 16, `z_min` ≈ 1.56 m. Sàn và vật gần camera vượt quá dải tìm kiếm, khớp sai, nên AbsRel tăng lên 0.074–0.084.
- Với 48, dải bên trái ảnh rộng 48 px không có điểm tương ứng, nên độ phủ chỉ còn 0.845.
- `blockSize` 7 có p95 thấp hơn 5 (0.684 so với 0.693 m trên seed 0–4). Khối lớn hơn trung bình nhiễu tốt hơn và bớt các điểm khớp lẻ sai, đổi lại làm mờ mép vật một chút.

**Vì sao ảnh không kết cấu hỏng?** SGBM tìm điểm tương ứng bằng cách so khối pixel dọc cùng một hàng. Trên mặt tô một màu phẳng, mọi vị trí trong dải tìm kiếm có chi phí khớp gần như bằng nhau, nên bài toán không có nghiệm duy nhất. Chỉ ở mép vật và mép bóng đổ mới có thông tin. Phần còn lại bị phạt làm trơn (P1/P2) lan disparity từ mép vào, hoặc chọn sai vị trí. Độ phủ vẫn còn 0.7721 nhưng phần lớn là depth sai: AbsRel 0.2884, p95 4.7306 m, gấp khoảng 7 lần ảnh có kết cấu. Đây là lý do stereo thụ động cần kết cấu, hoặc cần máy chiếu mẫu hồng ngoại như RealSense.

| TUM | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1453 / 0.1414 | 0.0922 / 0.0539 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

(Đơn vị mét. 8 khung TUM `freiburg1_xyz`, chỉ chấm trên pixel hợp lệ không được đưa làm đầu vào.)

**Vì sao RMSE và p95 xếp hạng ngược nhau?** Ở mọi mật độ, `linear` có RMSE thấp hơn nhưng `xyz_p95_m` cao gấp khoảng 1.9–2.2 lần `nearest`.

- Trên mặt phẳng trơn, nội suy tuyến tính chính xác hơn bậc thang của `nearest`. Sai số trung vị của `linear` thấp hơn (0.0066 so với 0.0118 m ở 1 %), và RMSE bị chi phối bởi rất nhiều pixel trên mặt trơn đó.
- Tại mép vật, `linear` lấy trung bình giữa tiền cảnh và hậu cảnh. Nó tạo ra một dải "điểm bay" nằm lơ lửng trong khoảng không giữa hai bề mặt. Nhiều pixel dọc mép đều sai ở mức trung bình, nên đuôi p95 phình ra.
- `nearest` không tạo giá trị mới: mỗi pixel lấy depth của một bề mặt có thật, nên sai ở ít pixel hơn và đuôi p95 nhỏ.

**Robot nên tin chỉ số nào?** Robot nên tin p95 (và dùng `nearest` hoặc nội suy có nhận biết mép). Va chạm và phanh gấp đến từ đuôi sai số. "Điểm bay" của `linear` tạo vật cản ma trong vùng trống, hoặc làm mép vật lệch về phía robot. RMSE thấp không bảo đảm các điểm đó an toàn.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.1 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |

Cấu hình chọn là **threshold 0.1, eps 0.4**, khác cả mặc định lẫn cấu hình F1 cao nhất. Số trên seed 5–9 lấy từ `results/ground_choice.json`: mean IoU 0.4995, `object_points_lost` 0.0412, 35.2 box/khung so với 9.2 box nhãn.

**Lý do chọn (chỉ dùng seed 0–4).** Tôi đặt ràng buộc an toàn trước rồi mới tối ưu F1. Robot phải thấy ít nhất 75 % điểm của chướng ngại thấp, tức `low_obstacle_points_lost` ≤ 0.25.

1. Trong bảng sweep seed 0–4, chỉ threshold 0.1 thoả ràng buộc này (0.2286). Các threshold 0.15 / 0.2 / 0.3 mất 0.4390 / 0.5866 / 0.9798.
2. Trong ba giá trị `eps` ở threshold 0.1, `eps` 0.4 có F1 cao nhất (0.2308, so với 0.1203 và 0.1385) và ít box nhất (34.0/khung, so với 82.2 và 64.6). Lý do là nó loại được các mảnh mặt đường xa như phân tích ở câu 4.
3. Trên seed 0–4, cấu hình này có F1 0.2308, cao hơn mặc định (0.2186) và mất ít điểm vật thấp bằng khoảng một nửa.

Tôi không chọn cấu hình F1 cao nhất (threshold 0.3, eps 0.8; trên seed 5–9: P 0.4933, R 0.8043, F1 0.6116). Nó đạt F1 cao chính vì xoá luôn chướng ngại thấp (`low_obstacle_points_lost` 0.9237 trên seed 5–9). F1 không phạt việc này vì vật thấp không có box nhãn. Với robot, đó là cấu hình nguy hiểm nhất.

**Số trên seed giữ lại 5–9, báo trung thực.** F1 của cấu hình chọn là 0.2613, *thấp hơn* mặc định (0.3122). Recall giảm từ 0.8043 xuống 0.6304: `eps` 0.4 tách nhiều ô tô thành nhiều mảnh (36 % số ô tô theo script chẩn đoán), mỗi mảnh có IoU < 0.3 với box nhãn. Đổi lại, `low_obstacle_points_lost` giảm từ 0.4547 xuống 0.2734 (giảm khoảng 40 %) và `object_points_lost` từ 0.0681 xuống 0.0412.

Lợi thế F1 nhỏ trên seed 0–4 (0.2308 so với 0.2186) không giữ được trên seed 5–9. Năm khung là quá ít để phân biệt hai cấu hình có F1 gần nhau. Tôi vẫn giữ lựa chọn vì tiêu chí chính là ràng buộc vật thấp, và ràng buộc này tổng quát hoá đúng hướng (0.2734 trên seed 5–9). Tôi không đổi cấu hình sau khi xem số seed 5–9. Bước tiếp theo nên là `eps` tăng theo khoảng cách để lấy lại recall ô tô mà không tạo thêm mảnh mặt đường.

**Rủi ro khi chuyển sang dữ liệu thật (KITTI hoặc VinFast).** Rủi ro chính là giả định "mặt đường là một mặt phẳng trong bán kính 40 m". Đường thật có dốc, gờ giảm tốc, khum mặt đường và đặc biệt là bó vỉa cao 10–20 cm, đúng cỡ threshold 0.1. Một mặt phẳng RANSAC duy nhất sẽ hoặc để lại cả dải mặt đường xa thành vật cản giả, hoặc coi bó vỉa và vật thấp là mặt đường. Ngoài ra, độ cao và độ nghiêng gắn cảm biến, số tia, mật độ điểm và tỉ lệ mất điểm (xe màu tối, kính) đều khác khung tổng hợp. Cả ngưỡng 0.1 lẫn `eps` 0.4 phải chọn lại trên một tập khung thật dùng để tuning, và báo trên khung thật khác. Nên thay RANSAC toàn cục bằng tách mặt đường theo vùng (Patchwork++, `--ground patchwork`) trước khi tin vào kết quả.

## Bonus (nếu làm)

Chưa làm bonus.

## Dùng AI

Dùng Claude Code (AI) để viết code TODO 1–9 theo đặc tả trong README và docstring, chạy `tests/test_todos.py`, `run_all.py` và `verify.py --rerun`, viết một script chẩn đoán phụ (đếm nguồn gốc các box và tỉ lệ ô tô bị tách cho câu 4 và 6, không nộp, số của nó không có trong `results.json`), và soạn báo cáo này từ số trong `results.json`, `results/*.csv` và `results/ground_choice.json`.

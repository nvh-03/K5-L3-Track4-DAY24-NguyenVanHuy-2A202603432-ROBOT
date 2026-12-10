# Báo cáo Day 24 · Robot

- **Họ tên:** Nguyễn Văn Huy · **MSSV:** 2A202603432 · **Nhánh:** Robot (K5-L3)
- **Môi trường:** Python 3.11.9, NumPy 2.4.6, Windows 11, chạy offline trên CPU.
- **Lời giải dùng cho mọi kết quả cuối:** `robot_lab/solution.py` có fingerprint `04bbd300056e` (TODO 1–7 + 3 bonus).
- **Commit chạy:** lượt `all` (A, B, C lần 2 và `diagnose`) chạy trên HEAD `4e0ad2f` khi bonus chưa commit; lời giải đó được khoá ở commit chẩn đoán.
- **Commit chẩn đoán trước reveal:** `dccfc48` (`docs: record diagnosis before reveal`). `reveal` chạy trên chính commit này.
- **Kết quả:** `src/robot/results.json`, `src/robot/results/A.csv`, `B.csv`, `C.csv`, nhật ký `src/robot/results/runs.csv`.
- **Verifier:** xem mục [Giới hạn và tái lập](#giới-hạn-và-tái-lập).

Mọi số trong báo cáo là kết quả **mô phỏng 2D** do code nộp sinh ra, không suy ra cho robot thật. Trừ khi ghi khác, "tuning" là trung bình 4 seed tuning (sạch, wheel_slip, gyro_drift, lidar_jump; lỗi từ 25 s) và "eval" là 4 seed eval với lỗi ẩn.

### Dòng thời gian (UTC+7, từ `results.json` và `runs.csv`)

| Bước | Thời điểm | Ghi chú |
|---|---|---|
| `predict A` | 12:08:00 | Dòng `predict A` lúc 12:07 trong `runs.csv` ghi nhầm văn bản mẫu của lệnh; dòng 12:08 là dự đoán thật, đè lên bản trước |
| `A` lần 1 | 12:11:07 | sau dự đoán A |
| `predict B` → `B` lần 1 | 12:26:19 → 12:30:59 | |
| `predict C` → `C` lần 1 | 13:10:09 → 13:10:45 | |
| `all`: `A`, `B`, `C` lần 2 | 13:18:23 · 13:22:15 · 13:22:35 | cùng lời giải `04bbd300056e`; số liệu A, B trùng từng dòng với lần 1 |
| `diagnose` | 13:22:49 | |
| commit chẩn đoán `dccfc48` | trước reveal | |
| `reveal` | 13:27:08 | |

---

## A · Offset thời gian

### Dự đoán (nguyên văn trong `results.json`, 12:08:00)

> Khi offset LiDAR tang tu 0 den 0.20 s, nearest va interpolated khong bu tau se tang ATE va nis_mean, giam nis_in_band va nees_in_band do lech tinh tien v\*dt va lech goc omega\*dt (tuong ung omega\*dt\*r tai beacon); doan quay nhay hon do omega\*dt\*r lon hon v\*dt. Cau hinh compensated uoc luong tau de cap nhat dung thoi diem t_scan - tau se giu ATE thap va NIS/NEES on dinh nhat qua cac offset; use_gyro=True giup giam sai so goc khi quay.

**Cơ chế:** timestamp LiDAR là `t_thật + Δt`. Nếu EKF cập nhật beacon tại timestamp này, nó so số đo với pose ở thời điểm muộn hơn Δt, nên innovation có thành phần hệ thống. Cấu hình `compensated` ước lượng τ bằng cách quét τ ∈ [0; 0,2] s (bước 10 ms) trên 18 s đầu và chọn τ cho NIS trung bình nhỏ nhất, rồi cập nhật ở `t_scan − τ`.

### Kết quả trên tuning (trung bình 4 seed; ATE tính bằng m)

| Cấu hình | Metric | Δt = 0 | 0,05 | 0,10 | 0,15 | 0,20 s |
|---|---|---|---|---|---|---|
| nearest, không gyro | ATE | 0,028 | 0,039 | 0,059 | 0,080 | 0,105 |
| | NIS trung bình | 2,12 | 2,21 | 2,36 | 2,54 | 2,78 |
| | tỉ lệ NEES trong dải | 0,773 | 0,617 | 0,200 | 0,060 | 0,011 |
| interpolated, không gyro | ATE | 0,028 | 0,039 | 0,059 | 0,082 | 0,105 |
| | tỉ lệ NEES trong dải | 0,772 | 0,601 | 0,200 | 0,053 | 0,011 |
| **compensated, không gyro** | ATE | **0,028** | **0,029** | **0,029** | **0,029** | **0,029** |
| | NIS trung bình | 2,13 | 2,13 | 2,13 | 2,13 | 2,13 |
| | tỉ lệ NEES trong dải | 0,772 | 0,778 | 0,778 | 0,778 | 0,778 |
| interpolated, có gyro | ATE | 0,035 | 0,046 | 0,066 | 0,090 | 0,114 |
| | NIS trung bình | 3,91 | 4,86 | 6,81 | 9,68 | 13,45 |
| compensated, có gyro | ATE | 0,035 | 0,036 | 0,036 | 0,036 | 0,036 |
| | NIS trung bình | 3,91 | 4,01 | 4,01 | 4,01 | 4,01 |

τ ước lượng trên tuning sai tối đa 10 ms so với Δt (ví dụ Δt = 0,10 s cho τ ∈ {0,09; 0,10}).

**Tiêu chí chọn:** runner chọn cấu hình có ATE nhỏ nhất trên tuning, được **`compensated`, `use_gyro = False`**.

### Kết quả eval (cấu hình đã chốt, 4 seed)

| Δt (s) | ATE trung bình / lớn nhất (m) | NIS trung bình | tỉ lệ NIS trong dải (nhỏ nhất) | tỉ lệ NEES trong dải: trung bình / nhỏ nhất | τ ước lượng (s) |
|---|---|---|---|---|---|
| 0 | 0,026 / 0,059 | 2,07 | 0,943 | 0,787 / 0,352 | 0; 0; 0; 0 |
| 0,10 | 0,027 / 0,063 | 2,08 | 0,937 | 0,790 / 0,343 | 0,09; 0,09; 0,09; 0,10 |
| 0,20 | 0,027 / 0,063 | 2,08 | 0,937 | 0,790 / 0,343 | 0,19; 0,19; 0,19; 0,20 |

### Phép tính minh họa (một hàng của `results/A.csv`)

Hàng chọn: **tuning, seed sạch `4522010679698041455`, Δt = 0,10 s, không gyro**.

| mode | ATE (m) | NIS trung bình | tỉ lệ NEES trong dải | τ ước lượng |
|---|---|---|---|---|
| nearest | 0,0519 | 2,118 | 0,137 | 0 |
| interpolated | 0,0519 | 2,120 | 0,137 | 0 |
| compensated | 0,0172 | 1,970 | 0,929 | 0,09 s |
| (cùng seed, Δt = 0) | 0,0161 | 1,975 | 0,942 | 0 |

Giả định (nêu rõ để minh họa, không phải số đo): v = 0,5 m/s (tốc độ tối đa của robot), ω = 0,4 rad/s (một lượt rẽ vừa; bộ điều khiển cho phép tới 1,5 rad/s), beacon cách r = 3 m.

- Lệch tịnh tiến: **v·Δt = 0,5 × 0,10 = 0,05 m**.
- Lệch do quay: bearing tới beacon sai **ω·Δt = 0,04 rad**, quy ra lệch ngang tại beacon **ω·Δt·r = 0,4 × 0,10 × 3 = 0,12 m**, gấp 2,4 lần phần tịnh tiến. Ở ω = 1,5 rad/s con số này là 0,45 m.

Như vậy, khi robot quay, offset thời gian gây sai lệch lớn hơn nhiều so với lúc đi thẳng. Sai lệch còn tăng theo khoảng cách tới beacon. Đây cũng là lý do offset chỉ **nhận dạng được** khi dữ liệu có lượt rẽ: lúc đi thẳng với tốc độ đều, các τ khác nhau cho NIS gần như nhau.

Đối chiếu với số đo: ATE của hàng này tăng **0,0519 − 0,0161 ≈ 0,036 m**. Con số nhỏ hơn cả 0,05 m lẫn 0,12 m, vì robot phần lớn thời gian đi thẳng (sai lệch do quay chỉ xuất hiện trong các lượt rẽ ngắn), và EKF trung bình hoá sai lệch qua nhiều beacon có hướng khác nhau. Bù offset đưa ATE về 0,0172 m, gần mức Δt = 0.

### Đối chiếu với dự đoán

| Nhận định | Kết quả | |
|---|---|---|
| nearest/interpolated không bù: ATE và NIS tăng, NIS/NEES trong dải giảm theo Δt | ATE tăng từ 0,028 lên 0,105 m (gấp 3,7 lần); NIS từ 2,12 lên 2,78; NEES trong dải từ 0,77 xuống 0,01 | ✅ |
| compensated giữ ATE thấp, NIS/NEES ổn định | ATE 0,028–0,029 m ở mọi Δt (eval: 0,026–0,027 m), NEES trong dải ổn định ở khoảng 0,78 | ✅ |
| `use_gyro = True` giảm sai số góc | **Sai.** Gyro làm NIS tăng ngay ở Δt = 0 (2,13 lên 3,91) và ATE tăng (0,028 lên 0,035 m) | ❌ |

**Vì sao gyro làm kết quả tệ hơn.** Tách theo seed ở Δt = 0: seed sạch có NIS 1,97 (không gyro) so với 1,99 (có gyro), gần như bằng nhau. Seed gyro_drift có NIS 2,05 so với **6,53** và ATE 0,016 so với 0,039 m. Seed lidar_jump có NIS 2,27 so với 4,89.

Cơ chế: phương sai Δθ tích phân từ gyro rất nhỏ (khoảng 3·10⁻⁸ rad² mỗi bước 20 ms), nên EKF tin hướng gần như tuyệt đối. Khi có sai lệch không nằm trong mô hình, như gyro trôi, LiDAR nhảy hay offset chưa bù, P_θθ quá nhỏ để hấp thụ sai lệch, nên toàn bộ sai lệch dồn vào innovation và NIS tăng mạnh. Không dùng gyro thì P_θθ lớn hơn, bộ lọc chỉnh θ để bám beacon, nên NIS trông đẹp hơn. Tuy vậy, NEES cho thấy bộ lọc đó vẫn sai mà không tự biết (NEES trong dải chỉ còn 0,011 ở Δt = 0,2 s). Kết luận: **gyro chỉ có lợi khi mô hình nhiễu của nó đúng.** Trong world này chưa có bánh trượt ở đoạn đầu, nên gyro không tạo lợi thế đo được.

Ghi thêm: nearest và interpolated gần như trùng nhau (ATE 0,0519 so với 0,0519 m). Odometry chạy 50 Hz nên chọn pose gần nhất chỉ lệch tối đa 10 ms, rất nhỏ so với offset 50–200 ms. Nội suy chỉ sửa được lỗi làm tròn thời gian, không sửa được offset hệ thống.

---

## B · Quỹ đạo và quyết định

### Dự đoán (nguyên văn, 12:26:19)

> ADE, FDE va miss tang theo horizon 1-3s. CV tot nhat cho nguoi di deu; CTRV giam sai so o nguoi quay deu nho uoc luong omega, nhung de nhieu o walk_stop/random_walk; static kem nhat tru pha dung. Luat worst_case co nhieu extra_stops hon (nhat la C=1.2m) nhung it missed_stops; luat predictive giam extra_stops nho dung van toc huong ve robot + 3\*sigma, nhung co rui ro missed_stops khi nguoi doi huong/tang toc bat ngo (nhat la C=0.1m). Do phu 3\*sigma cua cv_right xap xi 99.87%, con cv_wrong thap hon 99.87% do vi pham gia dinh van toc hang.

### Chọn `sigma_a` của tracker trên tuning

| sigma_a | HOTA | IDF1 | MOTA | IDSW | FDE trung bình của CV (m) |
|---|---|---|---|---|---|
| 0,5 | 0,156 | 0,127 | 0,526 | 63 | 1,85 |
| 1,0 | 0,310 | 0,303 | 0,710 | 30 | 1,77 |
| **2,0** | 0,423 | 0,505 | 0,805 | 13 | **1,69** |
| 4,0 | 0,426 | 0,517 | 0,805 | 12 | 1,73 |

Tiêu chí của runner là FDE nhỏ nhất trên tuning, nên chọn **sigma_a = 2,0**. sigma_a nhỏ làm track bám chậm khi người đổi hướng, gây mất detection và đổi ID (IDSW = 63). sigma_a lớn làm vận tốc nhiễu hơn, nên FDE tăng. Trên eval, sigma_a = 2,0 cho HOTA trung bình 0,391 (nhỏ nhất 0,294), IDF1 0,481 (nhỏ nhất 0,373), FDE lớn nhất 1,693 m.

### Sai số dự đoán theo mô hình, horizon và kiểu người (eval, sigma_a = 2,0)

FDE (m) / tỉ lệ miss (FDE > 0,5 m). n là số cặp (thời điểm, người) có track khớp, cộng 4 seed.

| Kiểu người (n) | h (s) | CV | CTRV | Static |
|---|---|---|---|---|
| đi đều, cv (329) | 1 | **0,40 / 0,28** | 0,43 / 0,33 | 1,09 / 1,00 |
| | 2 | **0,88 / 0,60** | 1,00 / 0,76 | 2,09 / 1,00 |
| | 3 | **1,56 / 0,84** | 1,73 / 0,90 | 3,01 / 1,00 |
| quay đều, ctrv (441) | 1 | 0,64 / 0,72 | **0,35 / 0,18** | 1,28 / 1,00 |
| | 2 | 1,88 / 1,00 | **0,61 / 0,52** | 2,37 / 1,00 |
| | 3 | 3,65 / 1,00 | **0,84 / 0,68** | 3,23 / 1,00 |
| đi–dừng, walk_stop (298) | 1 | **0,54 / 0,40** | 0,64 / 0,51 | 0,82 / 0,64 |
| | 2 | **1,27** / 0,79 | 1,60 / 0,86 | 1,55 / **0,77** |
| | 3 | **2,21** / 0,94 | 2,69 / 0,99 | 2,25 / **0,89** |
| ngẫu nhiên, random_walk (390) | 1 | 0,89 / 0,77 | 0,89 / **0,71** | 1,30 / 1,00 |
| | 2 | 2,18 / **0,92** | **2,12** / 0,93 | 2,26 / 1,00 |
| | 3 | 3,66 / 0,97 | 3,40 / **0,96** | **2,95** / 1,00 |

ADE có cùng xu hướng. Ví dụ với người quay đều ở h = 3 s: CV 1,48 m, CTRV 0,49 m, Static 1,84 m. Số trên tuning cho cùng kết luận (người quay đều ở h = 3 s: CV 3,57 m, CTRV 0,93 m).

### Nhận định về CV

- **Khi giả định đúng (người đi đều), CV tốt nhất ở mọi horizon**, nhưng vẫn miss 28 % ở 1 s và 84 % ở 3 s. Sai số đến từ vận tốc ước lượng bằng tracker (detection LiDAR nhiễu 6 cm, bị che, tâm detection lệch vì bán kính người) và từ phản xạ ở tường, không đến từ mô hình. Ngưỡng miss 0,5 m là chặt so với quãng 1–1,5 m người đi được trong 1 s.
- **Khi chuyển động có cấu trúc khác (quay đều), CV thất bại có hệ thống**: miss 0,72 ngay ở 1 s và FDE 3,65 m ở 3 s, gấp 4,3 lần CTRV. CV chạy theo tiếp tuyến, còn người đi theo cung tròn.
- **Khi chuyển động khó đoán (đi–dừng, ngẫu nhiên), không mô hình nào tốt**, và ở horizon dài, **Static ngang hoặc tốt hơn CV**: với người ngẫu nhiên ở 3 s, Static 2,95 m so với CV 3,66 m; với đi–dừng ở 3 s, miss của Static 0,89 so với CV 0,94. Hướng đi bị đổi ngẫu nhiên mỗi 0,8–1,6 s, nên ngoại suy vận tốc cũ trong 3 s đẩy dự đoán ra xa, còn "đứng yên" chỉ sai bằng độ dịch ròng.
- **Đối chiếu bài đọc** ([Schöller và cộng sự](https://arxiv.org/abs/1903.07933), "What the Constant Velocity Model Can Teach Us About Pedestrian Motion Prediction"): bài báo cho thấy trên dữ liệu thật (ETH/UCY), CV là baseline rất mạnh, cạnh tranh với nhiều mô hình học sâu. Kết quả ở đây đồng ý một phần: CV là lựa chọn mặc định tốt khi người chủ yếu đi thẳng (người đi đều, và horizon ngắn ở đi–dừng). Tuy vậy, world này có hai kiểu chuyển động cố ý vi phạm CV (quay đều có ω ≈ 0,55–0,75 rad/s, và đổi hướng ngẫu nhiên). Ở hai kiểu đó, CV không phải là baseline mạnh: CTRV thắng rõ ở quay đều, và Static thắng ở ngẫu nhiên khi h = 3 s. Kết luận "CV đủ tốt" phụ thuộc vào **phân phối kiểu chuyển động của dữ liệu**, không phải tính chất chung của người đi bộ.

### Đối chiếu dự đoán phần mô hình

| Nhận định | Kết quả | |
|---|---|---|
| ADE, FDE, miss tăng theo horizon | Đúng ở mọi mô hình và kiểu người | ✅ |
| CV tốt nhất cho người đi đều | FDE 0,40 / 0,88 / 1,56 m, thấp nhất ở cả 3 horizon | ✅ |
| CTRV giảm sai số ở người quay đều | FDE ở 3 s là 0,84 m so với 3,65 m của CV | ✅ |
| CTRV dễ nhiễu ở walk_stop/random_walk | Đúng với đi–dừng (2,69 so với 2,21 m ở 3 s). Với ngẫu nhiên thì CTRV ngang hoặc tốt hơn CV một chút (3,40 so với 3,66 m) | ⚠️ |
| Static kém nhất, trừ pha dừng | Sai ở horizon dài: Static tốt nhất cho người ngẫu nhiên ở 3 s, miss thấp nhất cho đi–dừng ở 2–3 s | ❌ |

### Luật dừng (eval, cộng 4 seed, n = 1792 cặp người–thời điểm)

Có 72 tình huống nguy hiểm thật (người cách robot dưới 0,5 m trong 2 s tới) và **334 mẫu thiếu track**. Khi thiếu track, cả hai luật **dừng bảo thủ**. Các mẫu này vẫn được tính trong n, nên chỉ có thể tạo dừng thừa, không tạo dừng sót.

| C | Luật | Dừng sót / nguy hiểm | Dừng thừa / n | Thiếu track |
|---|---|---|---|---|
| 0,1 m | worst_case (Sₚ ≈ 1,59 m) | 21 / 72 (29,2 %) | 408 / 1792 (22,8 %) | 334 |
| 0,1 m | predictive | 26 / 72 (36,1 %) | 378 / 1792 (21,1 %) | 334 |
| 1,2 m | worst_case (Sₚ ≈ 2,69 m) | 9 / 72 (12,5 %) | 571 / 1792 (31,9 %) | 334 |
| 1,2 m | predictive | 9 / 72 (12,5 %) | 502 / 1792 (28,0 %) | 334 |

Trên tuning, xu hướng giống hệt (49 tình huống nguy hiểm, 299 mẫu thiếu track). Ở C = 0,1 m: worst_case 17 sót / 362 thừa, predictive 21 sót / 338 thừa. Ở C = 1,2 m: worst_case 5 / 520, predictive 7 / 461.

**Phân tích rủi ro:**
- **predictive giảm dừng thừa** (408 → 378 ở C = 0,1 m, 571 → 502 ở C = 1,2 m), nhưng ở C = 0,1 m **phải trả bằng 5 lần dừng sót thêm** (21 → 26). Luật này dựa vào dự đoán CV trong τ = 0,65 s và biên 3σ. Khi người đổi hướng hoặc bắt đầu đi sau pha dừng, dự đoán ở thời điểm xét không thấy người tiến về robot.
- **worst_case vẫn dừng sót 29 % ở C = 0,1 m**, trái với dự đoán "ít missed_stops". Nguyên nhân là **horizon không khớp nhau**: "nguy hiểm" được định nghĩa trong 2 s tới, nhưng Sₚ chỉ bao quãng người đi trong thời gian phản ứng và dừng (Tᵣ + Tₛ). Người ở cách 2–3 m đi tới với 1 m/s, cộng thêm robot đang chạy, nằm ngoài Sₚ ở thời điểm xét nhưng vẫn chạm ngưỡng 0,5 m trong 2 s. Tăng C lên 1,2 m (vùng ngang theo ISO 13855 §9.3) giảm số dừng sót xuống 9 ở cả hai luật, đổi lại thêm khoảng 120–160 lần dừng thừa.
- **Phần lớn dừng thừa đến từ thiếu track**: 334/1792 mẫu là dừng bảo thủ, nên tối đa 334 trong 408 lần dừng thừa ở C = 0,1 m có thể là do tracking chứ không do luật. Muốn giảm can thiệp, cải thiện tracking (độ phủ detection) hiệu quả hơn nới luật.
- Đánh đổi chung: đổi dừng thừa lấy ít can thiệp chỉ chấp nhận được khi số dừng sót không tăng. Ở C = 1,2 m thì predictive đạt được điều này (9 = 9). Ở C = 0,1 m thì không. Cả hai luật là bản rút gọn để học, không phải chứng nhận an toàn.

### Độ phủ một phía 3σ (τ = 0,65 s) so với 99,87 %

| Nhóm | Eval | n | Tuning | n |
|---|---|---|---|---|
| cv_right (người đi đều) | **98,78 %** | 329 | 97,27 % | 330 |
| cv_wrong (ba kiểu còn lại) | **97,34 %** | 1129 | 97,16 % | 1163 |

- ❌ Dự đoán "cv_right ≈ 99,87 %" **sai**. Kết quả đo là 98,78 %, tức khoảng 4 lần vượt biên trên 329 mẫu, trong khi kỳ vọng dưới 0,5 lần. Hiệp phương sai track không chứa sai số pose robot khi đổi detection sang hệ toạ độ thế giới (runner có cộng P pose vào cov detection, nhưng không cộng vào bước dự đoán), không chứa độ lệch tâm detection do bán kính người, và không chứa phản xạ ở tường. Các mẫu liên tiếp còn tương quan, nên số mẫu độc lập nhỏ hơn n.
- ✅ cv_wrong thấp hơn cv_right, nhưng **chỉ chênh 1,4 điểm %**. Lý do là horizon kiểm chỉ 0,65 s, và sigma_a = 2,0 làm P đủ lớn để phủ phần lớn các lần đổi hướng trong khoảng ngắn đó. Biên 3σ của CV vì vậy không phải là "99,87 %" ở cả hai nhóm. Dùng nó làm Z_d trong luật predictive là giả định lạc quan.

---

## C · Chẩn đoán

### Dự đoán (nguyên văn, 13:10:09)

> CUSUM se bao som hon (delay nho hon va it delay_censored hon) so voi NIS cua so o cung nguong h, dac biet voi loi troi cham gyro_drift va truot banh nhe wheel_slip vi CUSUM tich luy lien tuc residual cung dau tren tung kenh rieng, trong khi NIS cua so bi beacon hap thu mot phan sai lech va lam mo qua cua so 20 mau. Voi lidar_jump, CUSUM tren time_residual cung nhay gan nhu tuc thi. Nguong h=5 giup CUSUM giam false_alarms_per_min ma chi tang nhe delay, cho loss tren tuning tot hon.

**Mốc quy trình:** C lần 1 lúc 13:10:45; `all` (C lần 2) lúc 13:22:35; `diagnose` lúc 13:22:49; commit chẩn đoán `dccfc48`; `reveal` lúc 13:27:08 trên commit `dccfc48` với lời giải `04bbd300056e`.

### Thiết kế bộ chẩn đoán (`diagnose`)

- Mỗi kênh residual (`wheel_residual`, `gyro_residual`, `time_residual`) được chuẩn hoá robust bằng median/MAD trong 10 s đầu. Các mẫu bằng 0 ở đầu lượt bị bỏ khỏi mức nền, vì residual dây cung 1 s chưa đủ dữ liệu ở 1 s đầu, và giữ chúng lại làm MAD bị đánh giá thấp.
- **CUSUM** hai phía trên từng kênh, ν = 0,5σ. Điểm được chia cho L = 10 mẫu, vì residual dùng dây cung 1 s ở 10 Hz nên 10 mẫu liên tiếp tương quan mạnh. σ của kênh gyro được nới 2,5 lần và z được cắt Huber |z| ≤ 2 (trừ kênh thời gian), để không báo giả ở các lượt rẽ.
- **NIS cửa sổ**: trung bình trượt 20 mẫu của NIS beacon (2 bậc tự do), báo khi vượt `h`. Khi báo, hàm định vị cảm biến bằng kênh có CUSUM tích luỹ lớn nhất.
- **Quy trình chọn tham số (minh bạch):** bản đầu (ν = 0,5, chưa chỉnh) báo giả trên kênh gyro ở mọi lượt chạy sạch. Phân tích tín hiệu cho thấy 10 s nền chưa có lượt rẽ gắt nào (lượt đầu ở khoảng 12 s), mà nhiễu odometry Δθ tăng theo tốc độ quay, nên σ nền của kênh gyro chỉ bằng khoảng 0,5–0,6 lần σ cả lượt. 100 % báo giả rơi vào kênh gyro, đúng các lượt rẽ. ν, hệ số nới σ gyro và ngưỡng cắt được chọn trên **16 seed riêng (300–315) × 4 loại lỗi**, không dùng seed tuning hay eval của MSSV này. Trên bộ seed riêng đó: CUSUM h = 4 đạt độ đúng 0,92 và 0 báo giả; NIS cửa sổ đạt 0,70 và không phát hiện bánh trượt ở lượt nào.

### So sánh trên tuning (cùng seed, cùng `h`, lỗi bắt đầu ở 25 s)

| Seed tuning | Window h=4 | Window h=5 | CUSUM h=4 | CUSUM h=5 |
|---|---|---|---|---|
| sạch | không báo ✅ | không báo ✅ | không báo ✅ | không báo ✅ |
| wheel_slip | **censored** (35 s) ❌ | censored ❌ | **8,01 s** ✅ | 9,01 s ✅ |
| gyro_drift | **11,40 s** ✅ | 13,60 s ✅ | **censored** (35 s) ❌ | censored ❌ |
| lidar_jump | 2,75 s ✅ | 2,75 s ✅ | **0,15 s** ✅ | 0,15 s ✅ |
| Báo giả / phút | 0 | 0 | 0 | 0 |
| Số lượt `delay_censored` | 1/3 | 1/3 | 1/3 | 1/3 |
| **Loss** (delay + 30·sai + 10·báo giả) | 79,2 | 81,4 | **73,2** | 74,2 |

Cấu hình được chốt trên tuning: **CUSUM, h = 4**.

### Kết quả eval của cấu hình đã chốt (sau reveal)

| Seed eval | Lỗi thật | Bắt đầu thật (s) | Chẩn đoán | Báo lúc (s) | Trễ (s) | Đúng |
|---|---|---|---|---|---|---|
| 14926044254351796096 | lidar_jump (+0,15 s) | 21,85 | lidar_jump | 22,05 | **0,21** | ✅ |
| 16773943309444641955 | gyro_drift (tới 0,03 rad/s trong 20 s) | 24,86 | gyro_drift | 39,41 | **14,55** | ✅ |
| 13996521658254643024 | wheel_slip (hệ số 1,085) | 19,93 | wheel_slip | 56,41 | **36,48** | ✅ |
| 4515541946057595906 | gyro_drift | 25,70 | gyro_drift | 40,40 | **14,70** | ✅ |

**Độ đúng chẩn đoán 1,00 (4/4), báo giả 0 lần/phút, không lượt nào bị censored. Trễ lớn nhất 36,48 s** vượt ngưỡng tự kiểm 19,48 s, nên verifier báo `WARN`.

### Phân tích

- **lidar_jump, 0,21 s:** xung timestamp đơn lẻ trên `time_residual`, kênh có mức nền gần như bằng 0 tuyệt đối, nên z rất lớn và CUSUM vượt h ngay ở scan kế tiếp. NIS cửa sổ cần chờ sai lệch bearing đẩy trung bình 20 mẫu vượt ngưỡng (2,75 s trên tuning).
- **wheel_slip:** NIS cửa sổ **không bao giờ** phát hiện, vì beacon ở 10 Hz liên tục kéo pose về đúng. NIS trên seed bánh trượt chỉ tăng từ khoảng 2,0 lên 2,2. Lỗi chỉ lộ ra khi so trực tiếp quãng đường bánh xe với quãng đường đo bằng beacon (`wheel_residual`). Trễ 36,5 s trên eval vì hệ số trượt **1,085** ở sát cận dưới của dải 1,08–1,15. Residual khi đó chỉ khoảng 0,085 × 0,5 m/s ≈ 0,04 m/s, tức khoảng 0,8σ, so với khoảng 1,4σ ở seed tuning. Độ dịch chỉ lớn hơn ν = 0,5σ một chút, nên g tăng khoảng 0,3 mỗi giây và bị kéo về khi robot rẽ hoặc dừng.
- **gyro_drift:** trên tuning, CUSUM bỏ sót; trên eval, CUSUM bắt được cả hai seed với trễ gần như bằng nhau (14,55 và 14,70 s). Lỗi trôi tăng từ 0 lên 0,03 rad/s, tối đa khoảng 2σ của nhiễu kênh gyro thật, nhưng chỉ khoảng 0,8σ sau khi nới σ 2,5 lần để chống báo giả. Lỗi có vượt ν hay không phụ thuộc vào nhiễu kênh gyro của từng seed (số và độ gắt của lượt rẽ). NIS cửa sổ lại bắt gyro trôi tốt (11,4 s trên tuning), vì khi EKF tin gyro (như TN A đã chỉ ra), hướng lệch dần làm bearing tới mọi beacon sai và NIS tăng mạnh (khoảng 2 lên 10–17).
- **Kết luận:** hai phương pháp **bổ sung cho nhau**. CUSUM trên residual chuyên biệt bắt lỗi mà beacon che đi (bánh trượt) và lỗi xung (LiDAR nhảy). NIS bắt lỗi làm hướng lệch dần mà EKF không hấp thụ được (gyro trôi). Một bộ chẩn đoán dùng cả hai (NIS để phát hiện, CUSUM residual để định vị) là hướng cải tiến tự nhiên. Hướng này **không** được áp dụng sau reveal, để giữ đúng quy trình.
- **Đánh đổi trễ và báo giả:** giảm ν hoặc h giúp bắt bánh trượt nhẹ sớm hơn, nhưng trên bộ seed riêng 300–315, ν thấp hơn hoặc không nới σ gyro sinh 0,5–0,8 báo giả mỗi lượt. Mỗi báo giả bị phạt +10 trong loss, và trên robot thật tương ứng một lần dừng vô cớ. Cấu hình đã chốt ưu tiên 0 báo giả và chấp nhận trễ dài với lỗi nhỏ.

### Đối chiếu dự đoán

| Nhận định | Tuning | Eval | |
|---|---|---|---|
| CUSUM sớm hơn với wheel_slip, ít censored hơn | 8 s so với censored | 36,5 s (NIS cửa sổ không chạy trên eval) | ✅ |
| CUSUM gần như tức thì với lidar_jump | 0,15 s so với 2,75 s | 0,21 s | ✅ |
| CUSUM sớm hơn với gyro_drift | **Ngược lại:** CUSUM censored, NIS cửa sổ 11,4 s | 14,6 s | ❌ trên tuning |
| h = 5 giảm báo giả, cho loss tốt hơn | Cả 4 cấu hình đều 0 báo giả. h = 5 chỉ thêm khoảng 1 s trễ, nên **h = 4** có loss thấp nhất | 0 báo giả | ❌ |

---

## Giới hạn và tái lập

### Giới hạn

- **Mô phỏng 2D:** cảm biến, người đi bộ và lỗi đều được sinh bằng NumPy. Độ lớn lỗi là thật, nhưng tốc độ xuất hiện bị nén lại trong lượt 60 s. Không suy kết luận cho robot hay cảm biến thật.
- **Mẫu nhỏ:** mỗi split chỉ có 4 seed, và mỗi loại lỗi chỉ có 1 seed trong tuning, 1–2 seed trong eval. Chênh lệch kiểu "CUSUM bỏ sót gyro_drift trên tuning nhưng bắt được trên eval" nằm trong phạm vi biến thiên giữa seed, không đủ để khái quát.
- **TN A:** kết luận "gyro làm xấu NIS" chỉ áp dụng cho mô hình nhiễu gyro hiện tại (chỉ có nhiễu trắng, không có bias). Bộ ước lượng τ cần lượt rẽ trong 18 s đầu; nếu robot chỉ đi thẳng, τ không nhận dạng được.
- **TN B:** độ phủ 3σ chỉ kiểm ở τ = 0,65 s; các mẫu liên tiếp tương quan, nên n thực tế nhỏ hơn. Luật dừng bỏ qua hình học robot và độ trễ phanh thực. Mẫu thiếu track được dừng bảo thủ, nên số dừng thừa phụ thuộc mạnh vào chất lượng tracking.
- **TN C:** tham số chống báo giả (nới σ gyro 2,5 lần, cắt Huber 2, ν = 0,5) được chọn trên seed riêng 300–315 của cùng world. Kết quả có thể kém đi nếu quỹ đạo robot khác (ví dụ có rẽ gắt trong 10 s nền). Trễ phát hiện phụ thuộc mạnh vào độ lớn lỗi (bánh trượt 1,085 so với 1,15).
- **Quy trình:** dòng `predict A` lúc 12:07 ghi nhầm văn bản mẫu; dòng 12:08 là dự đoán thật và có trước mọi lượt chạy A. Không có kết quả máy sinh nào bị sửa tay.

### Lệnh chạy lại (trong `src/robot/`)

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pytest -q tests
.\.venv\Scripts\python.exe run_all.py check --mssv 2A202603432
.\.venv\Scripts\python.exe verify.py --mssv 2A202603432 --rerun
```

- `pytest`: **56 passed, 1 skipped**. Test bị bỏ qua cần biến môi trường `TRACK4_SIM` (đối chiếu với repo ngoài), không liên quan tới lời giải.
- `run_all.py check`: TODO 1–7 đều `[PASS]`.

### Kết quả verifier

`python verify.py --mssv 2A202603432 --rerun`: **55/55 mục PASS, 0 `FAIL`, 1 `WARN`.**

- Quy trình: reveal sau chẩn đoán; dự đoán A, B, C đủ dài, đúng hash và có trước mọi lượt chạy; commit chẩn đoán trước reveal; CSV khớp JSON; fingerprint và attempt khớp nhật ký.
- Tái lập: chạy lại A, B, C khớp với dung sai 0,0001; chạy lại `diagnose` không dùng ground truth cho cùng kết quả; pytest 56 passed, 1 skipped.

| Ngưỡng (eval, giá trị xấu nhất) | Giá trị | Ngưỡng | |
|---|---|---|---|
| ATE | 0,0625 m | ≤ 0,093 | PASS |
| Tỉ lệ NEES trong dải | 0,343 | ≥ 0,211 | PASS |
| Tỉ lệ NIS trong dải | 0,937 | ≥ 0,743 | PASS |
| FDE | 1,693 m | ≤ 2,248 | PASS |
| HOTA | 0,294 | ≥ 0,204 | PASS |
| IDF1 | 0,373 | ≥ 0,207 | PASS |
| Độ đúng chẩn đoán | 1,000 | ≥ 0,4 | PASS |
| **Trễ phát hiện** | **36,48 s** | ≤ 19,477 | **WARN** |
| Báo giả | 0,00 lần/phút | ≤ 4,006 | PASS |

`WARN` trễ phát hiện đến từ seed eval bánh trượt có hệ số 1,085 (sát cận dưới). Cơ chế được giải thích ở mục [C · Chẩn đoán](#c--chẩn-đoán). Kết quả máy sinh được giữ nguyên, không chỉnh `diagnose` sau reveal.

### Bằng chứng bonus

Cả 3 test bonus đều pass (`pytest -k bonus`).

1. **`ci_heading`** (covariance intersection cho hướng). Hai hướng 179° và −179° cùng phương sai 0,04 rad² cho kết quả **θ = −π (180°), P = 0,04**: hướng được gộp trên cung ngắn qua ±π, và P không giảm xuống 0,02 như khi giả định hai nguồn độc lập. Với nguồn không cân bằng (0,1 rad, 0,01) và (0,5 rad, 0,04), CI vô hướng chọn nguồn chính xác hơn: θ = 0,1, P = 0,01.
2. **`retrodict`** (số đo tới muộn). Hàm khôi phục `x_cũ = F⁻¹x`, `P_cũ = F⁻¹(P − Q)F⁻ᵀ` và cập nhật trực tiếp trạng thái hiện tại bằng hiệp phương sai chéo `F·P_cũ·Hᵀ`. Kết quả trùng với việc chạy lại bộ lọc từ thời điểm đo (sai lệch < 10⁻¹⁰ trong test), mà không cần lưu lịch sử hay chạy lùi.
3. **`cusum_delay`** (trễ phát hiện theo độ dốc lỗi trôi). Residual chuẩn hoá N(0, 1) ở 10 Hz trong 120 s, lỗi trôi tuyến tính từ 10 s, mọi độ dốc dùng chung một chuỗi nhiễu. Dùng ν = 1σ, h = 4,5; với ν = 0,5 thì nhiễu trắng 10 Hz tự báo giả khoảng mỗi 30 s, và "trễ" đo được chỉ là báo giả.

| Độ dốc (σ/s) | 0,01 | 0,02 | 0,03 | 0,05 | 0,1 | 0,3 |
|---|---|---|---|---|---|---|
| Trễ, seed 0 (s) | 65,7 | 34,5 | 33,2 | 24,9 | 11,5 | 3,7 |
| Trễ, seed 4 (s) | 74,5 | 37,9 | 19,4 | 15,4 | 11,8 | 2,6 |
| Báo giả trước lỗi | 0 | 0 | 0 | 0 | 0 | 0 |

Trễ xấp xỉ thời gian để lỗi vượt ν (khoảng ν/slope) cộng thời gian tích luỹ tới h. Điều này giải thích định lượng vì sao trong TN C, lỗi nhỏ và chậm (bánh trượt 1,085, gyro trôi sau khi nới σ) có trễ hàng chục giây, còn xung LiDAR được bắt ngay.

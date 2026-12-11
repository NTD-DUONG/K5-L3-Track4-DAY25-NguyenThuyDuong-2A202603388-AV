# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Nguyen Thuy Duong
- MSSV: 2A202603388
- Repo: [link](https://github.com/NTD-DUONG/K5-L3-Track4-DAY25-NguyenThuyDuong-2A202603388-AV.git)

Số liệu dưới đây lấy từ `src/av/results.json` và `src/av/results/*.csv`. Kết quả đều là mô phỏng trong AI20K-AV-SIM, không phải phép đo trên xe thật.

## 0. Dự đoán so với kết quả

| TN  | Dự đoán đã ghi trước khi chạy                                                                                                                                                                                                                                                                                                                                                | Kết quả đo                                                                                                                                                    | Đúng / sai    | Giải thích                                                                                                                                            |
| --- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| C   | “Tôi dự đoán cả 3 bãi đỗ sẽ tìm được đường hợp lệ và xe tới đích. Làm phồng vật cản giúp A\* giữ khoảng cách với xe đang đỗ; bước rút gọn và bo góc tạo đường mà xe có thể bám theo. Tuy vậy, nếu đường đi qua chỗ hẹp, khoảng an toàn hoặc độ cong có thể khiến một số bãi thất bại.”                                                                                       | Cả 3 đường hợp lệ; 2/3 xe tới đích không va chạm. Độ cong lớn nhất: 0,334; 0,604; 0,333 1/m.                                                                  | Một phần      | Đúng khi dự đoán có thể thất bại do độ cong; sai ở dự đoán cả ba xe tới đích. Bãi thứ hai có độ cong vượt ngưỡng và xe va chạm khi bám đường.         |
| A   | “Tôi dự đoán khi độ trễ và tốc độ tăng, cả pure pursuit lẫn Stanley sẽ bám làn kém hơn vì xe tiếp tục chạy theo lệnh lái cũ. Pure pursuit có thể chịu trễ tốt hơn ở một số mức do nhìn trước, nhưng ở tốc độ cao khoảng cách xe đi trong thời gian trễ sẽ lớn và sai lệch tăng. Tôi dự đoán các lượt 30 m/s với trễ 0,2–0,3 s dễ có CTE rms cao hoặc không hoàn thành nhất.” | Pure pursuit hoàn thành 9/12 lượt; Stanley 7/12. Pure pursuit hỏng tại 0,3 s ở cả ba tốc độ. Stanley hỏng từ 0,2 s ở 23 và 30 m/s, và ở 0,3 s tại mọi tốc độ. | Phần lớn đúng | Dự đoán pure pursuit chịu trễ tốt hơn và tốc độ/trễ cao gây hỏng được ủng hộ. Tuy vậy, pure pursuit vẫn hoàn thành ở 30 m/s, 0,2 s; chỉ hỏng ở 0,3 s. |
| B   | “Tôi dự đoán tham số được tune ở trễ 0,1 s sẽ hoạt động tốt ở trễ thấp, nhưng CTE và số lượt hoàn thành sẽ giảm ở trễ 0,2–0,3 s. Trễ làm controller dùng sai số cũ khi lập lệnh lái, còn xe khác cắt vào hoặc chắn làn khiến việc đổi làn và giữ khoảng cách khó hơn.”                                                                                                       | Ở trễ 0 và 0,1 s: 4/4 lượt hoàn thành. Ở 0,2 và 0,3 s: 0/4 lượt hoàn thành; CTE rms trung vị lần lượt 1,033 và 0,843 m.                                       | Đúng          | Controller giữ được kết quả ở trễ thấp nhưng mất ổn định ở trễ cao, phù hợp với dự đoán về lệnh dựa trên trạng thái cũ.                               |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tại `δ_max = 0,55 rad`, với trục cơ sở 2,8 m: `R = L / tan(δ) = 2,8 / tan(0,55) ≈ 4,64 m`; độ cong cực đại tương ứng `1/R ≈ 0,216 1/m`.
- Bán kính quay lý tưởng 4,64 m lớn hơn bán kính fillet mặc định 3 m. Độ cong cung 3 m là khoảng `1/3 = 0,333 1/m`, thấp hơn giới hạn kiểm tra 0,40 1/m nhưng cao hơn khả năng quay lý tưởng khoảng 0,216 1/m. Việc bám được đường còn phụ thuộc hình học và footprint của xe.

| Seed                 | Đường hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích, không va chạm |
| -------------------- | -----------: | ---------------------: | ---------: | ----------------------- |
| 15333024093219419297 |           Có |                  0,334 |      36,91 | Có                      |
| 10850769512022694084 |           Có |                  0,604 |      39,97 | Không; va chạm          |
| 10920282279517904271 |           Có |                  0,333 |      37,52 | Có                      |

Nhận xét: Cả ba planner đều tạo đường được bộ kiểm tra đánh dấu hợp lệ, nhưng chỉ hai lượt bám đường tới đích an toàn. Bãi thứ hai có độ cong lớn nhất 0,604 1/m, vượt ngưỡng 0,40 1/m; xe va chạm sau 15,45 s. Hai lượt thành công có độ cong xấp xỉ 0,333 1/m và dài 36,91 m, 37,52 m.

## 2. Trễ actuator (TN A)

Bảng ghi `hoàn thành (CTE rms, m)`. Tất cả lượt dùng một seed tuning, đường trống. Dấu “—” nghĩa là không hoàn thành; nguyên nhân là `off_road`.

| Luật         | Tốc độ (m/s) |    τ = 0 s |  τ = 0,1 s |  τ = 0,2 s | τ = 0,3 s |
| ------------ | -----------: | ---------: | ---------: | ---------: | --------: |
| pure pursuit |           15 | Có (0,015) | Có (0,015) | Có (0,015) | — (0,372) |
| pure pursuit |           23 | Có (0,023) | Có (0,023) | Có (0,023) | — (0,443) |
| pure pursuit |           30 | Có (0,029) | Có (0,028) | Có (0,027) | — (0,472) |
| Stanley      |           15 | Có (0,066) | Có (0,066) | Có (0,067) | — (0,290) |
| Stanley      |           23 | Có (0,096) | Có (0,097) |  — (0,427) | — (0,327) |
| Stanley      |           30 | Có (0,115) | Có (0,115) |  — (0,439) | — (0,372) |

- **Luật hỏng trước:** Stanley ở 23 m/s, τ = 0,2 s là lượt thất bại có ngưỡng trễ thấp nhất; CTE rms 0,427 m và xe rời đường. Ở cùng tốc độ/trễ, pure pursuit hoàn thành với CTE rms 0,023 m. Stanley ở 15 m/s vẫn hoàn thành tại 0,2 s.
- **Cơ chế hình học:** xe đi `v·τ` trước khi lệnh mới tác dụng. Ví dụ `23 × 0,2 = 4,6 m`; ở 30 m/s và 0,3 s là `9 m`. Pure pursuit dùng khoảng nhìn trước `l_d = max(4, 0,5v)`, bằng 11,5 m tại 23 m/s và 15 m tại 30 m/s. Stanley đo sai số tại trục trước và dùng sai số đó để sửa hướng. Khi trễ dài, các lệnh sửa phản ánh vị trí cũ; xe có thể đi xa trước khi hiệu chỉnh mới được áp dụng. Dữ liệu cho thấy pure pursuit chịu được trễ 0,2 s ở mọi tốc độ được thử, trong khi Stanley hỏng ở 23 và 30 m/s.
- **Độ êm:** nên dùng `jerk_max_settled`, bỏ giây đầu, vì lúc hàng đợi trễ vừa phát lệnh đầu tiên có bước nhảy làm `jerk_max` toàn lượt tăng giả tạo. Ở lượt `off_road`, jerk settled cũng tăng lớn do mất ổn định; không nên xem nó là so sánh độ êm giữa các lượt lái bình thường.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên 4 seed tuning ở trễ 0,1 s: `k_lat = 2.5`, `k_soft = 1.0`. Controller hoàn thành 4/4; CTE rms trung vị **0,246 m**, thấp nhất trong lưới tham số khi cùng số lượt hoàn thành.
- Seed eval ở trễ 0 (trung vị trên 4 seed):

| Metric                        | Đo được | Ngưỡng | Đạt   |
| ----------------------------- | ------: | -----: | ----- |
| Hoàn thành                    |     4/4 |    4/4 | Có    |
| CTE rms (m)                   |   0,247 | ≤ 0,30 | Có    |
| `jerk_max_settled` (m/s³)     |   9,379 |    ≤ 8 | Không |
| Gia tốc ngang lớn nhất (m/s²) |   1,095 |  ≤ 3,0 | Có    |
| Thời gian hoàn thành (s)      |    51,3 |      — | —     |

Ở trễ 0,1 s, controller hoàn thành 4/4, CTE rms trung vị 0,246 m và jerk settled 10,5 m/s³. Ở trễ 0,2 và 0,3 s, controller hoàn thành 0/4; CTE rms trung vị lần lượt 1,033 m và 0,843 m. Các lượt kết thúc `off_road` sớm, nên các chỉ số của chúng mô tả đoạn chạy mất ổn định chứ không phải một hành trình hoàn chỉnh. Trễ làm lệnh lái đến muộn trong khi xe tiếp tục đi, dẫn tới lệch hướng lớn; tuning tại 0,1 s không đủ để bù trễ 0,2–0,3 s.

Do bổ sung hai hàm bonus vào `solution.py` sau lần chạy đầu, tôi chạy lại toàn bộ bằng `run_lab.py all --mpc --safety --mssv 2A202603388` để kết quả có cùng `solution_sha`. Dự đoán A/B/C được giữ nguyên. Các con số ở trên lấy từ lần chạy lại này.

## 4. Giới hạn

1. Đây chỉ là mô phỏng AI20K-AV-SIM với mô hình xe đạp và cách tạo xe khác/nhận thức của lab; không thể suy rộng trực tiếp thành hiệu năng hay an toàn trên xe thật.
2. TN A chạy trên một seed đường trống. Các kết quả so sánh luật lái chỉ đại diện course và tốc độ/trễ đã thử, không mô tả mọi hình học đường hoặc giao thông.
3. TN B dùng lưới nhỏ các giá trị `k_lat`, `k_soft`, chọn trên 4 seed tuning rồi đánh giá trên 4 seed eval. Những tham số hoặc tình huống ngoài phạm vi này có thể cho kết quả khác.

**Thảo luận diffusion planner:** Nếu thay planner bằng diffusion, kết quả TN A về độ trễ actuator không tự thay đổi, vì controller bám quỹ đạo vẫn nhận lệnh trễ và xe vẫn đi theo trạng thái cũ. Planner diffusion có thể đề xuất quỹ đạo khác để giảm độ cong hoặc tránh xe khác, nhưng quỹ đạo đó vẫn cần được kiểm tra trước khi chạy: kiểm tra va chạm/clearance, độ cong và khả năng bám trong mô phỏng có trễ. Kết quả ở đây cho thấy riêng việc đổi planner không loại bỏ lỗi do controller và actuator trễ.

## 5. Bonus

### MPC (TN A)

`MPC` không bù trễ hoàn thành ở trễ 0 và 0,1 s, nhưng thất bại ở 0,2–0,3 s tại cả ba tốc độ. Bù trễ dự đoán trạng thái qua hàng đợi trước khi tối ưu góc lái; với bù trễ, cả 9 lượt ở các mức 0,1–0,3 s đều hoàn thành.

| Tốc độ (m/s) | Trễ (s) | MPC không bù: hoàn thành / CTE rms / jerk settled | MPC bù trễ: hoàn thành / CTE rms / jerk settled | So sánh cùng điều kiện |
|---:|---:|---:|---:|---|
| 23 | 0,2 | Không / 0,341 m / 241,4 m/s³ | Có / 0,022 m / 10,7 m/s³ | Pure pursuit có / 0,023 m / 1,3 m/s³; Stanley không / 0,427 m / 544,0 m/s³ |
| 23 | 0,3 | Không / 0,361 m / 233,4 m/s³ | Có / 0,027 m / 12,0 m/s³ | Pure pursuit không / 0,443 m / 302,7 m/s³; Stanley không / 0,327 m / 415,6 m/s³ |
| 30 | 0,3 | Không / 0,488 m / 344,1 m/s³ | Có / 0,029 m / 10,5 m/s³ | Pure pursuit không / 0,472 m / 374,8 m/s³; Stanley không / 0,372 m / 844,8 m/s³ |

Ở 23 m/s, 0,2 s, MPC bù trễ hoàn thành với CTE rms 0,022 m, tương đương gần pure pursuit 0,023 m và tốt hơn Stanley 0,427 m trong lượt này. Tại 0,3 s, MPC không bù trễ mất đường, còn biến thể bù trễ hoàn thành. Bù trễ có hiệu quả rõ trên course thử nghiệm; jerk settled của MPC bù tăng theo mức trễ (10,7–12,0 m/s³ ở 23 m/s), nên không thể kết luận nó êm hơn các luật khác.

### Safety filter (TN B)

| Trễ (s) | Không filter: hoàn thành / CTE rms / jerk settled | Có filter: hoàn thành / CTE rms / jerk settled / gia tốc ngang |
|---:|---:|---:|---:|
| 0,0 | 4/4 / 0,247 m / 9,379 m/s³ | 4/4 / 0,247 m / 59,660 m/s³ / 1,094 m/s² |
| 0,1 | 4/4 / 0,246 m / 10,5 m/s³ | 4/4 / 0,246 m / 60,837 m/s³ / 1,272 m/s² |
| 0,2 | 0/4 / 1,033 m / 361,5 m/s³ | 4/4 / 0,264 m / 62,177 m/s³ / 3,205 m/s² |
| 0,3 | 0/4 / 0,843 m / 300,6 m/s³ | 4/4 / 0,500 m / 70,490 m/s³ / 3,316 m/s² |

Trong mô phỏng này, filter giữ tỷ lệ hoàn thành 4/4 ở 0,2 và 0,3 s, nơi controller không filter đạt 0/4. Ở trễ thấp, jerk settled tăng rõ với filter: tại 0 s là 59,660 so với 9,379 m/s³; tại 0,1 s là 60,837 so với 10,5 m/s³. Ở 0,2–0,3 s, các lượt không filter đã mất ổn định nên jerk của chúng cao hơn nhiều (361,5 và 300,6 m/s³), trong khi filter giữ jerk ở 62,177 và 70,490 m/s³. Gia tốc ngang trung vị ở trễ cao hơi vượt 3,0 m/s², cho thấy filter đơn giản này không bảo đảm tuyệt đối dưới động học actuator và trễ mô phỏng.

Không chạy mức thử thách (chưa có mã Key Coach) và chưa tạo biểu đồ bonus.

## Ghi nhận hỗ trợ

Đã dùng ChatGPT để giải thích yêu cầu lab, hỗ trợ triển khai TODO AV và Robot, chẩn đoán lỗi, hướng dẫn chạy thí nghiệm và soạn thảo báo cáo từ kết quả do chương trình sinh. AV: 25 test passed. Robot: 16 test passed, 1 skipped (bonus tự dựng bản đồ không triển khai). Tôi chịu trách nhiệm kiểm tra và giải thích mã cùng số liệu đã nộp.

# Nhánh phụ: Robot

Nhánh phụ dùng cùng MSSV `2A202603388`; code và kết quả nằm trong `src/robot/`. Đây là mô phỏng numpy 2D, không phải robot thật.

## 0. Dự đoán so với kết quả

| TN | Dự đoán đã ghi trước khi chạy | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | “Tôi dự đoán planner có làm mượt sẽ giúp pure pursuit bám đường tốt hơn đường A* thô, nhất là khi lookahead ngắn, vì đường A* có nhiều góc gấp mà robot không thể bám chính xác. Lookahead dài có thể làm robot cắt góc; điều này dễ gây va chạm trong hành lang hẹp. Tôi dự đoán cặp planner đã làm mượt với lookahead trung bình sẽ cân bằng tốt giữa tới đích và thời gian.” | A* + làm mượt, `l_d=0,3 m` được chọn; 5/5 tới đích ở tuning và 5/5 ở eval. | Một phần | Đúng về lợi ích của làm mượt và rủi ro khi lookahead dài. Dự đoán lookahead trung bình chưa đúng: `0,3 m` đạt 5/5, trong khi `0,6 m` cũng 5/5 nhưng chậm hơn, và `1,0 m` chỉ đạt 2/5. |
| B | “Tôi dự đoán hành lang càng hẹp thì lookahead tối đa còn giúp robot tới đích càng nhỏ, vì nhìn quá xa làm robot cắt góc và có thể chạm tường. Khi hành lang rộng hơn, robot chịu được lookahead dài hơn. Góc cua và hình dạng từng hành lang có thể làm ranh giới dao động quanh xu hướng này.” | Ngưỡng 5/5 tuning dịch từ `l_d=0,4 m` ở `W=0,6 m` tới `l_d=1,4 m` ở `W=1,6 m`; các lựa chọn đạt 5/5 eval. | Đúng | Tăng bề rộng tạo thêm khoảng trống cho robot cắt góc; hình dạng/góc cua vẫn làm một số ô ở ranh giới chỉ đạt một phần. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: **117/200** mục tiêu với tới được, đúng bằng số kỳ vọng; sai số FK lớn nhất **3,775×10⁻¹⁶ m**.
- Điểm `(0,5; 0,2) m` có hai nghiệm IK: elbow-up `(q1, q2) ≈ (0,963, −1,403) rad`; elbow-down `(−0,201, 1,403) rad`.
- Vật cản điểm sau khi làm phồng 0,25 m với ô 0,05 m có bán kính 5 ô; số ô nằm trong đĩa nguyên `i²+j² ≤ 25` là **85 ô**. Làm phồng tới bán kính robot cộng biên an toàn cho phép planner coi robot như điểm mà vẫn giữ khoảng hở dự phòng.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref=0,6 m/s`. Mỗi ô ghi số lần tới đích / số va chạm trên 5 seed và thời gian trung bình của lượt tới đích.

| Planner | `l_d=0,3 m` | `l_d=0,6 m` | `l_d=1,0 m` | Lập kế hoạch trung vị (ms) | Độ cong lớn nhất trung vị (1/m) |
|---|---|---|---|---:|---:|
| A* | 5/5 / 0 / 11,30 s | 3/5 / 2 / 10,95 s | 2/5 / 3 / 11,68 s | 12,05 | 15,116 |
| A* + làm mượt | 5/5 / 0 / 11,05 s | 5/5 / 0 / 11,50 s | 2/5 / 3 / 11,58 s | 15,50 | 4,414 |
| RRT* | 5/5 / 0 / 11,14 s | 5/5 / 0 / 11,53 s | 4/5 / 1 / 13,13 s | 1409,69 | 7,083 |
| RRT* + làm mượt | 5/5 / 0 / 11,08 s | 5/5 / 0 / 11,51 s | 4/5 / 1 / 13,11 s | 1395,86 | 3,344 |

Cặp được chọn trên tuning là **A* + làm mượt, `l_d=0,3 m`**. Trên 5 seed eval, cấu hình này tới đích 5/5, thời gian trung bình **14,27 s**, CTE rms trung vị **0,0223 m**, khoảng hở nhỏ nhất **0,0405 m**. Thời gian lập kế hoạch A* smooth ở tuning là 15,50 ms so với 1395,86 ms của RRT* smooth, gần **90 lần** nhanh hơn. Làm mượt giảm độ cong trung vị từ 15,116 xuống 4,414 1/m cho A* và giúp duy trì 5/5 ở `l_d=0,6 m`; lookahead `1,0 m` làm robot cắt góc, với khoảng hở nhỏ nhất âm ở các planner có va chạm. RRT* smooth có khoảng hở tối thiểu 0,071 m ở `l_d=0,3 m`, nhưng chi phí lập kế hoạch cao.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu là tâm hành lang, `v_ref=0,6 m/s`. Mỗi ô là số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Quan hệ gần đúng của ranh giới là `l_d,max ≈ W − 0,2 m` trong dải đo: ví dụ ở `W=0,6 m`, `l_d=0,4 m` đạt 5/5 nhưng `0,6 m` đạt 0/5; ở `W=1,2 m`, `l_d=1,0 m` đạt 5/5 nhưng `1,2 m` chỉ 1/5. Với robot bán kính 0,2 m, sai lệch tâm tối đa trước khi chạm tường xấp xỉ `W/2 − 0,2`: chỉ **0,1 m** ở hành lang 0,6 m, so với **0,6 m** ở hành lang 1,6 m. Lookahead dài khiến pure pursuit cắt góc và tạo sai lệch lớn hơn khoảng trống này. Quan hệ chỉ gần đúng vì góc cua và hình dạng từng seed khác nhau; có thể kiểm tra thêm ở tốc độ khác hoặc với đường A* thay cho tâm hành lang.

Các lookahead được chọn trên tuning là 0,4; 0,6; 0,8; 1,0; 1,2; 1,2 m khi `W` lần lượt là 0,6; 0,8; 1,0; 1,2; 1,4; 1,6 m. Trên eval, tất cả đều đạt 5/5; CTE rms trung vị tăng từ **0,0281 m** ở `W=0,6 m`, `l_d=0,4 m` lên **0,1558 m** ở `W=1,4 m`, `l_d=1,2 m`. Ở `W=1,6 m`, cùng `l_d=1,2 m`, CTE là 0,1558 m và thời gian trung bình 17,72 s. Quy tắc chọn ưu tiên số lần tới đích rồi thời gian, nên chọn lookahead dài nhất còn giữ 5/5 chỉ khi thời gian tốt hơn các ứng viên khác.

## 4. Giới hạn

1. Đây là mô phỏng numpy 2D với robot tròn bán kính 0,2 m; kết quả không chứng minh hành vi của robot thật, cảm biến thật hoặc các động lực học chưa mô hình hóa.
2. TN A và B chỉ dùng `v_ref=0,6 m/s`; kết quả không cho biết cùng planner/controller hoạt động ra sao ở tốc độ khác.
3. Mỗi phần chọn tham số trên 5 seed tuning và báo trên 5 seed eval. TN B dùng các hành lang zig-zag và góc cua thuộc bộ sinh đã cho; ranh giới có thể thay đổi nếu hình học hoặc đường tham chiếu đổi.

**Thảo luận diffusion planner:** Planner diffusion vẫn phải đưa ra quỹ đạo/waypoint cho controller bám, nên sự phụ thuộc của CTE vào lookahead và độ rộng hành lang vẫn còn. TN A có thể đổi số cụ thể vì planner sẽ tạo các đường có hình dạng và độ cong khác A* hoặc RRT*, nhưng controller vẫn có thể cắt góc hoặc không theo kịp đường gấp. Cần kiểm tra quỹ đạo sinh ra về va chạm, khoảng hở và khả năng bám trước khi cho robot chạy.

## 5. So sánh AV và Robot

Trong AV ở `v=23 m/s`, trễ 0 s, controller đạt CTE rms trung vị **0,247 m**; ở trễ 0,2 s, bản không filter không hoàn thành lượt nào, còn safety filter đạt 4/4 với CTE **0,264 m**. Trong Robot ở `v_ref=0,6 m/s`, hành lang `W=0,6 m`, `l_d=0,4 m`, CTE rms trung vị trên eval là **0,0281 m** và tới đích 5/5. Ở AV, CTE/hoàn thành nhạy rõ với độ trễ actuator; ở Robot, CTE tăng khi lookahead dài hơn, nhưng lookahead an toàn lớn nhất tăng khi hành lang rộng hơn. Các số được so trong điều kiện mô phỏng khác nhau, không phải so sánh trực tiếp hiệu năng hai nền tảng.

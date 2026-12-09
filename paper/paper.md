::: {custom-style="IOPTitle"}
Tự định vị tuyệt đối tầm xa ngoài trời từ ba mốc bản đồ vệ tinh với hướng trọng lực IMU và bộ phát hiện Tiny-YOLO lượng tử hóa trên vi xử lý biên K210
:::

::: {custom-style="IOPAuthor"}
Trọng-Thanh Han^a,b\*^, Huy Pham Quang^a^, Hieu Nguyen Trung^a^ và Y Dang Huu^a^
:::

::: {custom-style="IOPAff"}
^a^ Trường Điện – Điện tử, Đại học Bách khoa Hà Nội, Hà Nội 100000, Việt Nam

^b^ Viện Công nghệ Không gian và Dưới nước, Đại học Bách khoa Hà Nội, Hà Nội 100000, Việt Nam

E-mail: thanh.hantrong\@hust.edu.vn

Nhận bài xxxxxx

Chấp nhận đăng xxxxxx

Xuất bản xxxxxx
:::

::: {custom-style="IOPH1"}
Tóm tắt
:::

::: {custom-style="IOPAbsText"}
Bài báo đề xuất một phương pháp tự định vị tuyệt đối cho camera đặt trên cao (UAV bay treo, trạm quan sát) khi không có GNSS, chỉ cần ba mốc mặt đất lấy tọa độ từ bản đồ vệ tinh công cộng và một cảm biến quán tính giá rẻ. Hướng trọng lực từ bộ lọc bù cố định hai góc nghiêng, nên bài toán còn bốn ẩn (x, y, góc hướng, độ cao) và được giải bằng Levenberg–Marquardt trên sai số chiếu lại; cách này tránh điều kiện số kém của bài toán phối cảnh ba điểm (P3P) khi các mốc ở xa, trải trong góc phương vị hẹp và có góc nhìn xuống nhỏ. Các mốc (chậu cây) được phát hiện bằng mạng Tiny-YOLO lượng tử hóa 8 bit khoảng 100 nghìn tham số trên bộ tăng tốc KPU của Kendryte K210. Camera và IMU được hiệu chuẩn không cần bản đồ; tiêu cự tự hiệu chuẩn chênh 0,4 % so với hiệu chuẩn bàn cờ. Trên sáu chuỗi video thực địa (độ cao 6,1–17,5 m, khoảng cách tới mốc 26–82 m), bộ giải đề xuất đạt sai số ngang trung vị 0,58–2,70 m với sai lệch độ cao không quá 0,56 m, trong khi P3P có IMU chọn nghiệm và giao hội góc ngang Snellius–Pothenot lần lượt cho 1,0–11,5 m và 1,1–11,3 m. Với lớp chậu cây, bộ phát hiện đạt độ chính xác/độ phủ 0,99/1,00 và sai số định vị trung vị 1,01–1,11 m. Trong thử nghiệm phần cứng trong vòng lặp, K210 thực thi toàn bộ chuỗi xử lý và giải được 180/180 khung với sai số trung vị 1,08–1,35 m, chênh 24–37 cm so với máy tính; phần xử lý ảnh mất 31–34 ms mỗi khung, trong đó suy luận trên KPU chiếm 5,3 ms. Mô phỏng Monte Carlo cho thấy sai số tọa độ tương đối giữa mốc và điểm quan sát trên bản đồ (σ ≈ 0,5–1 m) là nguồn sai số chủ đạo. Đợt thu lặp lại tại bốn cấu hình cho 1,38–3,00 m, vẫn thấp hơn hai phương pháp đối chứng 1,7–4,6 lần, với thiên lệch hệ thống lặp lại giữa hai đợt.
:::

::: {custom-style="IOPKwd"}
Từ khóa: tự định vị; môi trường không có GNSS; mốc bản đồ vệ tinh; hướng trọng lực; P3P; giao hội Snellius–Pothenot; Tiny-YOLO; K210; KPU; Monte Carlo.
:::

SECTIONBREAK

# 1. Giới thiệu

Định vị tuyệt đối khi mất tín hiệu GNSS là yêu cầu then chốt đối với UAV và các trạm quan sát di động, vì tín hiệu vệ tinh có thể bị che chắn bởi nhà cao tầng, bị gây nhiễu hoặc bị giả mạo [1]. Các phương pháp định vị tương đối như odometry thị giác (visual odometry) hay định vị và lập bản đồ đồng thời (SLAM) [2], [3] cho quỹ đạo trơn nhưng có sai số trôi tích lũy theo thời gian, do đó vẫn cần một nguồn định vị tuyệt đối làm điểm neo. Các phương pháp định vị thị giác tuyệt đối dựa trên ảnh vệ tinh hoặc bản đồ có sẵn [4], [5] thường so khớp ảnh nhìn xuống với ảnh trực giao. Cách tiếp cận này đòi hỏi khối lượng tính toán lớn và kém hiệu quả khi camera nhìn xiên với góc nhìn xuống nhỏ, vốn là cấu hình phổ biến khi UAV bay thấp hoặc khi camera đặt trên tòa nhà.

Bài báo này xét một bài toán đơn giản hơn: camera ở độ cao H quan sát được một số vật thể cố định (chậu cây, cây trồng, cột đèn) có tọa độ xác định trực tiếp trên bản đồ vệ tinh công cộng. Với ba mốc đã biết tọa độ, vị trí camera về nguyên tắc tìm được bằng lời giải phối cảnh ba điểm (P3P) [6]–[8]. Tuy nhiên, khi các mốc ở xa (50–80 m) và chỉ phân bố trong một góc phương vị hẹp (35–45°), bài toán P3P sáu bậc tự do có điều kiện số rất kém: sai số tọa độ bản đồ cỡ một mét có thể gây sai số vị trí trên mười mét. Thông tin hướng trọng lực từ IMU, vốn sẵn có trên mọi UAV và điện thoại, cho phép loại hai bậc tự do nghiêng khỏi bài toán [9], [10]. Hướng tiếp cận này đã được áp dụng cho các bài toán tư thế tối thiểu, nhưng chưa được đánh giá cho cấu hình tầm xa, góc hẹp, với mốc lấy từ bản đồ công cộng và thực thi trên vi xử lý biên.

Các đóng góp chính của bài báo gồm:

- Bộ giải bốn ẩn (x, y, ψ, H) có hỗ trợ hướng trọng lực, cực tiểu hóa sai số chiếu lại của ba mốc. Độ cao được ước lượng đồng thời nên hệ thống không phụ thuộc vào phép đo độ cao, vốn là nguồn sai số lớn khi cố định H.
- Quy trình hiệu chuẩn không cần bản đồ cho camera điện thoại: tiêu cự được xác định từ tính bất biến của góc ngẩng các mốc khi camera chỉ quay, độ lệch thời gian camera–IMU từ tương quan vận tốc góc ba trục, cùng một góc lệch trục camera–IMU. Kết quả được đối chứng với hiệu chuẩn bàn cờ [11].
- Bộ phát hiện Tiny-YOLO [12] lượng tử hóa 8 bit [13] cho lớp "chậu cây", kèm quy tắc liên kết mốc hai trạng thái (khởi tạo/bám vết) sử dụng vị trí tiên nghiệm thô. Toàn bộ chuỗi xử lý gồm suy luận trên KPU, lọc IMU, liên kết mốc và giải vị trí được thực thi trên Kendryte K210 [14], [15].
- Đánh giá thực địa trên sáu chuỗi video với ba loại mốc và một đợt thu lặp lại tại bốn cấu hình, kèm phân tích Monte Carlo và phân tích độ nhạy tuyến tính theo đúng hình học thực. Phân tích này tách được đóng góp của sai số bản đồ, nhiễu điểm ảnh, sai số IMU và sai số tiêu cự, đồng thời lý giải vì sao P3P suy biến trong khi bộ giải có IMU thì không. So sánh với giao hội góc ngang Snellius–Pothenot cho thấy lợi ích của bộ giải đến từ việc khai thác thêm góc đứng của các mốc.

# 2. Các công trình liên quan

**Định vị thị giác tuyệt đối cho UAV.** Couturier và Akhloufi [4] phân loại các phương pháp so khớp ảnh UAV với ảnh vệ tinh thành nhóm dựa trên đặc trưng, dựa trên mẫu và dựa trên học sâu; Goforth và Lucey [5] căn chỉnh chuỗi ảnh UAV với ảnh vệ tinh có sẵn bằng đặc trưng học sâu. Các phương pháp này giả thiết camera nhìn gần thẳng đứng xuống và cần GPU hoặc CPU hiệu năng cao. Ngược lại, bài báo này sử dụng một tập mốc thưa được xác định thủ công trên bản đồ, nhờ đó khối lượng tính toán chỉ còn một bài toán tối ưu nhỏ.

**P3P và bài toán tư thế khi biết hướng thẳng đứng.** Bài toán P3P có tối đa bốn nghiệm [6]; Kneip và cộng sự [7] đề xuất cách tham số hóa trực tiếp, còn Ke và Roumeliotis [8] đưa ra lời giải đại số hiệu quả; EPnP [16] xử lý trường hợp nhiều điểm. Thompson [17] chỉ ra P3P suy biến khi tâm chiếu nằm trên "mặt trụ nguy hiểm" đi qua ba điểm mốc. Khi chỉ đo được phương vị ngang tới ba mốc, vị trí hai chiều có thể xác định bằng bài toán giao hội ngược cổ điển Snellius–Pothenot; Pierlot và Van Droogenbroeck [18] tổng hợp các lời giải dạng đóng của bài toán này (trong đó có công thức Tienstra) cho định vị robot di động. Kukelova và cộng sự [9] đề xuất lời giải dạng đóng cho bài toán tư thế tối thiểu khi đã biết hướng thẳng đứng. Bộ lọc bù trên SO(3) [10] là phương pháp tiêu chuẩn, chi phí thấp để ước lượng hướng trọng lực.

**Hiệu chuẩn.** Phương pháp hiệu chuẩn bàn cờ của Zhang [11] được dùng làm chuẩn đối chứng. Camera chỉ quay quanh tâm chiếu có thể tự hiệu chuẩn từ homography giữa các khung hình [19]. Đồng bộ thời gian camera–IMU thường dựa trên tương quan vận tốc góc hoặc ước lượng đồng thời trong một bài toán tối ưu chung [20].

**Suy luận trên thiết bị biên.** Mạng YOLO [12] với lượng tử hóa số nguyên [13] có thể được biên dịch bằng nncase [14] để thực thi trên KPU của K210 trong môi trường MaixPy [15]. Trong nghiên cứu trước, nhóm tác giả đã sử dụng K210 cho bài toán định vị theo mốc trong nhà ở cự ly dưới 2 m; bài báo này mở rộng sang môi trường ngoài trời với khoảng cách tới mốc 26–82 m.

# 3. Phương pháp

![](figures/hinh1_he_thong.png){width=3.3in}

::: {custom-style="IOPCaption"}
**Hình 1.** Sơ đồ chuỗi xử lý đề xuất. Nhánh ảnh (trái) phát hiện chậu cây trên KPU và suy ra điểm mốc; nhánh quán tính (phải) ước lượng hướng trọng lực; bộ giải bốn ẩn (nền xám) khớp ba mốc với tọa độ bản đồ. Trong thực nghiệm trên K210 (mục 4.7), ảnh và mẫu IMU được lấy từ bản ghi của điện thoại.
:::

## 3.1 Hệ tọa độ và mô hình camera

Hệ tọa độ thế giới là hệ Đông – Bắc – Lên (ENU) cục bộ với gốc đặt tại một điểm tham chiếu. Tọa độ mốc P~i~ = (X~i~, Y~i~, Z~i~) được quy đổi từ kinh độ, vĩ độ xác định trên Google Maps sang hệ tiếp tuyến cục bộ bằng bán kính cong kinh tuyến và bán kính cong vòng thẳng đứng thứ nhất của ellipsoid WGS-84 tại gốc. Trong phạm vi dưới 300 m của bộ dữ liệu, phép xấp xỉ này sai lệch dưới 1 mm so với phép chuyển ECEF → ENU đầy đủ; Z~i~ là độ cao của mặt trên chậu cây (0,5 m) hoặc của chân cột đèn và gốc cây (0 m) so với mặt đất quanh hồ. Camera tuân theo quy ước OpenCV với ma trận nội K và hệ số méo D. Tọa độ ảnh (u~i~, v~i~) của mốc được khử méo về tọa độ chuẩn hóa x̃~i~. Với tâm chiếu C = (x, y, H) và ma trận quay R biểu diễn hướng của camera trong hệ thế giới (R biến đổi tọa độ từ hệ camera sang hệ thế giới), véc-tơ hướng của mốc trong hệ camera là:

$$\mathbf{d}_i=\mathbf{R}^{\mathsf T}\left(\mathbf{P}_i-\mathbf{C}\right),\qquad \boldsymbol{\pi}(\mathbf{d}_i)=\left[\frac{d_{i,x}}{d_{i,z}},\;\frac{d_{i,y}}{d_{i,z}}\right]^{\mathsf T}$$ EQNO(1)

## 3.2 Hướng trọng lực và lệch trục camera – IMU

Bộ lọc bù ước lượng véc-tơ đơn vị hướng lên û trong hệ tọa độ thiết bị [10]. Tại mỗi mẫu IMU (≈ 400 Hz), véc-tơ được dự báo bằng vận tốc góc của con quay đã trừ độ lệch b (lấy bằng trung vị vận tốc góc con quay trên bản ghi), sau đó hiệu chỉnh về hướng gia tốc kế với hệ số α = 0,004. Hệ số này được đặt bằng 0 khi độ lớn gia tốc lệch khỏi g quá 0,6 m/s².

$$\hat{\mathbf{u}}_k\propto(1-\alpha_k)\left[\hat{\mathbf{u}}_{k-1}-\Delta t\,(\boldsymbol{\omega}_k-\mathbf{b})\times\hat{\mathbf{u}}_{k-1}\right]+\alpha_k\frac{\mathbf{a}_k}{\|\mathbf{a}_k\|}$$ EQNO(2)

Véc-tơ được chuyển sang hệ camera qua ma trận hoán trục M (điện thoại đặt ngang), sau đó hiệu chỉnh lệch trục bằng một phép quay góc δ quanh trục x của camera:

$$\hat{\mathbf{u}}_c=\mathbf{R}_x(\delta)\,\mathbf{M}\,\hat{\mathbf{u}},\qquad \mathbf{M}=\begin{bmatrix}0&-1&0\\-1&0&0\\0&0&-1\end{bmatrix}$$ EQNO(3)

Góc δ bao gồm cả sai lệch lắp đặt cảm biến và sai lệch tâm ảnh theo phương dọc. Góc này được hiệu chuẩn một lần tại một điểm quan sát có độ cao đo bằng dây dọi và giữ nguyên cho mọi chuỗi còn lại.

## 3.3 Bộ giải bốn ẩn có hỗ trợ hướng trọng lực và các phương án đối chứng

Từ û~c~ xây dựng ma trận cân bằng R~0~(û~c~) có hàng thứ ba là û~c~ và hàng thứ nhất là hình chiếu của trục quang lên mặt phẳng ngang. Khi đó R = R~z~(ψ)R~0~ và chỉ còn góc hướng ψ chưa biết. Véc-tơ ẩn θ = (x, y, ψ, H) được xác định bằng thuật toán Levenberg–Marquardt [21] trên sai số chiếu lại tính theo điểm ảnh (f là tiêu cự):

$$\boldsymbol{\theta}^{*}=\arg\min_{\boldsymbol{\theta}}\sum_{i=1}^{3}\left\|f\,\boldsymbol{\pi}\!\left(\left[\mathbf{R}_z(\psi)\mathbf{R}_0(\hat{\mathbf{u}}_c)\right]^{\mathsf T}(\mathbf{P}_i-\mathbf{C})\right)-f\,\tilde{\mathbf{x}}_i\right\|^{2}$$ EQNO(4)

Ba mốc cho sáu phương trình với bốn ẩn, do đó bài toán dư hai bậc và phần dư chiếu lại có thể dùng để kiểm tra tính đúng đắn của liên kết mốc. Ở khung đầu tiên, (x, y) được khởi tạo tại gốc tọa độ và bộ giải thử 12 giá trị khởi tạo ψ cách đều với H cố định bằng 15 m, sau đó giải đồng thời cả bốn ẩn từ nghiệm tốt nhất. Khi dời điểm khởi tạo (x, y) đi 30 m theo tám hướng trên 40 khung của mỗi chuỗi (1 920 lần giải), nghiệm không thay đổi (chênh dưới 0,1 mm), nên kết quả không phụ thuộc vào điểm khởi tạo. Ở các khung tiếp theo, nghiệm của khung trước được dùng làm giá trị khởi tạo. Ba phương án đối chứng được xét:

- **IMU + H đã biết:** cùng bộ giải nhưng H được cố định bằng giá trị đo.
- **Giao hội góc ngang Snellius–Pothenot:** các tia nhìn được cân bằng bằng R~0~(û~c~) như trên, nhưng chỉ phương vị ngang a~i~ của ba mốc được sử dụng. Do ba phương vị cùng chứa góc hướng chưa biết, chỉ có hai góc ngang giữa các mốc mang thông tin vị trí; (x, y) được tính bằng công thức dạng đóng Tienstra [18], sau đó H được suy ra từ góc nhìn xuống của từng mốc và lấy trung bình. Phương án này có ba phương trình cho ba ẩn (x, y, ψ), không có bậc dư và bỏ qua thông tin góc đứng.
- **P3P (IMU chọn nghiệm):** AP3P [8] cho tối đa bốn nghiệm; nghiệm được chọn là nghiệm có hướng "lên" gần với û~c~ nhất.

## 3.4 Hiệu chuẩn không cần bản đồ

**Tiêu cự.** Khi camera chỉ quay tại chỗ, góc ngẩng của mỗi mốc trong hệ đã cân bằng bằng IMU phải không đổi theo thời gian. Với một giá trị f thử, góc ngẩng ε~j~(t; f) của mốc j được tính từ tia nhìn và R~0~(û~c~). Tiêu cự được chọn là giá trị làm góc ngẩng ổn định nhất:

$$f^{*}=\arg\min_{f}\;\frac{1}{3}\sum_{j=1}^{3}\operatorname{std}_t\,\varepsilon_j(t;f)$$ EQNO(5)

Tiêu chí này chỉ sử dụng tọa độ ảnh tương đối và dữ liệu IMU, không dùng tọa độ bản đồ hay vị trí thật. Giá trị cuối cùng là trung vị trên các chuỗi của cùng một đợt thu.

**Độ lệch thời gian.** Vận tốc góc ba trục của camera được suy ra từ ma trận homography G giữa hai khung liên tiếp; do camera chỉ quay nên G = K R K^−1^. Độ lệch τ được chọn để cực đại hóa tương quan giữa vận tốc góc này và vận tốc góc con quay đã hoán trục:

$$\tau^{*}=\arg\max_{\tau}\;\operatorname{corr}\!\left(\boldsymbol{\omega}_{\text{ảnh}}(t),\;\mathbf{M}\boldsymbol{\omega}_{\text{gyro}}(t+\tau)\right)$$ EQNO(6)

Các đoạn lắc mạnh có chủ đích trong mỗi bản ghi (vận tốc góc tới 20 rad/s) được loại khỏi phép tính tương quan. Các khung nằm trong khoảng từ 0,5 s trước đến 2,5 s sau một đoạn lắc cũng bị loại khỏi phép định vị, vì bộ lọc cần thời gian hồi phục.

## 3.5 Bộ phát hiện chậu cây và liên kết mốc

**Mạng phát hiện.** Mạng Tiny-YOLO gồm 99 944 tham số, nhận ảnh đầu vào 224 × 224 (thu nhỏ từ ảnh 320 × 240 tương ứng camera QVGA) và cho lưới đầu ra 14 × 14 với ba anchor. Sau khi lượng tử hóa 8 bit bằng nncase [14], mô hình chiếm 106 kB. Hộp nhãn chuẩn bao trọn thân chậu với bề rộng w, kéo dài từ 0,12w phía trên mặt chậu đến 0,32w phía dưới mặt chậu. Do đó, điểm mốc (tâm mặt trên chậu) được suy ra từ hộp phát hiện có tâm (c~x~, c~y~) và chiều cao h, với k = (0,5·0,44 − 0,12)/0,44 = 0,227:

$$u_m=c_x,\qquad v_m=c_y-k\,h$$ EQNO(7)

Mạng được huấn luyện 60 epoch bằng AdamW [22] trên 1 837 ảnh, với tập kiểm định 322 ảnh. Ảnh huấn luyện được trích từ bốn video ghi vào những ngày trước các đợt thu đánh giá; nhãn được sinh tự động bằng bám vết mẫu và chưa được kiểm tra thủ công. Không ảnh nào của bộ dữ liệu đánh giá (mục 4) được dùng trong huấn luyện. Tuy nhiên, hai trong bốn video quan sát chính các chậu C1–C3 từ những vị trí cách điểm quan sát của D6T3-C và D8T4-C lần lượt khoảng 1,2 m và 3,9 m, nên tập huấn luyện chứa cùng các chậu cây với góc nhìn tương tự.

**Liên kết mốc.** Mỗi khung có thể chứa nhiều hơn ba phát hiện, chẳng hạn chậu X trong Hình 2b vốn không có trên bản đồ. Ở trạng thái *khởi tạo*, mọi bộ ba phát hiện sắp theo thứ tự từ trái sang phải đều được thử. Một bộ ba chỉ được giữ lại nếu nghiệm thỏa mãn 3 < H < 60 m, nằm trong bán kính 30 m quanh vị trí tiên nghiệm và có phần dư nhỏ hơn 25 px; bộ ba có phần dư nhỏ nhất được chọn. Ở trạng thái *bám vết*, ba mốc được chiếu lên ảnh bằng tư thế của khung trước cùng û~c~ hiện tại, và mỗi mốc được gán phát hiện gần nhất trong cổng 90 px. Vị trí tiên nghiệm có thể lấy từ quỹ đạo trước đó hoặc từ GNSS trước thời điểm mất tín hiệu; bán kính 30 m phản ánh độ bất định của nguồn thông tin này. Nếu không có ràng buộc này, một bộ ba sai có thể cho phần dư nhỏ hơn bộ ba đúng. Trong các thực nghiệm ở mục 4, tâm vùng tiên nghiệm được đặt tại gốc tọa độ, tức điểm quan sát tham chiếu.

# 4. Thực nghiệm

## 4.1 Dữ liệu và chuẩn đối chứng

Dữ liệu chính (đợt 1) được thu ngày 02/12/2026 quanh hồ trong khuôn viên Đại học Bách khoa Hà Nội (Hình 2a); bốn cấu hình được thu lặp lại ngày 04/12/2026 (đợt 2, mục 4.6). Ở đợt 1, điện thoại OPPO CPH2363 quay video 1920 × 1080 (khoảng 29 khung/s, tốc độ khung thay đổi, chống rung điện tử bật) và đồng thời ghi dữ liệu thô của gia tốc kế và con quay ở tần số khoảng 397 Hz bằng ứng dụng phyphox [23]. Tại mỗi điểm quan sát, người thu dữ liệu đứng yên và xoay điện thoại trên tay, nên tâm chiếu gần như cố định trong khi góc hướng và góc nghiêng thay đổi liên tục.

Mỗi chuỗi được đặt tên gồm mã tòa nhà, chữ T kèm số tầng và ký hiệu loại mốc sau dấu gạch nối. Ví dụ, D6T4-B là chuỗi quay từ tầng 4 tòa D6 với mốc là cây trong bồn. Có ba loại mốc: chậu cây C1–C3 quanh hồ (C), cây trồng trong bồn tròn B1–B3 (B) và cột đèn Đ1–Đ3 (Đ). Vị trí điểm quan sát dùng làm chuẩn so sánh được xác định trên Google Maps trong cùng hệ tọa độ với các mốc. Do ảnh vệ tinh thường được chụp xiên, các phần cao của tòa nhà bị dịch khỏi chân tường một khoảng tỉ lệ với độ cao, trong khi các mốc nằm sát mặt đất hầu như không bị ảnh hưởng. Vì vậy, điểm quan sát được xác định theo các chi tiết ở mặt đất (chân tường, mép sân) rồi suy ra vị trí ban công tương ứng, thay vì chấm trực tiếp lên phần tòa nhà nhìn thấy trên ảnh. Độ cao camera ở tòa D6 được đo bằng dây dọi từ vị trí điện thoại xuống mặt đất, còn ở C2T2-Đ được tính bằng độ cao sàn cộng chiều cao tay cầm. Ở tòa D8, độ cao chỉ được ước lượng trong khoảng 14–15,5 m và giá trị giữa 14,75 m được sử dụng, nên sai lệch độ cao ước lượng của D8T4-C và D8T4-B có độ bất định khoảng ±0,75 m.

Để tách sai số phát hiện khỏi sai số hình học, mỗi chuỗi có một bộ *điểm mốc gán thủ công*. Các mốc được đánh dấu thủ công trên một khung tham chiếu, sau đó được chiếu sang mọi khung khác bằng homography quay thuần túy ước lượng từ đặc trưng SIFT [24] và bộ ước lượng bền vững MAGSAC++ [25]. Các khung có dưới 40 cặp điểm khớp hoặc có mốc cách mép ảnh dưới 20 px bị loại. Bảng 1 tóm tắt sáu chuỗi dữ liệu.

::: {custom-style="IOPCaption"}
**Bảng 1.** Bộ dữ liệu thực địa. Tên chuỗi gồm mã tòa nhà, tầng (T) và loại mốc: C – chậu cây, B – cây trong bồn, Đ – cột đèn; H – độ cao camera (D8: giá trị giữa của khoảng ước lượng 14–15,5 m); d – khoảng cách ngang tới ba mốc; β – góc nhìn xuống; Δψ – độ trải phương vị của ba mốc; N – số khung hợp lệ (đợt 1).
:::

| Chuỗi | H (m) | d (m) | β (°) | Δψ (°) | N |
|---|---|---|---|---|---|
| C2T2-Đ | 6,1 | 44–61 | 6–8 | 35 | 994 |
| D6T3-C | 13,0 | 51–74 | 10–14 | 41 | 1100 |
| D6T4-C | 17,5 | 51–74 | 13–18 | 41 | 1068 |
| D6T4-B | 17,5 | 52–82 | 12–18 | 41 | 1086 |
| D8T4-C | 14,75 | 69–80 | 10–12 | 40 | 845 |
| D8T4-B | 14,75 | 26–71 | 12–29 | 42 | 766 |

![](figures/hinh2_hien_truong.png){width=3.3in}

::: {custom-style="IOPCaption"}
**Hình 2.** (a) Mặt bằng hiện trường trong hệ ENU: điểm quan sát (tam giác), chậu cây C1–C3 và cây trong bồn B1–B3; điểm quan sát tại tòa C2 và ba cột đèn Đ1–Đ3 nằm cách khoảng 250 m về phía bắc. (b) Một khung hình của chuỗi D6T4-C với hộp phát hiện YOLO (cam) và điểm mốc suy ra (+).
:::

## 4.2 Kết quả hiệu chuẩn

Tiêu cự tự hiệu chuẩn theo (5) trên sáu chuỗi của đợt 1 nằm trong khoảng 1681–1714 px, với trung vị **1693,5 px**. Hiệu chuẩn bàn cờ [11] trên 80 khung (bàn cờ 9 × 6 góc hiển thị trên màn hình máy tính xách tay) cho f~x~ = **1699,8 px** và f~y~ = 1697,5 px, tức chênh lệch chỉ 0,4 %. Phương pháp tự hiệu chuẩn bằng homography quay thuần túy [19] cho 1608–1632 px, thấp hơn khoảng 5 %. Sai lệch này nhiều khả năng do cơ chế chống rung điện tử: ở đợt 2, khi chống rung được tắt, hai phương pháp chỉ chênh dưới 1 % (mục 4.6). Vì vậy, phương pháp homography không được sử dụng cho dữ liệu đợt 1.

Hiệu chuẩn bàn cờ còn cho tâm ảnh (951,9; 560,7) px và hệ số méo k~1~ = 0,098, k~2~ = −0,25. Các kết quả tiếp theo sử dụng K, D từ bàn cờ. Độ lệch thời gian theo (6) là −0,81 đến −1,04 s ở năm chuỗi và −2,48 s ở D8T4-C, với hệ số tương quan 0,64–0,87. Góc lệch trục được hiệu chuẩn trên chuỗi D6T3-C (H = 13,0 m), cho δ = −0,56°. Do đó, độ cao ước lượng của D6T3-C trùng với giá trị đo theo cách xây dựng và không được dùng để đánh giá H.

## 4.3 Độ chính xác định vị với điểm mốc gán thủ công

Bảng 2 và Hình 3 so sánh bộ giải đề xuất với ba phương án đối chứng trên toàn bộ khung hợp lệ của từng chuỗi.

::: {custom-style="IOPCaption"}
**Bảng 2.** Sai số ngang trung vị (m) với điểm mốc gán thủ công. H đo – độ cao camera đo được (m); ĐX – bộ giải đề xuất; Ĥ – độ cao ước lượng của ĐX (trung bình, m); δ = 0 – ĐX không hiệu chỉnh lệch trục; H biết – IMU + H đã biết; S–P – giao hội góc ngang Snellius–Pothenot; P3P – AP3P với IMU chọn nghiệm. Độ cao của D6T3-C được dùng để hiệu chuẩn δ; độ cao của D8 là giá trị ước lượng (mục 4.1).
:::

| Chuỗi | H đo | ĐX | Ĥ | δ = 0 | H biết | S–P | P3P |
|-----------|-------|------|-------|------|-------|-------|-------|
| C2T2-Đ | 6,1 | **0,58** | 6,00 | 0,40 | 0,68 | 1,11 | 1,00 |
| D6T3-C | 13,0 | **2,70** | 13,01 | 3,74 | 2,67 | 11,25 | 11,52 |
| D6T4-C | 17,5 | **0,58** | 17,96 | 1,33 | 1,55 | 7,31 | 7,70 |
| D6T4-B | 17,5 | **2,28** | 16,94 | 1,69 | 1,34 | 6,17 | 6,14 |
| D8T4-C | 14,75 | **2,22** | 14,53 | 2,22 | 2,50 | 6,74 | 6,96 |
| D8T4-B | 14,75 | **1,38** | 14,35 | 0,75 | 0,80 | 5,11 | 3,99 |

![](figures/hinh3_so_sanh_phuong_phap.png){width=3.3in}

::: {custom-style="IOPCaption"}
**Hình 3.** Sai số ngang trung vị theo từng chuỗi (nhãn trục hoành: tên chuỗi và độ cao đo) của bộ giải đề xuất, bộ giải có H đã biết, giao hội góc ngang Snellius–Pothenot và P3P có IMU chọn nghiệm.
:::

Bộ giải đề xuất đạt sai số trung vị 0,58–2,70 m, trong khi P3P cho 1,0–11,5 m, tức kém hơn 2,7–13 lần ở năm chuỗi tầm xa. Sai số trung bình của bộ giải đề xuất (0,57–2,68 m) gần với trung vị và phân vị 90 % là 0,82–3,38 m, nên kết quả không bị chi phối bởi một số ít khung ngoại lai. Vì các khung trong một bản ghi tương quan theo thời gian, khoảng tin cậy 95 % được ước lượng bằng bootstrap khối (khối 2 s, 2 000 lần lấy mẫu lại). Khoảng tin cậy của trung vị có độ rộng 0,12–0,31 m, và khoảng tin cậy của hiệu trung vị giữa P3P hoặc Snellius–Pothenot với bộ giải đề xuất (tính có cặp trên cùng các khung) không chứa 0 ở cả sáu chuỗi; bộ giải đề xuất cho sai số nhỏ hơn ở 93–100 % số khung. Nếu xem mỗi chuỗi là một quan sát, kết quả 6/6 chuỗi tương ứng p = 0,016 theo kiểm định dấu một phía; do các chuỗi dùng chung một số điểm quan sát và mốc nên không hoàn toàn độc lập, giá trị này chỉ mang tính tham khảo. Các khoảng tin cậy này chỉ phản ánh biến thiên giữa các khung trong cùng bản ghi, không phản ánh biến thiên giữa các lần thu dữ liệu (xem đợt thu lặp lại ở mục 4.6). Độ cao ước lượng lệch so với giá trị đo không quá 0,56 m (lớn nhất ở D6T4-B: −0,56 m), với độ phân tán trong một chuỗi 0,2–0,4 m; sai lệch ở D8T4-C và D8T4-B (−0,22 và −0,40 m) nằm trong độ bất định của độ cao tham chiếu.

Giao hội góc ngang Snellius–Pothenot cho sai số 1,1–11,3 m, gần như trùng với P3P (chênh lệch dưới 0,4 m ở bốn chuỗi tầm xa), và sai lệch độ cao suy ra sau tới 1,6 m. Hai phương pháp này có chung một đặc điểm: số phương trình độc lập vừa đủ để xác định vị trí, không có bậc dư. Snellius–Pothenot đã loại bỏ hai góc nghiêng nhờ IMU nhưng đồng thời bỏ qua góc đứng; P3P dùng đủ sáu tọa độ ảnh nhưng phải ước lượng thêm hai góc nghiêng. Chỉ bộ giải đề xuất vừa dùng hướng trọng lực vừa giữ lại góc đứng, nhờ đó có sáu phương trình cho bốn ẩn. Mức giảm sai số 2,7–13 lần so với cả hai phương pháp cho thấy góc đứng tới các mốc, vốn nhạy với khoảng cách ngang khi camera đặt cao, là nguồn thông tin quyết định trong cấu hình góc hẹp này.

Việc biết trước H cải thiện kết quả ở hai chuỗi cây trong bồn nhưng không cải thiện rõ ở các chuỗi chậu cây, cho thấy sai số chủ yếu nằm ở tọa độ mốc chứ không ở độ cao. Hiệu chỉnh δ giảm sai số rõ rệt ở D6T3-C và D6T4-C (lần lượt 3,74 → 2,70 m và 1,33 → 0,58 m), nhưng làm tăng sai số 0,2–0,6 m ở C2T2-Đ và hai chuỗi cây trong bồn. Ở các chuỗi này, sai số bản đồ của mốc chiếm ưu thế, nên độ dịch do δ có thể cộng thêm hoặc bù trừ vào sai số đó.

Sai số có thiên lệch hệ thống về phía nam (thành phần N trung bình từ −0,4 đến −2,7 m) ở cả năm chuỗi quanh hồ, trong khi độ phân tán giữa các khung chỉ 0,3–1,1 m. Thiên lệch này phù hợp với giả thuyết về độ lệch tương đối giữa tọa độ điểm quan sát và tọa độ mốc khi cùng được xác định trên ảnh vệ tinh; thiên lệch được định lượng ở mục 4.5 và lặp lại ở đợt thu thứ hai (mục 4.6).

## 4.4 Chuỗi xử lý đầy đủ với bộ phát hiện YOLO

Bộ phát hiện được chạy trên một phần ba số khung hợp lệ (lấy mỗi 3 khung một khung). Một phát hiện được coi là đúng nếu điểm mốc suy ra theo (7) cách điểm mốc gán thủ công dưới một nửa bề rộng chậu. Bảng 3 tổng hợp kết quả; sai số trong bảng được tính trên đúng các khung mà chuỗi YOLO giải được. Độ lệch trung vị giữa điểm mốc YOLO và điểm mốc gán thủ công là 5,8–6,7 px với chậu cây và 12–14 px với cây trong bồn.

::: {custom-style="IOPCaption"}
**Bảng 3.** Chuỗi xử lý đầy đủ với YOLO (ONNX dấu phẩy động trên máy tính). P/R – độ chính xác/độ phủ (precision/recall); Giải – tỉ lệ khung giải được; Liên kết – tỉ lệ liên kết mốc đúng; YOLO, Thủ công – sai số ngang trung vị (m) khi dùng điểm mốc YOLO và điểm mốc gán thủ công trên cùng các khung.
:::

| Chuỗi | P/R | Giải | Liên kết | YOLO | Thủ công |
|---|---|---|---|---|---|
| D6T3-C | 0,99/1,00 | 99 % | 100 % | **1,08** | 2,70 |
| D6T4-C | 0,99/1,00 | 99 % | 100 % | 1,01 | **0,58** |
| D8T4-C | 0,99/1,00 | 100 % | 100 % | **1,11** | 2,19 |
| D6T4-B | 0,68/0,90 | 76 % | 88 % | 2,87 | 2,26 |
| D8T4-B | 0,64/0,62 | 2 % | – | – | 1,29 |

Với lớp chậu cây, bộ phát hiện đạt độ chính xác/độ phủ 0,99/1,00, liên kết mốc đúng ở mọi khung và giải được 99–100 % số khung, với sai số trung vị 1,01–1,11 m. Do các chậu C1–C3 đã xuất hiện trong video huấn luyện dưới góc nhìn tương tự (mục 3.5), kết quả này phản ánh khả năng nhận lại các mốc đã biết hơn là khả năng tổng quát hóa sang mốc mới. Đáng chú ý, ở D6T3-C và D8T4-C, sai số khi dùng điểm mốc YOLO còn *thấp hơn* khi dùng điểm mốc gán thủ công (2,70 → 1,08 m và 2,19 → 1,11 m); riêng D6T4-C, điểm gán thủ công cho kết quả tốt hơn (0,58 so với 1,01 m). Phân tích độ lệch cho thấy điểm mốc YOLO của chậu C3 luôn cao hơn điểm gán thủ công 7–10 px ở cả ba chuỗi (độ lệch theo phương dọc từ −6,9 đến −10,1 px), trong khi hai chậu C1, C2 chỉ lệch trong khoảng ±3,5 px. Điều này cho thấy điểm gán thủ công của C3 nhiều khả năng bị đặt thấp. Ở khoảng cách 74 m với góc nhìn xuống khoảng 10°, độ lệch này đủ gây ra 1–2 m sai số ngang. Kết quả cho thấy một bộ phát hiện có quy ước điểm mốc nhất quán có thể đạt độ chính xác tương đương hoặc tốt hơn việc đánh dấu thủ công, với điều kiện kích thước mốc trên ảnh tương tự dữ liệu huấn luyện (xem kết quả đợt 2 ở mục 4.6).

Cây trong bồn không thuộc lớp huấn luyện nhưng vẫn thường được phát hiện do bồn tròn màu trắng có hình dạng tương tự chậu. Hai hạn chế được ghi nhận. Thứ nhất, các bồn khác không có trên bản đồ gây ra bộ ba sai (12 % số khung giải được ở D6T4-B, sai số trung vị khoảng 30 m, sát biên của vùng tiên nghiệm). Thứ hai, ở D8T4-B, bồn B3 chỉ cách camera 26 m nên có kích thước ảnh lớn hơn nhiều so với tập huấn luyện và bị bỏ sót. Với cột đèn (C2T2-Đ), như dự kiến, bộ phát hiện không nhận ra cột nào vì đây là một lớp mốc chưa được huấn luyện; các phát hiện trong chuỗi này (trung bình 1,6 phát hiện mỗi khung) đều thuộc vật thể khác.

## 4.5 Phân tích sai số bằng Monte Carlo và độ nhạy tuyến tính

Để xác định nguồn gốc sai số thực địa, từng chuỗi được mô phỏng lại theo *đúng hình học* thực. Tâm chiếu được đặt tại điểm quan sát với độ cao đo; véc-tơ hướng lên và góc ψ lấy từ 20 khung phân bố đều của lời giải thực; tọa độ ảnh lý tưởng được sinh theo (1). Mỗi lần thử mô phỏng một lần thu dữ liệu và gồm năm nguồn nhiễu:

- nhiễu điểm ảnh N(0, σ~px~), độc lập giữa các khung;
- sai lệch hướng trọng lực: độ lệch cố định N(0, σ~tilt~) theo hai trục ngang, cộng nhiễu 0,1° theo từng khung;
- sai số tương đối cố định của tiêu cự N(0, σ~f~);
- sai số cố định của tọa độ bản đồ N(0, σ~map~) theo mỗi trục ngang của mỗi mốc;
- sai số độ cao N(0, σ~H~), chỉ áp dụng cho phương án H đã biết.

Chỉ số của mỗi lần thử là trung vị sai số ngang qua các khung, tương tự chỉ số thực địa; mỗi kịch bản gồm 300 lần thử.

::: {custom-style="IOPCaption"}
**Bảng 4.** Sai số ngang (m, trung vị qua 300 lần thử) khi chỉ xét một nguồn nhiễu: nhiễu điểm ảnh 2 px, sai lệch hướng trọng lực 0,5°, sai số tiêu cự 1 %, sai số bản đồ 1 m. Hai cột cuối là giao hội Snellius–Pothenot (S–P) và P3P với sai số bản đồ 1 m.
:::

| Chuỗi | 2 px | 0,5° | f 1 % | Bản đồ | S–P bản đồ | P3P bản đồ |
|---|---|---|---|---|---|---|
| C2T2-Đ | 0,30 | 0,42 | 0,38 | 4,51 | 4,98 | 5,17 |
| D6T3-C | 0,40 | 1,55 | 0,40 | 2,86 | 12,1 | 12,7 |
| D6T4-C | 0,32 | 1,17 | 0,46 | 2,31 | 10,6 | 11,8 |
| D6T4-B | 0,35 | 1,37 | 0,40 | 2,31 | 20,4 | 19,1 |
| D8T4-C | 0,52 | 1,86 | 0,41 | 3,44 | 13,1 | 13,3 |
| D8T4-B | 0,13 | 0,58 | 0,24 | 1,87 | 15,0 | 9,11 |

**Phân bổ sai số.** Bảng 4 cho thấy các nguồn sai số ngoài bản đồ đều nhỏ. Nhiễu điểm ảnh 2 px gây 0,13–0,52 m, sai số tiêu cự 1 % gây 0,24–0,46 m, còn sai lệch hướng trọng lực 0,5° gây 0,4–1,9 m; riêng theo phương góc chúc, mỗi độ sai lệch gây tới 3–5 m ở các điểm quan sát cao. Điều này lý giải vì sao hiệu chỉnh δ cỡ nửa độ có ảnh hưởng rõ rệt. Khi gộp các nguồn ngoài bản đồ ở mức thực tế (2 px; 0,3°; 0,5 %), sai số chỉ còn 0,42–1,12 m. Ngược lại, sai số bản đồ 1 m theo mỗi trục gây 1,9–4,5 m. Phương án H đã biết nhạy với sai số đo độ cao: sai lệch 1 m về H gây 1,2–4,3 m sai số ngang, trong khi bộ giải đề xuất ước lượng H nên không chịu ảnh hưởng của nguồn này.

![](figures/hinh4_monte_carlo.png){width=3.3in}

::: {custom-style="IOPCaption"}
**Hình 4.** Sai số ngang trung vị mô phỏng (đường liền: trung vị; dải: phân vị 10–90 % qua 300 lần thử) theo σ~map~ khi các nguồn khác ở mức thực tế. Đường đứt nét: kết quả thực địa với điểm mốc gán thủ công; chấm tròn: σ~map~ tương đương.
:::

**Đối chiếu kết quả thực địa với phân bố mô phỏng.** Hình 4 đặt kết quả thực địa vào phân bố mô phỏng. Nếu bản đồ không có sai số, kết quả thực địa của C2T2-Đ, D6T4-C và D8T4-C nằm ở phân vị 30–87 %, tức hoàn toàn giải thích được bằng các nguồn sai số khác; D6T3-C, D6T4-B và D8T4-B nằm ở phân vị 91–98 %. Sai số bản đồ tương đương là 0,55 m đối với D8T4-C, 0,67 m đối với D8T4-B, 0,80 m đối với D6T3-C, 0,96 m đối với D6T4-B và gần bằng 0 đối với C2T2-Đ và D6T4-C. Trên lưới σ~map~ từ 0 đến 4 m (bước 0,5 m), ước lượng hợp lý cực đại chung cho sáu chuỗi là σ~map~ ≈ 0,5 m. Như vậy, ở bốn chuỗi có sai số 1,4–2,7 m, nếu xấp xỉ phương sai bằng bình phương sai số trung vị, khoảng 74–91 % phương sai sai số xuất phát từ tọa độ tương đối giữa mốc và điểm quan sát chứ không từ phương pháp.

Hai quan sát độc lập củng cố kết luận này. Thứ nhất, tọa độ ba cột đèn được xác định cẩn thận và C2T2-Đ đạt 0,58 m, mặc dù đây là cấu hình nhạy nhất với sai số bản đồ (4,5 m sai số cho 1 m sai số bản đồ). Thứ hai, khi thay điểm mốc gán thủ công bằng điểm mốc YOLO nhất quán hơn, σ~map~ tương đương của ba chuỗi chậu cây chỉ còn 0–0,17 m (D6T3-C và D8T4-C giảm từ 0,80 và 0,55 m về 0). Điều này cho thấy một phần sai số tưởng như do bản đồ thực chất là sai số xác định điểm mốc trên ảnh.

::: {custom-style="IOPCaption"}
**Bảng 5.** Phân tích tuyến tính tại tư thế thực: độ lệch chuẩn sai số ngang trên 1 px nhiễu (σ/px, m) và số điều kiện κ của ma trận Jacobian, cho bộ giải đề xuất (ĐX, 4 ẩn), giao hội Snellius–Pothenot (S–P, 3 ẩn) và P3P (6 bậc tự do); r – khoảng cách từ camera tới mặt trụ nguy hiểm (m).
:::

| Chuỗi | σ/px ĐX | σ/px S–P | σ/px P3P | κ ĐX | κ P3P | r |
|---|---|---|---|---|---|---|
| C2T2-Đ | 0,22 | 0,24 | 0,24 | 681 | 758 | 31,4 |
| D6T3-C | 0,28 | 0,68 | 0,69 | 889 | 2285 | 20,2 |
| D6T4-C | 0,23 | 0,70 | 0,73 | 695 | 2376 | 20,2 |
| D6T4-B | 0,25 | 1,26 | 1,24 | 766 | 4315 | 16,5 |
| D8T4-C | 0,36 | 0,78 | 0,81 | 1133 | 2614 | 25,6 |
| D8T4-B | 0,09 | 0,58 | 0,45 | 283 | 2402 | 6,9 |

**Nguyên nhân P3P suy biến.** Theo Bảng 5, camera cách đường tròn ngoại tiếp ba mốc 6,9–31 m, nghĩa là *không* nằm trên mặt trụ nguy hiểm của Thompson [17]. Nguyên nhân nằm ở hình học hẹp: ba mốc chỉ trải trong 35–42° phương vị và đều có góc nhìn xuống 6–29°. Với sáu bậc tự do, các cột Jacobian tương ứng với hai góc nghiêng gần cộng tuyến với các cột tịnh tiến ngang và độ cao, làm số điều kiện tăng lên 2 285–4 315. Hệ quả là:

- Ở năm chuỗi tầm xa, P3P khuếch đại nhiễu điểm ảnh gấp 2,2–5,1 lần so với bộ giải đề xuất.
- Quan trọng hơn, P3P nhạy với sai số bản đồ gấp 4–8 lần: 1 m sai số bản đồ gây 9–19 m sai số vị trí, phù hợp với sai số 4,0–11,5 m của P3P trong Bảng 2.

Giao hội Snellius–Pothenot có mức khuếch đại nhiễu (0,24–1,26 m/px) và độ nhạy với sai số bản đồ (5,0–20,4 m cho 1 m) tương đương P3P, dù số ẩn ít hơn. Ngược lại, phương án này gần như không chịu ảnh hưởng của sai lệch hướng trọng lực (0,07–0,18 m cho 0,5°), vì phương vị ngang hầu như không đổi khi trục đứng nghiêng nhẹ. Điều này cho thấy chỉ loại bỏ hai góc nghiêng là chưa đủ: điều kiện số chỉ được cải thiện khi góc đứng, vốn mang thông tin về khoảng cách ngang tới mốc, được giữ lại trong bài toán. Khi hướng trọng lực được cố định từ IMU và góc đứng được giữ lại, sáu phương trình chỉ còn bốn ẩn; hai bậc dư cùng với góc đứng giúp hạn chế đáng kể ảnh hưởng của sai số tọa độ mốc.

## 4.6 Đợt thu lặp lại

Để đánh giá độ lặp lại, bốn cấu hình D6T3-C, D6T4-C, D6T4-B và D8T4-C được thu lại vào ngày 04/12/2026 (đợt 2) tại cùng điểm quan sát và cùng độ cao như đợt 1. Ở đợt này, video được quay bằng ứng dụng Open Camera với chống rung điện tử đã tắt, độ phân giải 1920 × 1080 và tốc độ khung cố định 30 khung/s; dữ liệu IMU vẫn được ghi bằng phyphox ở khoảng 397 Hz, và điện thoại được lắc mạnh có chủ đích nhiều lần ở đầu và cuối mỗi bản ghi để phục vụ đồng bộ. Điểm mốc gán thủ công được chuyển từ khung tham chiếu của đợt 1 sang một khung tham chiếu của đợt 2 bằng homography giữa hai khung (SIFT [24], MAGSAC++ [25]), sau đó được chiếu sang các khung còn lại như ở mục 4.1, cho 1292–1647 khung hợp lệ mỗi chuỗi. Như vậy, hai đợt dùng chung tọa độ bản đồ của mốc và điểm quan sát, cũng như chung quy ước điểm mốc thủ công; các yếu tố thay đổi giữa hai đợt là chế độ camera, tiêu cự, độ lệch thời gian, cách cầm điện thoại và vị trí đứng thực tế.

**Hiệu chuẩn đợt 2.** Chế độ quay mới có trường nhìn rộng hơn nên tiêu cự được hiệu chuẩn lại theo (5), cho 1374–1397 px trên bốn chuỗi với trung vị 1390,2 px. Phương pháp homography quay thuần túy [19] cho 1369–1389 px (trung vị 1377,0 px), chênh dưới 1 % so với (5), trong khi ở đợt 1 mức chênh là khoảng 5 %. Kết quả này phù hợp với giả thuyết sai lệch ở đợt 1 do chống rung điện tử, dù ứng dụng ghi hình và chế độ quay cũng thay đổi giữa hai đợt. Hệ số méo k~1~, k~2~ được dùng lại từ hiệu chuẩn bàn cờ của đợt 1, vì méo là hàm của tọa độ chuẩn hóa; độ lệch tâm ảnh được quy đổi theo tỉ lệ tiêu cự với giả thiết ảnh được cắt đối xứng, cho tâm ảnh (953,3; 556,9) px. Độ lệch thời gian theo (6) nằm trong khoảng −1,16 đến −0,28 s với hệ số tương quan 0,93–0,98, cao hơn đợt 1 (0,64–0,87). Khi ước lượng riêng trên từng đoạn ngăn cách bởi các lần lắc, độ lệch thời gian chênh nhau không quá 4 ms, tức độ lệch thời gian ổn định trong suốt bản ghi. Góc δ được giữ nguyên −0,56° từ đợt 1; hiệu chuẩn lại trên D6T3-C cho −0,49°, chỉ chênh 0,07° và làm sai số trung vị thay đổi không quá 0,14 m. Nhờ giữ nguyên δ, độ cao ước lượng của cả bốn chuỗi, kể cả D6T3-C, đều là phép kiểm tra độc lập.

::: {custom-style="IOPCaption"}
**Bảng 6.** Kết quả đợt 2 với điểm mốc gán thủ công (sai số ngang trung vị, m). ĐX – bộ giải đề xuất; ΔH – sai lệch độ cao ước lượng của ĐX so với độ cao đo (m); H biết, S–P, P3P – như Bảng 2; Đợt 1 – sai số của ĐX ở đợt 1 (Bảng 2); Dịch – khoảng cách giữa vị trí trung bình của ĐX ở hai đợt (m).
:::

| Chuỗi | ĐX | ΔH | H biết | S–P | P3P | Đợt 1 | Dịch |
|---|---|---|---|---|---|---|---|
| D6T3-C | **3,00** | −0,09 | 3,10 | 10,33 | 10,59 | 2,70 | 0,73 |
| D6T4-C | **1,38** | +0,05 | 1,41 | 6,02 | 6,38 | 0,58 | 1,01 |
| D6T4-B | **2,74** | −0,57 | 2,02 | 4,73 | 4,59 | 2,28 | 0,75 |
| D8T4-C | **1,90** | −0,15 | 2,03 | 6,88 | 7,13 | 2,22 | 1,65 |

**Độ chính xác.** Bảng 6 cho thấy bộ giải đề xuất đạt sai số trung vị 1,38–3,00 m (khoảng tin cậy 95 % theo bootstrap khối rộng 0,06–0,23 m; trung bình 1,38–2,93 m; phân vị 90 % 1,52–3,44 m), thấp hơn P3P và Snellius–Pothenot 1,7–4,6 lần. Khoảng tin cậy của hiệu trung vị có cặp giữa hai phương pháp này và bộ giải đề xuất không chứa 0 ở cả bốn chuỗi, và bộ giải đề xuất cho sai số nhỏ hơn ở 96–100 % số khung. Như vậy, ưu thế của bộ giải đề xuất được duy trì ở cả mười bản ghi của hai đợt. Sai lệch độ cao ước lượng nằm trong khoảng −0,57 đến +0,05 m; riêng D6T3-C, nay là phép kiểm tra độc lập, chỉ lệch −0,09 m. Độ cao trung bình của cùng một cấu hình ở hai đợt chênh nhau không quá 0,41 m. Các xu hướng của đợt 1 cũng lặp lại: Snellius–Pothenot gần trùng với P3P (chênh dưới 0,4 m); hiệu chỉnh δ giảm sai số ở ba chuỗi chậu cây (4,03 → 3,00 m; 1,89 → 1,38 m và 2,14 → 1,90 m) nhưng làm tăng sai số ở D6T4-B (2,38 → 2,74 m); việc biết trước H chỉ cải thiện rõ ở D6T4-B (2,74 → 2,02 m).

**Độ lặp lại.** Độ phân tán vị trí giữa các khung giảm ở ba chuỗi D6 (từ 0,59–0,84 m xuống 0,30–0,55 m) và giữ nguyên ở D8T4-C (1,11 m). Tuy nhiên, sai số so với bản đồ không giảm: sai số tăng 0,3–0,8 m ở ba chuỗi D6 và giảm 0,3 m ở D8T4-C. Vị trí trung bình của cùng một cấu hình ở hai đợt cách nhau 0,73–1,65 m, và thiên lệch về phía nam lặp lại ở cả bốn cấu hình (thành phần N trung bình từ −0,75 đến −2,88 m ở đợt 2, so với −0,43 đến −2,65 m ở đợt 1); ở ba chuỗi D6, thành phần này chỉ chênh 0,20–0,32 m giữa hai đợt. Do chế độ camera, tiêu cự, độ lệch thời gian và thời điểm thu đều khác nhau, thiên lệch lặp lại cho thấy đây chủ yếu là sai số cố định gắn với tọa độ bản đồ của mốc và điểm quan sát cùng quy ước điểm mốc thủ công dùng chung, phù hợp với phân tích ở mục 4.5. Ngoài ra, cả bốn chuỗi đều dịch về phía đông 0,69–0,95 m so với đợt 1. Độ dịch nhất quán này có thể đến từ tâm ảnh và hệ số méo chưa được hiệu chuẩn riêng cho chế độ quay mới, hoặc từ thay đổi nhỏ của vị trí đứng giữa hai đợt; dữ liệu hiện có chưa tách được hai nguyên nhân.

**Bộ phát hiện.** Với chuỗi xử lý YOLO (cùng cách đánh giá như mục 4.4), lớp chậu cây vẫn đạt độ phủ 0,98–1,00, giải được 94–99 % số khung và liên kết mốc đúng ở 99,6–100 % số khung giải được, nhưng độ chính xác giảm còn 0,87–0,90 và sai số trung vị tăng lên 2,08–2,71 m. Ở D6T3-C, điểm mốc YOLO vẫn cho sai số thấp hơn điểm gán thủ công (2,16 so với 3,01 m), phù hợp với nhận định ở mục 4.4 rằng điểm gán thủ công của C3 bị đặt thấp, vì điểm thủ công của đợt 2 được chuyển từ đợt 1. Ngược lại, ở D6T4-C và D8T4-C, điểm mốc YOLO kém hơn điểm gán thủ công (2,08 so với 1,38 m và 2,71 so với 1,90 m). Do tiêu cự nhỏ hơn khoảng 18 %, chậu cây trên ảnh cũng nhỏ hơn tương ứng so với đợt 1; độ lệch trung vị giữa điểm mốc YOLO và điểm thủ công tăng lên 6,5–9,0 px (đợt 1: 5,8–6,7 px), trong khi mỗi điểm ảnh lại ứng với một góc lớn hơn khoảng 22 %. Kết quả này cho thấy bộ phát hiện nhạy với kích thước ảnh của mốc và cần được huấn luyện trên dải tỉ lệ rộng hơn. Với cây trong bồn (D6T4-B), chuỗi YOLO chỉ giải được 44 % số khung.

## 4.7 Triển khai trên K210

Để kiểm chứng toàn bộ chuỗi xử lý trên phần cứng đích, thực nghiệm được tiến hành theo phương thức *phần cứng trong vòng lặp* (hardware-in-the-loop, HIL) trên bo mạch Sipeed Maix Bit (Kendryte K210: hai nhân RISC-V 64 bit, 8 MB SRAM, bộ tăng tốc KPU) với firmware MaixPy v0.6.2. Mô hình phát hiện được biên dịch bằng nncase thành tệp kmodel 106 kB và nạp vào bộ nhớ flash. Thực nghiệm này sử dụng dữ liệu đợt 1. Với mỗi chuỗi D6T3-C, D6T4-C và D8T4-C, máy tính trích 60 khung cách đều (mỗi 18 khung, tức khoảng 0,6 s), thu nhỏ về 224 × 224 RGB565 rồi truyền qua cổng nối tiếp USB. Các mẫu IMU thực (gia tốc kế và con quay, khoảng 400 Hz) ghi từ điện thoại được đọc từ một tệp trên flash (D6T4-C) hoặc được truyền kèm theo từng khung vào một bộ đệm RAM cấp phát sẵn (D6T3-C, D8T4-C); hai cách này cung cấp cùng một dữ liệu. Độ lệch con quay b, hướng trọng lực ban đầu của bộ lọc và tọa độ mốc được tính trước trên máy tính và nạp vào bo mạch. Mọi bước còn lại được thực thi trên bo mạch: chuyển ảnh sang bộ đệm KPU, suy luận INT8 trên KPU, giải mã hộp YOLO trên CPU, lọc bù trọng lực với các mẫu IMU thuộc khoảng thời gian giữa hai khung, liên kết mốc với vị trí tiên nghiệm và bộ giải LM bốn ẩn. Mã nguồn MicroPython của bộ lọc, bộ liên kết mốc và bộ giải trên bo mạch trùng với mã chạy trên máy tính làm đối chứng; điểm khác biệt duy nhất là bộ phát hiện (ONNX dấu phẩy động trên máy tính, kmodel INT8 trên bo mạch).

::: {custom-style="IOPCaption"}
**Bảng 7.** Kết quả trên K210 với 60 khung mỗi chuỗi. Giải – số khung giải được; K210, Máy tính – sai số ngang trung vị (m) của K210 và của đối chứng trên máy tính với cùng các khung; H – độ cao trung bình K210 / độ cao đo (m); Lệch – chênh lệch vị trí trung vị giữa K210 và máy tính (cm).
:::

| Chuỗi | Giải | K210 | Máy tính | H | Lệch |
|---|---|---|---|---|---|
| D6T3-C | 60/60 | 1,25 | 1,14 | 12,9/13,0 | 24 |
| D6T4-C | 60/60 | 1,08 | 0,99 | 17,7/17,5 | 27 |
| D8T4-C | 60/60 | 1,35 | 1,04 | 14,3/14,75 | 37 |

Bảng 7 cho thấy K210 giải được toàn bộ 180 khung với sai số trung vị 1,08–1,35 m, lớn hơn đối chứng trên máy tính 9–31 cm và giữ nguyên thứ tự D6T4-C < D6T3-C < D8T4-C như trong Bảng 3. Ở mọi khung, K210 và máy tính cho cùng một trạng thái (khởi tạo hoặc bám vết). Vị trí ước lượng của hai bên chênh nhau 24–37 cm (trung vị), tối đa 0,99 m; độ cao chênh tối đa 0,14 m. Do bộ lọc, bộ liên kết mốc và bộ giải dùng chung mã nguồn, và thử nghiệm trước đó cho thấy phép tính dấu phẩy động 32 bit trên bo mạch chỉ gây chênh lệch dưới 3 cm, phần chênh lệch này chủ yếu đến từ bộ phát hiện (kmodel INT8 so với ONNX dấu phẩy động). Ở tầm xa của các chuỗi này, mỗi điểm ảnh sai lệch của điểm mốc tương ứng 0,23–0,36 m sai số ngang (Bảng 5). Trong 180 khung có 15 lần khởi tạo (lần lượt 4, 3 và 8 lần ở D6T3-C, D6T4-C và D8T4-C), gồm 3 lần ở khung đầu tiên và 12 lần khởi tạo lại. Các lần khởi tạo lại xảy ra khi dự báo từ khung trước (cách 0,6 s) lệch ra ngoài cổng 90 px hoặc phần dư chiếu lại vượt ngưỡng; khi đó bộ liên kết duyệt lại mọi bộ ba và giải được ngay trong khung đó. Hình 5 so sánh kết quả của K210 với chuỗi YOLO trên máy tính và với điểm mốc gán thủ công.

![](figures/hinh5_chuoi_thoi_gian.png){width=3.3in}

::: {custom-style="IOPCaption"}
**Hình 5.** Sai số ngang theo thời gian ở ba chuỗi chậu cây: điểm mốc gán thủ công (đường liền), YOLO dấu phẩy động trên máy tính (chấm nhỏ) và toàn bộ chuỗi xử lý trên K210 (chấm tròn). Trục tung giới hạn ở 7,5 m; vài khung quanh giây thứ 2,5 của D6T3-C và D8T4-C có sai số vượt giới hạn này (tối đa 9,2 và 7,9 m).
:::

Hình 6 phân tích thời gian xử lý mỗi khung ở trạng thái bám vết. Phần mạng nơ-ron có chi phí thấp: chuẩn bị ảnh (chuyển ảnh sang bộ đệm KPU) mất 4,6 ms, suy luận trên KPU 5,3 ms và giải mã YOLO trên CPU 5,7–5,8 ms. Liên kết mốc và giải LM bốn ẩn mất 15–18 ms. Bước tốn thời gian nhất là lọc IMU (39–52 ms), do mỗi khung phải xử lý 200–270 mẫu tích lũy trong 0,6 s bằng mã MicroPython thông dịch. Tính theo từng mẫu, bộ lọc chỉ tốn 0,20 ms, tương đương khoảng 8 % thời gian CPU ở 400 Hz khi chạy liên tục. Như vậy, nếu bộ lọc chạy song song với luồng IMU, chuỗi xử lý ảnh chỉ còn khoảng 31–34 ms mỗi khung, tương ứng khoảng 30 khung/s chưa tính thời gian thu ảnh. Bước khởi tạo (duyệt mọi bộ ba) mất 1,2–1,4 s nhưng chỉ diễn ra ở khung đầu tiên và khi mất bám vết. Trong thực nghiệm này, thời gian thực tế của mỗi khung (13–14 s) chủ yếu là thời gian truyền ảnh qua cổng nối tiếp 115 200 baud của hệ thống kiểm thử và không thuộc chuỗi xử lý.

![](figures/hinh6_k210_thoi_gian.png){width=3.3in}

::: {custom-style="IOPCaption"}
**Hình 6.** Thời gian xử lý trung vị mỗi khung trên K210 ở trạng thái bám vết, phân theo từng bước xử lý.
:::

# 5. Thảo luận và hạn chế

**Chuẩn đối chứng.** Vị trí tham chiếu của điểm quan sát cũng được xác định trên Google Maps, nên sai số báo cáo bao gồm cả sai số xác định điểm quan sát. Điểm quan sát nằm trên cao nên chịu ảnh hưởng của độ nghiêng ảnh vệ tinh; với độ cao 13–17,5 m và góc chụp xiên 10–15°, chấm trực tiếp lên phần tòa nhà trên ảnh có thể gây lệch 2–5 m, vì vậy điểm quan sát được xác định theo chi tiết mặt đất (mục 4.1). Thiên lệch còn lại về phía nam, lặp lại ở cả hai đợt thu (mục 4.3 và 4.6), cho thấy sai số tọa độ tương đối giữa điểm quan sát và mốc vẫn là thành phần lớn nhất. Để tách biệt hoàn toàn, cần đo điểm quan sát và các mốc bằng GNSS RTK hoặc máy toàn đạc.

**Độ lặp lại.** Bốn trong sáu cấu hình (tòa nhà, tầng, loại mốc) được thu hai lần với chế độ camera khác nhau (mục 4.6); C2T2-Đ và D8T4-B mới được thu một lần. Vị trí trung bình giữa hai đợt chênh 0,73–1,65 m và thiên lệch về phía nam lặp lại, nhưng hai đợt dùng chung tọa độ bản đồ và chung quy ước điểm mốc thủ công, nên sai số bản đồ không độc lập giữa hai đợt. Các khoảng tin cậy ở mục 4.3 và 4.6 chỉ phản ánh biến thiên giữa các khung trong một bản ghi; để đánh giá đầy đủ độ lặp lại cần nhiều lần thu hơn, với tọa độ mốc và điểm quan sát được đo độc lập.

**Chuyển động.** Tại mọi điểm quan sát, camera chỉ quay tại chỗ, không tịnh tiến như UAV khi bay. Bộ giải xử lý từng khung độc lập (chỉ dùng khung trước để khởi tạo), nên không phụ thuộc vào giả thiết camera đứng yên. Tuy nhiên, khi bay, bộ lọc trọng lực sẽ chịu ảnh hưởng của gia tốc tịnh tiến; quy tắc đặt α~k~ = 0 khi độ lớn gia tốc lệch khỏi g giúp giảm ảnh hưởng này nhưng cần được kiểm chứng trên chuyến bay thực.

**Phạm vi bộ phát hiện.** Mạng hiện chỉ có một lớp "chậu cây"; cây trong bồn và cột đèn cần lớp riêng. Các chậu C1–C3 đã xuất hiện trong video huấn luyện, nên khả năng tổng quát hóa sang chậu cây hoặc địa điểm khác chưa được kiểm chứng; riêng việc thay đổi trường nhìn ở đợt 2 đã làm độ chính xác giảm còn 0,87–0,90 (mục 4.6). Liên kết mốc khi có nhiều vật thể tương tự không có trên bản đồ cần thêm ràng buộc hình học, chẳng hạn khoảng cách góc giữa các mốc. Ngoài ra, liên kết mốc hiện vẫn cần một vị trí tiên nghiệm thô (bán kính 30 m); trong thực nghiệm, tâm vùng tiên nghiệm trùng với điểm quan sát tham chiếu, và ảnh hưởng của sai lệch tiên nghiệm lên liên kết mốc chưa được đánh giá riêng. Dữ liệu ban đêm nằm ngoài phạm vi của bài báo.

**Phần cứng.** Thực nghiệm trên K210 được tiến hành theo phương thức HIL: ảnh và mẫu IMU lấy từ bản ghi của điện thoại rồi truyền vào bo mạch, chưa sử dụng camera và IMU gắn trực tiếp trên bo mạch. Độ lệch con quay hiện được ước lượng ngoại tuyến từ bản ghi; khi triển khai thực tế, giá trị này cần được ước lượng lúc thiết bị đứng yên trước khi bay hoặc ước lượng trực tuyến. Bộ lọc IMU viết bằng MicroPython chiếm khoảng 8 % thời gian CPU ở 400 Hz; việc chuyển sang mã C hoặc thực thi trên nhân thứ hai sẽ giảm đáng kể chi phí này.

**Hiệu chuẩn.** Góc lệch trục δ được hiệu chuẩn tại một điểm quan sát có độ cao đo. Bàn cờ hiển thị trên màn hình chỉ phủ khoảng 75 % vùng trung tâm ảnh, nên hệ số méo ở vùng rìa ảnh có thể còn sai số. Chế độ quay của đợt 2 chưa được hiệu chuẩn bàn cờ riêng: hệ số méo được dùng lại từ đợt 1 và tâm ảnh được quy đổi theo tỉ lệ tiêu cự, nên độ dịch về phía đông 0,69–0,95 m giữa hai đợt có thể một phần do giả thiết này.

# 6. Kết luận

Bài báo đã trình bày và đánh giá trên thực địa một phương pháp tự định vị tầm xa từ ba mốc bản đồ vệ tinh, sử dụng hướng trọng lực từ IMU để rút gọn bài toán về bốn ẩn. So với P3P và giao hội góc ngang Snellius–Pothenot, bộ giải đề xuất giảm sai số 2,7–13 lần ở năm cấu hình tầm xa, đạt sai số trung vị 0,58–2,70 m và ước lượng được độ cao với sai lệch dưới 0,6 m; so sánh này cho thấy việc giữ lại góc đứng của các mốc là yếu tố quyết định. Tiêu cự tự hiệu chuẩn không cần bản đồ khớp với kết quả hiệu chuẩn bàn cờ trong phạm vi 0,4 %. Bộ phát hiện Tiny-YOLO 106 kB đạt độ chính xác/độ phủ 0,99/1,00 trên các chậu cây của khu vực thử nghiệm, cho sai số định vị 1,0–1,1 m, nhưng nhạy với kích thước ảnh của mốc. Trong thử nghiệm phần cứng trong vòng lặp trên K210, toàn bộ chuỗi xử lý giải được mọi khung thử nghiệm với sai số trung vị 1,08–1,35 m, vị trí chỉ chênh 24–37 cm so với máy tính; phần xử lý ảnh mất khoảng 31–34 ms mỗi khung. Phân tích Monte Carlo chỉ ra rằng giới hạn hiện tại nằm ở độ chính xác tọa độ mốc và điểm quan sát trên bản đồ công cộng (σ ≈ 0,5–1 m) chứ không ở thuật toán. Đợt thu lặp lại với chống rung điện tử đã tắt củng cố nhận định này: ưu thế 1,7–4,6 lần so với P3P và Snellius–Pothenot được duy trì, tiêu cự tự hiệu chuẩn khớp với phương pháp homography trong phạm vi 1 % và độ phân tán giữa các khung giảm ở ba trong bốn chuỗi, trong khi sai số so với bản đồ không giảm và thiên lệch về phía nam lặp lại. Các hướng phát triển tiếp theo gồm đo tọa độ mốc và điểm quan sát bằng thiết bị trắc địa, thu dữ liệu lặp lại nhiều lần hơn tại mỗi điểm quan sát, hiệu chuẩn bàn cờ cho từng chế độ camera, huấn luyện bộ phát hiện trên dải kích thước mốc rộng hơn và tại các địa điểm khác, mở rộng các lớp mốc, bổ sung ràng buộc hình học cho liên kết mốc và thử nghiệm trên chuyến bay thực.

::: {custom-style="IOPH1"}
Tài liệu tham khảo
:::

::: {custom-style="IOPRefs"}
P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, 2nd ed. Boston, MA, USA: Artech House, 2013.

D. Scaramuzza and F. Fraundorfer, "Visual odometry [tutorial]," *IEEE Robotics & Automation Magazine*, vol. 18, no. 4, pp. 80–92, 2011.

C. Cadena *et al.*, "Past, present, and future of simultaneous localization and mapping: Toward the robust-perception age," *IEEE Transactions on Robotics*, vol. 32, no. 6, pp. 1309–1332, 2016.

A. Couturier and M. A. Akhloufi, "A review on absolute visual localization for UAV," *Robotics and Autonomous Systems*, vol. 135, p. 103666, 2021.

H. Goforth and S. Lucey, "GPS-denied UAV localization using pre-existing satellite imagery," in *Proc. IEEE Int. Conf. Robotics and Automation (ICRA)*, 2019, pp. 2974–2980.

X.-S. Gao, X.-R. Hou, J. Tang, and H.-F. Cheng, "Complete solution classification for the perspective-three-point problem," *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 25, no. 8, pp. 930–943, 2003.

L. Kneip, D. Scaramuzza, and R. Siegwart, "A novel parametrization of the perspective-three-point problem for a direct computation of absolute camera position and orientation," in *Proc. IEEE Conf. Computer Vision and Pattern Recognition (CVPR)*, 2011, pp. 2969–2976.

T. Ke and S. I. Roumeliotis, "An efficient algebraic solution to the perspective-three-point problem," in *Proc. IEEE Conf. Computer Vision and Pattern Recognition (CVPR)*, 2017, pp. 7225–7233.

Z. Kukelova, M. Bujnak, and T. Pajdla, "Closed-form solutions to minimal absolute pose problems with known vertical direction," in *Proc. Asian Conf. Computer Vision (ACCV)*, 2010, pp. 216–229.

R. Mahony, T. Hamel, and J.-M. Pflimlin, "Nonlinear complementary filters on the special orthogonal group," *IEEE Transactions on Automatic Control*, vol. 53, no. 5, pp. 1203–1218, 2008.

Z. Zhang, "A flexible new technique for camera calibration," *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 22, no. 11, pp. 1330–1334, 2000.

J. Redmon and A. Farhadi, "YOLO9000: Better, faster, stronger," in *Proc. IEEE Conf. Computer Vision and Pattern Recognition (CVPR)*, 2017, pp. 7263–7271.

B. Jacob *et al.*, "Quantization and training of neural networks for efficient integer-arithmetic-only inference," in *Proc. IEEE Conf. Computer Vision and Pattern Recognition (CVPR)*, 2018, pp. 2704–2713.

Kendryte, "nncase: Open deep learning compiler stack for Kendryte AI accelerators," GitHub. [Online]. Available: https://github.com/kendryte/nncase

Sipeed, "MaixPy-v1: MicroPython for K210 RISC-V," GitHub. [Online]. Available: https://github.com/sipeed/MaixPy-v1

V. Lepetit, F. Moreno-Noguer, and P. Fua, "EPnP: An accurate O(n) solution to the PnP problem," *International Journal of Computer Vision*, vol. 81, no. 2, pp. 155–166, 2009.

E. H. Thompson, "Space resection: Failure cases," *The Photogrammetric Record*, vol. 5, no. 27, pp. 201–207, 1966.

V. Pierlot and M. Van Droogenbroeck, "A new three object triangulation algorithm for mobile robot positioning," *IEEE Transactions on Robotics*, vol. 30, no. 3, pp. 566–577, 2014.

R. I. Hartley, "Self-calibration of stationary cameras," *International Journal of Computer Vision*, vol. 22, no. 1, pp. 5–23, 1997.

P. Furgale, J. Rehder, and R. Siegwart, "Unified temporal and spatial calibration for multi-sensor systems," in *Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems (IROS)*, 2013, pp. 1280–1286.

J. J. Moré, "The Levenberg–Marquardt algorithm: Implementation and theory," in *Numerical Analysis*, Lecture Notes in Mathematics, vol. 630. Berlin, Germany: Springer, 1978, pp. 105–116.

I. Loshchilov and F. Hutter, "Decoupled weight decay regularization," in *Proc. Int. Conf. Learning Representations (ICLR)*, 2019.

S. Staacks, S. Hütz, H. Heinke, and C. Stampfer, "Advanced tools for smartphone-based experiments: phyphox," *Physics Education*, vol. 53, no. 4, p. 045009, 2018.

D. G. Lowe, "Distinctive image features from scale-invariant keypoints," *International Journal of Computer Vision*, vol. 60, no. 2, pp. 91–110, 2004.

D. Barath, J. Noskova, M. Ivashechkin, and J. Matas, "MAGSAC++, a fast, reliable and accurate robust estimator," in *Proc. IEEE/CVF Conf. Computer Vision and Pattern Recognition (CVPR)*, 2020, pp. 1304–1312.
:::

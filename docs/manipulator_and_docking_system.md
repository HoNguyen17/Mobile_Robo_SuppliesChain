# SỔ TAY KỸ THUẬT: HỆ THỐNG TAY MÁY, KỆ NÂNG & GIAO THỨC CẬP CẢNG CHÍNH XÁC (MOBILE MANIPULATOR & PRECISION DOCKING SYSTEM)

> **Mục đích tài liệu:** Lưu trữ chi tiết toàn bộ nguyên lý động học tay máy, kết cấu kệ nâng, hệ toạ độ chuyển đổi giữa Unity 3D và ROS 1 Noetic, bảng toạ độ 12 kệ hàng, và giao thức tiếp cận 2 giai đoạn (Two-Phase Docking). Giúp kỹ sư và lập trình viên dễ dàng tra cứu, kiểm tra và hiệu chỉnh nhanh chóng mà không gặp phải các lỗi vật lý hay lệch điểm điều hướng.

---

## 1. Kết Cấu Cơ Khí & Động Học Tay Máy (Kinematics & Visual Linkages)

### 1.1. Nguyên nhân lỗi "Cánh tay lơ lửng, hở điểm nối" trước đây
1. Trong Unity, mesh nguyên thuỷ (`PrimitiveType.Cube`) có tâm hình học nằm tại toạ độ gốc $(0, 0, 0)$, nghĩa là một khối hộp có chiều dài $L$ sẽ mở rộng từ $-L/2$ đến $+L/2$.
2. Khi gắn khớp con (`Child Joint`) tại toạ độ $(0, L, 0)$ của khớp cha, nếu mesh thanh nối không được dịch chuyển một khoảng `localOffset = (0, L/2, 0)` thì thanh nối chỉ che từ $-L/2$ đến $+L/2$, để lại một khoảng trống $L/2$ ($20\text{ cm}$ robot = $80\text{ cm}$ trong Unity) hoàn toàn rỗng giữa thanh nối và khớp tiếp theo.
3. Điều này khiến thanh khuỷu màu cam (`Arm_Joint3_Elbow`) và cụm ngàm kẹp (`Gripper Claws`) trông như bị đứt rời và trôi nổi lơ lửng trong không trung.

### 1.2. Giải pháp kết cấu liền mạch chuẩn công nghiệp (Zero-Gap Industrial Design)
- **Cột nâng thẳng đứng (Vertical Lift Mast):** Gồm 2 cột ray thép chữ I dày $0.05\text{ m}$, cao $1.10\text{ m}$, cách nhau $0.26\text{ m}$, gắn cố định trên đế xe tại toạ độ $(0, 0.08, -0.16)$.
- **Bàn trượt con lăn (Elevator Carriage):** Khối trượt chữ U có 2 ống lót dẫn hướng (`Sliding Guide Sleeves`) bao bọc trọn vẹn 2 cột nâng ở toạ độ $X = \pm 0.13\text{ m}$, giúp bàn trượt bám khít và nâng hạ mượt mà từ tầng thấp nhất $0.05\text{ m}$ đến tầng cao nhất $1.05\text{ m}$.
- **Vòng bi khớp xoay (Rotary Bearing Housings):** Tại mỗi khớp xoay (`Shoulder`, `Elbow`, `Wrist`), một cylinder bạc đạn trục quay định hướng dọc trục pitch ($X$-axis, góc xoay `Euler(0, 0, 90)`) được chèn vào tâm trục $(0, 0, 0)$ để che chắn và tạo liên kết vật lý cơ khí liên tục.
- **Thanh dầm chịu lực (Structural Link Beams):**
  - **Khớp 2 (Vai - Shoulder):** Chiều dài $L_1 = 0.40\text{ m}$. Hộp kim loại nhôm bạc dày $0.08\text{ m}$, đặt `localOffset = (0, 0.20, 0)` mở rộng liền từ $Y=0$ lên đến $Y=0.40\text{ m}$.
  - **Khớp 3 (Khuỷu - Elbow):** Chiều dài $L_2 = 0.36\text{ m}$. Hộp thép cam công nghiệp dày $0.07\text{ m}$, đặt `localOffset = (0, 0.18, 0)` mở rộng liền từ $Y=0$ lên đến $Y=0.36\text{ m}$.
  - **Khớp 4 (Cổ tay - Wrist):** Cụm đế kẹp màu xám than mở rộng về phía trước $+Z$.
- **Ngàm kẹp song song (Parallel Claws):** Gồm 2 càng kẹp thép kèm má ma sát cao su nitrile đen (`PhysicMaterial` static friction: $0.95$, dynamic friction: $0.90$). Khoảng mở ngàm khi bung rộng là $0.42\text{ m}$ (dễ dàng bao quát thùng hàng $0.30\text{ m}$), khi kẹp chặt là $0.285\text{ m}$ ép chặt vào hai bên hông thùng hàng.

---

## 2. Hệ Toạ Độ & Ma Trận Quy Đổi (Coordinate Frames & Conversions)

Robot TurtleBot3 Waffle Pi trong Unity được phóng đại theo tỉ lệ **Scale 4.0** so với thế giới thực để tối ưu tương tác vật lý PhysX (ADR-010).

$$\text{Tỉ lệ: } 1.0\text{ m trong ROS (Robot Metres)} = 4.0\text{ m trong Unity (World Space)}$$

### Ma trận chuyển trục:
- **Unity (Left-Handed):** $+X$ sang Phải, $+Y$ lên Trời, $+Z$ Tiến về phía trước; Yaw quay theo chiều kim đồng hồ.
- **ROS REP-103 (Right-Handed):** $+X$ Tiến về phía trước, $+Y$ sang Trái, $+Z$ lên Trời; Yaw quay ngược chiều kim đồng hồ.

### Công thức quy đổi toán học chuẩn:
$$\begin{cases}
X_{\text{ROS}} = \dfrac{Z_{\text{Unity}}}{4.0} \\
Y_{\text{ROS}} = -\dfrac{X_{\text{Unity}}}{4.0}
\end{cases}
\iff
\begin{cases}
Z_{\text{Unity}} = 4.0 \times X_{\text{ROS}} \\
X_{\text{Unity}} = -4.0 \times Y_{\text{ROS}}
\end{cases}$$

$$\text{Yaw}_{\text{ROS}} = -(\text{Yaw}_{\text{Unity}}) \times \dfrac{\pi}{180}$$

---

## 3. Bảng Tra Cứu Toàn Bộ 12 Kệ & Toạ Độ Điểm Lấy / Điểm Đỗ (Rack Catalog)

Kho hàng gồm 3 dãy kệ (mỗi dãy gồm 4 kệ đôi):
- **Dãy 1 (Hàng trên):** R01, R02, R11, R12 (Tâm kệ Unity $X = -12.50\text{ m} \to$ ROS $Y = +3.13\text{ m}$).
- **Dãy 2 (Hàng giữa):** R05, R06, R07, R08 (Tâm kệ Unity $X = 0.00\text{ m} \to$ ROS $Y = 0.00\text{ m}$).
- **Dãy 3 (Hàng dưới):** R09, R10, R04, R03 (Tâm kệ Unity $X = +12.50\text{ m} \to$ ROS $Y = -3.13\text{ m}$).

### Bảng toạ độ chuẩn:
| ID | Mã Thùng | Tên Hàng Hoá | Kệ | Vị Trí Thùng ROS $(X, Y)$ | Vị Trí Thùng Unity $(X, Y, Z)$ | Điểm Đỗ Xe ROS $(X, Y, \theta)$ | Điểm Đỗ Xe Unity $(X, Z)$ |
|:---:|:---:|:---|:---:|:---:|:---:|:---:|:---:|
| **1** | B-0001 | Vi Mạch Điều Khiển | **R01** | $(3.75, 2.98)$ | $(-11.90, 1.20, 15.00)$ | $(3.75, 2.08, +1.57)$ | $(-8.32, 15.00)$ |
| **2** | B-0002 | Kính Cảm Ứng Quang Học | **R02** | $(1.25, 2.98)$ | $(-11.90, 1.20, 5.00)$ | $(1.25, 2.08, +1.57)$ | $(-8.32, 5.00)$ |
| **11** | B-0011 | Cụm Kính Stereo Camera | **R11** | $(-1.25, 2.98)$ | $(-11.90, 1.20, -5.00)$ | $(-1.25, 2.08, +1.57)$ | $(-8.32, -5.00)$ |
| **12** | B-0012 | Biến Áp Công Nghiệp | **R12** | $(-3.75, 2.98)$ | $(-11.90, 1.20, -15.00)$ | $(-3.75, 2.08, +1.57)$ | $(-8.32, -15.00)$ |
| **5** | B-0005 | Hóa Chất Chống Ẩm | **R05** | $(3.75, -0.15)$ | $(0.60, 1.20, 15.00)$ | $(3.75, -1.05, +1.57)$ | $(4.20, 15.00)$ |
| **6** | B-0006 | Cảm Biến LiDAR 2D | **R06** | $(1.25, -0.15)$ | $(0.60, 1.20, 5.00)$ | $(1.25, -1.05, +1.57)$ | $(4.20, 5.00)$ |
| **7** | B-0007 | Vi Xử Lý Jetson Xavier | **R07** | $(-1.25, -0.15)$ | $(0.60, 1.20, -5.00)$ | $(-1.25, -1.05, +1.57)$ | $(4.20, -5.00)$ |
| **8** | B-0008 | Bộ Hiệu Chuẩn Laser | **R08** | $(-3.75, -0.15)$ | $(0.60, 1.20, -15.00)$ | $(-3.75, -1.05, +1.57)$ | $(4.20, -15.00)$ |
| **9** | B-0009 | Khớp Robot 4-DOF | **R09** | $(3.75, -2.98)$ | $(11.90, 1.20, 15.00)$ | $(3.75, -2.08, -1.57)$ | $(8.32, 15.00)$ |
| **10** | B-0010 | Cuộn Cáp Robot Chịu Uốn | **R10** | $(1.25, -2.98)$ | $(11.90, 1.20, 5.00)$ | $(1.25, -2.08, -1.57)$ | $(8.32, 5.00)$ |
| **4** | B-0004 | Cụm Bánh Răng Cơ Khí | **R04** | $(-1.25, -2.98)$ | $(11.90, 1.20, -5.00)$ | $(-1.25, -2.08, -1.57)$ | $(8.32, -5.00)$ |
| **3** | B-0003 | Khối Pin Lithium LiFePO4 | **R03** | $(-3.75, -2.98)$ | $(11.90, 1.20, -15.00)$ | $(-3.75, -2.08, -1.57)$ | $(8.32, -15.00)$ |

> **Điểm Trả Hàng (HomePoint):** ROS $(6.32, 5.87, 0.0) \iff$ Unity $(-23.48, 0.40, 25.28)$.

---

## 4. Giải Thích Nguyên Nhân Xe Chạy Tới Điểm Cố Định & Cách Sửa Triệt Để

### 4.1. Hiện tượng lỗi
Người dùng chọn `B-0002` ở góc trên bản đồ, trên màn hình có hiện điểm cờ `LẤY: B-0002 (R02)`, nhưng robot lại không chạy đến kệ R02 mà rẽ xuống hàng dưới và dừng lại ở một toạ độ cố định $(1.55, 1.86)$.

### 4.2. Nguyên nhân kỹ thuật
1. **Lạm phát va chạm đè lên điểm đỗ:**
   - Kệ R02 có tâm $Y = 3.13$, chiều sâu $0.8\text{ m}$, mép kệ ở $Y = 2.73$.
   - Bán kính an toàn (`inflation_radius`) của thuật toán A* là $0.35\text{ m} - 0.40\text{ m}$, do đó toàn bộ vùng từ $Y = 2.73$ đến $Y = 2.33$ bị đánh dấu là **Vật cản (Obstacle)**.
   - Toạ độ đỗ cũ được khai báo là $Y = 2.56$. Vì $2.56 > 2.33$, điểm này rơi hoàn toàn vào vùng cấm của kệ R02!
   - Thuật toán `grid_planner.py` khi nhận thấy điểm đích nằm trong vùng cấm sẽ tự động gọi hàm `nearest_free()` để "snap" điểm đích về ô trống gần nhất có thể tiếp cận được.
2. **LiDAR tự nhân đôi vật cản tĩnh (Double-Inflation):**
   - Tia quét của cảm biến LDS-01 bắn trúng mặt kệ sách $Y = 2.73$. Hàm `on_scan` trong `astar_planner.py` lại nhét các điểm này vào danh sách `obstacle_cells` động, sau đó lại lạm phát thêm $0.40\text{ m}$ nữa, đẩy mép vật cản ra tận $Y = 1.90$!
   - Hậu quả: Thuật toán A* bị dồn ép và snap điểm đỗ xuống tận $Y = 1.86$ ở giữa hành lang.
3. **Kịch bản FSM bị gán cứng Task 1 (R03):**
   - Nút chạy kịch bản ROS trước đây chỉ gửi chuỗi `"S-00"`, khiến `mission_node.py` luôn tải task mặc định trong database là thùng hàng số 3 (Kệ R03), bỏ qua lựa chọn của người dùng trên web.

### 4.3. Cách sửa triệt để đã triển khai
1. **Dời điểm đỗ ra khoảng an toàn thông thoáng:**
   - Dãy 1 đổi thành $Y = 2.08$ (cách mép kệ $0.65\text{ m}$, hoàn toàn nằm ngoài bán kính lạm phát).
   - Dãy 2 đổi thành $Y = -1.05$.
   - Dãy 3 đổi thành $Y = -2.08$.
2. **Khử trùng lặp tia quét LiDAR:**
   - Trong `astar_planner.py`, bổ sung kiểm tra: nếu tia laser bắn trúng ô đã là vật cản tĩnh trong `/map` (`grid.data != 0`), lập tức bỏ qua. Nhờ vậy mép kệ không bao giờ bị phình to vào lối đi.
3. **Hỗ trợ payload JSON động cho `/mission/start`:**
   - Khi người dùng chọn bất kỳ thùng hàng nào (ví dụ B-0002) và bấm chạy, Dashboard sẽ gửi gói tin JSON gồm `{ item_id: 2, dock_x: 1.25, dock_y: 2.08, theta: 1.57 }`. Node `mission_node.py` nhận gói tin và tạo ngay Task chính xác cho thùng hàng đó.

---

## 5. Giao Thức Tiếp Cận 2 Giai Đoạn (Two-Phase Precision Docking Protocol)

Để đảm bảo robot di chuyển an toàn trên bản đồ lớn mà vẫn gắp được hàng chính xác đến từng centimet mà không bị va quệt, hệ thống sử dụng quy trình 2 giai đoạn:

```mermaid
flowchart TD
    A["Giai Đoạn 1: Global A* Navigation"] -->|"Xe đỗ tại Aisle Standoff (cách kệ 0.65m)"| B["Giai Đoạn 2: Precision Inching"]
    B --> C["1. Quay thẳng góc vuông mặt kệ (Quaternion.LookRotation)"]
    C --> D["2. Tiến nhẹ nhàng vào kệ đến cự ly 1.70m Unity (0.425m robot)"]
    D --> E["3. Nâng Mast Carriage khớp tầng hàng"]
    E --> F["4. Mở ngàm 0.42m -> Vươn tay ôm trọn thùng hàng"]
    F --> G["5. Kẹp ngàm 0.285m -> Tạo FixedJoint chính xác tại điểm chạm"]
    G --> H["6. Nhấc bổng +0.12m giải phóng khỏi mặt pallet"]
    H --> I["7. Thu tay về khay hàng trên lưng xe"]
    I --> J["8. Lùi xe mượt mà trở lại điểm đỗ trên lối đi"]
    J --> K["Hoàn thành: Tiếp tục lộ trình A* chở về trạm trả"]
```

### Tại sao giao thức này ngăn chặn hoàn toàn hiện tượng văng hộp?
- Trước đây, do xe dừng ở giữa lối đi cách kệ $4.6\text{ m}$ trong Unity, khi lệnh gắp được kích hoạt, một `FixedJoint` bị tạo nối xuyên qua $4.6\text{ m}$ không khí. Lực đòn bẩy vô cực của PhysX làm thùng hàng bị giật tung khỏi kệ và văng ra sàn.
- Với giao thức mới, robot nhích tới cách thùng chỉ $1.70\text{ m}$ (khoảng cách vừa vặn ngón tay kẹp chạm mặt bên thùng hàng). Khớp `FixedJoint` được thiết lập với `autoConfigureConnectedAnchor = false` và toạ độ neo chính xác tại điểm tiếp xúc, bảo đảm thùng hàng được nhấc êm ái, vững chắc $100\%$.

---

## 6. Sổ Tay Phím Tắt & Lệnh Kiểm Tra Cho Kỹ Sư

### 6.1. Phím tắt tương tác tức thì trong Unity Game View:
- **`G` hoặc `P`:** Kích hoạt chu trình gắp thùng hàng tự động (Inching $\to$ Gắp $\to$ Đặt lên khay $\to$ Lùi xe).
- **`D`:** Kích hoạt chu trình dỡ hàng xuống trạm/pallet (Vươn tay $\to$ Mở ngàm nhả trọng lực PhysX $\to$ Thu tay).
- **`S`:** Gập gọn cánh tay vào tư thế di chuyển an toàn (`Stowed`).
- **`O`:** Thả/Xóa hộp chướng ngại vật ngẫu nhiên trên đường đi của xe để kiểm tra tính năng tránh vật cản của A*.

### 6.2. Kiểm tra trạng thái hệ thống qua Terminal WSL:
```bash
# Kiểm tra toạ độ vị trí thực tế của xe:
rostopic echo /robot/pose -n 1

# Kiểm tra đường dẫn A* đang lập:
rostopic echo /planned_path -n 1

# Kiểm tra trạng thái phản hồi cánh tay:
rostopic echo /sim/arm_state -n 1

# Kiểm tra phản hồi chấp thuận từ Unity:
rostopic echo /sim/ack -n 1
```

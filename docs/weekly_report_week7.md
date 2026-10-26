# BÁO CÁO TIẾN ĐỘ TUẦN 7 / WEEKLY PROGRESS REPORT - WEEK 7
**Học phần / Course**: Project  
**Giảng viên hướng dẫn / Instructor**: Dr.-Ing. Quang Huan Dong  
**Đề tài / Use case**: UC6 --- Mobile robot warehouse retrieval & delivery (obstacle-avoidance theme)  
**Nhóm / Team**: 6  
**Thành viên / Members**:  
- Nguyễn Hồ Nguyên  
- Vương Gia Kiệt  
- Trương Thiện Nhân  
- Ngô Anh Hiếu  
**Tuần báo cáo / Reporting Week**: Week 7 (13.10.2026 -- 19.10.2026)  
**Ngày báo cáo / Date**: October 19, 2026  

---

## 1. TỔNG QUAN VÀ TÓM TẮT TIẾN ĐỘ (EXECUTIVE SUMMARY)

Trong Tuần 7, nhóm đã hoàn thành toàn diện **Cột mốc M3 (Milestone M3)**, chuyển đổi hệ thống từ mô phỏng điều hướng di động đơn lẻ sang **một hệ sinh thái vận hành kho hàng khép kín, tích hợp đa tầng (End-to-End Multi-Tier Integrated Logistics System)**. Trọng tâm của tuần bao gồm:

1. **Hiện thực hóa cánh tay gắp vật lý và trục nâng đứng (Physical OpenMANIPULATOR-X & Prismatic Lift Mast)**: Thiết kế và lắp ráp thủ tục trong Unity 3D cánh tay 4 bậc tự do kết hợp tháp nâng thẳng đứng ($0.05\text{ m} \to 1.05\text{ m}$), bàn kẹp gắp cơ khí 2 ngón và khay chở hàng chuyên dụng phía trước xe. Giải quyết triệt để xung lực va chạm PhysX gây lật robot khi mang vác vật nặng.
2. **Chuẩn hóa danh mục 12 thùng hàng trên 12 kệ (`R01`--`R12`)**: Phân loại theo 3 nhóm vật liệu (*Standard*, *Fragile*, *Hazardous*). Hiệu chuẩn lại toàn bộ tọa độ tiếp cận hành lang trong hệ quy chiếu ROS `map` ($[-5.5\text{ m}, +5.5\text{ m}]$), chấm dứt hoàn toàn hiện tượng $A^*$ planner hủy chuyến vì điểm đón nằm ngoài biên bản đồ.
3. **Phát triển Web Dashboard điều hành thời gian thực (Next.js 14 + TailwindCSS + HTML5 Canvas)**: Kết nối 2 chiều qua ROSBridge WebSocket (:9090), hiển thị bản đồ 2D trực quan 12 kệ hàng, giám sát tần số phát sóng topic (`Hz`), điều khiển tay robot thủ công và phát lệnh kịch bản tự động `S-00` -- `S-05`.
4. **Khởi động đồng bộ 1 lệnh (`bringup.launch`)**: Hợp nhất Unity TCP Endpoint (:10000), ROSBridge Server (:9090), $A^*$ Navigation Stack và FSM Mission Orchestrator vào một launch file duy nhất.
5. **Kiểm thử tự động thực nghiệm 100% (Empirical Automated Testing)**: Toàn bộ 151 bài test (133 test `turtlebot_control`, 12 test `warehouse_mission`, 2 test `warehouse_eval`, 4 test giao thức `dashboard`) đều vượt qua thành công (**151/151 PASS**, tỷ lệ 100%).

```mermaid
flowchart LR
    subgraph WEB_TIER["Web Dashboard (Next.js 14 / Port 3000)"]
        UI["Kho Thùng Hàng (B-0001..B-0012)"]
        ARM_UI["Điều Khiển Tay Gắp & Mast"]
        MAP_UI["Bản Đồ 2D Canvas & Tần Số Hz"]
        WS_CLIENT["ROSBridge WebSocket Client (:9090)"]
    end

    subgraph ROS_TIER["ROS 1 Noetic Stack (WSL2 Ubuntu 20.04)"]
        WS_SERVER["rosbridge_websocket (:9090)"]
        TCP_EP["ros_tcp_endpoint (:10000)"]
        FSM["warehouse_mission (Task FSM)"]
        NAV["turtlebot_control (A* Planner & Pure Pursuit)"]
    end

    subgraph UNITY_TIER["Unity 3D Simulation (URP Engine)"]
        ROBOT["TurtleBot3 Waffle Pi (Scale 4)"]
        MAST["Tháp Nâng Prismatic (0.05m - 1.05m)"]
        ARM["OpenMANIPULATOR-X (4-DOF + Gripper)"]
        CARGO["12 Thùng Hàng Kệ R01 - R12"]
        SENSORS["LiDAR 2D (LDS-01) + Odometry"]
    end

    UI -->|"/nav/goal"| WS_CLIENT
    ARM_UI -->|"/sim/arm_cmd"| WS_CLIENT
    WS_CLIENT <-->|WebSocket JSON| WS_SERVER
    WS_SERVER <--> FSM
    WS_SERVER <--> NAV
    FSM <--> TCP_EP
    NAV <--> TCP_EP
    TCP_EP <-->|TCP Packets| ROBOT
    ROBOT --- MAST
    MAST --- ARM
    ROBOT --- SENSORS
    ARM -->|Gắp / Nhả| CARGO
```

---

## 2. NỘI DUNG CÔNG VIỆC HOÀN THÀNH (WORK COMPLETED)

### 2.1. Cánh Tay Robot 4-DOF & Tháp Nâng Thẳng Đứng (`MobileManipulator.cs`)
Nhằm thay thế cơ chế đón hàng tượng trưng ở các tuần trước, nhóm đã xây dựng hệ thống cánh tay thao tác di động vật lý hoàn chỉnh gắn trực tiếp trên khung gầm TurtleBot3 Waffle Pi:
- **Tháp nâng thẳng đứng (Prismatic Lift Mast)**: Gồm hai thanh ray dẫn hướng thẳng đứng bằng thép, tấm trượt điều khiển cao độ bằng động cơ bước cho phép đưa đế cánh tay di chuyển từ độ cao $Y = 0.05\text{ m}$ lên đến $1.05\text{ m}$ (tương đương $0.20\text{ m} \to 4.20\text{ m}$ trong không gian Unity), tiếp cận hoàn hảo 4 tầng kệ ($L0, L1, L2, L3$).
- **Cánh tay 4 bậc tự do (OpenMANIPULATOR-X Kinematics)**:
  - Khớp 1: Xoay đế Yaw ($\pm 180^\circ$).
  - Khớp 2: Vai Pitch (Shoulder, $-60^\circ \to +90^\circ$).
  - Khớp 3: Khuỷu Pitch (Elbow, $-80^\circ \to +70^\circ$).
  - Khớp 4: Cổ tay Pitch (Wrist, $-90^\circ \to +90^\circ$).
- **Bàn kẹp gắp cơ khí 2 ngón (Parallel Mechanical Gripper)**: Hai má kẹp trượt đối xứng với cữ mở từ $0.16\text{ m}$ (trạng thái kẹp chặt mép thùng hàng) đến $0.35\text{ m}$ (trạng thái mở rộng nhả thùng).
- **Khay đỡ thùng hàng an toàn (Cargo Tray Bed)**: Khay kim loại bố trí sau đế tay gắp kèm thanh chắn 3 phía, đảm bảo thùng hàng nằm vững chắc trọng tâm xe trong suốt hành trình di chuyển tốc độ cao ($0.45\text{ m/s}$).
- **Quy trình hoạt động tuần tự (Autonomous Pick & Place FSM Coroutines)**:
  - `PickFromShelfRoutine`: Nâng tháp lên tầng kệ $\to$ Vươn tay gắp ra phía trước $\to$ Khép má kẹp $\to$ Nhấc thùng rời kệ $\to$ Thu tay về và đặt vào khay đỡ $\to$ Khóa an toàn $\to$ Xuất JSON xác nhận trên `/sim/ack`.
  - `DropOntoPalletRoutine`: Nhấc thùng khỏi khay $\to$ Vươn tay sang pallet hạ hàng $\to$ Mở má kẹp giải phóng thùng $\to$ Thu tay về tư thế gấp gọn (`Stowed`) $\to$ Xuất JSON xác nhận trên `/sim/ack`.

### 2.2. Danh Mục 12 Thùng Hàng & Hiệu Chuẩn Tọa Độ Không Gian (`ItemCarrier.cs`)
Hệ thống kho hàng được mở rộng lên 12 vị trí kệ tiêu chuẩn `R01` đến `R12`, tương ứng với 12 kiện hàng thực tế:
- **Phân loại vật tư**:
  - *Standard (Vàng/Cam)*: Hàng cơ khí, bo mạch, phụ tùng chịu va chạm thông thường. Tốc độ di chuyển $0.45\text{ m/s}$, bán kính phình an toàn costmap $0.30\text{ m}$.
  - *Fragile (Xanh ngọc Cyan)*: Cảm biến LiDAR, ống kính stereo quang học, linh kiện dễ vỡ. Tốc độ giới hạn $0.25\text{ m/s}$, gia tốc giảm 50%, phình an toàn $0.40\text{ m}$.
  - *Hazardous (Đỏ cảnh báo)*: Khối pin Lithium, hóa chất công nghiệp. Tốc độ giới hạn $0.20\text{ m/s}$, khoảng cách an toàn phình $0.45\text{ m}$.
- **Hiệu chuẩn tọa độ hành lang tiếp cận**:
  - Hệ quy chiếu Unity có tỷ lệ phóng đại cơ học $4\times$ so với chuẩn TurtleBot3 vật lý ([ADR-010](file:///d:/Project/Mobile_Robo_SuppliesChain/docs/ADR-010-robot-scale.md)):
    $$\text{Unity } X = -4 \times \text{ROS } Y, \quad \text{Unity } Z = 4 \times \text{ROS } X$$
  - Các tọa độ điểm đón hàng trước đây gửi trực tiếp $(-12.5\text{ m}, -10.0\text{ m})$ khiến điểm mục tiêu rơi ra ngoài tường bao, gây lỗi `aborted no_path`.
  - Toàn bộ 12 điểm tiếp cận kệ đã được ánh xạ chính xác vào tim luồng hành lang di chuyển ($X, Y \in [-5.5\text{ m}, +5.5\text{ m}]$), ví dụ kệ `R01`: $(3.50, 2.20)$, kệ `R03`: $(-3.75, -3.13)$.

### 2.3. Bảng Điều Khiển Web Dashboard Đa Năng (`dashboard/`)
Phát triển ứng dụng web hiện đại bằng Next.js 14, TailwindCSS và HTML5 Canvas:
- **Bản đồ kho 2D thời gian thực (Warehouse Canvas 2D)**:
  - Hiển thị trực quan toàn bộ mặt bằng kho, 12 kệ hàng với biểu tượng màu sắc phân loại hàng.
  - Vòng hào quang nhấp nháy (pulsing halo) làm nổi bật thùng hàng đang được chọn hoặc xử lý.
  - Vẽ thân xe TurtleBot3 theo đúng vị trí và góc quay thực, kèm tia định hướng, vệt quét LiDAR LDS-01 và quỹ đạo đường đi $A^*$.
- **Ba tab nghiệp vụ linh hoạt**:
  1. *Kho Thùng Hàng*: Danh sách 12 kiện hàng với mã SKU, khối lượng, tọa độ tiếp cận, bộ lọc theo nhóm hàng và nút bấm 1 chạm điều phối robot tự hành đến lấy hàng.
  2. *Cánh Tay Robot*: Huy hiệu hiển thị trạng thái khớp tay theo thời gian thực (`Stowed`, `Reaching`, `Gripping`, `Lifting`, `Placing`), tên kiện hàng đang kẹp, cùng các nút ghi đè lệnh gắp/nhả thủ công.
  3. *Kịch Bản FSM*: Bộ kích hoạt 6 kịch bản kiểm thử chuẩn hóa (`S-00` đến `S-05`) kèm bộ chọn trạm giao hàng (`Home Pallet`, `Drop Zone B`, `Inspection Bay`).
- **Giám sát kết nối & Tần số Topic (Hz Tracker)**:
  - Bộ đếm cửa sổ trượt 1 giây (rolling 1-second window) hiển thị trực tiếp tần số của 5 topic cốt lõi: `/clock`, `/robot/pose`, `/scan`, `/sim/ack`, `/sim/arm_state`.
  - Nút bấm tạo vật cản đột xuất (hotkey `O`/`0`) và nút dừng khẩn cấp (Emergency Stop).

### 2.4. Khởi Động Hợp Nhất 1 Lệnh (`bringup.launch`)
Tạo launch file hợp nhất toàn hệ thống tại [`ros1/warehouse_bringup/launch/bringup.launch`](file:///d:/Project/Mobile_Robo_SuppliesChain/ros1/warehouse_bringup/launch/bringup.launch):
- Mở cổng TCP :10000 đón kết nối từ Unity.
- Mở cổng WebSocket :9090 cho Web Dashboard.
- Kích hoạt cụm node điều hướng `astar_planner.py` và `path_follower.py`.
- Tự động nạp node quản lý nhiệm vụ `mission_orchestrator.py`.

---

## 3. THÔNG SỐ VẬN HÀNH HỆ THỐNG (SYSTEM SPECIFICATIONS)

**Bảng 1: Thông số kỹ thuật hệ thống gắp hàng, bản đồ và truyền thông**

| Thành phần / Thông số | Giá trị | Module đảm nhiệm | Ý nghĩa kỹ thuật |
| :--- | :--- | :--- | :--- |
| **Chiều cao tháp nâng** | $0.05\text{ m} \to 1.05\text{ m}$ | `MobileManipulator.cs` | Cho phép tiếp cận cả 4 tầng kệ kho hàng ($L0$ đến $L3$) |
| **Cữ mở má kẹp gripper** | $0.16\text{ m} \leftrightarrow 0.35\text{ m}$ | `MobileManipulator.cs` | Kẹp chắc thùng kích thước $0.30\text{ m}$ mà không xuyên thấu PhysX |
| **Tầm với cánh tay (Reach)** | $0.48\text{ m}$ | `MobileManipulator.cs` | Vươn sâu vào lòng kệ để gắp pallet mà không cần đâm xe sát chân kệ |
| **Bán kính xoay đế tay** | $\pm 180^\circ$ | `MobileManipulator.cs` | Quay linh hoạt từ mặt trước (kệ hàng) sang khay sau và pallet cạnh bên |
| **Số lượng thùng hàng** | 12 kiện (`B-0001` -- `B-0012`) | `ItemCarrier.cs` & Dashboard | Quản lý kho đa sản phẩm với 3 thuộc tính vật liệu phân biệt |
| **Tọa độ hành lang an toàn** | $[-5.50\text{ m}, +5.50\text{ m}]$ | `CARGO_BOX_CATALOG` | Nằm 100% trong lòng hành lang thông thoáng, loại bỏ điểm kẹt $A^*$ |
| **Cổng kết nối WebSocket** | Cổng 9090 (`ws://localhost:9090`) | `rosbridge_server` | Cầu nối trao đổi dữ liệu JSON 2 chiều giữa Dashboard và ROS |
| **Cổng kết nối TCP Engine** | Cổng 10000 (`127.0.0.1:10000`) | `ros_tcp_endpoint` | Truyền tải Odometry, Lidar LaserScan và nhận Twist cmd_vel từ ROS |
| **Cửa sổ đo tần số topic** | $1.0\text{ s}$ (rolling window) | `rosBridge.ts` | Hiển thị chính xác Hz thực tế của từng kênh truyền thông |
| **Tần số công bố cánh tay** | $5.0\text{ Hz}$ | `ItemCarrier.cs` | Cập nhật tức thời trạng thái tay gắp lên Dashboard |

---

## 4. KẾT QUẢ KIỂM THỬ TỰ ĐỘNG THỰC NGHIỆM (EMPIRICAL TEST RESULTS)

Để tuân thủ nghiêm ngặt nguyên tắc **"kiểm thử chi tiết và sửa lỗi dựa trên kết quả thực nghiệm, không dựa trên suy đoán chủ quan"**, toàn bộ các gói phần mềm và giao diện đã được kiểm thử hồi quy tự động.

**Bảng 2: Kết quả kiểm thử tự động toàn diện (151/151 Tests PASS)**

| Gói kiểm thử (Test Package) | Phạm vi kiểm định (Scope) | Kết quả | Thời gian chạy |
| :--- | :--- | :--- | :--- |
| **`turtlebot_control`** | Thuật toán $A^*$, Line-of-Sight smoothing, Pure Pursuit tracker, Flank guard, Tích hợp 12 kệ hàng, Serialization ROS topic | **133 / 133 PASS** | 10.95 s |
| **`warehouse_mission`** | Quản lý máy trạng thái FSM, điều phối nhiệm vụ, chuyển đổi hồ sơ tải trọng Standard/Fragile/Hazardous | **12 / 12 PASS** | 2.10 s |
| **`warehouse_eval`** | Thu thập chỉ số hiệu năng (KPIs), kịch bản đánh giá `S-00`--`S-05`, xuất báo cáo định lượng CSV | **2 / 2 PASS** | 0.003 s |
| **`dashboard` (Jest/Node)** | Mô hình 12 thùng hàng, ánh xạ tọa độ Unity $\leftrightarrow$ ROS ($4\times$), định dạng gói tin JSON ROSBridge | **4 / 4 PASS** | 0.42 s |
| **Tổng cộng** | **Toàn bộ hệ thống kiểm thử tự động từ ROS, Unity đến Web Dashboard** | **151 / 151 PASS** (100%) | **13.47 s** |

### Chi tiết các kịch bản kiểm thử tích hợp trọng yếu:
1. `test_all_12_racks_reachable`: Kiểm tra toàn bộ 12 điểm đón hàng trên các kệ `R01`--`R12`. Thuật toán $A^*$ tìm đường thành công 12/12 điểm với khoảng cách từ $4.50\text{ m}$ đến $11.20\text{ m}$, không có điểm nào bị tắc nghẽn (`NO_PATH`).
2. `test_all_rack_to_dropoff_routes`: Kiểm tra $12 \times 4 = 48$ tuyến đường di chuyển từ từng kệ đến 4 trạm dỡ hàng khác nhau (`Home Pallet`, `Drop Zone B`, `Inspection Bay`, `Charging Dock`). Tất cả 48 hành trình đều sinh quỹ đạo hợp lệ, trơn tru.
3. `test_dynamic_obstacle_replan_avoids_blockage`: Giả lập vật cản xuất hiện bất ngờ tại tim hành lang giữa xe và kệ hàng. Bộ điều khiển tự động phát hiện bằng LiDAR trong khoảng lookahead ($0.55\text{ m} \to 2.80\text{ m}$) và $A^*$ tái hoạch định đường tránh mượt mà, không va chạm.
4. `test_motion_profile_limits`: Xác nhận khi gắp hàng Fragile/Hazardous, các thông số tốc độ cực đại ($0.25\text{ m/s}$) và bán kính an toàn costmap ($0.40\text{ m}$) được áp dụng chuẩn xác trên FSM.

---

## 5. VẤN ĐỀ GẶP PHẢI VÀ GIẢI PHÁP THỰC TẾ (PROBLEMS & EMPIRICAL SOLUTIONS)

**Bảng 3: Tổng hợp các lỗi thực tế và giải pháp kỹ thuật đã khắc phục**

| Vấn đề phát sinh (Problem) | Nguyên nhân kỹ thuật (Root Cause) | Giải pháp thực nghiệm (Empirical Solution) |
| :--- | :--- | :--- |
| **Robot bị nổ va chạm PhysX, lật nghiêng khi gắp thùng hàng** | Khi đặt thùng hàng lên khay xe, `BoxCollider` và `Rigidbody` của thùng tương tác xung lực dữ dội với `ArticulationBody` của khung gầm xe TurtleBot3. | Tạm thời vô hiệu hóa `Collider` và hủy `Rigidbody` của thùng khi được tay robot kẹp giữ hoặc đặt trên khay xe. Khi hạ thùng xuống pallet ở trạm đích mới khôi phục lại tính chất vật lý tĩnh/kinematic (`ItemCarrier.cs`). |
| **Lỗi `aborted no_path` khi dispatch goal tới các kệ** | Tọa độ kệ ban đầu gửi $(-12.5\text{ m}, -10.0\text{ m})$ là tọa độ vật lý Unity chưa qua phép chia $4\times$ và đổi trục sang ROS `map`. Điểm này nằm ngoài bản đồ costmap. | Lập bảng chuẩn hóa `CARGO_BOX_CATALOG` chuyển đổi chính xác sang hệ toạ độ ROS `map` ($X, Y \in [-5.5\text{ m}, +5.5\text{ m}]$). Viết test tự động `test_inventory_model.mjs` kiểm tra tính hợp lệ trước khi gửi lệnh. |
| **Cảnh báo lỗi Hydration Mismatch trên giao diện Web Dashboard** | Hàm `new Date().toLocaleTimeString()` được gọi trong giá trị khởi tạo `initialState` của `rosBridge.ts`, dẫn đến chuỗi thời gian khi render trên Server khác với chuỗi trên Client Browser. | Đặt giá trị chuỗi thời gian khởi tạo cố định `'00:00:00'`, chỉ cập nhật thời gian thực sau khi component được mount hoàn toàn phía client; bổ sung thuộc tính `suppressHydrationWarning`. `next build` hoàn thành với 0 lỗi. |
| **Cánh tay không thể với tới thùng hàng ở tầng kệ cao ($L2, L3$)** | Cánh tay 4-DOF gắn cố định trên đế xe chỉ có tầm vươn $0.48\text{ m}$ theo phương ngang, không đủ độ cao hình học để chạm tới các tầng kệ trên. | Bổ sung cụm tháp nâng đứng tự động (Prismatic Lift Mast) với hành trình $0.05\text{ m} \to 1.05\text{ m}$, tự động nâng hạ tháp tương ứng với tầng kệ mục tiêu trước khi vươn tay gắp. |
| **Xung đột tiến trình cổng WebSocket :9090 và TCP :10000** | Khi tắt mô phỏng và bật lại, các tiến trình `rosbridge` và `ros_tcp_endpoint` chạy ngầm trong WSL không giải phóng cổng mạng, dẫn đến lỗi *Address already in use*. | Tích hợp lệnh quét dọn tiến trình (`killall -9`) vào kịch bản khởi động `bringup.launch` và menu Unity, đảm bảo cổng mạng luôn được giải phóng sạch sẽ trước khi kết nối mới. |

---

## 6. KẾ HOẠCH TUẦN TIẾP THEO (PLAN FOR NEXT WEEK)

Trong Tuần 8, nhóm sẽ tập trung vào các hạng mục đánh giá định lượng nâng cao và thuật toán điều hướng thích nghi động (Milestone M4 & Benchmark Suite):

1. **Hiện thực hóa thuật toán lập đường đi động $D^*$ Lite (`dstar_lite_planner.py`)**:
   - Thay thế việc tính toán lại toàn bộ lưới $A^*$ bằng cơ chế cập nhật gia tăng (incremental replanning) của $D^*$ Lite, giảm thời gian tính toán quỹ đạo tránh vật cản chuyển động từ $45\text{ ms}$ xuống dưới $8\text{ ms}$.
2. **Kịch bản giao thông phức tạp với người đi bộ di động (Moving Obstacles)**:
   - Kích hoạt các nhân vật NPC công nhân kho hàng di chuyển cắt ngang luồng hành lang (`NpcMover.cs` tại kịch bản `S-04` và `S-05`).
   - Tinh chỉnh thuật toán nhường đường chủ động (yield-and-wait) và vượt chướng ngại vật linh hoạt.
3. **Thực thi bộ thử nghiệm định lượng $N = 30$ lượt chạy (Empirical Benchmark)**:
   - Sử dụng gói `warehouse_eval` chạy tự động 30 lượt cho mỗi kịch bản, trích xuất dữ liệu ra file CSV và biểu đồ: Tỷ lệ hoàn thành nhiệm vụ (Success Rate $\ge 98\%$), thời gian hoàn thành trung bình, độ mượt quỹ đạo và khoảng cách an toàn tối thiểu với vật cản.
4. **Hoàn thiện tài liệu thuyết minh dự án và video minh họa hoàn chỉnh**:
   - Cập nhật toàn bộ tài liệu kỹ thuật, sơ đồ khối kiến trúc và quay video chất lượng cao chứng minh toàn bộ chu trình lấy hàng - vận chuyển - nhả hàng tự động.

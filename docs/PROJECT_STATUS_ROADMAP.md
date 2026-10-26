# BÁO CÁO TỔNG QUAN HỆ THỐNG, QUẢN LÝ FILE & KẾ HOẠCH PHÁT TRIỂN TIẾP THEO
## Project: Mobile Robot Supply Chain (Warehouse AMR Digital Twin)

---

## MỤC LỤC
1. [Tổng kết Chi tiết Những gì đã Hoàn thành](#1-tổng-kết-chi-tiết-những-gì-đã-hoàn-thành)
2. [Cơ chế Lấy & Trả Hàng Hiện tại (Pick & Drop Lifecycle)](#2-cơ-chế-lấy--trả-hàng-hiện-tại-pick--drop-lifecycle)
3. [Cấu trúc Quản lý Thư mục & File (Repository File Map)](#3-cấu-trúc-quản-lý-thư-mục--file-repository-file-map)
4. [So sánh Kỹ thuật: A* Hiện tại vs D* Lite (Dynamic A*)](#4-so-sánh-kỹ-thuật-a-hiện-tại-vs-d-lite-dynamic-a)
5. [Kế hoạch Chi tiết Bước tiếp theo (Next Phases Roadmap)](#5-kế-hoạch-chi-tiết-bước-tiếp-theo-next-phases-roadmap)
   - [Trụ cột 1: Web Dashboard (React / Next.js + rosbridge)](#trụ-cột-1-web-dashboard-react--nextjs--rosbridge)
   - [Trụ cột 2: Cánh tay Robot & Gắp Vật lý Thật (OpenMANIPULATOR-X)](#trụ-cột-2-cánh-tay-robot--gắp-vật-lý-thật-openmanipulator-x)
   - [Trụ cột 3: Benchmark Thuật toán & Machine Learning](#trụ-cột-3-benchmark-thuật-toán--machine-learning)

---

## 1. TỔNG KẾT CHI TIẾT NHỮNG GÌ ĐÃ HOÀN THÀNH

Tính đến thời điểm hiện tại (Tuần 7), hệ thống đã hoàn thiện toàn diện cả về mô phỏng vật lý trong Unity, bộ điều hướng tự hành trong ROS, cánh tay OpenMANIPULATOR-X kết hợp tháp nâng Prismatic Lift Mast, Web Dashboard Next.js 14 và hệ thống quản lý nhiệm vụ cơ sở dữ liệu:

### 1.1. Nền tảng Robot Vật lý (Physical Robot in Unity)
- **Robot Platform**: TurtleBot3 Waffle Pi mô hình vật lý đầy đủ theo chuẩn [ADR-015](ADR-015-physical-waffle-pi-body.md) và [ADR-010](ADR-010-robot-scale.md).
- **Quy chuẩn Tỷ lệ 4x (Physics Standard)**: Unity vận hành ở quy mô $4\times$ Trái Đất (trọng lực $g = 39.24\text{ m/s}^2$) để giữ ổn định tiếp xúc vật lý cho hệ bánh xe dẫn động vi sai; mọi dữ liệu ROS xuất bản và tiếp nhận đều quy đổi về mét thực tế của robot (robot metres).
- **Hệ thống khớp ArticulationBody**: Bánh xe truyền động bằng `DiffDriveController.cs`, tránh trượt ma sát và giữ vững thăng bằng.
- **Cánh tay OpenMANIPULATOR-X & Tháp nâng Prismatic Lift Mast**: Tích hợp tháp nâng thẳng đứng ($0.05\text{ m} \to 1.05\text{ m}$) tiếp cận 4 tầng kệ ($L0 \to L3$), cánh tay 4-DOF và kẹp gắp cơ khí 2 ngón (`MobileManipulator.cs`).

### 1.2. Cảm biến LDS-01 LiDAR 360° & Cơ chế Chống Cào Xước
- Quét 360 tia trong mặt phẳng ngang $360^\circ$ ở tần số $5\text{ Hz}$.
- Tầm quét: $3.5\text{ m}$ (mét robot) $\leftrightarrow 14.0\text{ m}$ (khoảng cách Unity thế giới).
- **4 tầng bảo vệ chống cào xước (Anti-Scraping Layers)**:
  1. *Lọc điểm mù thân xe*: Bỏ qua các tia $< 0.22\text{ m}$ để không bị nhiễu bởi chính khung xe.
  2. *Bộ đệm phồng đa tầng (Adaptive Inflation)*: Tự động điều chỉnh bán kính an toàn $0.40\text{ m} \to 0.35\text{ m} \to 0.28\text{ m}$ đảm bảo robot luôn cách mép vật cản ít nhất $7\text{ cm}$.
  3. *Lớp cảnh báo cạnh sườn (Flank Proximity Guard)*: Giám sát vùng hông ($0.28\text{ m}$), tự động bẻ lái né xa vật cản và giảm tốc khi đi ngang chướng ngại vật.
  4. *Khớp đến đích an toàn (Final Standoff)*: Robot dừng trước chân kệ hàng tại khoảng cách an toàn $0.32\text{ m}$, không va vào chân kệ.

### 1.3. Bộ Điều hướng Tự hành Độc lập (Autonomous Navigation Stack)
- **Bộ định tuyến 2D A\* (`astar_planner.py`)**:
  - Tìm đường tối ưu trên lưới Occupancy Grid.
  - Tích hợp lớp nhớ vật cản động (`obstacle_cells`), tự động xoá sau 6 giây nếu vật cản di chuyển đi nơi khác.
  - Phát hiện vật cản cắt ngang lộ trình từ xa (`is_path_blocked`) để kích hoạt re-plan tức thời.
- **Bộ bám quỹ đạo (`path_follower.py` & `path_tracker.py`)**:
  - Bộ điều khiển P-controller bám waypoint mượt mà với góc cua $45^\circ$ tự xoay tại chỗ (pivot-in-place).
  - Tự động điều chỉnh vận tốc theo 3 cấu hình hàng hoá (Standard: $0.45\text{ m/s}$, Fragile: $0.25\text{ m/s}$, Hazardous: $0.20\text{ m/s}$).

### 1.4. Quản lý Nhiệm vụ, Dashboard & Báo cáo Số liệu (Task Management & Metrics)
- Máy trạng thái **`MissionOrchestrator`** quản lý chu trình nhiệm vụ:
  $$\text{IDLE} \longrightarrow \text{TO\_SHELF} \longrightarrow \text{AT\_SHELF} \longrightarrow \text{TO\_DROPOFF} \longrightarrow \text{AT\_DROPOFF} \longrightarrow \text{REPORT}$$
- **Web Dashboard Next.js 14**: Bản đồ 2D canvas 12 kệ hàng, tab điều khiển tay robot, tab kho thùng hàng, giám sát tần số topic (`Hz`), kết nối WebSocket :9090.
- Tích hợp **MySQL 8** (lưu trữ nhiệm vụ bảng `tasks`, kết quả chạy bảng `runs`, sự kiện `run_events`).
- Cơ chế đệm an toàn **Local JSON Fallback Buffer**: Nếu mất kết nối MySQL, tự động lưu file JSON và đẩy lên lại khi có kết nối.
- **151 Unit & Integration Tests tự động** (133 tests trong `turtlebot_control`, 12 tests trong `warehouse_mission`, 2 tests trong `warehouse_eval`, 4 tests trong `dashboard`) đạt tỷ lệ **PASS 100%**.

---

## 2. CƠ CHẾ LẤY & TRẢ HÀNG HIỆN TẠI (PICK & DROP LIFECYCLE)

```mermaid
sequenceDiagram
    autonumber
    participant FSM as Mission Orchestrator (ROS)
    participant TCP as ROS-TCP-Connector
    participant CARRIER as ItemCarrier.cs (Unity)
    participant BOX as WarehouseCargoBox_001

    Note over FSM: Đến kệ hàng (outcome=succeeded)
    Note over FSM: Dừng chờ 3.0s (Dwell Time)
    FSM->>TCP: Publish /sim/attach_item (item_id)
    TCP->>CARRIER: Nhận lệnh OnAttachItem()
    Note over CARRIER: 1. Tắt Collider & hủy Rigidbody<br/>2. SetParent vào base_link<br/>3. Nâng theo Parabol 0.6s
    CARRIER->>BOX: Cố định vị trí tại localAttachOffset (0, 0.22, -0.05)
    CARRIER-->>TCP: Publish /sim/ack (ok=true)
    TCP-->>FSM: Nhận ACK -> Chuyển sang STATE_TO_DROPOFF

    Note over FSM: Đến trạm trả hàng (outcome=succeeded)
    Note over FSM: Dừng chờ 3.0s (Dwell Time)
    FSM->>TCP: Publish /sim/release_item
    TCP->>CARRIER: Nhận lệnh OnReleaseItem()
    Note over CARRIER: 1. SetParent(null)<br/>2. Hạ theo Parabol 0.6s xuống Pallet (Y=0.40m)<br/>3. Khôi phục Kinematic Rigidbody & Collider
    CARRIER-->>TCP: Publish /sim/ack (ok=true)
    TCP-->>FSM: Nhận ACK -> Ghi kết quả & kết thúc chu trình
```

### Điểm kỹ thuật mấu chốt (Anti-PhysX Explosion):
Robot sử dụng cấu trúc `ArticulationBody`. Khi gắn đối tượng có `Rigidbody` và `Collider` vào `ArticulationBody`, hệ thống PhysX sẽ tính toán va chạm giao cắt nội bộ sinh ra xung lực vô hạn khiến robot bị lật đổ. Giải pháp hiện tại là **vô hiệu hóa va chạm và huỷ Rigidbody trong lúc mang hàng**, sau đó **khôi phục lại khi đặt hàng lên pallet**.

---

## 3. CẤU TRÚC QUẢN LÝ THƯ MỤC & FILE (REPOSITORY FILE MAP)

Toàn bộ dự án được phân cấp rõ ràng theo các phân vùng chức năng:

```
Mobile_Robo_SuppliesChain/
├── WarehouseProjectURP/               # [MÔ PHỎNG VẬT LÝ TRÊN WINDOWS]
│   ├── Assets/
│   │   ├── Scripts/
│   │   │   ├── Ros/                  # Cầu nối ROS và mô phỏng xe
│   │   │   │   ├── DiffDriveController.cs   # Điều khiển truyền động bánh xe vật lý
│   │   │   │   ├── LaserScanner.cs          # Quét LiDAR LDS-01 360 tia
│   │   │   │   ├── ItemCarrier.cs           # Vòng đời nhấc/thả hàng hoá Parabol
│   │   │   │   ├── RobotPosePublisher.cs    # Xuất bản vị trí thực thế giới (/robot/pose)
│   │   │   │   └── WarehouseMapPublisher.cs # Xuất bản Occupancy Grid bản đồ tĩnh
│   │   │   └── Scenarios/            # Cấu hình bài toán vật cản M1, M2, M3
│   │   └── URDF/                     # Mô hình 3D và khung khớp TurtleBot3 Waffle Pi
│   └── ProjectSettings/
│
├── ros1/                             # [BỘ NÃO ĐIỀU HƯỚNG & NHIỆM VỤ TRÊN WSL2]
│   ├── turtlebot_control/            # Package điều hướng chính
│   │   ├── scripts/
│   │   │   ├── astar_planner.py      # Lập đường đi A* và lớp nhớ vật cản động
│   │   │   ├── grid_planner.py       # Thuật toán A* thuần túy trên mảng 2D (NumPy)
│   │   │   ├── path_follower.py      # Node ROS bám quỹ đạo và phản xạ né vật cản
│   │   │   ├── path_tracker.py       # Bộ điều khiển P-controller và kiểm tra khoảng cách
│   │   │   └── nav_common.py         # Hàm phụ trợ, chuyển đổi góc và đồng hồ sim
│   │   └── test/                     # 121 bài kiểm thử tự động (Unit & Closed-loop)
│   │
│   ├── warehouse_mission/            # Package quản lý nhiệm vụ & vận tốc
│   │   ├── scripts/
│   │   │   └── mission_node.py       # Node điều phối ROS chính
│   │   ├── src/warehouse_mission/
│   │   │   ├── mission_orchestrator.py # Máy trạng thái FSM điều khiển luồng lấy/trả
│   │   │   ├── task_manager.py       # Kết nối MySQL và Local JSON fallback
│   │   │   ├── motion_profile.py     # Cấu hình vận tốc (Standard, Fragile, Hazardous)
│   │   │   ├── metrics_collector.py  # Thu thập chỉ số (quãng đường, độ hở lề, va chạm)
│   │   │   └── models.py             # Data classes (Task, Pose2D, RunSummary)
│   │   └── test/                     # 12 bài kiểm thử nhiệm vụ
│   │
│   ├── warehouse_bringup/            # Khởi động toàn bộ hệ thống
│   │   ├── launch/
│   │   │   └── bringup.launch        # Khởi chạy đồng thời astar_planner, follower, endpoint
│   │   ├── rviz/                     # Cấu hình trực quan hoá RViz
│   │   └── config/                   # File YAML cấu hình hệ thống
│   │
│   └── warehouse_eval/               # Tự động hóa đánh giá và xuất báo cáo CSV
│       ├── scripts/run_scenarios.py  # Chạy tự động N lần lặp
│       └── src/warehouse_eval/
│           ├── scenario_runner.py    # Điều khiển kịch bản từ S-00 đến S-05
│           └── csv_exporter.py       # Xuất dữ liệu thống kê ra file CSV
│
├── docs/                             # [TÀI LIỆU KỸ THUẬT & HƯỚNG DẪN KIẾN TRÚC]
│   ├── architecture.md               # Kiến trúc tổng thể hệ thống
│   ├── milestones.md                 # Kế hoạch tiến độ tuần
│   ├── ADR-*.md                      # Các quyết định thiết kế kiến trúc (ADR 001 - 015)
│   ├── data-model.md                 # Lược đồ cơ sở dữ liệu MySQL
│   ├── schema.sql                    # Script khởi tạo database
│   ├── weekly_report_week6.tex       # Báo cáo học thuật LaTeX Tuần 6
│   └── PROJECT_STATUS_ROADMAP.md     # Tài liệu này (Single Source of Truth)
│
└── infra/                            # [HẠ TẦNG DOCKER & CƠ SỞ DỮ LIỆU]
    └── docker-compose.yml            # Docker container chạy MySQL 8
```

---

## 4. SO SÁNH KỸ THUẬT: A* HIỆN TẠI VS D* LITE (DYNAMIC A*)

| Tiêu chí | Bản hiện tại của chúng ta (`A* + Dynamic Layer`) | D* Lite (Dynamic A*) |
| :--- | :--- | :--- |
| **Hướng tìm kiếm** | Xuất phát $\to$ Đích ($S_{\text{robot}} \to S_{\text{goal}}$). | Đích $\to$ Xuất phát ($S_{\text{goal}} \to S_{\text{robot}}$). |
| **Cơ chế tái sử dụng** | **Không lưu vết (Stateless)**: Khi có vật cản, hủy đường cũ và tính lại từ đầu. | **Tái sử dụng chi phí (Stateful)**: Giữ lại toàn bộ giá trị $g(s)$ và $rhs(s)$ đã tính. |
| **Phản ứng khi có vật cản mới** | Gọi lại toàn bộ hàm A* tìm kiếm toàn cục từ vị trí hiện tại. | Chỉ nạp các ô láng giềng bị ảnh hưởng vào hàng đợi ưu tiên để cập nhật cục bộ. |
| **Độ phức tạp khi Re-plan** | $O(N \log N)$ phụ thuộc vào diện tích toàn bản đồ. | $O(k \log k)$ phụ thuộc vào quy mô khu vực có vật cản ($k \ll N$). |
| **Ưu điểm** | Đơn giản, tin cậy, không lỗi trạng thái ngầm, thời gian chạy $\sim 15\text{ ms}$ trên bản đồ hiện tại. | Cực nhanh trên bản đồ siêu lớn (vài triệu ô), tối ưu cho môi trường có nhiều người/vật cản đi lại. |

---

## 5. KẾ HOẠCH & TIẾN ĐỘ THỰC HIỆN CÁC TRỤ CỘT

| Trụ cột | Hạng mục | Trạng thái | Chi tiết triển khai |
| :--- | :--- | :---: | :--- |
| **Trụ cột 1: Web Dashboard v2.0** | Giao diện điều hành Next.js 14 + ROSBridge | **✅ HOÀN THÀNH** | Đã tích hợp cổng `9090`, bản đồ 2D Canvas 60 FPS, chọn 12 thùng hàng, điều khiển tay máy, nhịp tim Heartbeat Hz và nút thả vật cản. |
| **Trụ cột 2: Cánh tay & Gắp Vật lý** | OpenMANIPULATOR-X + Prismatic Lift Mast | **✅ HOÀN THÀNH** | Trụ nâng $0.05\text{m} \to 1.05\text{m}$, tay máy 4-DOF, kẹp cơ khí, khay chở hàng bảo vệ, chu trình Pick/Drop mượt mà và phím tắt Unity. |
| **Trụ cột 3: Benchmark & Thuật toán** | So sánh A* vs D* Lite & Học máy | **🔄 KẾ HOẠCH TIẾP THEO** | Thu thập tập dữ liệu lộ trình, cài đặt D* Lite, lập bảng so sánh benchmark học thuật và phát triển mô hình Machine Learning. |

---

### TRỤ CỘT 1: WEB DASHBOARD (REACT / NEXT.JS + ROSBRIDGE) — [ĐÃ HOÀN THÀNH]

Hệ thống giao diện web công nghiệp hiện đại hoạt động tại `http://localhost:3000`:
- **Frontend**: Next.js 14, TailwindCSS, Lucide Icons, HTML5 Canvas.
- **Giao tiếp ROS**: WebSocket kết nối tới cổng `9090` của `rosbridge_suite`.
- **Module 1: Warehouse Live 2D Canvas**: Vẽ bản đồ kho, vị trí robot, 360 tia quét LiDAR, 12 thùng hàng trên kệ.
- **Module 2: Kho 12 Thùng Hàng (Inventory Catalog)**: Click chọn thùng (`B-0001` .. `B-0012`), lọc theo phân loại (Standard, Fragile, Hazardous), tự động điều phối tới điểm tiếp cận an toàn.
- **Module 3: Điều Khiển Cánh Tay Robot**: Nút gửi lệnh `/sim/attach_item`, `/sim/release_item`, `/sim/arm_cmd`, hiển thị khớp tay và tình trạng khay xe.
- **Module 4: Chẩn Đoán Heartbeat**: Đo tần số thời gian thực (`Hz`) của `/robot/pose`, `/scan`, `/clock`.

---

### TRỤ CỘT 2: CÁNH TAY ROBOT & GẮP VẬT LÝ THẬT (OPENMANIPULATOR-X) — [ĐÃ HOÀN THÀNH]

Đã hoàn thiện và tích hợp vào Unity qua [MobileManipulator.cs](file:///d:/Project/Mobile_Robo_SuppliesChain/WarehouseProjectURP/Assets/Scripts/Ros/MobileManipulator.cs) và [ItemCarrier.cs](file:///d:/Project/Mobile_Robo_SuppliesChain/WarehouseProjectURP/Assets/Scripts/Ros/ItemCarrier.cs):
- **Trụ nâng (Lift Mast)**: Vươn tới cả 4 tầng kệ kho hàng.
- **Tay máy 4-DOF**: Xoay và vươn tay tiếp cận chuẩn xác mặt kệ.
- **Đầu kẹp cơ khí (Clamp Gripper)**: Ôm trọn thùng hàng, nhấc về khay xe.
- **Khay chở hàng an toàn (Cargo Tray)**: Gờ chắn 2 bên giữ thùng hàng vững chãi khi robot di chuyển.
- **Phím tắt kiểm tra trong Unity**: `G`/`P` (Gắp), `D` (Dỡ), `S` (Gấp gọn tay), `O`/`0` (Thả vật cản).

---

### TRỤ CỘT 3: BENCHMARK THUẬT TOÁN & MACHINE LEARNING (KẾ HOẠCH MỞ RỘNG)

Nâng cấp cơ cấu lấy hàng từ "giả lập tắt va chạm" sang "kẹp gắp vật lý thực tế".

#### Giai đoạn A: Tích hợp Cánh tay Robot & Trụ nâng (Lift Mast)
- **Cấu hình phần cứng**:
  - Tích hợp mô hình URDF chính thức của **OpenMANIPULATOR-X (4 bậc tự do)** lên thân xe TurtleBot3 Waffle Pi.
  - Thêm một **trục nâng trượt thẳng đứng (Prismatic Lift Mast)** phía sau xe để cánh tay có thể vươn tới cả 4 tầng kệ ($0\text{ m} \to 0.91\text{ m}$).
  - Thiết kế khay chứa hàng (Cargo Tray) nằm trên thân robot để đặt hộp sau khi lấy từ kệ.
- **Bộ giải Inverse Kinematics (IK)**:
  - Tích hợp bộ giải IK (MoveIt! trên ROS hoặc Animation Rigging CCD-IK trong Unity).
  - Đầu gắp (End-Effector) tự động tính toán các góc khớp $(\theta_1, \theta_2, \theta_3, \theta_4)$ và độ cao trục nâng $z_{\text{mast}}$ để đưa tay tiếp cận chính xác tâm hộp hàng.

#### Giai đoạn B: Cơ cấu Kẹp Gắp Vật lý Thật (Contact Dynamics & Friction)
- **Khớp nối ArticulationBody**:
  - Toàn bộ các khớp ngón kẹp (Gripper Fingers) sử dụng `ArticulationBody` thay vì Rigidbody truyền thống để triệt tiêu hiện tượng rung lắc/xuyên thấu vật lý của PhysX.
- **Thiết lập Vật liệu Ma sát Cao (PhysicMaterial)**:
  - Tạo `PhysicMaterial` cho bề mặt ngón kẹp và vỏ thùng hàng:
    - Hệ số ma sát tĩnh $\mu_s = 1.0$
    - Hệ số ma sát động $\mu_d = 0.8$
    - Friction Combine Mode: `Maximum`
- **Điều khiển Lực Ép (Grip Force Control)**:
  - Sử dụng `ArticulationDrive` ở chế độ Target Position kết hợp Force Limit.
  - Hai ngón kẹp từ từ ép vào hai bên thùng hàng với lực pháp tuyến đủ lớn:
    $$F_N \ge \frac{m \cdot g}{2\mu}$$
  - Nhấc thùng hàng lên khay xe bằng lực ma sát tiếp xúc thuần túy mà **không cần tắt Collider hay huỷ Rigidbody**.

---

### TRỤ CỘT 3: BENCHMARK THUẬT TOÁN & MACHINE LEARNING

Xây dựng khung đánh giá học thuật tự động so sánh hiệu năng các thuật toán tìm đường:

#### 1. Cài đặt thuật toán đối sánh:
- **A\* (Baseline hiện tại)**: Tìm kiếm đường đi tối ưu tĩnh kết hợp lớp phủ vật cản động.
- **D\* Lite**: Cập nhật đường đi thích nghi gia tăng (Incremental Path Planning).
- **Dijkstra**: Tìm kiếm vét cạn không heuristic (làm mốc đo đạc số nút duyệt).
- **RRT\* (Rapidly-exploring Random Tree Star)**: Sinh đường đi trong không gian mẫu liên tục.

#### 2. Bộ chỉ số Đánh giá Chuẩn quốc tế (Benchmarking Metrics):
1. **Thời gian tính toán (Computation Latency)**: Thời gian lập đường ban đầu ($t_{\text{plan}}$) và thời gian phản ứng khi có vật cản ($t_{\text{replan}}$) tính bằng mili-giây.
2. **Hiệu suất Quãng đường (Path Length Ratio)**: Tỷ số giữa quãng đường thực tế so với đường thẳng lý thuyết ($L / L_{\text{optimal}}$).
3. **Độ an toàn (Clearance & Collisions)**: Khoảng cách tối thiểu tới vật cản trong suốt quá trình chạy ($d_{\min}$) và số lần va chạm ($N_{\text{coll}}$).
4. **Độ mượt vận động (Smoothness / Jerk)**: Tổng biến thiên gia tốc góc $\int \dot{\omega}^2 dt$, đo lường mức độ giật lắc khi né vật cản.
5. **Tỷ lệ Thành công (Success Rate %)**: Tỷ lệ hoàn thành nhiệm vụ trong thời gian cho phép ($T \le 90\text{s}$) qua 50 lần lặp lại tự động.

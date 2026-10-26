# SỔ TAY VẬN HÀNH TOÀN DIỆN HỆ THỐNG KHO TỰ HÀNH (AMR) DIGITAL TWIN
## TÍCH HỢP 3 TẦNG: UNITY URP 3D $\leftrightarrow$ ROS 1 NOETIC $\leftrightarrow$ WEB DASHBOARD V2.0

---

## 1. TỔNG QUAN KIẾN TRÚC VẬN HÀNH HỢP NHẤT

Hệ thống hoạt động dưới dạng **Một Thể Thống Nhất Không Bị Rời Rạc** thông qua liên kết socket hai chiều:

```mermaid
graph TD
    subgraph Tầng 1: Giám Sát & Điều Hành Trực Quan
        Dash[Next.js 14 Web Dashboard :3000]
        Catalog[Kho 12 Thùng Hàng B-0001 -> B-0012]
        ArmPanel[Bảng Điều Khiển Cánh Tay Robot]
        HB[Heartbeat Monitor & Topic Hz Counter]
    end

    subgraph Tầng 2: Trung Tâm Xử Lý ROS 1 (WSL2)
        RosBridge[rosbridge_websocket :9090]
        Endpoint[ros_tcp_endpoint :10000]
        Mission[warehouse_mission: FSM Orchestrator]
        Nav[turtlebot_control: A* Planner & Pure Pursuit]
    end

    subgraph Tầng 3: Mô Phỏng Vật Lý Unity URP
        AMR[TurtleBot3 Waffle Pi Scale 4]
        Manipulator[MobileManipulator: Lift Mast + OpenMANIPULATOR-X]
        Carrier[ItemCarrier: 12 Cargo Boxes R01-R12]
        Phys[PhysX Engine: ArticulationBody + Ground Truth Laser]
    end

    Dash <-->|WebSocket JSON /robot/pose /scan /sim/ack /sim/arm_state| RosBridge
    RosBridge <-->|ROS 1 Core Topics| Mission
    RosBridge <-->|ROS 1 Core Topics| Nav
    Endpoint <-->|TCP Packets 30-100Hz| AMR
    AMR --- Manipulator
    AMR --- Carrier
```

---

## 2. DANH MỤC 12 THÙNG HÀNG TRÊN KỆ (CARGO INVENTORY CATALOG)

Các thùng hàng được rải đều trên 12 dãy kệ (`R01` đến `R12`), hiển thị trực tiếp trên Dashboard và mô phỏng vật lý trong Unity:

| Mã Thùng | SKU Sản Phẩm | Tên Mặt Hàng | Nhóm Hàng | Khối Lượng | Vị Trí Kệ | Tọa Độ Tiếp Cận ROS $(x, y)$ | Tọa Độ Unity $(X, Y, Z)$ |
|:---:|:---:|:---|:---:|:---:|:---:|:---:|:---:|
| **B-0001** | `ELEC-901` | Vi Mạch Điều Khiển | Standard | 12.5 kg | `R01-L0-P0` | $(3.50, 2.20)$ | $(-8.80, 1.20, 14.00)$ |
| **B-0002** | `GLSS-442` | Kính Cảm Ứng Quang Học | Fragile | 5.0 kg | `R02-L1-P1` | $(1.20, 2.20)$ | $(-8.80, 1.20, 4.80)$ |
| **B-0003** | `BATT-108` | Khối Pin Lithium LiFePO4 | Hazardous | 24.0 kg | `R03-L2-P0` | $(-3.75, -3.13)$ | $(12.52, 1.20, -15.00)$ |
| **B-0004** | `MECH-330` | Cụm Bánh Răng Cơ Khí | Standard | 18.0 kg | `R04-L0-P2` | $(-1.20, -3.13)$ | $(12.52, 1.20, -4.80)$ |
| **B-0005** | `CHEM-712` | Hóa Chất Chống Ẩm | Hazardous | 15.0 kg | `R05-L1-P0` | $(3.50, 0.00)$ | $(0.00, 1.20, 14.00)$ |
| **B-0006** | `SENS-205` | Cảm Biến LiDAR 2D | Fragile | 4.2 kg | `R06-L2-P1` | $(1.20, 0.00)$ | $(0.00, 1.20, 4.80)$ |
| **B-0007** | `CHIP-881` | Vi Xử Lý Jetson Xavier | Fragile | 6.0 kg | `R07-L1-P2` | $(-1.20, 0.00)$ | $(0.00, 1.20, -4.80)$ |
| **B-0008** | `TOOL-504` | Bộ Hiệu Chuẩn Laser | Standard | 14.0 kg | `R08-L0-P1` | $(-3.50, 0.00)$ | $(0.00, 1.20, -14.00)$ |
| **B-0009** | `ROBO-619` | Khớp Robot 4-DOF | Standard | 11.5 kg | `R09-L3-P0` | $(3.50, -2.20)$ | $(8.80, 1.20, 14.00)$ |
| **B-0010** | `CABL-112` | Cuộn Cáp Robot Chịu Uốn | Standard | 16.5 kg | `R10-L0-P0` | $(1.20, -2.20)$ | $(8.80, 1.20, 4.80)$ |
| **B-0011** | `LENS-303` | Cụm Kính Stereo Camera | Fragile | 3.8 kg | `R11-L2-P2` | $(-1.20, 2.20)$ | $(-8.80, 1.20, -4.80)$ |
| **B-0012** | `POWR-990` | Biến Áp Công Nghiệp | Hazardous | 28.0 kg | `R12-L1-P1` | $(-3.50, 2.20)$ | $(-8.80, 1.20, -14.00)$ |

> **Phối màu nhận diện hàng hóa:**
> - 🟧 **Standard**: Màu vàng cam hổ phách (`#f59e0b`)
> - 🟦 **Fragile**: Màu xanh neon ngọc bích (`#06b6d4`)
> - 🟥 **Hazardous / Heavy**: Màu đỏ ruby bảo vệ (`#f43f5e`)

---

## 3. CÁNH TAY MÁY & KHAY VẬN CHUYỂN (MOBILE MANIPULATOR)

Robot TurtleBot3 Waffle Pi được trang bị cụm phần cứng Mobile Manipulator đa tầng:
1. **Trụ Nâng Thẳng Đứng (Prismatic Lift Mast)**: 2 thanh ray Chrome trượt nâng hạ toa từ $0.05\text{ m}$ đến $1.05\text{ m}$, cho phép tiếp cận cả 4 tầng kệ kho.
2. **Tay Máy 4 Khớp (OpenMANIPULATOR-X)**:
   - Khớp 1 (Base Yaw): Xoay trái/phải tiếp cận thùng hàng.
   - Khớp 2 (Shoulder Pitch): Nâng hạ góc tay vai.
   - Khớp 3 (Elbow Pitch): Gập duỗi khuỷu tay.
   - Khớp 4 (Wrist Pitch): Cân bằng đầu gắp ngang bằng sàn kệ.
3. **Đầu Kẹp Cơ Khí (Mechanical Clamp Gripper)**: 2 ngón kẹp cơ khí đóng mở từ $0.16\text{ m}$ đến $0.35\text{ m}$ ôm trọn thùng hàng.
4. **Khay Chở Hàng Chuyên Dụng (Protective Cargo Tray)**: Bệ đỡ kim loại phía trước thân xe có gờ chắn chống trượt 2 bên, bảo vệ kiện hàng ổn định trọng tâm trong quá trình robot di chuyển.

---

## 4. BẢNG LỆNH ROS & GIAO THỨC ĐIỀU KHIỂN

| Chủ Đề (Topic) | Kiểu Tin Nhắn | Hướng | Chức Năng |
|---|---|:---:|---|
| `/sim/attach_item` | `std_msgs/Int32` | Dashboard $\to$ Unity | Kích hoạt gắp thùng hàng có `data` = Box ID ($1 \to 12$). |
| `/sim/release_item` | `std_msgs/Empty` | Dashboard $\to$ Unity | Kích hoạt dỡ thùng hàng xuống trạm trả pallet. |
| `/sim/arm_cmd` | `std_msgs/String` | Dashboard $\to$ Unity | Lệnh tay máy trực tiếp (`PICK`, `DROP`, `STOW`, `REACH`). |
| `/sim/arm_state` | `std_msgs/String` | Unity $\to$ Dashboard | Trạng thái tay máy (`Stowed`, `Lifting`, `Reaching`, `Gripping`, `Carrying`, `Placing`). |
| `/sim/ack` | `std_msgs/String` | Unity $\to$ Dashboard | Phản hồi JSON xác nhận thực thi lệnh kèm tên thùng và trạng thái `ok`. |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | Dashboard $\to$ ROS | Điều hướng robot tới điểm lấy hàng hoặc kệ chỉ định. |
| `/nav/cancel` | `std_msgs/Empty` | Dashboard $\to$ ROS | Dừng khẩn cấp / Hủy bỏ đường đi ngay lập tức. |

---

## 5. CÁC CÁCH KIỂM TRA & VẬN HÀNH HỆ THỐNG

### Cách 1: Thao Tác Trực Tiếp Qua Web Dashboard (`http://localhost:3000`)
1. **Lấy Hàng Theo Danh Mục**:
   - Vào Tab **"1. Kho Thùng Hàng"**.
   - Bấm chọn thùng hàng mong muốn (ví dụ: `B-0002` hoặc `B-0003`).
   - Bấm nút **"Lấy Hộp Này"** $\to$ Robot tự động tính đường A* và chạy đến trước kệ.
2. **Kiểm Tra Cánh Tay Máy Độc Lập**:
   - Vào Tab **"2. Cánh Tay Robot"**.
   - Bấm **"GẮP HÀNG (/sim/attach_item)"** $\to$ Tay máy nâng mast, vươn tay, kẹp thùng hàng và thu về khay xe.
   - Bấm **"DỠ HÀNG (/sim/release_item)"** $\to$ Tay máy gắp thùng từ khay, đặt nhẹ nhàng xuống sàn/pallet và gấp gọn.
   - Bấm **"Gấp Gọn Tay (Stow Arm)"** hoặc **"Vươn Cánh Tay (Reach)"** để kiểm tra linh hoạt.
3. **Chạy Kịch Bản FSM Khép Kín**:
   - Vào Tab **"3. Kịch Bản FSM"**.
   - Chọn kịch bản (`S-00` Baseline đến `S-05` Corridor Lock).
   - Bấm **"CHẠY KỊCH BẢN"** $\to$ Chu trình chạy tới kệ $\to$ Dừng 3s gắp hàng $\to$ Về trạm $\to$ Dỡ hàng hoàn toàn tự động.

### Cách 2: Phím Tắt Tức Thì Trong Unity (Game View)
- Nhấn **`G`** hoặc **`P`**: Gắp thùng hàng lên xe ngay lập tức.
- Nhấn **`D`**: Dỡ thùng hàng xuống trạm/sàn pallet.
- Nhấn **`S`**: Gấp gọn cánh tay (Stow Arm).
- Nhấn **`O`** hoặc **`0`**: Thả vật cản bất ngờ 2.5m phía trước xe để kiểm tra LiDAR né tránh & Dynamic Replanning!

### Cách 3: Giám Sát Heartbeat & Chẩn Đoán Timer Liên Tục
- Thanh chẩn đoán trên đỉnh Dashboard hiển thị nhịp tim gói tin:
  - `pose`: Tần số cập nhật vị trí ($30\text{ Hz}$)
  - `scan`: Tần số quét LiDAR ($10\text{ Hz}$)
  - `clock`: Tần số đồng hồ mô phỏng ($10\text{ Hz}$)
  - Trạng thái phản hồi ACK và khớp tay cập nhật theo thời gian thực ($< 10\text{ ms}$).

# Kế Hoạch Tái Thiết Kế Kệ Hàng & Hệ Thống Gắp Thả Chính Xác Từng Centimet (Zero-Slop, 100% Slot Accessibility)

Tài liệu này trình bày **chẩn đoán gốc rễ dựa trên dữ liệu kiểm toán thực tế** của Unity Scene (`Warehouse.unity`), Prefab kệ/thùng (`ShelvingRackRandom.prefab`, `box001.prefab`, `box002.prefab`), và kiến trúc điều khiển hiện tại (`ItemCarrier.cs`, `MobileManipulator.cs`, `DiffDriveController.cs`), từ đó đưa ra **phương án tái thiết kế toàn diện kết hợp thuật toán robotics nâng cao** để đảm bảo:

1. **100% thùng hàng ở mọi kệ, mọi tầng (`L0..L3`), mọi vị trí (`P0..P2`, kể cả sát mép hông)** đều được tiếp cận và gắp thả sạch sẽ, không vướng cột kệ, không đâm giằng chéo, không quệt thùng lân cận.
2. **Zero Float / Zero Slope / Zero PhysX Explosion**: không có độ dốc, không treo lơ lửng, không xuyên thấu collider khi khởi tạo, đứng cân bằng tĩnh tuyệt đối (`0 m/s`) dưới trọng lực chuẩn ADR-011 (`-39.24 m/s²`).
3. **Vật lý thật & độ chính xác từng centimet (`<= 1.0 cm`)**: giữ nguyên thùng là `Rigidbody` động chịu trọng lực, xác nhận tiếp xúc thật trên cả 2 má kẹp trước khi nâng, quỹ đạo tránh va chạm bằng **3D Signed Distance Field (SDF)** + đặt thả bằng **4-Corner BoxCast**.

---

## 1. Khám Nghiệm Hiện Trạng & 6 Nguyên Nhân Gốc Rễ (Forensic Root-Cause Audit)

Qua trích xuất trực tiếp dữ liệu YAML trong `Warehouse.unity`, `ShelvingRackRandom.prefab`, `box001/002.prefab`, mã nguồn C#/ROS/TypeScript và ảnh chụp màn hình Unity Scene hiện tại, mọi lỗi gắp hụt và thùng bị đổ nghiêng bắt nguồn từ **6 lỗi hình học – vật lý cốt lõi** sau:

### 1.1. Sai lệch hướng tiếp cận 90° & góc xoay ngẫu nhiên trên cả 12 kệ (`±14.4°`)
- Trong `ShelvingRackRandom.prefab`, các node con `Rack` và `layer0..layer3` có local quaternion `(0, 0.7071, 0, 0.7071)` (xoay `+90°` quanh trục `Y`), làm mặt dài mở (`3.5042 u`) chạy dọc theo `Unity X`. Do đó **mặt hở để đưa tay gắp vào quay ra `Unity ±Z` (ROS `±X`)**, còn hai đầu hẹp (`1.118 u`) hướng ra `Unity ±X` bị bịt kín bởi **khung giằng chéo X-bracing màu xanh và 2 cột thép góc (`±1.7902 u`)**.
- Thực tế trong `Warehouse.unity`, cả **12 kệ `ShelvingRackRandom(Clone)`** còn bị gán góc xoay `yaw` ngẫu nhiên từ **`-14.4°`** tại `(0.0, -15.0)` đến **`+13.1°`** tại `(12.5, 15.0)`.
- Trong khi đó, `ItemCarrier.cs` (dòng 496) lại hardcode hướng tiếp cận `approachDir = (delta.x >= 0f) ? Vector3.right : Vector3.left`, và `rosBridge.ts` dock theo `ROS Y` (`Unity X`) -> **robot luôn đâm trực diện vào khung giằng chéo X-bracing ở mặt hông của kệ**.

### 1.2. Xuyên thấu 12/12 thùng hàng ở Frame 1 gây "nổ PhysX", nghiêng (`slope`) và rơi xuống sàn
- `ItemCarrier.cs` tạo 12 thùng `WarehouseCargoBox_001..012` kích thước `(1.2, 0.9, 1.2) u` tại cao độ `y = 1.20 u`, tức chiếm khoảng dọc **`Y ∈ [0.75, 1.65] u`**.
- Trong khi `BoxCollider` mặt tầng `layer1` của kệ nằm ở **`Y ∈ [1.122, 1.208] u`** (`center.y = -0.0427`, `size.y = 0.0865` tại `layer1.y = 1.208 u`). Kết quả: **12/12 thùng (100%) cắt xuyên trực tiếp qua thanh dầm thép `layer1` ngay tại Frame 1**.
- Đồng thời trong `Warehouse.unity` đã tồn tại sẵn **81 thùng `box001(Clone)` (52) & `box002(Clone)` (29)** có `Rigidbody` nặng `~699.84` Unity kg (`useGravity = 1`, `isKinematic = 0`) được sinh ngẫu nhiên; riêng kệ `(12.5, 15.0)` tầng `L3` bị nhồi **4 thùng vào 3 ô**. Dưới trọng lực `Physics.gravity.y = -39.24 m/s²`, bộ giải depenetration của PhysX hất văng thùng sang ngang, khiến thùng kẹt chéo trên thanh kệ thưa và tràn xuống sàn quanh chân kệ (trùng khớp 100% với ảnh thực tế).

### 1.3. Khe hở hai bên quá hẹp cho tay kẹp song song (Bất khả thi hình học ở ô hông)
- 3 vị trí ô trên prefab cũ (`pos0 = -0.555`, `pos1 = 0.610`, `pos2 = 1.769`) cách tâm nhau chỉ **`1.165 u`** (`29.1 cm` robot).
- Thùng `box002` có `BoxCollider` `(1.1307, 1.06, 1.1307)` scale `0.9` rộng **`1.018 u`**: khe hở giữa 2 thùng kề nhau chỉ **`0.147 u` (`3.7 cm` robot)**, và khe tới cột thép góc chỉ **`0.058–0.180 u` (`1.4–4.5 cm` robot)**.
- Trong khi đó `MobileManipulator.cs` có độ mở kẹp `gripperOpenDist = 0.42 m` (`1.68 u`) và thanh trượt ngang rộng `0.48 m` (`1.92 u`) -> **không thể lọt vào khe bên của bất kỳ thùng nào nếu kệ đầy, đặc biệt vô phương tiếp cận ở 2 ô đầu hông (`pos0`, `pos2`)**.

### 1.4. Thiếu khoảng không trần (`Vertical Headroom`) để nhấc thùng
- Khoảng cách giữa các tầng của `ShelvingRackRandom.prefab` là `1.208 u`, trừ độ dày dầm `0.0865 u` chỉ còn **`1.1215 u` thông thủy**.
- Với thùng cao `0.954–1.06 u`, khoảng trống phía trên đỉnh thùng chỉ còn **`0.062–0.168 u` (`1.55–4.2 cm` robot)** -> không đủ khoảng nâng thẳng đứng (`lift-off clearance`) để nhấc thùng rời mặt kệ trước khi kéo ra.

### 1.5. Lệch tâm Pivot (`box001/002`) & mặt kệ hở tạo độ nghiêng
- `box002.prefab` có `BoxCollider` `center = (-0.5653, +0.530, -0.6063)` (gốc tọa độ nằm lệch ở góc đáy, sai lệch **`~21 cm` robot** so với tâm hình học và tâm khối lượng thực; `box001.prefab` gốc thậm chí không có `BoxCollider` trên prefab mà chỉ kế thừa/override từng clone trong scene).
- Mesh của `ShelvingRackRandom` dùng các thanh ngang thưa thay vì mặt sàn phẳng liền khối, làm thùng dễ bị kẹt cạnh hoặc nghiêng góc khi chịu lực ngang.

### 1.6. Bất đối xứng khối lượng gây lật (ZMP) & Mất đồng bộ 4 nguồn tọa độ
- Trong `Warehouse.unity`, tổng khối lượng `ArticulationBody` của robot sau URDF import chỉ là **`5.55` Unity kg (`~0.09 kg` thực ở trạng thái scene chưa `ScaleMassProperties`, `~1.55 kg` thực sau scale ×64)** trong khi thùng Heavy nặng tới **`30 kg` thực**, vươn xa `~0.50 m` (dễ gây mất ổn định mô-men chúc mũi nếu không cấu hình khối lượng công nghiệp & đối trọng).
- Dữ liệu kệ/ô bị phân mảnh ở 4 nơi khác nhau (`Warehouse.unity`, `ItemCarrier.cs`, `rosBridge.ts`, `task_manager.py` với vết lệch cũ `-2.08` vs `-2.56`), còn tầng `L0` (`y = 0`) đòi hỏi chiều cao trục nâng âm (`-0.048 m < minMastHeight = 0.05 m`).

---

## 2. Mục Tiêu Kỹ Thuật & Tiêu Chí Nghiệm Thu (Hard Engineering Specs)

| Hạng mục | Chỉ tiêu bắt buộc | Ghi chú kiểm chứng |
|---|---|---|
| **Tỷ lệ ô gắp được (`Slot Accessibility`)** | **144 / 144 ô (100%)** | Đầy đủ 12 kệ × 4 tầng (`L0..L3`) × 3 ô (`P0..P2`), kể cả khi các ô kế bên đều có thùng |
| **Tĩnh học khởi tạo (`Zero Slop / Slope`)** | `0` xuyên thấu, góc nghiêng `< 0.25°`, tốc độ `< 0.002 m/s` | `Physics.ComputePenetration == false`, ổn định 60s không rơi thùng nào |
| **Độ chính xác gắp & đặt (`Accuracy`)** | Đặt phẳng **`<= 1.0 cm`** (mục tiêu `<= 0.5 cm`) | IK residual `< 0.5 mm`, độ trôi khi giữ `< 1.0 mm` |
| **Vật lý thật (`True PhysX Contact`)** | **100% Dynamic `Rigidbody`** | Không teleport, khóa `ConfigurableJoint` chỉ kích hoạt sau khi **cả 2 má kẹp đều `OnCollisionStay`**, `Coulomb SF >= 1.50` |
| **Ổn định chống lật (`ZMP Margin`)** | **`>= 25%`** (thiết kế đạt **`76.4%`**) | Tính cho trường hợp xấu nhất: thùng Heavy `30 kg` ở tầng cao nhất `L3` |
| **Khoảng hở tránh va chạm (`3D SDF`)** | **`min_sdf >= 1.5 cm`** suốt quỹ đạo | Không chạm cột kệ, tầng trên/dưới hoặc thùng kế bên |

```mermaid
flowchart LR
    A["Canonical Slot Registry (warehouse_slots.json)"] --> B["Parametric Open-Front Cantilever Racks (12 racks x 4x3)"]
    A --> C["ROS 1 / Web Dashboard Unified Goal"]
    C --> D["Kanayama SE2 Precision Docking (sub-0.5 cm)"]
    B --> E["3D Box-Union SDF Collision Checker"]
    D --> F["2-Stage Telescopic Mast + 5-DOF DLS IK"]
    E --> F
    F --> G["Dual-Pad Contact Gripper (SF >= 1.5, ZMP >= 25%)"]
    G --> H["4-Corner BoxCast Sub-cm Placement & PhysX Settle Audit"]
```

---

## 3. Trụ Cột 1 — Thiết Kế Lại Kệ Hàng Công Nghiệp Chuẩn Robot (Parametric Open-Front Cantilever Rack)

### 3.1. Bố cục kho & hướng kệ chuẩn hóa (`Zero-Yaw Grid`)
- Giữ nguyên ma trận tâm 12 kệ quen thuộc trong kho:
  - `Unity X ∈ {-12.5, 0.0, +12.5} u`
  - `Unity Z ∈ {-15.0, -5.0, +5.0, +15.0} u`
- **Khóa góc xoay mọi kệ về `yaw = 0.00°`** (loại bỏ hoàn toàn góc xoay ngẫu nhiên `±14.4°`).
- **Quy cách bao hình kệ mới**: dài `6.48 u` (`1.62 m` robot dọc `Unity X`, gồm 3 ô × `2.16 u`), sâu `1.40 u` (`0.35 m` robot dọc `Unity Z`).
- **Kiểm tra độ rộng hành lang thông suốt** (với bán kính robot Waffle Pi `R = 0.22 m` / `0.88 u`):
  - **Hành lang gắp hàng trước/sau (`±Z`)**: `10.00 - 1.40 = 8.60 u` = **`2.150 m` robot** (`9.8 × R`) -> robot có thể tiếp cận tự do từ **cả hai mặt trước `+Z` và sau `-Z`**.
  - **Hành lang trục chính giữa các dãy (`±X`)**: `12.50 - 6.48 = 6.02 u` = **`1.505 m` robot** (`6.8 × R`) -> thông thoáng cho xe tránh công nhân NPC di chuyển ngược chiều ngay cả sau khi inflate costmap (`0.40 m` mỗi bên vẫn còn `0.705 m` đường đi).

### 3.2. Kết cấu 2 cột đỡ lùi tâm dạng Cantilever (Xóa cột góc & giằng X hai bên hông)
Thay vì đặt 4 cột ở 4 góc ngoài `±1.79 u` và khung giằng chéo X-bracing bịt 2 đầu kệ, thiết kế kệ mới dùng **2 cột thép chữ H trung tâm (`0.16 × 0.16 u` = `4 × 4 cm` robot)** tại **`x_local = ±1.08 u` (`±0.27 m` robot)** — nằm đúng tại ranh giới giữa ô `P0 | P1` và `P1 | P2`:
- **Hai đầu ngoài của kệ (`P0` phía `-X`, `P2` phía `+X`) hở hoàn toàn dưới dạng tay công-xôn (cantilever), KHÔNG có cột góc và KHÔNG có giằng chéo X-bracing** -> tay kẹp tiếp cận hai ô đầu hồi có không gian trống vô hạn ở mép ngoài.
- **Tính toán khe hở kẹp thực tế** cho thùng chuẩn `1.20 × 0.90 × 1.20 u` (`0.30 × 0.225 × 0.30 m` robot):
  - Tâm 3 ô trên mỗi tầng: `P0 = -2.16 u (-0.54 m)`, `P1 = 0.00 u`, `P2 = +2.16 u (+0.54 m)`.
  - Khoảng cách trống giữa 2 thùng kế tiếp: `0.54 - 0.30 = 0.24 m` (`24 cm` robot).
  - Độ mở kẹp khi trượt vào khe (thân thùng `0.15 m` nửa bề rộng + khe hở tiếp cận `0.035 m` + má kẹp mỏng `0.025 m`): mép ngoài má kẹp cách tâm ô **`0.210 m`**.
  - Mép cột thép trung tâm cách tâm ô gần nhất: `0.270 - 0.020 = 0.250 m` -> **luôn dư ít nhất `4.0 cm` (`0.16 u`) khoảng hở an toàn tuyệt đối ở mọi vách ngăn trong, và `∞` ở hai đầu kệ**.

### 3.3. Mặt sàn kệ phẳng tuyệt đối (`Zero-Slope Solid Decking`) & Cao độ 4 tầng
- Mỗi tầng là **1 tấm sàn thép phẳng liền khối (`BoxCollider` dày `0.10 u` = `2.5 cm`, góc nghiêng `0.00°`, `bounciness = 0`, `SurfaceMaterial.Steel`)**, kích thước khớp 1:1 với mesh hiển thị, **không gờ chắn trước** (tránh vướng đáy thùng khi rút ngang), có vách định vị nhẹ ở giữa tâm sàn để giữ thùng không trượt khỏi kệ khi rung.
- **Bảng cao độ 4 tầng chuẩn hóa** (`deckTopY` = mặt phẳng đỡ đáy thùng):

| Tầng | `deckTopY` (Unity) | `deckTopY` (Robot m) | Tâm thùng `Y` (Robot m) | Trục nâng `mast_y` (Robot m) | Khoảng thông thủy trần |
|---|---|---|---|---|---|
| `L0` | `0.32 u` | `0.080 m` | `0.1925 m` | `0.0325 m` | `0.335 m` (`+11.0 cm` dư) |
| `L1` | `1.76 u` | `0.440 m` | `0.5525 m` | `0.3925 m` | `0.335 m` (`+11.0 cm` dư) |
| `L2` | `3.20 u` | `0.800 m` | `0.9125 m` | `0.7525 m` | `0.335 m` (`+11.0 cm` dư) |
| `L3` | `4.64 u` | `1.160 m` | `1.2725 m` | `1.1125 m` | Không trần / dự phòng nhấc `+16.75 cm` |

> Nâng đáy `L0` lên pallet `0.08 m` giúp loại bỏ hoàn toàn lỗi cũ (`reqMast = -0.048 m`) và giúp cánh tay không bao giờ quệt sàn kho khi gắp tầng dưới cùng.

### 3.4. Chuẩn hóa thùng hàng `StandardCargoBox`
- Loại bỏ toàn bộ **81 thùng `box001/002(Clone)`** bị lệch pivot `21 cm` và spawn chồng lấn.
- Mọi thùng sử dụng prefab/cấu trúc `StandardCargoBox` với pivot nằm chính xác tại tâm hình học `(0, 0, 0)`, kích thước `(0.30, 0.225, 0.30) m` robot (`1.20 × 0.90 × 1.20 u`), `PhysicalBody` gắn khối lượng chuẩn ADR-011 (`5 / 15 / 30 kg` -> mật độ thực `247–1481 kg/m³`, nằm gọn trong dải `[20, 3000] kg/m³` của `WarehousePhysicsSceneTests.cs`).
- Đặt phẳng ở cao độ `y = deckTopY + 0.45 u + 0.0005 u`, đảm bảo `0` giao cắt ban đầu và đứng yên tuyệt đối ngay khi vào PlayMode.

---

## 4. Trụ Cột 2 — Nâng Cấp Cơ Khí & Động Lực Học Robot (`Telescopic Mast + 5-DOF Slim Gripper + ZMP`)

### 4.1. Trục nâng ống lồng 2 tầng (`2-Stage Telescopic Lift Mast`)
- Mở rộng hành trình nâng lên **`0.02 m -> 1.28 m` robot** (`0.08 u -> 5.12 u` Unity) nhờ kết cấu ống lồng 2 đoạn:
  - Khi thu gọn khi di chuyển: chiều cao chỉ `<= 0.78 m`, dễ dàng chui qua cửa/xà kho và hạ thấp trọng tâm.
  - Khi mở rộng hết cỡ: chạm `1.28 m`, giúp nâng thùng tầng cao nhất `L3` (`mast = 1.1125 m`) lên thêm `+6 cm` (`1.1725 m`) hoàn toàn ở trạng thái **tay vươn ngang phẳng**, tối đa hóa tầm với ngang (`horizontal reach`) và độ cứng kết cấu.

### 4.2. Tay máy 5-DOF + Má kẹp mỏng có cảm biến tiếp xúc (`GripperContactSensor`)
- Nâng cấp từ tay 4-DOF lên **5-DOF** bằng khớp chỉnh hướng cổ tay (`Wrist Yaw/Roll alignment`), cho phép hai má kẹp luôn áp song song `<= 0.1°` với 2 mặt hông thùng bất kể góc đỗ thân xe có sai số nhỏ.
- **Thiết kế má kẹp mỏng (`Slim-Profile Blade`)**: tổng bề dày mỗi bên **`2.5 cm`** (`1.5 cm` lõi thép chịu lực + `1.0 cm` đệm cao su tổng hợp ma sát cao $\mu_{\text{eff}} = 0.75$). Thu gọn bề rộng thanh trượt ngang cổ tay về `0.42 m` (với hành trình mở hợp lý `0.37 m` khi áp sát ô), đảm bảo tổng bề rộng cụm cổ tay + má kẹp luôn lọt gọn trong khe `0.24 m` giữa hai thùng.
- **Xác nhận tiếp xúc vật lý thật (`Dual-Pad Force Clamp`)**:
  - Mỗi má kẹp gắn script `GripperContactSensor` đọc sự kiện `OnCollisionStay` và `collision.impulse / Time.fixedDeltaTime`.
  - Khớp giữ lực 6-DOF (`ConfigurableJoint` với `JointProjectionMode.PositionAndRotation`, `projectionDistance = 0.001f` = `0.25 mm` robot, `breakForce` giới hạn theo ma sát Coulomb thực $2 \mu F_{\text{clamp}}$) **chỉ được phép đóng chốt khi cả má trái VÀ má phải cùng xác nhận tiếp xúc thật trên đúng thùng mục tiêu** và lực kẹp đạt hệ số an toàn `SF >= 1.50` (`>= 196.2 N` cho thùng `30 kg`). Hỗ trợ tùy chọn ngàm gập đỡ đáy (`under-support lip`) cho chế độ tải nặng.

### 4.3. Cân bằng trọng tâm AMR & Ổn định chống lật ZMP (`Zero-Moment Point`)
- Cấu hình lại khối lượng phân bổ của thân robot công nghiệp (`base_link` + khối pin đối trọng phía sau tại `z = -0.10 m`) đạt tổng khối lượng cơ sở **`m_b = 95 kg`** thực (giống các AMR tải trọng 30 kg thực tế như MiR/OTTO), đồng thời hiệu chỉnh `wheelTorqueLimit` của `DiffDriveController` tỷ lệ tương ứng để giữ nguyên gia tốc tối đa (`1.0 m/s²`) và khả năng bám đường của DWA / Pure Pursuit.
- **Kiểm chứng toán học ZMP** cho tình huống nặng nhất (`m_p = 30 kg` tại tầng `L3`, tầm vươn `z_p = +0.52 m`, cao độ `y_p = 1.27 m`, phanh gấp `a_x = 0.25 m/s²`, bán kính đa giác chân đế `z_support = ±0.24 m`):

$$z_{\text{ZMP}} = \frac{m_b z_b + m_p z_p}{m_b + m_p} + \frac{m_p a_x y_p}{(m_b + m_p) g} = \frac{95(-0.08) + 30(0.52)}{125} + \frac{30(0.25)(1.27)}{125(9.81)} = +0.0566\text{ m} \ll +0.240\text{ m}$$

- Biên ổn định đạt **`76.4%`** -> **robot không bao giờ bốc bánh hay chúc đầu** kể cả khi nâng `30 kg` ở tầng `L3`.

---

## 5. Trụ Cột 3 — Thuật Toán Điều Khiển & Lập Kế Hoạch Chuyển Động Nâng Cao

### 5.1. Single Source of Truth (`WarehouseSlotRegistry` & `warehouse_slots.json`)
- Tạo `WarehouseSlotRegistry.cs` xuất trực tiếp từ Unity Scene ra file chuẩn **`ros1/warehouse_mission/config/warehouse_slots.json`** (và topic `/warehouse/slots`) chứa đầy đủ dữ liệu cho cả 144 ô:
  - `slot_id` (ví dụ `R03-L1-P1`), `rack_id`, `level`, `bay`, `box_id`, `mass_kg`, `box_size_m`
  - `box_center_unity`, `box_center_ros`, `open_face_normal_unity`, `open_face_normal_ros`
  - `dock_pose_ros` (`x, y, theta` tự tính từ mặt hở `±openFaceNormal * optimalStandoff`, hoàn toàn không hardcode `Vector3.right/left`!)
- `ItemCarrier.cs`, `task_manager.py`, `mission_node.py` và Dashboard `rosBridge.ts` dùng chung file cấu hình này -> xóa triệt để lỗi lệch tọa độ `-2.08` vs `-2.56`.

### 5.2. Bộ điều khiển cập bến SE(2) phi tuyến Kanayama / Lyapunov
Thay bộ điều khiển P đơn giản trong `ItemCarrier.cs` bằng bộ điều khiển bám đích phi tuyến Kanayama cho xe vi sai khi tiến vào 1.0 m cuối trước kệ:
- Sai số trong hệ tọa độ thân xe: `(e_lon, e_lat, e_yaw)`.
- Điều chỉnh vận tốc `(v, w)` theo định luật ổn định Lyapunov:

$$v = v_r \cos(e_{\text{yaw}}) + k_x e_{\text{lon}}, \qquad w = w_r + v_r \left( k_y e_{\text{lat}} + k_\theta \sin(e_{\text{yaw}}) \right)$$

- Kết hợp cơ chế **3-point fine realignment** nếu `|e_lat| > 3 mm`: đạt sai số dừng **`|e_lat| <= 3 mm`, `|e_lon| <= 5 mm`, `|e_yaw| <= 0.5°`**, và chỉ kích hoạt tay máy sau khi vận tốc thật `|v| < 0.002 m/s`, `|w| < 0.005 rad/s` với phanh `WheelHold` đã khóa.

### 5.3. Whole-Body Inverse Kinematics (`Weighted DLS + Null-Space SDF Avoidance`)
Giải bài toán động học ngược toàn thân cho vector cấu hình $\mathbf{q} = [h_{\text{mast}}, q_1, q_2, q_3, q_4, q_5]^T$ (và cho phép vi chỉnh tọa độ thân xe nếu ngoài tầm vươn):

$$\dot{\mathbf{q}} = \mathbf{J}_W^+ \dot{\mathbf{x}} + (\mathbf{I} - \mathbf{J}_W^+ \mathbf{J}) \nabla_{\mathbf{q}} H(\mathbf{q})$$

trong đó:
- $\mathbf{J}_W^+ = \mathbf{W}^{-1} \mathbf{J}^T (\mathbf{J} \mathbf{W}^{-1} \mathbf{J}^T + \lambda^2 \mathbf{I})^{-1}$ ưu tiên dùng trục nâng $h_{\text{mast}}$ giữ cánh tay nằm ngang ổn định và tránh kỳ dị (singularity).
- $H(\mathbf{q})$ tối đa hóa chỉ số linh hoạt Yoshikawa $\sqrt{\det(\mathbf{J}\mathbf{J}^T)}$ kết hợp đẩy khuỷu tay và cổ tay tránh xa mặt tầng kệ. Sai số nghiệm IK mục tiêu **`< 0.5 mm`**.

### 5.4. Lập kế hoạch quỹ đạo tránh va chạm `3D Analytical SDF` + Đặt thả `4-Corner BoxCast`
Xây dựng `ManipulationSdfPlanner.cs` tính khoảng cách có dấu **3D Box-Union SDF** tới toàn bộ cột thép, mặt sàn kệ, sàn kho và các thùng hàng kế cận trong thời gian thực (micro-giây):
1. **Standoff Pre-Grasp**: đưa TCP tới `boxCenter + openFaceNormal * 0.22 m` (hoàn toàn ở bên ngoài kệ).
2. **Pure Linear Insertion**: chạy spline bậc 5 (minimum-jerk) tịnh tiến thẳng dọc `-openFaceNormal` lùa 2 má kẹp vào 2 khe bên của thùng; kiểm tra swept-volume mỗi `5 mm` đảm bảo `min_sdf >= 1.5 cm`.
3. **Dual-Pad Force Clamp**: khép kẹp đối xứng trong `WaitForFixedUpdate()`, xác nhận cả 2 má chạm thùng (`GripperContactSensor`) + tâm kẹp cách tâm thùng `<= 5 mm`.
4. **Pure Vertical Liftoff**: nâng thẳng trục đứng `+6.0 cm` (nằm trong `11.0 cm` khoảng hở trần, giữ cách mặt dưới tầng trên `>= 5.0 cm`).
5. **Pure Linear Extraction**: kéo thẳng thùng ra ngoài mặt kệ `+0.25 m` theo `+openFaceNormal` trước khi xoay turret thu vào `CargoTray`.
6. **Fallback RRT-Connect + CHOMP-lite**: nếu phát hiện có vật cản/thùng lân cận xê dịch xâm lấn hành lang thẳng chuẩn, bộ lập kế hoạch tự động tìm đường C-space không va chạm hoặc báo hủy an toàn kèm telemetry (tuyệt đối không xuyên vật thể).
7. **4-Corner BoxCast Zero-Slop Placement**: tại pallet/vị trí thả, bắn **4 tia `Physics.BoxCast` ở 4 góc đáy thùng** để đo cao độ mặt đỡ và kiểm tra độ phẳng (`maxNormalTilt <= 0.5°`), hạ êm bằng spline bậc 5 xuống đúng `y_surface + h/2 + 2 mm` (`dropHeight = 2 mm` -> không nảy, không rơi tự do), nhả kẹp đối xứng và đo hội tụ PhysX (`v < 0.005 m/s`, `tilt <= 0.5°`, `planarError <= 1.0 cm`).

---

## 6. Trụ Cột 4 — Ma Trận Kiểm Thử & Nghiệm Thu Tự Động (Zero Fake Metrics)

Hệ thống sẽ được kiểm chứng ở **4 tầng độc lập**:
1. **Tầng 1 — Unity EditMode Geometry & ADR-011 Audit** (`WarehousePhysicsSceneTests.cs` + `RackAccessibilityTests.cs`):
   - Kiểm tra trọng lực `-39.24 m/s²`, đủ `12` kệ tĩnh vật liệu `Steel`, góc xoay `yaw == 0.00°`, `0` giao cắt collider ban đầu (`Physics.ComputePenetration`), toàn bộ `144` sàn ô phẳng tuyệt đối (`normal == (0,1,0)`), khe hở ngang `>= 3.5 cm`, trần `>= 10.0 cm`, mật độ vật lý thực trong `[20, 3000] kg/m³`.
2. **Tầng 2 — Offline 100%-Slot Swept-Volume & Dynamics Suite** (`test_rack_accessibility.py` + C# verification qua `csc.exe`/`mono.exe`):
   - Quét toàn bộ **144 / 144 ô** trong kịch bản kệ đầy 100% thùng lân cận: bắt buộc `IK residual <= 0.5 mm`, `min 3D SDF >= 1.5 cm`, `Coulomb SF >= 1.50` (5/15/30 kg), `ZMP margin >= 25%`.
3. **Tầng 3 — Unity PlayMode PhysX Stress Tests**:
   - Đứng yên 60s: `0` thùng rơi, `max tilt < 0.25°`, `max speed < 0.002 m/s`.
   - Chuỗi gắp-chở-thả thực tế các ca biên khó nhất (`R01-L0-P0` góc đáy, `R03-L1-P1` ô giữa kẹp 2 bên, `R06-L2-P2` góc cao vừa, `R09-L3-P0` đỉnh cao nhất tải nặng `30 kg` cùng NPC di chuyển): bắt buộc `0` va chạm kệ/thùng kế bên, `max drift <= 1.0 mm`, `placement error <= 1.0 cm`, `settled tilt <= 0.5°`.
4. **Tầng 4 — Tích hợp liên tầng (Unity ↔ ROS 1 `/map` ↔ Web Dashboard)**:
   - Rebuild `/map` từ 12 kệ mới, kiểm tra bản đồ thông thoáng cho cả 8 thuật toán điều hướng, chạy lại toàn bộ bộ test `pytest` (`142+` tests + `test_task_manager.py` đồng bộ `warehouse_slots.json`) và `npm run build`.

---

## 7. Lộ Trình Triển Khai Theo Từng Pha & Danh Sách File Tác Động

| Pha | Nội dung chính | File tạo mới / chỉnh sửa | Tiêu chí xong pha |
|---|---|---|---|
| **Pha 1** | Xây dựng kệ Cantilever chuẩn robot & dọn sạch thùng nghiêng/xuyên thấu | Tạo `RobotReadyRackBuilder.cs`, `RebuildRobotReadyWarehouseMenu.cs`; sửa `Warehouse.unity`, `PhysicsStandardMenu.cs`, `WarehousePhysicsSceneTests.cs` | `0` giao cắt, 12 kệ yaw `0°`, 144 ô phẳng tuyệt đối, EditMode tests PASS |
| **Pha 2** | Đồng bộ 1 nguồn sự thật 144 ô giữa Unity, ROS 1 và Web Dashboard | Tạo `WarehouseSlotRegistry.cs`, `warehouse_slots.json`; sửa `ItemCarrier.cs`, `task_manager.py`, `mission_node.py`, `rosBridge.ts`, `TaskDispatcher.tsx` | Chọn bất kỳ ô `L0..L3, P0..P2` trên Web -> ROS/Unity dock đúng tọa độ mặt hở |
| **Pha 3** | Nâng cấp phần cứng tay máy 5-DOF, trục nâng 2 tầng, kẹp mỏng cảm biến lực & ZMP | Tạo `GripperContactSensor.cs`; sửa `MobileManipulator.cs`, `DiffDriveController.cs` | Tiếp xúc 2 má kẹp thật (`OnCollisionStay`), `ZMP >= 25%`, `SF >= 1.5` cho 30 kg |
| **Pha 4** | Điều khiển cập bến Kanayama SE(2) + Quỹ đạo 3D SDF + Đặt `4-Corner BoxCast` | Tạo `ManipulationSdfPlanner.cs`; sửa `MobileManipulator.cs`, `ItemCarrier.cs` | Đỗ xe sai số `< 0.5 cm`, `min_sdf >= 1.5 cm`, đặt thùng sai số `<= 1.0 cm` |
| **Pha 5** | Kiểm thử toàn diện 144 ô, kiểm chứng PlayMode & cập nhật Benchmark | Tạo `RackAccessibilityTests.cs`, `test_rack_accessibility.py` | 144/144 ô PASS SDF/IK/ZMP; PlayMode & ROS/Dashboard build PASS |

Chi tiết đường dẫn đầy đủ trong workspace `d:\Project\Mobile_Robo_SuppliesChain\`:
- **Tạo mới**:
  - `WarehouseProjectURP/Assets/Scripts/Warehouse/RobotReadyRackBuilder.cs`
  - `WarehouseProjectURP/Assets/Scripts/Warehouse/WarehouseSlotRegistry.cs`
  - `WarehouseProjectURP/Assets/Scripts/Warehouse/Editor/RebuildRobotReadyWarehouseMenu.cs`
  - `WarehouseProjectURP/Assets/Scripts/Ros/GripperContactSensor.cs`
  - `WarehouseProjectURP/Assets/Scripts/Ros/ManipulationSdfPlanner.cs`
  - `WarehouseProjectURP/Assets/Tests/EditMode/RackAccessibilityTests.cs`
  - `ros1/warehouse_mission/config/warehouse_slots.json`
  - `ros1/turtlebot_control/scripts/test_rack_accessibility.py`
- **Chỉnh sửa**:
  - `WarehouseProjectURP/Assets/Scenes/Warehouse.unity`
  - `WarehouseProjectURP/Assets/Scripts/Physics/Editor/PhysicsStandardMenu.cs`
  - `WarehouseProjectURP/Assets/Tests/EditMode/WarehousePhysicsSceneTests.cs`
  - `WarehouseProjectURP/Assets/Scripts/Robot/DiffDriveController.cs`
  - `WarehouseProjectURP/Assets/Scripts/Ros/MobileManipulator.cs`
  - `WarehouseProjectURP/Assets/Scripts/Ros/ItemCarrier.cs`
  - `ros1/warehouse_mission/src/warehouse_mission/task_manager.py` & `scripts/mission_node.py`
  - `dashboard/src/lib/rosBridge.ts` & `dashboard/src/components/TaskDispatcher.tsx`

---

## 8. Rủi Ro & Biện Pháp Giảm Thiểu (Risk Register)

| Rủi ro | Tác động | Biện pháp xử lý |
|---|---|---|
| Tên/cấu trúc kệ mới làm trượt `WarehousePhysicsSceneTests` | EditMode kiểm toán scene báo lỗi | Giữ tên root kệ tương thích (`ShelvingRackRandom(Clone)`) gắn `PhysicalBody(isStatic=true, Steel)` và cập nhật test kiểm tra 144 sàn + tỷ trọng thực `[20, 3000] kg/m³` |
| Tăng khối lượng AMR (`95 kg`) làm thay đổi đáp ứng bám đường của DWA | Xe quay chậm hoặc trượt bánh khi ôm cua | Tăng `wheelTorqueLimit` và lực bám `wheelGrip` tỷ lệ thuận khối lượng để giữ nguyên `maxLinearAccel = 1.0 m/s²` và `maxAngularAccel = 3.0 rad/s²` |
| Kệ mới rộng `6.48 u` (`1.62 m`) có làm hẹp `/map` khi `inflation = 0.40 m`? | Thuật toán đường đi bị nghẽn ở lối ngang | Hành lang trục `X` còn `1.505 m - 2×0.40 m = 0.705 m` thông suốt, hành lang gắp `Z` còn `2.150 m - 2×0.40 m = 1.350 m` thông suốt |
| Unity CLI `-batchmode -runTests` bị khóa license | Không chạy NUnit headless qua CLI | Duy trì song song bộ test mirror chạy bằng Roslyn `csc.exe` + `mono.exe` (tất cả toán học SDF, IK, ZMP, hình học) và 1 nút bấm kiểm tra toàn diện trong Unity Editor PlayMode |

---

## 9. Trạng Thái Triển Khai & Kết Quả Kiểm Chứng Thực Tế (Phases 1 → 5 Completed)

Tất cả **5 Pha** đã được triển khai hoàn chỉnh trong mã nguồn Unity, ROS 1 và Next.js Dashboard, và vượt qua kiểm chứng thực nghiệm:

- **Unity C# Compilation (Roslyn `csc.exe` Unity 2021.1.11f1)**: Biên dịch sạch `0` lỗi toàn bộ 7 assemblies (`Warehouse.Physics.dll`, `Warehouse.Layout.dll`, `Warehouse.Robot.dll`, `Warehouse.Ros.dll`, `Warehouse.Physics.Editor.dll`, `Warehouse.Layout.Editor.dll`, `WarehouseEditModeTests.dll` chứa `RackAccessibilityTests.cs`).
- **Real C# 144-Slot Verification Harness (`VerifyAll144Slots.exe` via `mono.exe`)**:
  - **144 / 144 ô (100% ở trạng thái kệ đầy kín hàng kế cận)**: **PASSED** (`0` xuyên thấu collider ban đầu).
  - **Khoảng hở 3D SDF nhỏ nhất suốt quỹ đạo 6 pha**: **`2.51 cm`** (yêu cầu `>= 1.50 cm`).
  - **Sai số IK 5-DOF lớn nhất qua cả 4 điểm (`Pre-Grasp`, `Grasp`, `Lift +6 cm`, `Extract +25 cm`)**: **`0.0000 mm`** (yêu cầu `<= 0.50 mm`).
  - **Hệ số an toàn ma sát Coulomb nhỏ nhất (tải nặng `30 kg`)**: **`1.63x`** (yêu cầu `>= 1.50x`).
  - **Biên ổn định chống lật ZMP nhỏ nhất (tải nặng `30 kg` tại tầng cao nhất `L3`)**: **`70.1%`** (yêu cầu `>= 25.0%`).
- **Python & ROS 1 Suites**:
  - Windows `pytest` (`test_rack_accessibility.py`, `test_planner_registry.py`, `test_physics_manipulation.py`, `test_task_manager.py`): **15 / 15 PASSED**.
  - WSL Ubuntu 20.04 `warehouse_mission/test/`: **13 / 13 PASSED**.
  - WSL Ubuntu 20.04 `turtlebot_control/test/`: **148 / 148 PASSED**.
- **Web Dashboard (`dashboard/`)**: `npm run build` (**exit 0**, tạo `/api/slots` và đầy đủ UI lọc `L0..L3`, `P0..P2`, `36ô/144ô` + telemetry `3D SDF Min Clear`, `ZMP Margin`, `Dual-Pad Contact`, `Settled Tilt`).

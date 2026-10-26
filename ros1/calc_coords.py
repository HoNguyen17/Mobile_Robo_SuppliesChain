import math

racks = [
    (1, 'B-0001', 'Vi Mạch Điều Khiển', 'R01', 15.0, -12.5, -12.0, 1.20, 15.0, -10.3, 15.0, 90.0),
    (2, 'B-0002', 'Kính Cảm Ứng Quang Học', 'R02', 5.0, -12.5, -12.0, 1.20, 5.0, -10.3, 5.0, 90.0),
    (3, 'B-0003', 'Khối Pin Lithium LiFePO4', 'R03', -15.0, 12.5, 12.0, 1.20, -15.0, 10.3, -15.0, -90.0),
    (4, 'B-0004', 'Cụm Bánh Răng Cơ Khí', 'R04', -5.0, 12.5, 12.0, 1.20, -5.0, 10.3, -5.0, -90.0),
    (5, 'B-0005', 'Hóa Chất Chống Ẩm', 'R05', 15.0, 0.0, 0.5, 1.20, 15.0, 2.2, 15.0, -90.0),
    (6, 'B-0006', 'Cảm Biến LiDAR 2D', 'R06', 5.0, 0.0, 0.5, 1.20, 5.0, 2.2, 5.0, -90.0),
    (7, 'B-0007', 'Vi Xử Lý Jetson Xavier', 'R07', -5.0, 0.0, 0.5, 1.20, -5.0, 2.2, -5.0, -90.0),
    (8, 'B-0008', 'Bộ Hiệu Chuẩn Laser', 'R08', -15.0, 0.0, 0.5, 1.20, -15.0, 2.2, -15.0, -90.0),
    (9, 'B-0009', 'Khớp Robot 4-DOF', 'R09', 15.0, 12.5, 12.0, 1.20, 15.0, 10.3, 15.0, -90.0),
    (10, 'B-0010', 'Cuộn Cáp Robot Chịu Uốn', 'R10', 5.0, 12.5, 12.0, 1.20, 5.0, 10.3, 5.0, -90.0),
    (11, 'B-0011', 'Cụm Kính Stereo Camera', 'R11', -5.0, -12.5, -12.0, 1.20, -5.0, -10.3, -5.0, 90.0),
    (12, 'B-0012', 'Biến Áp Công Nghiệp', 'R12', -15.0, -12.5, -12.0, 1.20, -15.0, -10.3, -15.0, 90.0),
]

for r in racks:
    idx, code, name, rackId, rowZ, colX, sux, suy, suz, dux, duz, dyaw = r
    s_rx = suz / 4.0
    s_ry = -sux / 4.0
    d_rx = duz / 4.0
    d_ry = -dux / 4.0
    # Unity yaw in degrees: 0 = +Z (ROS +X), 90 = +X (ROS -Y, so ROS yaw = -pi/2), -90 = -X (ROS +Y, so ROS yaw = +pi/2)
    # Per RosConversions.cs: ROS yaw = -(UnityYawDeg) * pi / 180
    d_theta = -math.radians(dyaw)
    print(f"{{ id: {idx}, code: '{code}', sku: '...', name: '{name}', rackId: '{rackId}', coord: {{ x: {s_rx:.2f}, y: {s_ry:.2f} }}, dockCoord: {{ x: {d_rx:.2f}, y: {d_ry:.2f}, theta: {d_theta:.2f} }} }},")

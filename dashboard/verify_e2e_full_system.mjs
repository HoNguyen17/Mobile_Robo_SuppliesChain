// Complete E2E integration test between Web Dashboard (WebSocket) -> ROS 1 -> Unity PhysX
const ws = new WebSocket('ws://localhost:9090');

console.log('=== KHỞI ĐỘNG KIỂM TRA ĐIỀU KHIỂN GIAO DIỆN & VẬN HÀNH THỰC TẾ ===');

let initialPose = null;
let currentPose = null;
let pathReceived = null;
let cmdVelCount = 0;
let maxLinVel = 0;
let armStateReceived = null;

ws.onopen = () => {
  console.log('[1. KẾT NỐI] Đã kết nối thành công tới ROSBridge ws://localhost:9090');

  // Subscriptions
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/robot/pose', type: 'geometry_msgs/PoseStamped' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/planned_path', type: 'nav_msgs/Path' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/cmd_vel', type: 'geometry_msgs/Twist' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/sim/arm_state', type: 'std_msgs/String' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/sim/ack', type: 'std_msgs/String' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/nav/leg_result', type: 'std_msgs/String' }));

  // Step 1: Wait 1s for initial pose
  setTimeout(() => {
    if (!currentPose) {
      console.error('[LỖI] Chưa nhận được /robot/pose từ Unity!');
      process.exit(1);
    }
    initialPose = { ...currentPose };
    console.log(`[2. TRẠNG THÁI BAN ĐẦU] Vị trí xe TurtleBot3: (${initialPose.x.toFixed(2)}, ${initialPose.y.toFixed(2)})`);

    // Step 2: Dispatch Goal for Box B-0004 (-1.20, -3.13)
    const targetX = -1.20;
    const targetY = -3.13;
    console.log(`[3. PHÁT LỆNH TỪ DASHBOARD] Điều hướng tới Thùng hàng B-0004 tại (${targetX}, ${targetY})...`);

    ws.send(JSON.stringify({
      op: 'publish',
      topic: '/move_base_simple/goal',
      type: 'geometry_msgs/PoseStamped',
      msg: {
        header: { frame_id: 'map' },
        pose: {
          position: { x: targetX, y: targetY, z: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1.0 }
        }
      }
    }));
  }, 1200);
};

ws.onmessage = (event) => {
  const msg = JSON.parse(event.data);
  if (msg.topic === '/robot/pose') {
    const p = msg.msg.pose.position;
    currentPose = { x: p.x, y: p.y };
  } else if (msg.topic === '/planned_path') {
    pathReceived = msg.msg.poses || [];
    console.log(`[4. QUỸ ĐẠO A* NHẬN ĐƯỢC] Gồm ${pathReceived.length} điểm corners từ astar_planner.`);
  } else if (msg.topic === '/cmd_vel') {
    cmdVelCount++;
    const v = msg.msg.linear?.x || 0;
    const w = msg.msg.angular?.z || 0;
    if (v > maxLinVel) maxLinVel = v;
    if (cmdVelCount % 20 === 1) {
      console.log(`[5. XE ĐANG CHẠY /cmd_vel] v=${v.toFixed(2)} m/s, w=${w.toFixed(2)} rad/s, vị trí hiện tại: (${currentPose.x.toFixed(2)}, ${currentPose.y.toFixed(2)})`);
    }
  } else if (msg.topic === '/sim/arm_state') {
    armStateReceived = msg.msg.data;
  } else if (msg.topic === '/sim/ack') {
    console.log('[ACK TỪ UNITY]:', msg.msg.data);
  } else if (msg.topic === '/nav/leg_result') {
    console.log('[LEG RESULT]:', msg.msg.data);
  }
};

// Monitor for 8 seconds
setTimeout(() => {
  console.log('\n=== KẾT QUẢ KIỂM TRA ĐIỀU KHIỂN THỰC NGHIỆM ===');
  console.log(`- Số gói tin /cmd_vel phát ra: ${cmdVelCount}`);
  console.log(`- Vận tốc tuyến tính tối đa đạt được: ${maxLinVel.toFixed(2)} m/s`);
  if (initialPose && currentPose) {
    const distMoved = Math.hypot(currentPose.x - initialPose.x, currentPose.y - initialPose.y);
    console.log(`- Vị trí ban đầu: (${initialPose.x.toFixed(2)}, ${initialPose.y.toFixed(2)})`);
    console.log(`- Vị trí hiện tại: (${currentPose.x.toFixed(2)}, ${currentPose.y.toFixed(2)})`);
    console.log(`- Khoảng cách robot đã di chuyển thực tế: ${distMoved.toFixed(2)} mét`);
    if (distMoved > 0.3) {
      console.log('===> THÀNH CÔNG: Robot đã thực sự chuyển bánh di chuyển theo lệnh phát từ Web Dashboard!');
    } else {
      console.log('===> CẢNH BÁO: Khoảng cách di chuyển < 0.3m.');
    }
  }
  ws.close();
  process.exit(0);
}, 9000);

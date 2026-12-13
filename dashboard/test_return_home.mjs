const ws = new WebSocket('ws://localhost:9090');

console.log('=== ĐIỀU HƯỚNG VỀ HOME/DROPOFF STATION (5.0, 0.0) ===');

ws.onopen = () => {
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/robot/pose', type: 'geometry_msgs/PoseStamped' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/cmd_vel', type: 'geometry_msgs/Twist' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/nav/leg_result', type: 'std_msgs/String' }));

  setTimeout(() => {
    console.log('[LỆNH VỀ TRẠM] Điều hướng tới (5.0, 0.0)...');
    ws.send(JSON.stringify({
      op: 'publish',
      topic: '/move_base_simple/goal',
      type: 'geometry_msgs/PoseStamped',
      msg: {
        header: { frame_id: 'map' },
        pose: {
          position: { x: 5.0, y: 0.0, z: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1.0 }
        }
      }
    }));
  }, 1000);
};

let count = 0;
ws.onmessage = (event) => {
  const msg = JSON.parse(event.data);
  if (msg.topic === '/cmd_vel') {
    count++;
    if (count % 20 === 1) {
      console.log(`[ĐANG CHẠY VỀ TRẠM] lin: ${msg.msg.linear?.x?.toFixed(2)} m/s, ang: ${msg.msg.angular?.z?.toFixed(2)} rad/s`);
    }
  } else if (msg.topic === '/nav/leg_result') {
    console.log('[KẾT QUẢ ĐÍCH]:', msg.msg.data);
  }
};

setTimeout(() => {
  console.log(`[TỔNG KẾT] Đã nhận ${count} gói cmd_vel.`);
  ws.close();
  process.exit(0);
}, 8000);

const ws = new WebSocket('ws://localhost:9090');

console.log('=== KIỂM TRA LỆNH GẮP HÀNG TỪ DASHBOARD (PHYSX MANIPULATOR) ===');

ws.onopen = () => {
  console.log('[1. KẾT NỐI] Đã kết nối ws://localhost:9090');

  ws.send(JSON.stringify({ op: 'subscribe', topic: '/sim/arm_state', type: 'std_msgs/String' }));
  ws.send(JSON.stringify({ op: 'subscribe', topic: '/sim/ack', type: 'std_msgs/String' }));

  // Gửi lệnh gắp thùng hàng B-0004 (ID 4)
  setTimeout(() => {
    console.log('[2. GỬI LỆNH GẮP] /sim/attach_item (ID: 4)...');
    ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/attach_item',
      type: 'std_msgs/Int32',
      msg: { data: 4 }
    }));
  }, 1000);
};

ws.onmessage = (event) => {
  const msg = JSON.parse(event.data);
  if (msg.topic === '/sim/arm_state') {
    console.log('[TRẠNG THÁI TAY MÁY]:', msg.msg.data);
  } else if (msg.topic === '/sim/ack') {
    console.log('[ACK TỪ UNITY]:', msg.msg.data);
    setTimeout(() => {
      console.log('Hoàn thành kiểm tra lệnh gắp hàng.');
      ws.close();
      process.exit(0);
    }, 1500);
  }
};

setTimeout(() => {
  ws.close();
  process.exit(0);
}, 6000);

// Test WebSocket connection from Node to rosbridge port 9090
const ws = new WebSocket('ws://localhost:9090');

ws.onopen = () => {
  console.log('[CONNECTED] Connected to ws://localhost:9090 successfully!');
  
  // 1. Subscribe to /robot/pose and /planned_path and /cmd_vel
  ws.send(JSON.stringify({
    op: 'subscribe',
    topic: '/robot/pose',
    type: 'geometry_msgs/PoseStamped'
  }));

  ws.send(JSON.stringify({
    op: 'subscribe',
    topic: '/planned_path',
    type: 'nav_msgs/Path'
  }));

  ws.send(JSON.stringify({
    op: 'subscribe',
    topic: '/cmd_vel',
    type: 'geometry_msgs/Twist'
  }));

  // 2. Dispatch a test goal to (4.0, 0.5)
  setTimeout(() => {
    console.log('[DISPATCH] Sending goal to (4.0, 0.5) exactly as Dashboard does...');
    ws.send(JSON.stringify({
      op: 'publish',
      topic: '/move_base_simple/goal',
      type: 'geometry_msgs/PoseStamped',
      msg: {
        header: { frame_id: 'map' },
        pose: {
          position: { x: 4.0, y: 0.5, z: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1.0 }
        }
      }
    }));
  }, 1000);
};

let cmdCount = 0;
ws.onmessage = (event) => {
  const msg = JSON.parse(event.data);
  if (msg.topic === '/robot/pose') {
    // console.log('[POSE]', msg.msg.pose.position.x.toFixed(2), msg.msg.pose.position.y.toFixed(2));
  } else if (msg.topic === '/planned_path') {
    console.log('[PATH RECEIVED]', msg.msg.poses?.length, 'poses');
  } else if (msg.topic === '/cmd_vel') {
    cmdCount++;
    if (cmdCount % 10 === 1) {
      console.log('[CMD_VEL]', 'lin:', msg.msg.linear.x.toFixed(2), 'ang:', msg.msg.angular.z.toFixed(2));
    }
  }
};

setTimeout(() => {
  console.log(`[DONE] Total cmd_vel packets received over WebSocket: ${cmdCount}`);
  ws.close();
  process.exit(0);
}, 6000);

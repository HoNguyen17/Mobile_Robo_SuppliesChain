/**
 * ROSBridge v2.0 Client for Warehouse AMR Digital Twin
 * Native WebSocket implementation (Zero external dependency issues)
 */

export interface Pose2D {
  x: number;
  y: number;
  theta: number;
}

export interface LaserScanData {
  ranges: number[];
  angle_min: number;
  angle_max: number;
  angle_increment: number;
  range_min: number;
  range_max: number;
}

export interface PathPoint {
  x: number;
  y: number;
}

export interface OccupancyGridData {
  width: number;
  height: number;
  resolution: number;
  originX: number;
  originY: number;
  data: number[];
}

export interface CargoBoxItem {
  id: number;
  code: string;
  sku: string;
  name: string;
  category: 'Standard' | 'Fragile' | 'Hazardous';
  weightKg: number;
  rackId: string;
  slot: string;
  coord: { x: number; y: number }; // Shelf pallet location where the box rests
  dockCoord: { x: number; y: number; theta: number }; // Navigable standoff point in open aisle facing rack
  status: 'OnShelf' | 'Carried' | 'Delivered';
}

export const CARGO_BOX_CATALOG: CargoBoxItem[] = [
  // Column 1 (Racks R01, R02, R11, R12 at Unity X=-12.50 -> ROS Y=3.13. Shelf pallets at ROS Y=2.98. Safe aisle standoff at ROS Y=2.08, theta=+1.57 rad / +90°)
  { id: 1, code: 'B-0001', sku: 'ELEC-901', name: 'Vi Mạch Điều Khiển', category: 'Standard', weightKg: 12.5, rackId: 'R01', slot: 'R01-L0-P0', coord: { x: 3.75, y: 2.98 }, dockCoord: { x: 3.75, y: 2.08, theta: 1.57 }, status: 'OnShelf' },
  { id: 2, code: 'B-0002', sku: 'GLSS-442', name: 'Kính Cảm Ứng Quang Học', category: 'Fragile', weightKg: 5.0, rackId: 'R02', slot: 'R02-L1-P1', coord: { x: 1.25, y: 2.98 }, dockCoord: { x: 1.25, y: 2.08, theta: 1.57 }, status: 'OnShelf' },
  { id: 11, code: 'B-0011', sku: 'LENS-303', name: 'Cụm Kính Stereo Camera', category: 'Fragile', weightKg: 3.8, rackId: 'R11', slot: 'R11-L2-P2', coord: { x: -1.25, y: 2.98 }, dockCoord: { x: -1.25, y: 2.08, theta: 1.57 }, status: 'OnShelf' },
  { id: 12, code: 'B-0012', sku: 'POWR-990', name: 'Biến Áp Công Nghiệp', category: 'Hazardous', weightKg: 28.0, rackId: 'R12', slot: 'R12-L1-P1', coord: { x: -3.75, y: 2.98 }, dockCoord: { x: -3.75, y: 2.08, theta: 1.57 }, status: 'OnShelf' },

  // Column 2 (Racks R05, R06, R07, R08 at Unity X=0.00 -> ROS Y=0.00. Shelf pallets at ROS Y=-0.15. Safe aisle standoff at ROS Y=-1.05, theta=+1.57 rad / +90°)
  { id: 5, code: 'B-0005', sku: 'CHEM-712', name: 'Hóa Chất Chống Ẩm', category: 'Hazardous', weightKg: 15.0, rackId: 'R05', slot: 'R05-L1-P0', coord: { x: 3.75, y: -0.15 }, dockCoord: { x: 3.75, y: -1.05, theta: 1.57 }, status: 'OnShelf' },
  { id: 6, code: 'B-0006', sku: 'SENS-205', name: 'Cảm Biến LiDAR 2D', category: 'Fragile', weightKg: 4.2, rackId: 'R06', slot: 'R06-L2-P1', coord: { x: 1.25, y: -0.15 }, dockCoord: { x: 1.25, y: -1.05, theta: 1.57 }, status: 'OnShelf' },
  { id: 7, code: 'B-0007', sku: 'CHIP-881', name: 'Vi Xử Lý Jetson Xavier', category: 'Fragile', weightKg: 6.0, rackId: 'R07', slot: 'R07-L1-P2', coord: { x: -1.25, y: -0.15 }, dockCoord: { x: -1.25, y: -1.05, theta: 1.57 }, status: 'OnShelf' },
  { id: 8, code: 'B-0008', sku: 'TOOL-504', name: 'Bộ Hiệu Chuẩn Laser', category: 'Standard', weightKg: 14.0, rackId: 'R08', slot: 'R08-L0-P1', coord: { x: -3.75, y: -0.15 }, dockCoord: { x: -3.75, y: -1.05, theta: 1.57 }, status: 'OnShelf' },

  // Column 3 (Racks R09, R10, R04, R03 at Unity X=12.50 -> ROS Y=-3.13. Shelf pallets at ROS Y=-2.98. Safe aisle standoff at ROS Y=-2.08, theta=-1.57 rad / -90°)
  { id: 9, code: 'B-0009', sku: 'ROBO-619', name: 'Khớp Robot 4-DOF', category: 'Standard', weightKg: 11.5, rackId: 'R09', slot: 'R09-L3-P0', coord: { x: 3.75, y: -2.98 }, dockCoord: { x: 3.75, y: -2.08, theta: -1.57 }, status: 'OnShelf' },
  { id: 10, code: 'B-0010', sku: 'CABL-112', name: 'Cuộn Cáp Robot Chịu Uốn', category: 'Standard', weightKg: 16.5, rackId: 'R10', slot: 'R10-L0-P0', coord: { x: 1.25, y: -2.98 }, dockCoord: { x: 1.25, y: -2.08, theta: -1.57 }, status: 'OnShelf' },
  { id: 4, code: 'B-0004', sku: 'MECH-330', name: 'Cụm Bánh Răng Cơ Khí', category: 'Standard', weightKg: 18.0, rackId: 'R04', slot: 'R04-L0-P2', coord: { x: -1.25, y: -2.98 }, dockCoord: { x: -1.25, y: -2.08, theta: -1.57 }, status: 'OnShelf' },
  { id: 3, code: 'B-0003', sku: 'BATT-108', name: 'Khối Pin Lithium LiFePO4', category: 'Hazardous', weightKg: 24.0, rackId: 'R03', slot: 'R03-L2-P0', coord: { x: -3.75, y: -2.98 }, dockCoord: { x: -3.75, y: -2.08, theta: -1.57 }, status: 'OnShelf' },
];

export interface TelemetryState {
  connected: boolean;
  simTime: number;
  pose: Pose2D;
  linearVelocity: number;
  angularVelocity: number;
  minClearance: number;
  fsmState: string;
  carriedItem: string | null;
  selectedBoxId: number;
  currentGoal: { x: number; y: number } | null;
  path: PathPoint[];
  scan: LaserScanData | null;
  costmap: OccupancyGridData | null;
  heartbeat: {
    lastPacketTimestamp: number;
    armState: string;
    topicHz: {
      clock: number;
      pose: number;
      scan: number;
      ack: number;
      armState: number;
    };
    lastAck: { cmd: string; ok: boolean; message?: string } | null;
  };
  logs: { time: string; level: 'info' | 'warn' | 'error' | 'success'; message: string }[];
  history: {
    taskId: number;
    scenarioId: string;
    category: string;
    duration: number;
    collisions: number;
    minClearance: number;
    outcome: string;
  }[];
}

export class RosBridgeClient {
  private ws: WebSocket | null = null;
  private url: string;
  private reconnectTimer: NodeJS.Timeout | null = null;
  private listeners: ((state: TelemetryState) => void)[] = [];
  private topicCounts: Record<string, number> = {};
  private hzTimer: NodeJS.Timeout | null = null;

  public state: TelemetryState = {
    connected: false,
    simTime: 0,
    pose: { x: 6.32, y: 5.87, theta: 0 },
    linearVelocity: 0,
    angularVelocity: 0,
    minClearance: 3.5,
    fsmState: 'Idle',
    carriedItem: null,
    selectedBoxId: 3,
    currentGoal: null,
    path: [],
    scan: null,
    costmap: null,
    heartbeat: {
      lastPacketTimestamp: 0,
      armState: 'Stowed',
      topicHz: {
        clock: 0,
        pose: 0,
        scan: 0,
        ack: 0,
        armState: 0
      },
      lastAck: null
    },
    logs: [
      { time: '00:00:00', level: 'info', message: 'Hệ thống Dashboard sẵn sàng. Chế độ Standby.' }
    ],
    history: [
      { taskId: 101, scenarioId: 'S-00', category: 'Standard', duration: 32.4, collisions: 0, minClearance: 0.42, outcome: 'SUCCESS' },
      { taskId: 102, scenarioId: 'S-01', category: 'Fragile', duration: 44.1, collisions: 0, minClearance: 0.38, outcome: 'SUCCESS' },
      { taskId: 103, scenarioId: 'S-02', category: 'Hazardous', duration: 58.6, collisions: 0, minClearance: 0.35, outcome: 'SUCCESS' }
    ]
  };

  private demoMode: boolean = false;
  private demoTimer: NodeJS.Timeout | null = null;

  constructor(url: string = 'ws://localhost:9090') {
    this.url = url;
    this.startHzTracker();
  }

  private startHzTracker() {
    if (this.hzTimer) clearInterval(this.hzTimer);
    this.hzTimer = setInterval(() => {
      this.state.heartbeat.topicHz = {
        clock: this.topicCounts['/clock'] || 0,
        pose: this.topicCounts['/robot/pose'] || 0,
        scan: this.topicCounts['/scan'] || 0,
        ack: this.topicCounts['/sim/ack'] || 0,
        armState: this.topicCounts['/sim/arm_state'] || 0
      };
      this.topicCounts = {};
      if (this.state.connected) {
        this.notify();
      }
    }, 1000);
  }

  public connect(url?: string) {
    if (url) this.url = url;
    if (this.ws) {
      try { this.ws.close(); } catch {}
    }

    try {
      this.ws = new WebSocket(this.url);

      this.ws.onopen = () => {
        this.state.connected = true;
        this.state.heartbeat.lastPacketTimestamp = Date.now();
        this.addLog('success', `Đã kết nối tới ROSBridge tại ${this.url}`);
        this.subscribeTopics();
        this.notify();
      };

      this.ws.onclose = () => {
        this.state.connected = false;
        this.addLog('warn', `Mất kết nối với ROSBridge (${this.url}).`);
        this.notify();
      };

      this.ws.onerror = () => {
        this.state.connected = false;
        this.notify();
      };

      this.ws.onmessage = (event) => {
        try {
          const msg = JSON.parse(event.data);
          this.handleMessage(msg);
        } catch {}
      };
    } catch {
      this.state.connected = false;
      this.notify();
    }
  }

  public disconnect() {
    if (this.reconnectTimer) clearInterval(this.reconnectTimer);
    if (this.ws) {
      this.ws.close();
      this.ws = null;
    }
    this.state.connected = false;
    this.notify();
  }

  public toggleDemoMode(enable?: boolean) {
    this.demoMode = enable !== undefined ? enable : !this.demoMode;
    if (this.demoMode) {
      this.addLog('info', 'Kích hoạt Chế độ Mô phỏng Demo (Cập nhật Telemetry, Quỹ đạo & Cánh tay ảo)');
      this.startDemoLoop();
    } else {
      this.addLog('info', 'Đã tắt Chế độ Mô phỏng Demo.');
      if (this.demoTimer) clearInterval(this.demoTimer);
    }
    this.notify();
    return this.demoMode;
  }

  public isDemoMode(): boolean {
    return this.demoMode;
  }

  private startDemoLoop() {
    if (this.demoTimer) clearInterval(this.demoTimer);
    let step = 0;
    const waypoints: PathPoint[] = [
      { x: 6.32, y: 5.87 },
      { x: 4.0, y: 3.5 },
      { x: 1.0, y: 0.0 },
      { x: -1.5, y: -1.5 },
      { x: -3.75, y: -3.13 },
      { x: -1.5, y: -1.5 },
      { x: 2.0, y: 2.0 },
      { x: 6.32, y: 5.87 },
    ];
    this.state.path = waypoints;

    this.demoTimer = setInterval(() => {
      step = (step + 1) % 400;
      this.state.simTime += 0.1;
      this.state.heartbeat.lastPacketTimestamp = Date.now();
      this.state.heartbeat.topicHz = { clock: 10, pose: 30, scan: 10, ack: 1, armState: 5 };

      // Animate movement along waypoints
      const legProgress = (step % 200) / 200;
      const isPickLeg = step < 200;
      const startP = isPickLeg ? waypoints[0] : waypoints[4];
      const endP = isPickLeg ? waypoints[4] : waypoints[7];

      this.state.pose.x = startP.x + (endP.x - startP.x) * legProgress;
      this.state.pose.y = startP.y + (endP.y - startP.y) * legProgress;
      this.state.pose.theta = Math.atan2(endP.y - startP.y, endP.x - startP.x);
      this.state.linearVelocity = isPickLeg ? 0.26 : 0.15;
      this.state.angularVelocity = Math.sin(step * 0.1) * 0.1;
      this.state.minClearance = 0.35 + Math.sin(step * 0.05) * 0.15;

      if (step < 20) {
        this.state.fsmState = 'ToShelf';
        this.state.heartbeat.armState = 'Stowed';
        this.state.carriedItem = null;
      } else if (step >= 180 && step < 190) {
        this.state.fsmState = 'AtShelf (Dwell 3s)';
        this.state.heartbeat.armState = 'Reaching';
      } else if (step >= 190 && step < 200) {
        this.state.fsmState = 'AtShelf (Pick Complete)';
        this.state.heartbeat.armState = 'Carrying';
        this.state.carriedItem = 'WarehouseCargoBox_003 (B-0003)';
      } else if (step >= 200 && step < 380) {
        this.state.fsmState = 'ToDropoff';
        this.state.heartbeat.armState = 'Stowed';
      } else {
        this.state.fsmState = 'AtDropoff (Release)';
        this.state.heartbeat.armState = 'Placing';
        this.state.carriedItem = null;
      }

      this.notify();
    }, 100);
  }

  private subscribeTopics() {
    this.subTopic('/robot/pose', 'geometry_msgs/PoseStamped');
    this.subTopic('/cmd_vel', 'geometry_msgs/Twist');
    this.subTopic('/odom', 'nav_msgs/Odometry');
    this.subTopic('/scan', 'sensor_msgs/LaserScan');
    this.subTopic('/planned_path', 'nav_msgs/Path');
    this.subTopic('/clock', 'rosgraph_msgs/Clock');
    this.subTopic('/nav/leg_result', 'std_msgs/String');
    this.subTopic('/sim/ack', 'std_msgs/String');
    this.subTopic('/sim/arm_state', 'std_msgs/String');
    this.subTopic('/costmap', 'nav_msgs/OccupancyGrid');

    // Explicitly advertise published topics to rosbridge
    this.advertiseTopic('/move_base_simple/goal', 'geometry_msgs/PoseStamped');
    this.advertiseTopic('/mission/start', 'std_msgs/String');
    this.advertiseTopic('/sim/attach_item', 'std_msgs/Int32');
    this.advertiseTopic('/sim/release_item', 'std_msgs/Empty');
    this.advertiseTopic('/sim/arm_cmd', 'std_msgs/String');
    this.advertiseTopic('/sim/spawn_obstacle', 'std_msgs/Empty');
    this.advertiseTopic('/sim/spawn_npc', 'std_msgs/Bool');
    this.advertiseTopic('/sim/reset_scenario', 'std_msgs/String');
  }

  private advertiseTopic(topic: string, type: string) {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'advertise',
      topic,
      type
    }));
  }

  private subTopic(topic: string, type: string) {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'subscribe',
      topic,
      type
    }));
  }

  private handleMessage(msg: any) {
    if (msg.op !== 'publish') return;

    this.state.heartbeat.lastPacketTimestamp = Date.now();
    this.topicCounts[msg.topic] = (this.topicCounts[msg.topic] || 0) + 1;

    if (msg.topic === '/cmd_vel') {
      this.state.linearVelocity = msg.msg.linear?.x || 0;
      this.state.angularVelocity = msg.msg.angular?.z || 0;
    } else if (msg.topic === '/odom') {
      if (this.state.linearVelocity === 0 && this.state.angularVelocity === 0) {
        this.state.linearVelocity = msg.msg.twist?.twist?.linear?.x || 0;
        this.state.angularVelocity = msg.msg.twist?.twist?.angular?.z || 0;
      }
    } else if (msg.topic === '/clock') {
      this.state.simTime = msg.msg.clock.secs + msg.msg.clock.nsecs * 1e-9;
    } else if (msg.topic === '/robot/pose') {
      const p = msg.msg.pose.position;
      const q = msg.msg.pose.orientation;
      const siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
      const cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
      this.state.pose = {
        x: p.x,
        y: p.y,
        theta: Math.atan2(siny_cosp, cosy_cosp)
      };
    } else if (msg.topic === '/planned_path') {
      this.state.path = (msg.msg.poses || []).map((p: any) => ({
        x: p.pose.position.x,
        y: p.pose.position.y
      }));
    } else if (msg.topic === '/scan') {
      const ranges = msg.msg.ranges || [];
      const valid = ranges.filter((r: number) => Number.isFinite(r) && r > 0.22);
      if (valid.length > 0) {
        this.state.minClearance = Math.min(...valid);
      }
      this.state.scan = {
        ranges,
        angle_min: msg.msg.angle_min,
        angle_max: msg.msg.angle_max,
        angle_increment: msg.msg.angle_increment,
        range_min: msg.msg.range_min,
        range_max: msg.msg.range_max
      };
    } else if (msg.topic === '/nav/leg_result') {
      try {
        const res = JSON.parse(msg.msg.data);
        this.addLog(res.outcome === 'succeeded' ? 'success' : 'warn', `Leg result: ${res.outcome} ${res.reason || ''}`);
      } catch {}
    } else if (msg.topic === '/sim/arm_state') {
      const st = String(msg.msg.data).trim();
      this.state.heartbeat.armState = st;
    } else if (msg.topic === '/sim/ack') {
      try {
        const ack = JSON.parse(msg.msg.data);
        this.state.heartbeat.lastAck = ack;
        if (ack.cmd === 'attach_item' && ack.ok) {
          const itemLabel = ack.item_name || `WarehouseCargoBox_${(ack.item_id || this.state.selectedBoxId).toString().padStart(3, '0')}`;
          this.state.carriedItem = itemLabel;
          this.addLog('success', `[GẮP HÀNG THÀNH CÔNG] Cánh tay máy đã nhấc ${itemLabel} lên khay xe an toàn.`);
        } else if (ack.cmd === 'release_item' && ack.ok) {
          this.state.carriedItem = null;
          this.addLog('success', `[DỠ HÀNG THÀNH CÔNG] Cánh tay máy đã hạ kiện hàng xuống trạm trả hàng.`);
        } else {
          this.addLog(ack.ok ? 'success' : 'error', `Sim ACK: [${ack.cmd}] ok=${ack.ok} ${ack.error || ''}`);
        }
      } catch {}
    }

    this.notify();
  }

  public setSelectedBox(boxId: number) {
    this.state.selectedBoxId = boxId;
    const box = CARGO_BOX_CATALOG.find((b) => b.id === boxId);
    if (box) {
      this.addLog('info', `Đã chọn thùng hàng: [${box.code}] ${box.name} (${box.weightKg}kg) tại ${box.slot}`);
    }
    this.notify();
  }

  public attachItem(itemId?: number) {
    const id = itemId || this.state.selectedBoxId || 1;
    this.addLog('info', `[LỆNH ROS] Gửi /sim/attach_item (Box ID: ${id}) tới Unity`);
    if (this.demoMode) {
      this.state.heartbeat.armState = 'Gripping';
      setTimeout(() => {
        this.state.carriedItem = `WarehouseCargoBox_${id.toString().padStart(3, '0')}`;
        this.state.heartbeat.armState = 'Stowed';
        this.addLog('success', `[DEMO] Đã gắp thùng hàng B-${id.toString().padStart(4, '0')} lên khay xe`);
        this.notify();
      }, 800);
      return;
    }
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/attach_item',
      type: 'std_msgs/Int32',
      msg: { data: id }
    }));
  }

  public releaseItem() {
    this.addLog('info', `[LỆNH ROS] Gửi /sim/release_item tới Unity để dỡ hàng`);
    if (this.demoMode) {
      this.state.heartbeat.armState = 'Placing';
      setTimeout(() => {
        this.state.carriedItem = null;
        this.state.heartbeat.armState = 'Stowed';
        this.addLog('success', `[DEMO] Đã dỡ hàng xuống trạm trả hàng`);
        this.notify();
      }, 800);
      return;
    }
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/release_item',
      type: 'std_msgs/Empty',
      msg: {}
    }));
  }

  public sendArmCommand(cmd: 'PICK' | 'DROP' | 'STOW' | 'REACH' | 'LIFT_HIGH' | 'LIFT_LOW') {
    this.addLog('info', `[LỆNH TAY MÁY] Gửi /sim/arm_cmd: ${cmd}`);
    if (this.demoMode) {
      if (cmd === 'PICK') this.attachItem();
      else if (cmd === 'DROP') this.releaseItem();
      else this.state.heartbeat.armState = cmd === 'STOW' ? 'Stowed' : 'Reaching';
      this.notify();
      return;
    }
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/arm_cmd',
      type: 'std_msgs/String',
      msg: { data: cmd }
    }));
  }

  public resetScenario(scenarioId: string = 'S-00') {
    this.addLog('info', `[RESET SCENARIO] Đặt lại kịch bản ${scenarioId}`);
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/reset_scenario',
      type: 'std_msgs/String',
      msg: { data: scenarioId }
    }));
  }

  public toggleObstacle() {
    this.addLog('warn', '[VẬT CẢN] Gửi lệnh /sim/spawn_obstacle tới Unity để thả/xóa vật cản 2.5m phía trước xe');
    if (this.demoMode) {
      this.addLog('info', '[DEMO] Đã mô phỏng thả vật cản chắn đường (Robot A* replan)');
      return;
    }
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/spawn_obstacle',
      type: 'std_msgs/Empty',
      msg: {}
    }));
  }

  public toggleNpc(enabled: boolean = true) {
    this.addLog('warn', `[NPC WORKER] Gửi /sim/spawn_npc (${enabled ? 'BẬT TUẦN TRA' : 'TẮT'}) tới Unity để kiểm thử né vật cản động A* / D* Lite`);
    if (this.demoMode) {
      this.addLog('info', `[DEMO] Nhân viên tuần tra kho đã ${(enabled ? 'bắt đầu di chuyển qua lại lối đi' : 'dừng lại')}`);
      return;
    }
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/sim/spawn_npc',
      type: 'std_msgs/Bool',
      msg: { data: enabled }
    }));
  }

  public dispatchGoal(x: number, y: number, theta: number = 0) {
    this.state.currentGoal = { x, y };
    this.addLog('info', `Dispatching goal to (${x.toFixed(2)}, ${y.toFixed(2)})`);

    if (this.demoMode) {
      this.state.path = [
        { x: this.state.pose.x, y: this.state.pose.y },
        { x: (this.state.pose.x + x) / 2, y: (this.state.pose.y + y) / 2 + 0.5 },
        { x, y }
      ];
      this.notify();
      return;
    }

    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      this.addLog('error', 'Không thể gửi lệnh: Chưa kết nối tới ROSBridge (ws://localhost:9090)! Vui lòng kiểm tra ROS bringup.');
      return;
    }

    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/move_base_simple/goal',
      type: 'geometry_msgs/PoseStamped',
      msg: {
        header: {
          stamp: {
            secs: Math.floor(this.state.simTime || Date.now() / 1000),
            nsecs: 0
          },
          frame_id: 'map'
        },
        pose: {
          position: { x, y, z: 0 },
          orientation: {
            x: 0,
            y: 0,
            z: Math.sin(theta / 2),
            w: Math.cos(theta / 2)
          }
        }
      }
    }));
  }

  public startMission(scenarioId: string = 'S-00', boxId?: number) {
    const targetBoxId = boxId || this.state.selectedBoxId || 3;
    const box = CARGO_BOX_CATALOG.find((b) => b.id === targetBoxId) || CARGO_BOX_CATALOG[2];
    this.addLog('info', `Starting scenario mission ${scenarioId} for box [${box.code}] at ${box.rackId}...`);
    if (this.demoMode) {
      this.state.fsmState = 'ToShelf';
      this.notify();
      return;
    }

    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      this.addLog('error', 'Không thể gửi lệnh: Chưa kết nối tới ROSBridge (ws://localhost:9090)! Vui lòng kiểm tra ROS bringup.');
      return;
    }
    const payload = JSON.stringify({
      scenario: scenarioId,
      item_id: box.id,
      category: box.category,
      dock_x: box.dockCoord.x,
      dock_y: box.dockCoord.y,
      theta: box.dockCoord.theta
    });

    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/mission/start',
      type: 'std_msgs/String',
      msg: { data: payload }
    }));

    // Also dispatch goal directly so navigation starts immediately
    this.dispatchGoal(box.dockCoord.x, box.dockCoord.y, box.dockCoord.theta);
  }

  public cancelNav() {
    this.addLog('warn', 'EMERGENCY STOP / Nav Cancelled');
    this.state.linearVelocity = 0;
    this.state.angularVelocity = 0;
    this.state.fsmState = 'Cancelled';
    this.state.path = [];

    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      this.notify();
      return;
    }

    this.ws.send(JSON.stringify({
      op: 'publish',
      topic: '/nav/cancel',
      type: 'std_msgs/Empty',
      msg: {}
    }));
    this.notify();
  }

  public addLog(level: 'info' | 'warn' | 'error' | 'success', message: string) {
    const time = new Date().toLocaleTimeString();
    this.state.logs.unshift({ time, level, message });
    if (this.state.logs.length > 50) this.state.logs.pop();
    this.notify();
  }

  public subscribe(cb: (state: TelemetryState) => void) {
    this.listeners.push(cb);
    cb(this.state);
    return () => {
      this.listeners = this.listeners.filter(l => l !== cb);
    };
  }

  private notify() {
    for (const l of this.listeners) {
      l({ ...this.state });
    }
  }
}

// Global Singleton for easy use across components
export const rosBridge = new RosBridgeClient();

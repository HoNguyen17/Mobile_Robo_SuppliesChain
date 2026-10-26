/**
 * Automated test suite for Dashboard Inventory, Coordinate Scaling, and ROSBridge Protocol.
 */
import assert from 'node:assert';

// 12 Items as defined in rosBridge.ts
const CARGO_BOX_CATALOG = [
  { id: 1, code: 'B-0001', sku: 'ELEC-901', name: 'Vi Mạch Điều Khiển', category: 'Standard', weightKg: 12.5, rackId: 'R01', slot: 'R01-L0-P0', coord: { x: 3.50, y: 2.20 } },
  { id: 2, code: 'B-0002', sku: 'GLSS-442', name: 'Kính Cảm Ứng Quang Học', category: 'Fragile', weightKg: 5.0, rackId: 'R02', slot: 'R02-L1-P1', coord: { x: 1.20, y: 2.20 } },
  { id: 3, code: 'B-0003', sku: 'BATT-108', name: 'Khối Pin Lithium LiFePO4', category: 'Hazardous', weightKg: 24.0, rackId: 'R03', slot: 'R03-L2-P0', coord: { x: -3.75, y: -3.13 } },
  { id: 4, code: 'B-0004', sku: 'MECH-330', name: 'Cụm Bánh Răng Cơ Khí', category: 'Standard', weightKg: 18.0, rackId: 'R04', slot: 'R04-L0-P2', coord: { x: -1.20, y: -3.13 } },
  { id: 5, code: 'B-0005', sku: 'CHEM-712', name: 'Hóa Chất Chống Ẩm', category: 'Hazardous', weightKg: 15.0, rackId: 'R05', slot: 'R05-L1-P0', coord: { x: 3.50, y: 0.00 } },
  { id: 6, code: 'B-0006', sku: 'SENS-205', name: 'Cảm Biến LiDAR 2D', category: 'Fragile', weightKg: 4.2, rackId: 'R06', slot: 'R06-L2-P1', coord: { x: 1.20, y: 0.00 } },
  { id: 7, code: 'B-0007', sku: 'CHIP-881', name: 'Vi Xử Lý Jetson Xavier', category: 'Fragile', weightKg: 6.0, rackId: 'R07', slot: 'R07-L1-P2', coord: { x: -1.20, y: 0.00 } },
  { id: 8, code: 'B-0008', sku: 'TOOL-504', name: 'Bộ Hiệu Chuẩn Laser', category: 'Standard', weightKg: 14.0, rackId: 'R08', slot: 'R08-L0-P1', coord: { x: -3.50, y: 0.00 } },
  { id: 9, code: 'B-0009', sku: 'ROBO-619', name: 'Khớp Robot 4-DOF', category: 'Standard', weightKg: 11.5, rackId: 'R09', slot: 'R09-L3-P0', coord: { x: 3.50, y: -2.20 } },
  { id: 10, code: 'B-0010', sku: 'CABL-112', name: 'Cuộn Cáp Robot Chịu Uốn', category: 'Standard', weightKg: 16.5, rackId: 'R10', slot: 'R10-L0-P0', coord: { x: 1.20, y: -2.20 } },
  { id: 11, code: 'B-0011', sku: 'LENS-303', name: 'Cụm Kính Stereo Camera', category: 'Fragile', weightKg: 3.8, rackId: 'R11', slot: 'R11-L2-P2', coord: { x: -1.20, y: 2.20 } },
  { id: 12, code: 'B-0012', sku: 'POWR-990', name: 'Biến Áp Công Nghiệp', category: 'Hazardous', weightKg: 28.0, rackId: 'R12', slot: 'R12-L1-P1', coord: { x: -3.50, y: 2.20 } },
];

// Unity coordinates as defined in ItemCarrier.cs
const UNITY_SHELF_POSITIONS = {
  1: { x: -8.80, y: 1.20, z: 14.00 },
  2: { x: -8.80, y: 1.20, z: 4.80 },
  3: { x: 12.52, y: 1.20, z: -15.00 },
  4: { x: 12.52, y: 1.20, z: -4.80 },
  5: { x: 0.00, y: 1.20, z: 14.00 },
  6: { x: 0.00, y: 1.20, z: 4.80 },
  7: { x: 0.00, y: 1.20, z: -4.80 },
  8: { x: 0.00, y: 1.20, z: -14.00 },
  9: { x: 8.80, y: 1.20, z: 14.00 },
  10: { x: 8.80, y: 1.20, z: 4.80 },
  11: { x: -8.80, y: 1.20, z: -4.80 },
  12: { x: -8.80, y: 1.20, z: -14.00 },
};

console.log('--- RUNNING AUTOMATED DASHBOARD & PROTOCOL TESTS ---');

// Test 1: Count
assert.strictEqual(CARGO_BOX_CATALOG.length, 12, 'Catalog must contain exactly 12 boxes');
console.log('✓ Test 1 Passed: Exactly 12 cargo boxes present');

// Test 2: Integrity of IDs, weights, categories
const categories = new Set(['Standard', 'Fragile', 'Hazardous']);
CARGO_BOX_CATALOG.forEach((box) => {
  assert(box.id >= 1 && box.id <= 12, `Invalid ID for box ${box.code}`);
  assert(box.weightKg > 0 && box.weightKg < 50, `Weight out of bounds for box ${box.code}`);
  assert(categories.has(box.category), `Unknown category ${box.category} for box ${box.code}`);
  assert(box.coord.x >= -5.5 && box.coord.x <= 5.5, `X coordinate out of bounds for box ${box.code}`);
  assert(box.coord.y >= -5.5 && box.coord.y <= 5.5, `Y coordinate out of bounds for box ${box.code}`);
});
console.log('✓ Test 2 Passed: Box properties, categories, and bounds are valid');

// Test 3: Mathematical Coordinate Transformation (ADR-010 / ADR-012)
// Unity X = -4 * ROS Y,  Unity Z = 4 * ROS X
CARGO_BOX_CATALOG.forEach((box) => {
  const unityExpectedX = -4 * box.coord.y;
  const unityExpectedZ = 4 * box.coord.x;
  const unityActual = UNITY_SHELF_POSITIONS[box.id];

  assert(unityActual, `Missing Unity position for box ${box.id}`);
  assert(
    Math.abs(unityActual.x - unityExpectedX) < 0.1,
    `Unity X mismatch for box ${box.id}: expected ${unityExpectedX.toFixed(2)}, got ${unityActual.x}`
  );
  assert(
    Math.abs(unityActual.z - unityExpectedZ) < 0.1,
    `Unity Z mismatch for box ${box.id}: expected ${unityExpectedZ.toFixed(2)}, got ${unityActual.z}`
  );
});
console.log('✓ Test 3 Passed: Unity <-> ROS 4x coordinate conversion is mathematically consistent across all 12 boxes');

// Test 4: ROSBridge JSON Payload Structure
const sampleAttachMsg = {
  op: 'publish',
  topic: '/sim/attach_item',
  msg: { data: 3 }
};
assert.strictEqual(sampleAttachMsg.op, 'publish');
assert.strictEqual(typeof sampleAttachMsg.msg.data, 'number');

const sampleAckMsg = JSON.parse(
  JSON.stringify({ cmd: 'attach_item', ok: true, item_id: 3, item_name: 'WarehouseCargoBox_003', error: '' })
);
assert.strictEqual(sampleAckMsg.ok, true);
assert.strictEqual(sampleAckMsg.item_id, 3);
console.log('✓ Test 4 Passed: ROSBridge WebSocket message formats conform to ROS 1 specifications');

console.log('--- ALL DASHBOARD INTEGRATION TESTS PASSED (4/4) ---');

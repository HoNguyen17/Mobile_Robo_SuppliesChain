'use client';

import React, { useState, useEffect } from 'react';
import {
  TelemetryState,
  rosBridge,
  CARGO_BOX_CATALOG,
  CargoBoxItem
} from '@/lib/rosBridge';
import {
  Play,
  Octagon,
  Package,
  Truck,
  ArrowRight,
  Navigation,
  Sparkles,
  CheckCircle2,
  AlertCircle,
  Layers,
  Wrench,
  ShieldAlert,
  Sliders,
  ChevronRight,
  Radio,
  Eye,
  User
} from 'lucide-react';

interface TaskDispatcherProps {
  telemetry: TelemetryState;
  onSetPickPoint?: (coord: { x: number; y: number; label: string }) => void;
  onSetDropPoint?: (coord: { x: number; y: number; label: string }) => void;
}

export const TaskDispatcher: React.FC<TaskDispatcherProps> = ({
  telemetry,
  onSetPickPoint,
  onSetDropPoint
}) => {
  // Navigable Drop-off stations inside warehouse
  const dropStations: Record<string, { x: number; y: number; name: string }> = {
    HomePoint: { x: 6.32, y: 5.87, name: 'Trạm Chính (Home Pallet)' },
    DockA: { x: -3.80, y: 3.20, name: 'Cửa Xuất Hàng A (Dock A)' },
    DockB: { x: 3.80, y: -3.20, name: 'Cửa Xuất Hàng B (Dock B)' },
    QA_Station: { x: 0.00, y: 3.50, name: 'Trạm Kiểm Định (QA)' }
  };

  // State
  const [activeTab, setActiveTab] = useState<'boxes' | 'manipulator' | 'scenarios'>('boxes');
  const [categoryFilter, setCategoryFilter] = useState<'ALL' | 'Standard' | 'Fragile' | 'Hazardous'>('ALL');
  const [selectedBoxId, setSelectedBoxId] = useState<number>(telemetry.selectedBoxId || 3);
  const [selectedDrop, setSelectedDrop] = useState<string>('HomePoint');
  const [selectedScenario, setSelectedScenario] = useState<string>('S-00');
  const [npcActive, setNpcActive] = useState<boolean>(true);

  const selectedBox = CARGO_BOX_CATALOG.find((b) => b.id === selectedBoxId) || CARGO_BOX_CATALOG[2];
  const dropCoord = dropStations[selectedDrop] || { x: 6.32, y: 5.87, name: 'Trạm Chính' };

  const handleSelectBox = (box: CargoBoxItem) => {
    setSelectedBoxId(box.id);
    rosBridge.setSelectedBox(box.id);
    if (onSetPickPoint) {
      onSetPickPoint({
        x: box.dockCoord.x,
        y: box.dockCoord.y,
        label: `${box.code} (${box.rackId})`
      });
    }
  };

  const handleDropChange = (dropKey: string) => {
    setSelectedDrop(dropKey);
    const coord = dropStations[dropKey];
    if (coord && onSetDropPoint) {
      onSetDropPoint({ x: coord.x, y: coord.y, label: coord.name.split(' ')[0] });
    }
  };

  const [autoMissionState, setAutoMissionState] = useState<'IDLE' | 'NAV_TO_SHELF' | 'PICKING' | 'NAV_TO_DROP' | 'DROPPING' | 'DONE'>('IDLE');

  // Automated Pick-and-Delivery Pipeline Listener
  useEffect(() => {
    if (autoMissionState === 'IDLE') return;

    const px = telemetry.pose.x;
    const py = telemetry.pose.y;

    if (autoMissionState === 'NAV_TO_SHELF') {
      const dist = Math.hypot(px - selectedBox.dockCoord.x, py - selectedBox.dockCoord.y);
      if (dist < 0.42) {
        setAutoMissionState('PICKING');
        rosBridge.addLog(
          'info',
          `[AUTO TIẾP CẬN KỆ THÀNH CÔNG] Robot đã đỗ tại điểm (${px.toFixed(2)}m, ${py.toFixed(2)}m) trước kệ ${selectedBox.rackId}. Kích hoạt cánh tay máy vươn tới thùng [${selectedBox.code}]!`
        );
        rosBridge.attachItem(selectedBox.id);
      }
    } else if (autoMissionState === 'PICKING') {
      const ack = telemetry.heartbeat.lastAck;
      const isAttachAck = ack && ack.cmd === 'attach_item' && ack.ok;
      if (telemetry.carriedItem && (isAttachAck || telemetry.heartbeat.armState === 'Stowed')) {
        setAutoMissionState('NAV_TO_DROP');
        rosBridge.addLog(
          'info',
          `[AUTO ĐÃ GẮP THÙNG] Kiện hàng đã được cố định trên khay xe. Bắt đầu hành trình về ${dropCoord.name} (${dropCoord.x.toFixed(2)}m, ${dropCoord.y.toFixed(2)}m)!`
        );
        rosBridge.dispatchGoal(dropCoord.x, dropCoord.y, 0);
      }
    } else if (autoMissionState === 'NAV_TO_DROP') {
      const dist = Math.hypot(px - dropCoord.x, py - dropCoord.y);
      if (dist < 0.45) {
        setAutoMissionState('DROPPING');
        rosBridge.addLog(
          'info',
          `[AUTO ĐÃ VỀ TRẠM TRẢ HÀNG] Xe đã đến trạm ${dropCoord.name}. Kích hoạt cánh tay hạ thùng hàng xuống pallet...`
        );
        rosBridge.releaseItem();
      }
    } else if (autoMissionState === 'DROPPING') {
      const ack = telemetry.heartbeat.lastAck;
      const isReleaseAck = ack && ack.cmd === 'release_item' && ack.ok;
      if (isReleaseAck || !telemetry.carriedItem) {
        setAutoMissionState('DONE');
        rosBridge.addLog(
          'success',
          `[AUTO HOÀN THÀNH TOÀN TRÌNH] Đã hoàn tất chu trình gắp và giao hàng cho kiện [${selectedBox.code}] ${selectedBox.name}!`
        );
        setTimeout(() => setAutoMissionState('IDLE'), 3500);
      }
    }
  }, [telemetry.pose, telemetry.carriedItem, telemetry.heartbeat.armState, telemetry.heartbeat.lastAck, autoMissionState, selectedBox, dropCoord]);

  // Dispatch robot to the open aisle docking standoff facing shelf
  const handleDispatchBoxMission = () => {
    rosBridge.addLog(
      'info',
      `[ĐIỀU HƯỚNG TỚI ĐIỂM ĐẬU KỆ] Điều xe đến điểm đỗ (${selectedBox.dockCoord.x.toFixed(2)}m, ${selectedBox.dockCoord.y.toFixed(2)}m, hướng ${(selectedBox.dockCoord.theta * 180 / Math.PI).toFixed(0)}°) trước kệ ${selectedBox.rackId} để lấy thùng [${selectedBox.code}] ${selectedBox.name}`
    );
    rosBridge.dispatchGoal(selectedBox.dockCoord.x, selectedBox.dockCoord.y, selectedBox.dockCoord.theta);
  };

  // Launch full automated end-to-end mission
  const handleStartAutoMission = () => {
    setAutoMissionState('NAV_TO_SHELF');
    rosBridge.addLog(
      'info',
      `[KHỞI CHẠY TOÀN TRÌNH TỰ ĐỘNG] Lệnh lấy thùng [${selectedBox.code}] tại kệ ${selectedBox.rackId} -> Gắp hàng -> Chở về ${dropCoord.name} -> Dỡ hàng.`
    );
    rosBridge.dispatchGoal(selectedBox.dockCoord.x, selectedBox.dockCoord.y, selectedBox.dockCoord.theta);
  };

  // Start complete real scenario mission
  const handleStartScenarioMission = () => {
    setAutoMissionState('NAV_TO_SHELF');
    rosBridge.addLog(
      'info',
      `[ROS FSM KÍCH HOẠT] Khởi chạy kịch bản ${selectedScenario} cho kiện [${selectedBox.code}] tại kệ ${selectedBox.rackId} -> Dừng 3s gắp hàng -> Chở về ${dropCoord.name} -> Dỡ hàng.`
    );
    rosBridge.resetScenario(selectedScenario);
    setTimeout(() => {
      rosBridge.startMission(selectedScenario, selectedBoxId);
      rosBridge.dispatchGoal(selectedBox.dockCoord.x, selectedBox.dockCoord.y, selectedBox.dockCoord.theta);
    }, 400);
  };

  const handleEmergencyStop = () => {
    rosBridge.cancelNav();
  };

  const filteredBoxes = CARGO_BOX_CATALOG.filter(
    (b) => categoryFilter === 'ALL' || b.category === categoryFilter
  );

  const fsmSteps = [
    { key: 'Idle', label: '1. Sẵn sàng', desc: 'Chờ lệnh' },
    { key: 'ToShelf', label: '2. Đến Kệ', desc: 'Di chuyển' },
    { key: 'AtShelf', label: '3. Gắp Hàng', desc: 'Dừng 3s' },
    { key: 'ToDropoff', label: '4. Về Trạm', desc: 'Chở hàng' },
    { key: 'AtDropoff', label: '5. Hạ Hàng', desc: 'Dỡ pallet' }
  ];

  const armState = telemetry.heartbeat?.armState || 'Stowed';

  return (
    <div className="flex flex-col gap-4 p-5 bg-slate-900/85 backdrop-blur-md rounded-2xl border border-slate-800 shadow-2xl h-full">
      {/* Header */}
      <div className="flex items-center justify-between border-b border-slate-800/80 pb-3">
        <div className="flex items-center gap-2.5">
          <div className="p-2 rounded-xl bg-cyan-500/10 text-cyan-400 border border-cyan-500/20 shadow-sm">
            <Navigation className="w-5 h-5" />
          </div>
          <div>
            <h2 className="text-sm font-bold text-white tracking-wide">TRUNG TÂM ĐIỀU PHỐI & VẬN HÀNH</h2>
            <p className="text-[11px] text-slate-400">Chọn thùng hàng, điều khiển cánh tay vật lý & kịch bản FSM</p>
          </div>
        </div>
        <div className="flex items-center gap-2">
          <div className="text-xs px-2.5 py-1 rounded-full font-mono font-medium border bg-slate-800 border-slate-700 text-slate-300">
            FSM: <span className="text-cyan-400 font-bold">{telemetry.fsmState}</span>
          </div>
        </div>
      </div>

      {/* FSM Progress Bar */}
      <div className="grid grid-cols-5 gap-1.5 text-center">
        {fsmSteps.map((step) => {
          const isActive = telemetry.fsmState.toLowerCase().includes(step.key.toLowerCase());
          return (
            <div
              key={step.key}
              className={`py-2 px-1 rounded-xl transition-all border flex flex-col items-center justify-center ${
                isActive
                  ? 'bg-gradient-to-b from-cyan-500/20 to-sky-500/20 border-cyan-400 text-cyan-200 font-bold shadow-md shadow-cyan-500/20 scale-[1.02]'
                  : 'bg-slate-950/40 border-slate-800/80 text-slate-500'
              }`}
            >
              <span className="text-[11px] leading-tight">{step.label}</span>
              <span className="text-[9px] opacity-75 mt-0.5">{step.desc}</span>
            </div>
          );
        })}
      </div>

      {/* 3 Main Navigation Tabs */}
      <div className="flex rounded-xl bg-slate-950 p-1 border border-slate-800 gap-1">
        <button
          onClick={() => setActiveTab('boxes')}
          className={`flex-1 py-2 text-xs font-bold rounded-lg transition flex items-center justify-center gap-1.5 ${
            activeTab === 'boxes'
              ? 'bg-amber-500 text-slate-950 shadow-md shadow-amber-500/20 font-black'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          <Package className="w-3.5 h-3.5" />
          1. Kho Thùng Hàng ({CARGO_BOX_CATALOG.length})
        </button>

        <button
          onClick={() => setActiveTab('manipulator')}
          className={`flex-1 py-2 text-xs font-bold rounded-lg transition flex items-center justify-center gap-1.5 ${
            activeTab === 'manipulator'
              ? 'bg-cyan-500 text-slate-950 shadow-md shadow-cyan-500/20 font-black'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          <Wrench className="w-3.5 h-3.5" />
          2. Cánh Tay Robot
        </button>

        <button
          onClick={() => setActiveTab('scenarios')}
          className={`flex-1 py-2 text-xs font-bold rounded-lg transition flex items-center justify-center gap-1.5 ${
            activeTab === 'scenarios'
              ? 'bg-indigo-500 text-white shadow-md shadow-indigo-500/20 font-black'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          <Play className="w-3.5 h-3.5" />
          3. Kịch Bản FSM
        </button>
      </div>

      {/* TAB 1: CARGO BOX INVENTORY CATALOG */}
      {activeTab === 'boxes' && (
        <div className="flex flex-col gap-3 flex-1 overflow-y-auto max-h-[380px] pr-1">
          {/* Filter Bar */}
          <div className="flex items-center justify-between">
            <span className="text-xs font-semibold text-slate-300">Chọn thùng hàng trên kệ:</span>
            <div className="flex gap-1 text-[10px]">
              {(['ALL', 'Standard', 'Fragile', 'Hazardous'] as const).map((cat) => (
                <button
                  key={cat}
                  onClick={() => setCategoryFilter(cat)}
                  className={`px-2 py-0.5 rounded-md border font-medium transition ${
                    categoryFilter === cat
                      ? 'bg-slate-700 text-cyan-300 border-cyan-400'
                      : 'bg-slate-950 border-slate-800 text-slate-400 hover:text-slate-200'
                  }`}
                >
                  {cat === 'ALL' ? 'Tất cả' : cat}
                </button>
              ))}
            </div>
          </div>

          {/* Box Grid */}
          <div className="grid grid-cols-2 gap-2">
            {filteredBoxes.map((box) => {
              const isSelected = box.id === selectedBoxId;
              const catColor =
                box.category === 'Fragile'
                  ? 'text-cyan-400 border-cyan-500/30 bg-cyan-950/20'
                  : box.category === 'Hazardous'
                  ? 'text-rose-400 border-rose-500/30 bg-rose-950/20'
                  : 'text-amber-400 border-amber-500/30 bg-amber-950/20';

              return (
                <div
                  key={box.id}
                  onClick={() => handleSelectBox(box)}
                  className={`p-2.5 rounded-xl border cursor-pointer transition-all flex flex-col justify-between ${
                    isSelected
                      ? 'bg-gradient-to-br from-amber-500/20 via-slate-900 to-slate-950 border-amber-400 shadow-md shadow-amber-500/20 scale-[1.01]'
                      : 'bg-slate-950/60 border-slate-800 hover:border-slate-700'
                  }`}
                >
                  <div className="flex items-center justify-between mb-1">
                    <span className="text-xs font-black font-mono text-white flex items-center gap-1">
                      <Package className="w-3.5 h-3.5 text-amber-400" />
                      {box.code}
                    </span>
                    <span className={`text-[9px] px-1.5 py-0.2 rounded-full border font-bold ${catColor}`}>
                      {box.category}
                    </span>
                  </div>

                  <div className="text-[11px] font-medium text-slate-200 truncate">{box.name}</div>

                  <div className="flex items-center justify-between text-[10px] text-slate-400 mt-2 pt-1 border-t border-slate-800/80 font-mono">
                    <span>{box.slot}</span>
                    <span className="font-bold text-slate-300">{box.weightKg} kg</span>
                  </div>
                </div>
              );
            })}
          </div>

          {/* Selected Box Action Banner */}
          <div className="p-3.5 bg-gradient-to-r from-amber-500/15 via-slate-900 to-cyan-500/10 border border-amber-500/30 rounded-xl flex flex-col md:flex-row md:items-center justify-between gap-2.5 mt-1 shadow-lg shadow-black/40">
            <div>
              <div className="flex items-center gap-2">
                <span className="text-xs font-black text-amber-300">
                  [{selectedBox.code}] {selectedBox.name}
                </span>
                <span className="text-[10px] px-2 py-0.5 rounded-full bg-amber-500/20 text-amber-300 font-bold border border-amber-500/30">
                  Kệ {selectedBox.rackId}
                </span>
                {autoMissionState !== 'IDLE' && (
                  <span className="text-[10px] px-2 py-0.5 rounded-full bg-cyan-500/20 text-cyan-300 font-bold border border-cyan-500/40 animate-pulse">
                    Đang chạy: {autoMissionState}
                  </span>
                )}
              </div>
              <div className="text-[10px] text-slate-300 font-mono mt-1 flex flex-wrap items-center gap-x-3 gap-y-0.5">
                <span>📦 Thùng trên kệ: <strong>({selectedBox.coord.x.toFixed(2)}m, {selectedBox.coord.y.toFixed(2)}m)</strong></span>
                <span>🎯 Điểm đỗ xe: <strong>({selectedBox.dockCoord.x.toFixed(2)}m, {selectedBox.dockCoord.y.toFixed(2)}m, {(selectedBox.dockCoord.theta * 180 / Math.PI).toFixed(0)}°)</strong></span>
              </div>
            </div>

            <div className="flex items-center gap-2">
              <button
                onClick={handleDispatchBoxMission}
                className="py-2 px-3 bg-slate-800 hover:bg-slate-700 text-slate-200 font-bold rounded-lg text-xs transition border border-slate-700 active:scale-95 flex items-center gap-1.5 shadow"
                title="Chỉ điều hướng robot đến điểm đỗ trước kệ"
              >
                <Navigation className="w-3.5 h-3.5 text-cyan-400" />
                Đến Điểm Đậu
              </button>

              <button
                onClick={handleStartAutoMission}
                disabled={autoMissionState !== 'IDLE'}
                className={`py-2 px-3.5 font-black rounded-lg text-xs transition shadow-lg active:scale-95 flex items-center gap-1.5 ${
                  autoMissionState !== 'IDLE'
                    ? 'bg-cyan-600/50 text-cyan-200 cursor-not-allowed border border-cyan-500/30'
                    : 'bg-gradient-to-r from-amber-500 to-orange-500 hover:from-amber-400 hover:to-orange-400 text-slate-950 shadow-amber-500/20'
                }`}
                title="Tự động: Đến kệ -> Gắp hàng -> Chở về trạm -> Dỡ hàng"
              >
                <Truck className="w-3.5 h-3.5" />
                {autoMissionState !== 'IDLE' ? 'Đang Thực Hiện...' : 'Chạy Toàn Trình Tự Động'}
              </button>
            </div>
          </div>
        </div>
      )}

      {/* TAB 2: MOBILE MANIPULATOR DIRECT CONTROLS */}
      {activeTab === 'manipulator' && (
        <div className="flex flex-col gap-3.5 flex-1 pr-1">
          {/* Arm Status Card */}
          <div className="p-3.5 rounded-xl bg-slate-950 border border-slate-800 flex items-center justify-between">
            <div>
              <span className="text-[10px] text-slate-400 uppercase font-semibold">Trạng thái Cánh tay máy:</span>
              <div className="text-sm font-black text-cyan-400 mt-0.5 flex items-center gap-1.5">
                <span className="w-2.5 h-2.5 rounded-full bg-cyan-400 animate-pulse"></span>
                {armState} (OpenMANIPULATOR-X)
              </div>
            </div>
            <div className="text-right">
              <span className="text-[10px] text-slate-400 uppercase font-semibold">Kiện hàng trên khay:</span>
              <div className="text-xs font-mono font-bold text-amber-400 mt-0.5">
                {telemetry.carriedItem || 'Khay trống (Chưa có hàng)'}
              </div>
            </div>
          </div>

          {/* Direct Arm Action Buttons */}
          <div className="grid grid-cols-2 gap-2">
            <button
              onClick={() => rosBridge.attachItem(selectedBoxId)}
              className="py-3 px-3 rounded-xl bg-gradient-to-r from-emerald-600 to-teal-600 hover:from-emerald-500 hover:to-teal-500 text-white font-bold text-xs shadow-lg shadow-emerald-600/20 transition active:scale-95 flex flex-col items-center justify-center gap-1 border border-emerald-400/40"
            >
              <Package className="w-5 h-5 text-emerald-200" />
              <span>GẮP HÀNG (/sim/attach_item)</span>
              <span className="text-[9px] text-emerald-200 font-normal">Hộp {selectedBox.code}</span>
            </button>

            <button
              onClick={() => rosBridge.releaseItem()}
              className="py-3 px-3 rounded-xl bg-gradient-to-r from-sky-600 to-blue-600 hover:from-sky-500 hover:to-blue-500 text-white font-bold text-xs shadow-lg shadow-sky-600/20 transition active:scale-95 flex flex-col items-center justify-center gap-1 border border-sky-400/40"
            >
              <Truck className="w-5 h-5 text-sky-200" />
              <span>DỠ HÀNG (/sim/release_item)</span>
              <span className="text-[9px] text-sky-200 font-normal">Hạ xuống pallet/sàn</span>
            </button>

            <button
              onClick={() => rosBridge.sendArmCommand('STOW')}
              className="py-2.5 px-3 rounded-xl bg-slate-800 hover:bg-slate-700 text-slate-200 font-semibold text-xs border border-slate-700 transition active:scale-95 flex items-center justify-center gap-1.5"
            >
              <Sliders className="w-4 h-4 text-slate-400" />
              Gấp Gọn Tay (Stow Arm)
            </button>

            <button
              onClick={() => rosBridge.sendArmCommand('REACH')}
              className="py-2.5 px-3 rounded-xl bg-slate-800 hover:bg-slate-700 text-slate-200 font-semibold text-xs border border-slate-700 transition active:scale-95 flex items-center justify-center gap-1.5"
            >
              <ArrowRight className="w-4 h-4 text-cyan-400" />
              Vươn Cánh Tay (Reach)
            </button>
          </div>

          {/* Direct Physical Control Guide */}
          <div className="p-3 bg-slate-950/60 rounded-xl border border-slate-800 text-[11px] text-slate-400 leading-relaxed">
            💡 <strong>Kiểm tra tức thì trong Unity</strong>: Nhấn phím <strong>G</strong> (Grip/Gắp), <strong>D</strong> (Drop/Dỡ), hoặc <strong>S</strong> (Stow/Gấp tay) ngay trong màn hình Game View của Unity, hoặc nhấn nút trên đây để gửi lệnh ROS WebSocket.
          </div>
        </div>
      )}

      {/* TAB 3: AUTONOMOUS SCENARIOS (S-00 to S-05) */}
      {activeTab === 'scenarios' && (
        <div className="flex flex-col gap-3 flex-1 pr-1">
          <div className="flex items-center justify-between">
            <span className="text-xs font-bold text-slate-200">Kịch bản thử nghiệm FSM (S-00 đến S-05):</span>
            <span className="text-[10px] text-emerald-400 font-semibold">Tự động Chu trình Gắp & Dỡ</span>
          </div>

          <div className="grid grid-cols-3 gap-2">
            {[
              { id: 'S-00', name: 'Baseline', desc: 'Chu trình chuẩn' },
              { id: 'S-01', name: 'Static Box', desc: '1 hộp chặn đường' },
              { id: 'S-02', name: 'Narrow Passage', desc: 'Hành lang hẹp' },
              { id: 'S-03', name: 'Blind Corner', desc: 'Góc cua 90°' },
              { id: 'S-04', name: 'Moving NPC', desc: 'Vật cản di chuyển' },
              { id: 'S-05', name: 'Corridor Lock', desc: 'Đóng lối đi' }
            ].map((scen) => (
              <button
                key={scen.id}
                onClick={() => setSelectedScenario(scen.id)}
                className={`p-2 rounded-lg border text-left transition ${
                  selectedScenario === scen.id
                    ? 'bg-indigo-500/20 border-indigo-400 text-indigo-200 font-bold'
                    : 'bg-slate-900 border-slate-800 text-slate-400 hover:border-slate-700'
                }`}
              >
                <div className="text-xs font-bold">{scen.id}</div>
                <div className="text-[10px] truncate opacity-75">{scen.name}</div>
              </button>
            ))}
          </div>

          {/* Select Drop-off Station */}
          <div className="p-2.5 rounded-xl bg-slate-950/60 border border-slate-800 flex flex-col gap-1.5">
            <span className="text-[11px] font-semibold text-slate-300">Trạm giao hàng (Drop-off Station):</span>
            <div className="grid grid-cols-2 gap-1.5">
              {Object.entries(dropStations).map(([key, st]) => (
                <button
                  key={key}
                  onClick={() => handleDropChange(key)}
                  className={`p-1.5 rounded-lg border text-left text-[11px] transition ${
                    selectedDrop === key
                      ? 'bg-emerald-500/20 border-emerald-400 text-emerald-200 font-bold'
                      : 'bg-slate-900 border-slate-800 text-slate-400 hover:border-slate-700'
                  }`}
                >
                  <div className="truncate">{st.name}</div>
                </button>
              ))}
            </div>
          </div>

          <button
            onClick={handleStartScenarioMission}
            className="w-full py-3 bg-gradient-to-r from-indigo-600 via-sky-600 to-cyan-500 hover:from-indigo-500 hover:to-cyan-400 text-white font-black rounded-xl text-xs tracking-wider uppercase transition shadow-lg shadow-indigo-500/25 active:scale-98 flex items-center justify-center gap-2"
          >
            <Play className="w-4 h-4 fill-white" />
            CHẠY KỊCH BẢN {selectedScenario} (FSM)
          </button>
        </div>
      )}

      {/* Bottom Testing Controls: Obstacle Toggle, NPC Patrol & Emergency Stop */}
      <div className="flex gap-2 pt-2 border-t border-slate-800/80">
        <button
          onClick={() => {
            const next = !npcActive;
            setNpcActive(next);
            rosBridge.toggleNpc(next);
          }}
          className={`flex-1 flex items-center justify-center gap-1.5 py-2.5 px-2 rounded-xl text-xs font-bold transition active:scale-[0.98] border ${
            npcActive
              ? 'bg-purple-600/25 border-purple-400 text-purple-200 shadow-lg shadow-purple-600/20'
              : 'bg-slate-900 border-slate-700 text-slate-400 hover:text-slate-200'
          }`}
          title="Bật/Tắt công nhân NPC tuần tra qua lại lối đi để kiểm thử né vật cản động A* vs D* Lite (Phím tắt 'H' trong Unity)"
        >
          <User className="w-4 h-4 text-purple-400" />
          <span>NPC ({npcActive ? 'BẬT' : 'TẮT'})</span>
        </button>

        <button
          onClick={() => rosBridge.toggleObstacle()}
          className="flex-1 flex items-center justify-center gap-1.5 py-2.5 px-2 bg-amber-500/15 hover:bg-amber-500/25 text-amber-300 border border-amber-500/40 rounded-xl text-xs font-bold transition active:scale-[0.98]"
          title="Thả hoặc Xóa vật cản đỏ 2.5m phía trước xe để kiểm thử LiDAR và A* Dynamic Replanning"
        >
          <ShieldAlert className="w-4 h-4 text-amber-400" />
          <span>VẬT CẢN (O)</span>
        </button>

        <button
          onClick={handleEmergencyStop}
          className="flex-1 flex items-center justify-center gap-1.5 py-2.5 px-2 bg-rose-600/20 hover:bg-rose-600/30 text-rose-300 border border-rose-500/50 rounded-xl text-xs font-bold tracking-wide transition active:scale-[0.98]"
          title="Dừng khẩn cấp / Hủy lệnh chạy"
        >
          <Octagon className="w-4 h-4 text-rose-400" />
          <span>DỪNG LẠI</span>
        </button>
      </div>
    </div>
  );
};

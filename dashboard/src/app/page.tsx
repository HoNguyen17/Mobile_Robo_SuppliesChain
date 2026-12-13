'use client';

import React, { useEffect, useState } from 'react';
import { rosBridge, TelemetryState, PLANNER_CATALOG, PlannerAlgorithmId } from '@/lib/rosBridge';
import { WarehouseMapCanvas } from '@/components/WarehouseMapCanvas';
import { TaskDispatcher } from '@/components/TaskDispatcher';
import { TelemetryCards } from '@/components/TelemetryCards';
import { ActivityLogs } from '@/components/ActivityLogs';
import {
  Radio,
  Wifi,
  Bot,
  RefreshCw,
  SlidersHorizontal,
  ArrowRight,
  Globe,
  Cpu,
  Gamepad2,
  HelpCircle,
  Sparkles,
  Layers
} from 'lucide-react';

export default function DashboardPage() {
  const [telemetry, setTelemetry] = useState<TelemetryState>(rosBridge.state);
  const [rosUrl, setRosUrl] = useState<string>('ws://localhost:9090');
  const [showConfig, setShowConfig] = useState<boolean>(false);
  const [showGuide, setShowGuide] = useState<boolean>(false);
  const [isDemo, setIsDemo] = useState<boolean>(false);

  // Dynamic Pick and Drop points
  const [pickPoint, setPickPoint] = useState<{ x: number; y: number; label: string }>({
    x: -3.75,
    y: -2.08,
    label: 'B-0003 (R03)'
  });

  const [dropPoint, setDropPoint] = useState<{ x: number; y: number; label: string }>({
    x: 6.32,
    y: 5.87,
    label: 'Trạm Chính (Home)'
  });

  useEffect(() => {
    const unsubscribe = rosBridge.subscribe((newState) => {
      setTelemetry(newState);
      setIsDemo(rosBridge.isDemoMode());
    });

    rosBridge.connect(rosUrl);

    return () => {
      unsubscribe();
    };
  }, []);

  const handleConnect = () => {
    rosBridge.connect(rosUrl);
  };

  const handleToggleDemo = () => {
    const active = rosBridge.toggleDemoMode();
    setIsDemo(active);
  };

  const handleSelectGoal = (x: number, y: number) => {
    rosBridge.dispatchGoal(x, y);
  };

  return (
    <div className="min-h-screen bg-[#070a12] text-slate-100 flex flex-col font-sans selection:bg-cyan-500/30 selection:text-cyan-200">
      {/* Top Navigation Bar */}
      <header className="sticky top-0 z-50 bg-slate-950/85 backdrop-blur-md border-b border-slate-800/80 px-6 py-3 flex items-center justify-between shadow-xl">
        {/* Brand */}
        <div className="flex items-center gap-3">
          <div className="w-10 h-10 rounded-2xl bg-gradient-to-tr from-cyan-600 via-sky-500 to-indigo-500 flex items-center justify-center shadow-lg shadow-cyan-500/25 border border-cyan-300/30">
            <Bot className="w-5 h-5 text-slate-950 font-black" />
          </div>
          <div>
            <div className="flex items-center gap-2">
              <h1 className="text-base font-black tracking-wider uppercase bg-gradient-to-r from-white via-slate-200 to-slate-400 bg-clip-text text-transparent">
                HỆ THỐNG ĐIỀU KHIỂN & GIÁM SÁT ROBOT KHO TỰ HÀNH (AMR)
              </h1>
              <span className="text-[10px] font-mono px-2 py-0.5 rounded-full bg-cyan-500/10 border border-cyan-500/30 text-cyan-400 font-bold">
                Digital Twin
              </span>
            </div>
            <p className="text-[11px] text-slate-400">
              Mô phỏng vật lý Unity 3D & Điều hướng tự động ROS 1 Noetic (TurtleBot3 Waffle Pi)
            </p>
          </div>
        </div>

        {/* Status Badges & Controls */}
        <div className="flex items-center gap-2.5">
          {/* Quick Algorithm Switcher Dropdown */}
          <div className="flex items-center gap-1.5 bg-slate-900/90 border border-slate-800 px-2.5 py-1 rounded-xl text-xs">
            <Cpu className="w-3.5 h-3.5 text-emerald-400" />
            <span className="text-[10px] text-slate-400 hidden sm:inline">Thuật toán:</span>
            <select
              value={telemetry.activePlanner}
              onChange={(e) => rosBridge.setPlannerAlgorithm(e.target.value as PlannerAlgorithmId)}
              className="bg-slate-950 border border-slate-700 rounded-lg px-2 py-0.5 text-xs font-bold text-cyan-300 focus:outline-none focus:border-cyan-500"
            >
              {PLANNER_CATALOG.map((p) => (
                <option key={p.id} value={p.id}>
                  {p.label}
                </option>
              ))}
            </select>
          </div>

          {/* Connection Pill */}
          <div className="flex items-center gap-2 bg-slate-900/90 border border-slate-800 px-3 py-1.5 rounded-xl text-xs shadow-sm">
            {telemetry.connected ? (
              <span className="flex items-center gap-1.5 text-emerald-400 font-bold">
                <span className="w-2 h-2 rounded-full bg-emerald-400 animate-pulse"></span>
                ROS: Đã kết nối
              </span>
            ) : (
              <span className="flex items-center gap-1.5 text-slate-400 font-medium">
                <span className="w-2 h-2 rounded-full bg-slate-500"></span>
                ROS: Chế độ chờ
              </span>
            )}
            <span className="text-slate-600">|</span>
            <span className="font-mono text-slate-400 text-[11px]">{rosUrl}</span>
            <button
              onClick={() => setShowConfig(!showConfig)}
              className="p-1 hover:bg-slate-800 rounded text-slate-400 hover:text-white transition"
              title="Cấu hình cổng WebSocket"
            >
              <SlidersHorizontal className="w-3.5 h-3.5" />
            </button>
          </div>

          {/* Quick Guide Toggle */}
          <button
            onClick={() => setShowGuide(!showGuide)}
            className="flex items-center gap-1.5 px-3 py-1.5 rounded-xl text-xs font-semibold bg-slate-900 border border-slate-800 text-slate-300 hover:border-slate-700 transition"
          >
            <HelpCircle className="w-3.5 h-3.5 text-sky-400" />
            Hướng dẫn
          </button>

          {/* Demo Simulation Toggle */}
          <button
            onClick={handleToggleDemo}
            className={`flex items-center gap-1.5 px-3.5 py-1.5 rounded-xl text-xs font-bold border transition ${
              isDemo
                ? 'bg-amber-500/20 border-amber-500 text-amber-300 shadow-md shadow-amber-500/20 animate-pulse'
                : 'bg-slate-900 border-slate-800 text-slate-300 hover:border-slate-700'
            }`}
          >
            <Radio className="w-3.5 h-3.5" />
            {isDemo ? 'Tắt Chế Độ Offline Demo' : 'Chế độ Demo Ảo (Offline)'}
          </button>

          {/* Reconnect Button */}
          <button
            onClick={handleConnect}
            className="flex items-center gap-1.5 px-3.5 py-1.5 bg-cyan-500 hover:bg-cyan-400 text-slate-950 font-black rounded-xl text-xs transition active:scale-95 shadow-md shadow-cyan-500/25"
          >
            <RefreshCw className="w-3.5 h-3.5" />
            Kết nối lại
          </button>
        </div>
      </header>

      {/* Offline Demo Warning Banner */}
      {isDemo && (
        <div className="bg-amber-500/20 border-b border-amber-500/40 px-6 py-2.5 text-xs text-amber-200 flex flex-wrap items-center justify-between gap-2 shadow-lg">
          <div className="flex items-center gap-2">
            <span className="w-2.5 h-2.5 rounded-full bg-amber-400 animate-ping"></span>
            <span>
              ⚠️ <strong>Chế độ Mô phỏng Ảo (Offline Demo) đang BẬT:</strong> Robot đang chạy hoạt họa giả lập trên web và <strong>KHÔNG</strong> gửi lệnh điều khiển đến Unity 3D!
            </span>
          </div>
          <button
            onClick={handleToggleDemo}
            className="px-3 py-1 bg-amber-400 hover:bg-amber-300 text-slate-950 font-black rounded-lg text-xs transition shadow"
          >
            Tắt Offline Demo & Điều Khiển Unity
          </button>
        </div>
      )}

      {/* Connection Architecture & Real-Time Heartbeat Diagnostic Banner */}
      <div className="bg-slate-950/70 border-b border-slate-800/80 px-6 py-2 flex flex-wrap items-center justify-between text-xs gap-3">
        <div className="flex items-center gap-3">
          <span className="text-slate-400 font-semibold uppercase tracking-wider text-[10px]">Luồng kết nối:</span>
          <div className="flex items-center gap-2">
            <span className="inline-flex items-center gap-1 bg-slate-900 px-2.5 py-1 rounded-lg border border-slate-800 text-sky-400 font-medium">
              <Globe className="w-3.5 h-3.5" /> 1. Web Dashboard
            </span>
            <ArrowRight className="w-3 h-3 text-slate-500" />
            <span className="inline-flex items-center gap-1 bg-slate-900 px-2.5 py-1 rounded-lg border border-slate-800 text-indigo-400 font-medium">
              <Cpu className="w-3.5 h-3.5" /> 2. ROS 1 Noetic (WSL2 :9090)
            </span>
            <ArrowRight className="w-3 h-3 text-slate-500" />
            <span className="inline-flex items-center gap-1 bg-slate-900 px-2.5 py-1 rounded-lg border border-slate-800 text-cyan-400 font-medium">
              <Gamepad2 className="w-3.5 h-3.5" /> 3. Unity URP (:10000)
            </span>
          </div>

          {/* Heartbeat Topic Frequency Monitor */}
          <div className="hidden xl:flex items-center gap-2 pl-3 border-l border-slate-800 text-[10px] font-mono text-slate-400">
            <span className="flex items-center gap-1">
              <span className={`w-1.5 h-1.5 rounded-full ${telemetry.heartbeat?.topicHz.pose ? 'bg-emerald-400 animate-pulse' : 'bg-slate-600'}`}></span>
              pose: <strong className="text-slate-200">{telemetry.heartbeat?.topicHz.pose || 0}Hz</strong>
            </span>
            <span>•</span>
            <span className="flex items-center gap-1">
              scan: <strong className="text-slate-200">{telemetry.heartbeat?.topicHz.scan || 0}Hz</strong>
            </span>
            <span>•</span>
            <span className="flex items-center gap-1">
              clock: <strong className="text-slate-200">{telemetry.heartbeat?.topicHz.clock || 0}Hz</strong>
            </span>
          </div>
        </div>

        <div className="flex items-center gap-3 text-slate-400 text-[11px]">
          <span className="hidden sm:inline bg-slate-900/90 px-2 py-0.5 rounded border border-slate-800 font-mono text-[10px] text-amber-300">
            ⌨️ Phím tắt Unity: G = Gắp | D = Dỡ | S = Gấp tay | O = Thả vật cản
          </span>
          <span className="text-slate-600">•</span>
          <span>📍 Lấy: <strong className="text-amber-400">{pickPoint.label}</strong></span>
          <span className="text-slate-600">•</span>
          <span>🎯 Trả: <strong className="text-emerald-400">{dropPoint.label}</strong></span>
        </div>
      </div>

      {/* Guide Drawer */}
      {showGuide && (
        <div className="bg-slate-900/90 border-b border-slate-800 px-6 py-3 grid grid-cols-1 md:grid-cols-3 gap-4 text-xs animate-in fade-in duration-200">
          <div className="p-3 bg-slate-950/60 rounded-xl border border-amber-500/20">
            <div className="font-bold text-amber-300 mb-1 flex items-center gap-1.5">
              <span>Bước 1: Chọn Điểm Lấy Hàng</span>
            </div>
            <p className="text-slate-400 leading-relaxed">
              Click chọn bất kỳ kệ nào trong 12 kệ (<strong>R01 đến R12</strong>) và tầng tương ứng. Kiện hàng màu cam sẽ xuất hiện tại đó để robot tới gắp.
            </p>
          </div>
          <div className="p-3 bg-slate-950/60 rounded-xl border border-emerald-500/20">
            <div className="font-bold text-emerald-300 mb-1 flex items-center gap-1.5">
              <span>Bước 2: Chọn Điểm Trả Hàng</span>
            </div>
            <p className="text-slate-400 leading-relaxed">
              Chọn trạm dỡ hàng: <strong>Trạm Chính (HomePoint)</strong>, <strong>Cửa Xuất Hàng A/B</strong>, hoặc <strong>Trạm Kiểm Định QA</strong>.
            </p>
          </div>
          <div className="p-3 bg-slate-950/60 rounded-xl border border-cyan-500/20">
            <div className="font-bold text-cyan-300 mb-1 flex items-center gap-1.5">
              <span>Bước 3: Bấm BẮT ĐẦU CHUYẾN HÀNG</span>
            </div>
            <p className="text-slate-400 leading-relaxed">
              Robot sẽ tự động lập đường A*, chạy tới kệ lấy hàng (dừng 3s gắp), rồi chở kiện hàng tới đích trả và dỡ xuống pallet.
            </p>
          </div>
        </div>
      )}

      {/* Config Drawer */}
      {showConfig && (
        <div className="bg-slate-900 border-b border-slate-800 px-6 py-2.5 flex items-center gap-3 text-xs">
          <span className="text-slate-400 font-semibold">Địa chỉ ROSBridge WebSocket:</span>
          <input
            type="text"
            value={rosUrl}
            onChange={(e) => setRosUrl(e.target.value)}
            className="bg-slate-950 border border-slate-700 rounded-lg px-2.5 py-1 text-slate-200 font-mono text-xs w-64 focus:outline-none focus:border-cyan-500"
            placeholder="ws://localhost:9090"
          />
          <button
            onClick={handleConnect}
            className="px-3 py-1 bg-slate-800 hover:bg-slate-700 rounded-lg font-semibold text-slate-200 transition"
          >
            Lưu & Kết nối
          </button>
        </div>
      )}

      {/* Main Content Area */}
      <main className="flex-1 p-6 flex flex-col gap-5 max-w-[1720px] mx-auto w-full">
        {/* 1. Telemetry Top Row */}
        <TelemetryCards telemetry={telemetry} />

        {/* 2. Middle Row: Interactive Map & Task Dispatcher */}
        <div className="grid grid-cols-1 lg:grid-cols-12 gap-5 flex-1 min-h-[560px]">
          {/* Warehouse 2D Live Canvas (8 Cols) */}
          <div className="lg:col-span-8 h-full min-h-[520px]">
            <WarehouseMapCanvas
              telemetry={telemetry}
              pickPoint={pickPoint}
              dropPoint={dropPoint}
              onSelectGoal={handleSelectGoal}
            />
          </div>

          {/* Task Dispatcher Sidebar (4 Cols) */}
          <div className="lg:col-span-4 h-full">
            <TaskDispatcher
              telemetry={telemetry}
              onSetPickPoint={(pt) => setPickPoint(pt)}
              onSetDropPoint={(pt) => setDropPoint(pt)}
            />
          </div>
        </div>

        {/* 3. Bottom Row: ROS Terminal Console & Run History */}
        <div className="h-56">
          <ActivityLogs telemetry={telemetry} />
        </div>
      </main>

      {/* Footer */}
      <footer className="border-t border-slate-900 px-6 py-2.5 bg-slate-950 text-slate-500 text-[11px] flex items-center justify-between">
        <div>
          Autonomous Mobile Robot (AMR) Supply Chain · Tích hợp ROS 1 Noetic & Unity URP
        </div>
        <div className="flex items-center gap-4 font-mono text-[10px]">
          <span>TurtleBot3 Waffle Pi Scale 4</span>
          <span>LDS-01 LiDAR 360°</span>
          <span>{PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner)?.label || 'A* Adaptive'}</span>
          <span>MySQL 8 Telemetry</span>
        </div>
      </footer>
    </div>
  );
}

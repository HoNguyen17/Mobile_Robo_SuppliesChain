'use client';

import React, { useEffect, useRef, useState, useCallback } from 'react';
import { TelemetryState, CARGO_BOX_CATALOG, PLANNER_CATALOG } from '@/lib/rosBridge';
import { ZoomIn, ZoomOut, RotateCcw, Crosshair } from 'lucide-react';

interface LandmarkPoint {
  x: number;
  y: number;
  label: string;
}

interface WarehouseMapCanvasProps {
  telemetry: TelemetryState;
  pickPoint?: LandmarkPoint;
  dropPoint?: LandmarkPoint;
  onSelectGoal?: (x: number, y: number) => void;
}

export const WarehouseMapCanvas: React.FC<WarehouseMapCanvasProps> = ({
  telemetry,
  pickPoint = { x: -3.75, y: -3.13, label: 'Kệ R03' },
  dropPoint = { x: 6.32, y: 5.87, label: 'Trạm Chính (Home)' },
  onSelectGoal
}) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [zoom, setZoom] = useState<number>(34); // pixels per robot metre
  const [pan, setPan] = useState<{ x: number; y: number }>({ x: 0, y: 0 });
  const [isDragging, setIsDragging] = useState<boolean>(false);
  const [dragStart, setDragStart] = useState<{ x: number; y: number }>({ x: 0, y: 0 });
  const [hoverCoord, setHoverCoord] = useState<{ wx: number; wy: number } | null>(null);

  // Exact 12 Open-Front Cantilever Shelving Racks (Zero-Yaw, 0.35m ROS-X depth x 1.62m ROS-Y length)
  const racks = [
    // Column 1 (Unity X = -12.50 -> ROS Y = +3.125m)
    { id: 'R01', x:  3.75, y:  3.125, w: 0.35, h: 1.62 },
    { id: 'R02', x:  1.25, y:  3.125, w: 0.35, h: 1.62 },
    { id: 'R11', x: -1.25, y:  3.125, w: 0.35, h: 1.62 },
    { id: 'R12', x: -3.75, y:  3.125, w: 0.35, h: 1.62 },
    // Column 2 (Unity X = 0.00 -> ROS Y = 0.00m)
    { id: 'R05', x:  3.75, y:  0.000, w: 0.35, h: 1.62 },
    { id: 'R06', x:  1.25, y:  0.000, w: 0.35, h: 1.62 },
    { id: 'R07', x: -1.25, y:  0.000, w: 0.35, h: 1.62 },
    { id: 'R08', x: -3.75, y:  0.000, w: 0.35, h: 1.62 },
    // Column 3 (Unity X = +12.50 -> ROS Y = -3.125m)
    { id: 'R09', x:  3.75, y: -3.125, w: 0.35, h: 1.62 },
    { id: 'R10', x:  1.25, y: -3.125, w: 0.35, h: 1.62 },
    { id: 'R04', x: -1.25, y: -3.125, w: 0.35, h: 1.62 },
    { id: 'R03', x: -3.75, y: -3.125, w: 0.35, h: 1.62 } // Target Shelf
  ];

  // Convert World coordinates (m) to Canvas pixels
  const worldToCanvas = useCallback(
    (wx: number, wy: number, width: number, height: number) => {
      const cx = width / 2 + pan.x + wx * zoom;
      const cy = height / 2 + pan.y - wy * zoom;
      return { cx, cy };
    },
    [zoom, pan]
  );

  // Convert Canvas pixels to World coordinates (m)
  const canvasToWorld = useCallback(
    (cx: number, cy: number, width: number, height: number) => {
      const wx = (cx - width / 2 - pan.x) / zoom;
      const wy = -(cy - height / 2 - pan.y) / zoom;
      return { wx, wy };
    },
    [zoom, pan]
  );

  // Main Render Loop
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    let animId: number;

    const render = () => {
      if (canvas.clientWidth && (canvas.width !== canvas.clientWidth || canvas.height !== canvas.clientHeight)) {
        canvas.width = canvas.clientWidth;
        canvas.height = canvas.clientHeight;
      }
      const width = canvas.width;
      const height = canvas.height;

      // 1. Clear background
      ctx.fillStyle = '#070a12';
      ctx.fillRect(0, 0, width, height);

      // 2. Draw 1-metre Grid Pattern
      ctx.lineWidth = 1;
      ctx.strokeStyle = '#172033';
      const gridSize = 1.0;
      const minCorner = canvasToWorld(0, height, width, height);
      const maxCorner = canvasToWorld(width, 0, width, height);

      const startX = Math.floor(minCorner.wx / gridSize) * gridSize;
      const endX = Math.ceil(maxCorner.wx / gridSize) * gridSize;
      const startY = Math.floor(minCorner.wy / gridSize) * gridSize;
      const endY = Math.ceil(maxCorner.wy / gridSize) * gridSize;

      ctx.beginPath();
      for (let x = startX; x <= endX; x += gridSize) {
        const { cx } = worldToCanvas(x, 0, width, height);
        ctx.moveTo(cx, 0);
        ctx.lineTo(cx, height);
      }
      for (let y = startY; y <= endY; y += gridSize) {
        const { cy } = worldToCanvas(0, y, width, height);
        ctx.moveTo(0, cy);
        ctx.lineTo(width, cy);
      }
      ctx.stroke();

      // Axis lines
      ctx.beginPath();
      ctx.strokeStyle = '#1e293b';
      ctx.lineWidth = 1.5;
      const origin = worldToCanvas(0, 0, width, height);
      ctx.moveTo(0, origin.cy);
      ctx.lineTo(width, origin.cy);
      ctx.moveTo(origin.cx, 0);
      ctx.lineTo(origin.cx, height);
      ctx.stroke();

      // 3. Draw Warehouse Outer Perimeter Walls [-5.75m, +5.75m]
      const p1 = worldToCanvas(-5.75, -5.75, width, height);
      const p2 = worldToCanvas(5.75, 5.75, width, height);
      ctx.strokeStyle = '#0284c7';
      ctx.lineWidth = 2.5;
      ctx.strokeRect(p1.cx, p2.cy, (p2.cx - p1.cx), (p1.cy - p2.cy));

      // 4. Draw Racks R01 - R12
      racks.forEach((r) => {
        const p = worldToCanvas(r.x - r.w / 2, r.y + r.h / 2, width, height);
        const wPx = r.w * zoom;
        const hPx = r.h * zoom;

        ctx.fillStyle = '#111827';
        ctx.fillRect(p.cx, p.cy, wPx, hPx);
        ctx.strokeStyle = '#374151';
        ctx.lineWidth = 1.5;
        ctx.strokeRect(p.cx, p.cy, wPx, hPx);

        ctx.fillStyle = '#9ca3af';
        ctx.font = '10px Inter, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(r.id, p.cx + wPx / 2, p.cy + hPx / 2 + 3);

        // Find cargo box on this rack
        const boxOnRack = CARGO_BOX_CATALOG.find((b) => b.rackId === r.id);
        if (boxOnRack) {
          const isSelected = boxOnRack.id === telemetry.selectedBoxId;
          const boxColor =
            boxOnRack.category === 'Fragile'
              ? '#06b6d4'
              : boxOnRack.category === 'Hazardous'
              ? '#f43f5e'
              : '#f59e0b';

          // Box indicator on shelf (exact world coordinate)
          const bCanvas = worldToCanvas(boxOnRack.coord.x, boxOnRack.coord.y, width, height);
          const bx = bCanvas.cx;
          const by = bCanvas.cy;

          if (isSelected) {
            // Draw docking stance in aisle and reach line to shelf
            const dockCanvas = worldToCanvas(boxOnRack.dockCoord.x, boxOnRack.dockCoord.y, width, height);
            ctx.save();
            ctx.setLineDash([2, 2]);
            ctx.strokeStyle = '#38bdf8';
            ctx.lineWidth = 1.5;
            ctx.beginPath();
            ctx.moveTo(dockCanvas.cx, dockCanvas.cy);
            ctx.lineTo(bx, by);
            ctx.stroke();

            // Docking stance waypoint circle
            ctx.beginPath();
            ctx.arc(dockCanvas.cx, dockCanvas.cy, 4.5, 0, 2 * Math.PI);
            ctx.fillStyle = '#0284c7';
            ctx.fill();
            ctx.strokeStyle = '#38bdf8';
            ctx.lineWidth = 1.5;
            ctx.stroke();
            ctx.restore();

            // Halo for selected box
            ctx.beginPath();
            ctx.arc(bx, by, 9, 0, 2 * Math.PI);
            ctx.strokeStyle = '#38bdf8';
            ctx.lineWidth = 2;
            ctx.stroke();
          }

          ctx.fillStyle = boxColor;
          ctx.fillRect(bx - 4, by - 4, 8, 8);
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = 0.8;
          ctx.strokeRect(bx - 4, by - 4, 8, 8);
        }
      });

      // 5. Draw Flight Plan Line: Robot -> Pick -> Drop
      const robP = worldToCanvas(telemetry.pose.x, telemetry.pose.y, width, height);
      const pickP = worldToCanvas(pickPoint.x, pickPoint.y, width, height);
      const dropP = worldToCanvas(dropPoint.x, dropPoint.y, width, height);

      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.4)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(robP.cx, robP.cy);
      ctx.lineTo(pickP.cx, pickP.cy);
      ctx.lineTo(dropP.cx, dropP.cy);
      ctx.stroke();
      ctx.restore();

      // 6. Draw PICK-UP Landmark (Dynamic Orange Marker)
      ctx.beginPath();
      ctx.arc(pickP.cx, pickP.cy, 12, 0, 2 * Math.PI);
      ctx.fillStyle = 'rgba(245, 158, 11, 0.25)';
      ctx.fill();
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 2;
      ctx.stroke();

      ctx.fillStyle = '#f59e0b';
      ctx.fillRect(pickP.cx - 5, pickP.cy - 5, 10, 10);
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(`📍 LẤY: ${pickPoint.label}`, pickP.cx, pickP.cy - 16);

      // 7. Draw DROP-OFF Landmark (Dynamic Emerald Marker)
      ctx.beginPath();
      ctx.arc(dropP.cx, dropP.cy, 14, 0, 2 * Math.PI);
      ctx.fillStyle = 'rgba(16, 185, 129, 0.25)';
      ctx.fill();
      ctx.strokeStyle = '#10b981';
      ctx.lineWidth = 2;
      ctx.stroke();

      ctx.fillStyle = '#10b981';
      ctx.fillRect(dropP.cx - 6, dropP.cy - 4, 12, 8);
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(`🎯 TRẢ: ${dropPoint.label}`, dropP.cx, dropP.cy - 18);

      // 8. Draw Planned Path colored by active navigation algorithm
      const activeMeta = PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner) || PLANNER_CATALOG[3];
      if (telemetry.path && telemetry.path.length > 1) {
        ctx.beginPath();
        ctx.strokeStyle = activeMeta.color;
        ctx.lineWidth = 3;
        ctx.shadowColor = activeMeta.color;
        ctx.shadowBlur = 10;
        const first = worldToCanvas(telemetry.path[0].x, telemetry.path[0].y, width, height);
        ctx.moveTo(first.cx, first.cy);
        for (let i = 1; i < telemetry.path.length; i++) {
          const pt = worldToCanvas(telemetry.path[i].x, telemetry.path[i].y, width, height);
          ctx.lineTo(pt.cx, pt.cy);
        }
        ctx.stroke();
        ctx.shadowBlur = 0;

        telemetry.path.forEach((pt) => {
          const wp = worldToCanvas(pt.x, pt.y, width, height);
          ctx.beginPath();
          ctx.arc(wp.cx, wp.cy, 3, 0, 2 * Math.PI);
          ctx.fillStyle = activeMeta.color;
          ctx.fill();
        });
      }

      // 9. Draw LiDAR Laser Scan Hits
      if (telemetry.scan && telemetry.scan.ranges) {
        const { ranges, angle_min, angle_increment } = telemetry.scan;
        const rx = telemetry.pose.x;
        const ry = telemetry.pose.y;
        const ryaw = telemetry.pose.theta;

        ctx.fillStyle = 'rgba(239, 68, 68, 0.75)';
        for (let k = 0; k < ranges.length; k += 2) {
          const r = ranges[k];
          if (!Number.isFinite(r) || r < 0.22 || r > 3.5) continue;
          const beamAngle = ryaw + angle_min + k * angle_increment;
          const ox = rx + r * Math.cos(beamAngle);
          const oy = ry + r * Math.sin(beamAngle);
          const op = worldToCanvas(ox, oy, width, height);
          ctx.beginPath();
          ctx.arc(op.cx, op.cy, 2.2, 0, 2 * Math.PI);
          ctx.fill();
        }
      }

      // 10. Draw Robot Body
      const robotRadiusPx = Math.max(0.257 * zoom, 10);
      const coneLength = 28;
      const hx = robP.cx + Math.cos(telemetry.pose.theta) * coneLength;
      const hy = robP.cy - Math.sin(telemetry.pose.theta) * coneLength;

      // Heading beam
      ctx.beginPath();
      ctx.moveTo(robP.cx, robP.cy);
      ctx.lineTo(hx, hy);
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2.5;
      ctx.stroke();

      // Chassis
      ctx.beginPath();
      ctx.arc(robP.cx, robP.cy, robotRadiusPx, 0, 2 * Math.PI);
      ctx.fillStyle = '#0284c7';
      ctx.shadowColor = '#38bdf8';
      ctx.shadowBlur = 12;
      ctx.fill();
      ctx.shadowBlur = 0;
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1.5;
      ctx.stroke();

      // Box Mounted Indicator
      if (telemetry.carriedItem) {
        ctx.fillStyle = '#f97316';
        ctx.fillRect(robP.cx - 5, robP.cy - 5, 10, 10);
        ctx.strokeStyle = '#ffedd5';
        ctx.lineWidth = 1;
        ctx.strokeRect(robP.cx - 5, robP.cy - 5, 10, 10);
      }

      // Goal Crosshair
      if (telemetry.currentGoal) {
        const gp = worldToCanvas(telemetry.currentGoal.x, telemetry.currentGoal.y, width, height);
        ctx.beginPath();
        ctx.arc(gp.cx, gp.cy, 8, 0, 2 * Math.PI);
        ctx.strokeStyle = '#e11d48';
        ctx.lineWidth = 2;
        ctx.stroke();
      }

      animId = requestAnimationFrame(render);
    };

    render();
    return () => cancelAnimationFrame(animId);
  }, [telemetry, zoom, pan, worldToCanvas, canvasToWorld, racks, pickPoint, dropPoint]);

  // Handle Resize
  useEffect(() => {
    const handleResize = () => {
      const canvas = canvasRef.current;
      if (canvas && canvas.parentElement) {
        canvas.width = canvas.parentElement.clientWidth;
        canvas.height = canvas.parentElement.clientHeight || 580;
      }
    };
    handleResize();
    window.addEventListener('resize', handleResize);
    return () => window.removeEventListener('resize', handleResize);
  }, []);

  const handleMouseDown = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (e.button === 0) {
      setIsDragging(true);
      setDragStart({ x: e.clientX - pan.x, y: e.clientY - pan.y });
    }
  };

  const handleMouseMove = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current;
    if (!canvas) return;

    if (isDragging) {
      setPan({
        x: e.clientX - dragStart.x,
        y: e.clientY - dragStart.y
      });
    }

    const rect = canvas.getBoundingClientRect();
    const cx = e.clientX - rect.left;
    const cy = e.clientY - rect.top;
    const worldPos = canvasToWorld(cx, cy, canvas.width, canvas.height);
    setHoverCoord(worldPos);
  };

  const handleMouseUp = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (isDragging) {
      const moved = Math.hypot(e.clientX - (dragStart.x + pan.x), e.clientY - (dragStart.y + pan.y));
      if (moved < 5 && onSelectGoal && canvasRef.current) {
        const rect = canvasRef.current.getBoundingClientRect();
        const cx = e.clientX - rect.left;
        const cy = e.clientY - rect.top;
        const { wx, wy } = canvasToWorld(cx, cy, canvasRef.current.width, canvasRef.current.height);
        onSelectGoal(Number(wx.toFixed(2)), Number(wy.toFixed(2)));
      }
    }
    setIsDragging(false);
  };

  const handleWheel = (e: React.WheelEvent<HTMLCanvasElement>) => {
    e.preventDefault();
    const zoomFactor = e.deltaY < 0 ? 1.15 : 0.85;
    setZoom((prev) => Math.max(12, Math.min(80, prev * zoomFactor)));
  };

  return (
    <div className="relative w-full h-full min-h-[520px] rounded-2xl overflow-hidden border border-slate-800 bg-slate-950 flex flex-col shadow-2xl">
      {/* Top Overlay Bar */}
      <div className="absolute top-3 left-3 right-3 flex items-center justify-between pointer-events-none z-10">
        <div className="flex items-center gap-2 pointer-events-auto bg-slate-900/90 backdrop-blur-md px-3.5 py-1.5 rounded-xl border border-slate-700/60 text-xs text-slate-300 shadow-xl">
          <Crosshair className="w-4 h-4 text-cyan-400" />
          <span>
            Toạ độ con trỏ: {hoverCoord ? `(${hoverCoord.wx.toFixed(2)}m, ${hoverCoord.wy.toFixed(2)}m)` : 'Ngoài bản đồ'}
          </span>
          <span className="text-slate-600">|</span>
          <span className="text-slate-400">Tỉ lệ: {zoom.toFixed(1)} px/m</span>
          <span className="text-slate-600">|</span>
          <span
            className="font-bold flex items-center gap-1"
            style={{ color: (PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner) || PLANNER_CATALOG[3]).color }}
          >
            {(PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner) || PLANNER_CATALOG[3]).label}
          </span>
        </div>

        {/* Zoom & Reset Controls */}
        <div className="flex items-center gap-1 pointer-events-auto bg-slate-900/90 backdrop-blur-md p-1 rounded-xl border border-slate-700/60 shadow-xl">
          <button
            onClick={() => setZoom((z) => Math.min(80, z * 1.2))}
            className="p-1.5 text-slate-400 hover:text-white hover:bg-slate-800 rounded-lg transition"
            title="Phóng to"
          >
            <ZoomIn className="w-4 h-4" />
          </button>
          <button
            onClick={() => setZoom((z) => Math.max(12, z * 0.8))}
            className="p-1.5 text-slate-400 hover:text-white hover:bg-slate-800 rounded-lg transition"
            title="Thu nhỏ"
          >
            <ZoomOut className="w-4 h-4" />
          </button>
          <button
            onClick={() => { setZoom(34); setPan({ x: 0, y: 0 }); }}
            className="p-1.5 text-slate-400 hover:text-white hover:bg-slate-800 rounded-lg transition"
            title="Đặt lại khung nhìn"
          >
            <RotateCcw className="w-4 h-4" />
          </button>
        </div>
      </div>

      {/* Canvas */}
      <canvas
        ref={canvasRef}
        onMouseDown={handleMouseDown}
        onMouseMove={handleMouseMove}
        onMouseUp={handleMouseUp}
        onWheel={handleWheel}
        className="w-full flex-1 cursor-crosshair"
      />

      {/* Legend Footer */}
      <div className="bg-slate-900/95 border-t border-slate-800/90 px-4 py-2.5 flex flex-wrap items-center justify-between gap-3 text-xs text-slate-400">
        <div className="flex items-center gap-4">
          <div className="flex items-center gap-1.5">
            <span className="w-3 h-3 rounded-full bg-sky-500 shadow-sm shadow-sky-500/50"></span>
            <span className="text-slate-200">Robot AMR</span>
          </div>
          <div className="flex items-center gap-1.5">
            <span
              className="w-3 h-1 rounded"
              style={{ backgroundColor: (PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner) || PLANNER_CATALOG[3]).color }}
            ></span>
            <span className="text-slate-200">
              Đường {(PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner) || PLANNER_CATALOG[3]).shortLabel}
            </span>
          </div>
          <div className="flex items-center gap-1.5">
            <span className="w-3 h-3 rounded-full bg-amber-500/30 border border-amber-500 flex items-center justify-center text-[9px] text-amber-300 font-bold">P</span>
            <span className="text-amber-300 font-medium">Lấy: {pickPoint.label}</span>
          </div>
          <div className="flex items-center gap-1.5">
            <span className="w-3 h-3 rounded-full bg-emerald-500/30 border border-emerald-500 flex items-center justify-center text-[9px] text-emerald-300 font-bold">D</span>
            <span className="text-emerald-300 font-medium">Trả: {dropPoint.label}</span>
          </div>
          <div className="flex items-center gap-1.5">
            <span className="w-2.5 h-2.5 rounded-full bg-red-500"></span>
            <span>Vật cản LiDAR</span>
          </div>
        </div>
        <div className="text-slate-500 text-[11px]">
          Click bất kỳ vị trí để đặt Goal · Kéo chuột để dịch chuyển · Cuộn để phóng to
        </div>
      </div>
    </div>
  );
};

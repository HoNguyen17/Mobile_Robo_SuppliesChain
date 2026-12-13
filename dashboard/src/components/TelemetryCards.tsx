'use client';

import React from 'react';
import { TelemetryState } from '@/lib/rosBridge';
import { Activity, Gauge, Compass, Shield, Clock, Box, Zap } from 'lucide-react';

interface TelemetryCardsProps {
  telemetry: TelemetryState;
}

export const TelemetryCards: React.FC<TelemetryCardsProps> = ({ telemetry }) => {
  const yawDegrees = ((telemetry.pose.theta * 180) / Math.PI).toFixed(1);
  const isClearanceLow = telemetry.minClearance < 0.40;

  return (
    <div className="grid grid-cols-2 md:grid-cols-4 lg:grid-cols-6 gap-3">
      {/* 1. Coordinates (Pose) */}
      <div className="p-3.5 bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md flex flex-col justify-between">
        <div className="flex items-center justify-between text-slate-400 text-xs mb-1">
          <span className="font-semibold uppercase tracking-wider">Position (X, Y)</span>
          <Compass className="w-4 h-4 text-sky-400" />
        </div>
        <div>
          <div className="text-lg font-mono font-bold text-white">
            {telemetry.pose.x.toFixed(2)}m, {telemetry.pose.y.toFixed(2)}m
          </div>
          <div className="text-[11px] text-slate-400 font-mono mt-0.5">Yaw: {yawDegrees}°</div>
        </div>
      </div>

      {/* 2. Linear Velocity */}
      <div className="p-3.5 bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md flex flex-col justify-between">
        <div className="flex items-center justify-between text-slate-400 text-xs mb-1">
          <span className="font-semibold uppercase tracking-wider">Linear Speed</span>
          <Gauge className="w-4 h-4 text-emerald-400" />
        </div>
        <div>
          <div className="text-lg font-mono font-bold text-white">
            {telemetry.linearVelocity.toFixed(2)} <span className="text-xs font-normal text-slate-400">m/s</span>
          </div>
          <div className="text-[11px] text-slate-400 font-mono mt-0.5">
            Max: 0.26 m/s
          </div>
        </div>
      </div>

      {/* 3. Angular Velocity */}
      <div className="p-3.5 bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md flex flex-col justify-between">
        <div className="flex items-center justify-between text-slate-400 text-xs mb-1">
          <span className="font-semibold uppercase tracking-wider">Angular Yaw</span>
          <Activity className="w-4 h-4 text-cyan-400" />
        </div>
        <div>
          <div className="text-lg font-mono font-bold text-white">
            {telemetry.angularVelocity.toFixed(2)} <span className="text-xs font-normal text-slate-400">rad/s</span>
          </div>
          <div className="text-[11px] text-slate-400 font-mono mt-0.5">
            Max: ±1.82 rad/s
          </div>
        </div>
      </div>

      {/* 4. Min Clearance (LiDAR) */}
      <div className="p-3.5 bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md flex flex-col justify-between">
        <div className="flex items-center justify-between text-slate-400 text-xs mb-1">
          <span className="font-semibold uppercase tracking-wider">Min Clearance</span>
          <Shield className={`w-4 h-4 ${isClearanceLow ? 'text-amber-400' : 'text-emerald-400'}`} />
        </div>
        <div>
          <div className={`text-lg font-mono font-bold ${isClearanceLow ? 'text-amber-400' : 'text-white'}`}>
            {telemetry.minClearance.toFixed(2)} <span className="text-xs font-normal text-slate-400">m</span>
          </div>
          <div className="text-[11px] text-slate-400 font-mono mt-0.5">
            Safety Floor: 0.28m
          </div>
        </div>
      </div>

      {/* 5. Carried Cargo & Manipulator */}
      <div className="p-3.5 bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md flex flex-col justify-between">
        <div className="flex items-center justify-between text-slate-400 text-xs mb-1">
          <span className="font-semibold uppercase tracking-wider">Khay Hàng & Tay Máy</span>
          <Box className="w-4 h-4 text-orange-400" />
        </div>
        <div>
          <div className="text-sm font-semibold truncate text-white flex items-center gap-1.5">
            <span className={`w-2 h-2 rounded-full ${telemetry.carriedItem ? 'bg-orange-500 animate-pulse' : 'bg-slate-600'}`}></span>
            {telemetry.carriedItem ? telemetry.carriedItem.split(' ')[0] : 'Khay Trống'}
          </div>
          <div className="text-[11px] text-cyan-400 font-mono mt-0.5 truncate">
            Khớp tay: {telemetry.heartbeat?.armState || 'Stowed'}
          </div>
        </div>
      </div>

      {/* 6. Sim Time Clock */}
      <div className="p-3.5 bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md flex flex-col justify-between">
        <div className="flex items-center justify-between text-slate-400 text-xs mb-1">
          <span className="font-semibold uppercase tracking-wider">Sim Clock</span>
          <Clock className="w-4 h-4 text-purple-400" />
        </div>
        <div>
          <div className="text-lg font-mono font-bold text-white">
            {telemetry.simTime.toFixed(1)} <span className="text-xs font-normal text-slate-400">s</span>
          </div>
          <div className="text-[11px] text-slate-400 font-mono mt-0.5">
            Rate: 10 Hz Synced
          </div>
        </div>
      </div>
    </div>
  );
};

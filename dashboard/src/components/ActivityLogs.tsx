'use client';

import React, { useState } from 'react';
import { TelemetryState } from '@/lib/rosBridge';
import { Terminal, History, CheckCircle2, XCircle, AlertTriangle } from 'lucide-react';

interface ActivityLogsProps {
  telemetry: TelemetryState;
}

export const ActivityLogs: React.FC<ActivityLogsProps> = ({ telemetry }) => {
  const [activeTab, setActiveTab] = useState<'console' | 'history'>('console');

  return (
    <div className="flex flex-col h-full bg-slate-900/80 backdrop-blur-md rounded-xl border border-slate-800 shadow-md overflow-hidden">
      {/* Tabs */}
      <div className="flex items-center justify-between px-4 py-2.5 border-b border-slate-800 bg-slate-950/40">
        <div className="flex items-center gap-2">
          <button
            onClick={() => setActiveTab('console')}
            className={`flex items-center gap-1.5 px-3 py-1 rounded-lg text-xs font-semibold transition ${
              activeTab === 'console'
                ? 'bg-slate-800 text-cyan-300 border border-slate-700'
                : 'text-slate-400 hover:text-slate-200'
            }`}
          >
            <Terminal className="w-3.5 h-3.5" />
            Live ROS Terminal
          </button>
          <button
            onClick={() => setActiveTab('history')}
            className={`flex items-center gap-1.5 px-3 py-1 rounded-lg text-xs font-semibold transition ${
              activeTab === 'history'
                ? 'bg-slate-800 text-cyan-300 border border-slate-700'
                : 'text-slate-400 hover:text-slate-200'
            }`}
          >
            <History className="w-3.5 h-3.5" />
            Run History (MySQL)
          </button>
        </div>
        <div className="text-[11px] text-slate-500 font-mono">
          {activeTab === 'console' ? `${telemetry.logs.length} Events` : `${telemetry.history.length} Runs`}
        </div>
      </div>

      {/* Content */}
      <div className="p-3 flex-1 overflow-y-auto max-h-[180px] font-mono text-xs">
        {activeTab === 'console' ? (
          <div className="flex flex-col gap-1">
            {telemetry.logs.map((log, idx) => {
              let color = 'text-slate-300';
              if (log.level === 'success') color = 'text-emerald-400';
              if (log.level === 'warn') color = 'text-amber-400';
              if (log.level === 'error') color = 'text-rose-400';
              if (log.level === 'info') color = 'text-sky-300';

              return (
                <div key={idx} className="flex items-start gap-2 leading-relaxed">
                  <span className="text-slate-500 shrink-0 font-mono" suppressHydrationWarning>[{log.time}]</span>
                  <span className={`shrink-0 uppercase text-[10px] font-bold px-1 rounded ${
                    log.level === 'success' ? 'bg-emerald-500/10 text-emerald-400' :
                    log.level === 'warn' ? 'bg-amber-500/10 text-amber-400' :
                    log.level === 'error' ? 'bg-rose-500/10 text-rose-400' :
                    'bg-sky-500/10 text-sky-400'
                  }`}>
                    {log.level}
                  </span>
                  <span className={color}>{log.message}</span>
                </div>
              );
            })}
          </div>
        ) : (
          <div className="w-full overflow-x-auto">
            <table className="w-full text-left text-xs">
              <thead>
                <tr className="border-b border-slate-800 text-slate-400 text-[11px]">
                  <th className="py-1 px-2 font-semibold">TASK</th>
                  <th className="py-1 px-2 font-semibold">SCENARIO</th>
                  <th className="py-1 px-2 font-semibold">PROFILE</th>
                  <th className="py-1 px-2 font-semibold">DURATION</th>
                  <th className="py-1 px-2 font-semibold">COLLISIONS</th>
                  <th className="py-1 px-2 font-semibold">MIN CLEARANCE</th>
                  <th className="py-1 px-2 font-semibold">OUTCOME</th>
                </tr>
              </thead>
              <tbody>
                {telemetry.history.map((h) => (
                  <tr key={h.taskId} className="border-b border-slate-800/40 hover:bg-slate-800/30">
                    <td className="py-1.5 px-2 font-bold text-white">#{h.taskId}</td>
                    <td className="py-1.5 px-2 text-cyan-400">{h.scenarioId}</td>
                    <td className="py-1.5 px-2 text-slate-300">{h.category}</td>
                    <td className="py-1.5 px-2 font-mono text-slate-300">{h.duration.toFixed(1)}s</td>
                    <td className="py-1.5 px-2 text-slate-300">{h.collisions}</td>
                    <td className="py-1.5 px-2 text-slate-300 font-mono">{h.minClearance.toFixed(2)}m</td>
                    <td className="py-1.5 px-2">
                      <span className="inline-flex items-center gap-1 text-[11px] font-bold text-emerald-400 bg-emerald-500/10 px-1.5 py-0.5 rounded">
                        <CheckCircle2 className="w-3 h-3" />
                        {h.outcome}
                      </span>
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
      </div>
    </div>
  );
};

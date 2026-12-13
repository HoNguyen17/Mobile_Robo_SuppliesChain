'use client';

import React, { useEffect, useState } from 'react';
import {
  PLANNER_CATALOG,
  PlannerAlgorithmId,
  TelemetryState,
  rosBridge,
} from '@/lib/rosBridge';
import { Cpu, CheckCircle2, Clock, GitBranch, BarChart3, RefreshCw } from 'lucide-react';

interface PlannerSelectorProps {
  telemetry: TelemetryState;
}

interface BenchmarkSummaryRow {
  success_rate_pct: number;
  path_length_mean_m: number;
  path_ratio_mean: number;
  time_mean_s: number;
  initial_plan_mean_ms: number;
  replan_p50_ms: number;
  replan_p95_ms: number;
  collisions_mean: number;
}

interface BenchmarkResponse {
  metadata: { total_trials: number; repeats_per_scenario: number } | null;
  summary: Record<string, Record<string, BenchmarkSummaryRow>>;
  statistical_tests: Array<{
    anchor: string;
    comparator: string;
    latency_p_value: number | null;
    nav_time_p_value: number | null;
  }>;
}

export const PlannerSelector: React.FC<PlannerSelectorProps> = ({ telemetry }) => {
  const [benchData, setBenchData] = useState<BenchmarkResponse | null>(null);
  const [benchErr, setBenchErr] = useState<string | null>(null);
  const [selectedScen, setSelectedScen] = useState<string>('MEAN');

  useEffect(() => {
    let active = true;
    fetch('/api/benchmark')
      .then((res) => {
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return res.json();
      })
      .then((json: BenchmarkResponse) => {
        if (active) setBenchData(json);
      })
      .catch((err) => {
        if (active) setBenchErr(err instanceof Error ? err.message : 'Chưa có dữ liệu benchmark');
      });
    return () => {
      active = false;
    };
  }, []);

  const activeEntry = PLANNER_CATALOG.find((p) => p.id === telemetry.activePlanner) || PLANNER_CATALOG[3];
  const scenarioKeys = benchData ? Object.keys(benchData.summary) : [];

  const getRowStats = (benchmarkKey: string): BenchmarkSummaryRow | null => {
    if (!benchData || scenarioKeys.length === 0) return null;
    if (selectedScen !== 'MEAN') {
      return benchData.summary[selectedScen]?.[benchmarkKey] || null;
    }
    const rows = scenarioKeys
      .map((sc) => benchData.summary[sc]?.[benchmarkKey])
      .filter((r): r is BenchmarkSummaryRow => Boolean(r));
    if (rows.length === 0) return null;
    const avg = (fn: (r: BenchmarkSummaryRow) => number) =>
      rows.reduce((acc, r) => acc + fn(r), 0) / rows.length;
    const dynRows = rows.filter((r) => r.replan_p50_ms > 0);
    return {
      success_rate_pct: Number(avg((r) => r.success_rate_pct).toFixed(1)),
      path_length_mean_m: Number(avg((r) => r.path_length_mean_m).toFixed(2)),
      path_ratio_mean: Number(avg((r) => r.path_ratio_mean).toFixed(3)),
      time_mean_s: Number(avg((r) => r.time_mean_s).toFixed(1)),
      initial_plan_mean_ms: Number(avg((r) => r.initial_plan_mean_ms).toFixed(1)),
      replan_p50_ms: dynRows.length
        ? Number((dynRows.reduce((a, r) => a + r.replan_p50_ms, 0) / dynRows.length).toFixed(1))
        : 0,
      replan_p95_ms: dynRows.length
        ? Number(Math.max(...dynRows.map((r) => r.replan_p95_ms)).toFixed(1))
        : 0,
      collisions_mean: Number(avg((r) => r.collisions_mean).toFixed(2)),
    };
  };

  return (
    <div className="flex flex-col gap-3 flex-1 overflow-y-auto max-h-[380px] pr-1">
      {/* Active Planner Live Telemetry Banner */}
      <div className="p-3 rounded-xl bg-slate-950 border border-slate-800 flex flex-col gap-1.5">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-2">
            <Cpu className="w-4 h-4 text-cyan-400" />
            <span className="text-xs font-black text-white">{activeEntry.label}</span>
            <span
              className="w-2.5 h-2.5 rounded-full"
              style={{ backgroundColor: activeEntry.color }}
            />
          </div>
          <span
            className={`text-[10px] px-2 py-0.5 rounded-full font-bold border ${
              telemetry.plannerStatus.confirmedByRos
                ? 'bg-emerald-500/15 border-emerald-500/40 text-emerald-300'
                : 'bg-amber-500/15 border-amber-500/40 text-amber-300'
            }`}
          >
            {telemetry.plannerStatus.confirmedByRos ? 'ROS Synced' : 'Pending ROS'}
          </span>
        </div>
        <div className="grid grid-cols-4 gap-1.5 text-[10px] font-mono text-slate-300 pt-1 border-t border-slate-800/80">
          <div>
            <span className="text-slate-500 block">Plan ms</span>
            <strong className="text-cyan-300">{telemetry.plannerStatus.planMs.toFixed(1)} ms</strong>
          </div>
          <div>
            <span className="text-slate-500 block">Nodes</span>
            <strong>{telemetry.plannerStatus.nodesExpanded}</strong>
          </div>
          <div>
            <span className="text-slate-500 block">Length</span>
            <strong>{telemetry.plannerStatus.pathLengthM.toFixed(2)} m</strong>
          </div>
          <div>
            <span className="text-slate-500 block">Local</span>
            <strong className="text-amber-300">{telemetry.plannerStatus.localController}</strong>
          </div>
        </div>
      </div>

      {/* 8-Algorithm Grid Switcher */}
      <div className="grid grid-cols-2 gap-1.5">
        {PLANNER_CATALOG.map((p) => {
          const isActive = telemetry.activePlanner === p.id;
          return (
            <button
              key={p.id}
              onClick={() => rosBridge.setPlannerAlgorithm(p.id as PlannerAlgorithmId)}
              className={`p-2 rounded-xl border text-left transition flex flex-col justify-between ${
                isActive
                  ? 'bg-slate-800/90 border-cyan-400 shadow-md shadow-cyan-500/15'
                  : 'bg-slate-950/60 border-slate-800 hover:border-slate-700'
              }`}
            >
              <div className="flex items-center justify-between gap-1">
                <span className="text-[11px] font-bold text-white flex items-center gap-1.5 truncate">
                  <span
                    className="w-2 h-2 rounded-full shrink-0"
                    style={{ backgroundColor: p.color }}
                  />
                  {p.shortLabel}
                </span>
                <span className="text-[9px] px-1.5 py-0.5 rounded bg-slate-900 text-slate-400 border border-slate-800 shrink-0">
                  {p.category}
                </span>
              </div>
              <div className="text-[9px] text-slate-400 mt-1 line-clamp-2 leading-snug">
                {p.description}
              </div>
            </button>
          );
        })}
      </div>

      {/* Benchmark Comparison Evidence Widget */}
      <div className="p-2.5 rounded-xl bg-slate-950/75 border border-slate-800 flex flex-col gap-2">
        <div className="flex items-center justify-between gap-2">
          <div className="flex items-center gap-1.5 text-[11px] font-bold text-slate-200">
            <BarChart3 className="w-3.5 h-3.5 text-emerald-400" />
            <span>Benchmark Thực Nghiệm</span>
            {benchData?.metadata && (
              <span className="text-[9px] font-mono text-slate-400">
                ({benchData.metadata.total_trials} trials)
              </span>
            )}
          </div>
          {scenarioKeys.length > 0 && (
            <select
              value={selectedScen}
              onChange={(e) => setSelectedScen(e.target.value)}
              className="bg-slate-900 border border-slate-700 rounded-md px-1.5 py-0.5 text-[10px] text-slate-200 font-mono focus:outline-none"
            >
              <option value="MEAN">Mean (S1–S6)</option>
              {scenarioKeys.map((sc) => (
                <option key={sc} value={sc}>
                  {sc.split('_')[0]} ({sc.split('_').slice(1, 3).join(' ')})
                </option>
              ))}
            </select>
          )}
        </div>

        {benchData ? (
          <div className="overflow-x-auto">
            <table className="w-full text-[10px] font-mono text-left">
              <thead>
                <tr className="border-b border-slate-800 text-slate-400">
                  <th className="py-1 pr-1">Planner</th>
                  <th className="py-1 px-1 text-right">SR%</th>
                  <th className="py-1 px-1 text-right">Dyn p50</th>
                  <th className="py-1 px-1 text-right">Ratio</th>
                  <th className="py-1 pl-1 text-right">Col</th>
                </tr>
              </thead>
              <tbody>
                {PLANNER_CATALOG.map((p) => {
                  const row = getRowStats(p.benchmarkKey);
                  const isSel = telemetry.activePlanner === p.id;
                  return (
                    <tr
                      key={p.id}
                      className={`border-b border-slate-800/40 ${
                        isSel ? 'bg-cyan-500/15 text-cyan-200 font-bold' : 'text-slate-300'
                      }`}
                    >
                      <td className="py-1 pr-1 truncate max-w-[85px]">{p.shortLabel}</td>
                      <td className="py-1 px-1 text-right">
                        {row ? `${row.success_rate_pct.toFixed(0)}%` : '—'}
                      </td>
                      <td className="py-1 px-1 text-right">
                        {row ? (row.replan_p50_ms > 0 ? `${row.replan_p50_ms.toFixed(1)}ms` : 'n/a') : '—'}
                      </td>
                      <td className="py-1 px-1 text-right">
                        {row && row.path_ratio_mean > 0 ? row.path_ratio_mean.toFixed(2) : '—'}
                      </td>
                      <td className="py-1 pl-1 text-right">
                        {row ? row.collisions_mean.toFixed(1) : '—'}
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
        ) : (
          <div className="text-[10px] text-slate-400 flex items-center gap-1.5 py-1">
            <Clock className="w-3 h-3 text-slate-500" />
            <span>{benchErr ? `Đang chờ benchmark JSON (${benchErr})` : 'Đang tải benchmark_comprehensive_results.json...'}</span>
          </div>
        )}
      </div>
    </div>
  );
};

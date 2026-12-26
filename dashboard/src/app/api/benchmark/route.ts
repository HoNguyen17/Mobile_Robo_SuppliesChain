import fs from 'fs';
import path from 'path';
import { NextResponse } from 'next/server';

export async function GET() {
  try {
    const filePath = path.resolve(process.cwd(), '..', 'docs', 'manipulator', 'benchmark_comprehensive_results.json');
    if (!fs.existsSync(filePath)) {
      return NextResponse.json(
        { error: 'Benchmark results file not found yet.' },
        { status: 404 }
      );
    }
    const raw = fs.readFileSync(filePath, 'utf-8');
    const parsed = JSON.parse(raw);
    return NextResponse.json({
      metadata: parsed.metadata || null,
      summary: parsed.summary || {},
      statistical_tests: parsed.statistical_tests || [],
      rl_training_history: parsed.rl_training_history || [],
    });
  } catch (err: unknown) {
    const message = err instanceof Error ? err.message : 'Failed to load benchmark JSON';
    return NextResponse.json({ error: message }, { status: 500 });
  }
}

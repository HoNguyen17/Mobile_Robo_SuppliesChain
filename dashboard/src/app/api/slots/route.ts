import { NextResponse } from 'next/server';
import fs from 'fs';
import path from 'path';

export async function GET() {
  try {
    const candidates = [
      path.resolve(process.cwd(), '..', 'ros1', 'warehouse_mission', 'config', 'warehouse_slots.json'),
      path.resolve(process.cwd(), 'ros1', 'warehouse_mission', 'config', 'warehouse_slots.json'),
    ];
    const targetPath = candidates.find((p) => fs.existsSync(p));
    if (!targetPath) {
      return NextResponse.json({ error: 'warehouse_slots.json not found' }, { status: 404 });
    }
    const raw = fs.readFileSync(targetPath, 'utf-8');
    const parsed = JSON.parse(raw);
    return NextResponse.json(parsed);
  } catch (err) {
    return NextResponse.json({ error: String(err) }, { status: 500 });
  }
}

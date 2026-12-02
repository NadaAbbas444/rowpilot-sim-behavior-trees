// What a run has shown so far, built from its stream of messages. Pure; tested in runState.test.ts.
import type { EndMsg, RunMessage, Status, Summary, TickMsg } from './types';

export interface LogLine {
  t: number;
  id?: string;
  node: string;
  msg: string;
  kind: 'log' | 'status' | 'end' | 'system';
  status?: Status;
  source?: string; // system messages: who said it
  robot?: string; // a fleet: which drone
}

export interface PathPoint {
  x: number;
  y: number;
}

/** What one drone has shown: its tree's node states, its path, its latest tick. */
export interface DroneTrack {
  status: Record<string, Status>; // by graph node id
  lastLog: Record<string, string>;
  truePath: PathPoint[];
  estPath: PathPoint[];
  last: TickMsg | null;
}

/** A run so far. The DroneTrack fields at the top are the first drone's (the only one, without a fleet);
 * `drones` has every drone's, by name ('' without a fleet), in the order they first spoke (`order`). */
export interface RunView extends DroneTrack {
  runId: string | null;
  phase: 'idle' | 'running' | EndMsg['status'];
  logs: LogLine[];
  drones: Record<string, DroneTrack>;
  order: string[];
  lastSystem: LogLine | null; // the flight stack's latest message
  summary: Summary | null;
  error: string | null;
  received: number; // messages so far, to resume the stream after a reconnect
}

export const idleRun: RunView = {
  runId: null,
  phase: 'idle',
  status: {},
  lastLog: {},
  logs: [],
  truePath: [],
  estPath: [],
  last: null,
  lastSystem: null,
  summary: null,
  error: null,
  received: 0,
  drones: {},
  order: [],
};

const emptyTrack = (): DroneTrack => ({ status: {}, lastLog: {}, truePath: [], estPath: [], last: null });

/** The run as one drone sees it: its track on top (an unknown name: the first drone's). */
export function follow(view: RunView, robot: string | null): RunView {
  const t = robot !== null ? view.drones[robot] : undefined;
  return t ? { ...view, ...t } : view;
}

export function startRun(runId: string): RunView {
  return { ...idleRun, runId, phase: 'running' };
}

const MIN_STEP = 0.05; // m between stored path points

function addPoint(path: PathPoint[], x: number, y: number): void {
  const p = path[path.length - 1];
  if (!p || Math.hypot(p.x - x, p.y - y) >= MIN_STEP) path.push({ x, y });
}

/** The run view after a batch of messages (returns a new object; the input is not changed). */
export function applyMessages(view: RunView, msgs: RunMessage[]): RunView {
  if (!msgs.length) return view;
  const v: RunView = {
    ...view,
    logs: view.logs.slice(),
    drones: { ...view.drones },
    order: view.order.slice(),
    received: view.received + msgs.length,
  };
  const copied = new Set<string>();
  const track = (robot: string | undefined): DroneTrack => {
    const name = robot ?? '';
    if (!copied.has(name)) {
      copied.add(name);
      const t = v.drones[name] ?? emptyTrack();
      if (!(name in v.drones)) v.order.push(name);
      v.drones[name] = {
        status: { ...t.status },
        lastLog: { ...t.lastLog },
        truePath: t.truePath.slice(),
        estPath: t.estPath.slice(),
        last: t.last,
      };
    }
    return v.drones[name];
  };
  const tag = (robot: string | undefined) => (robot ? { robot } : {});
  for (const m of msgs) {
    if (m.kind === 'tick') {
      const d = track(m.robot);
      addPoint(d.truePath, m.x, m.y);
      addPoint(d.estPath, m.est_x, m.est_y);
      d.last = m;
    } else if (m.kind === 'event') {
      if (m.type === 'status' && m.id && m.status) {
        const d = track(m.robot);
        const first = !(m.id in d.status);
        d.status[m.id] = m.status;
        if (first && m.status === 'INVALID') continue; // not ticked yet: nothing to report
        v.logs.push({ t: m.t, id: m.id, node: m.node, msg: m.status, kind: 'status', status: m.status, ...tag(m.robot) });
      } else if (m.type === 'log') {
        if (m.id) track(m.robot).lastLog[m.id] = m.msg ?? '';
        v.logs.push({ t: m.t, id: m.id, node: m.node, msg: m.msg ?? '', kind: 'log', ...tag(m.robot) });
      } else if (m.type === 'system') {
        const line: LogLine = {
          t: m.t,
          node: m.source ?? m.node,
          msg: m.msg ?? '',
          kind: 'system',
          source: m.source,
          ...tag(m.robot),
        };
        v.logs.push(line);
        v.lastSystem = line;
      } else if (m.type === 'end') {
        v.logs.push({ t: m.t, id: m.id, node: m.node, msg: `run ended: ${m.msg}`, kind: 'end', ...tag(m.robot) });
      }
    } else if (m.kind === 'end') {
      v.phase = m.status;
      v.summary = m.summary;
      v.error = m.error;
      if (m.error) v.logs.push({ t: v.last?.t ?? 0, node: 'server', msg: m.error, kind: 'end' });
    }
  }
  const first = v.order.length ? v.drones[v.order[0]] : null;
  return first ? { ...v, ...first } : v;
}

/** The drones' names in a run, as the server gives them (rowpilot.fleet): lacewing alone, lacewing_0,
 * lacewing_1 ... in a fleet; '' for a run's only robot (its messages carry no name). */
export function fleetNames(fleet: string[]): string[] {
  return fleet.length > 1 ? fleet.map((p, k) => `${p}_${k}`) : [''];
}

export function formatTime(t: number): string {
  const m = Math.floor(t / 60);
  const s = t - m * 60;
  return `${m}:${s.toFixed(1).padStart(4, '0')}`;
}

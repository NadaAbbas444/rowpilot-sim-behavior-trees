import { useEffect, useRef, useState } from 'react';
import { api } from '../api';
import { fleetNames, type RunView } from '../runState';
import { droneClass } from './MapView';
import type { LayoutInfo, Robot, RobotProfile, Settings, Simulators } from '../types';

interface Props {
  settings: Settings;
  onChange: (s: Settings) => void;
  run: RunView;
  simulators: Simulators | null;
  /** The saved trees (a robot of a fleet can fly one of its own). */
  saved?: string[];
  /** The warehouse as the server has it for these settings: each robot's spot and lanes. */
  layout?: LayoutInfo | null;
  /** Why the robots' spots or lanes do not fit (from the server), or null. */
  layoutError?: string | null;
  say?: (text: string, bad?: boolean) => void;
}

/** A text field that is parsed when it is left (or Enter); an empty field is null (the default). */
function RowText<T>({
  value,
  show,
  parse,
  onCommit,
  ...rest
}: {
  value: T | null;
  show: (v: T) => string;
  parse: (s: string) => T | null | undefined; // undefined: not valid
  onCommit: (v: T | null) => void;
  placeholder: string;
  title: string;
  'aria-label': string;
  disabled?: boolean;
}) {
  const [text, setText] = useState(value == null ? '' : show(value));
  const [bad, setBad] = useState(false);
  useEffect(() => setText(value == null ? '' : show(value)), [value, show]);
  const commit = () => {
    const v = text.trim() ? parse(text) : null;
    if (v === undefined) return setBad(true);
    setBad(false);
    onCommit(v);
  };
  return (
    <input
      className={`row-text ${bad ? 'invalid' : ''}`}
      value={text}
      onChange={(e) => setText(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => e.key === 'Enter' && commit()}
      {...rest}
    />
  );
}

const showXY = (v: [number, number]) => `${v[0]}, ${v[1]}`;
const parseXY = (s: string): [number, number] | undefined => {
  const m = /^\s*(-?\d+(?:\.\d+)?)\s*[, ]\s*(-?\d+(?:\.\d+)?)\s*$/.exec(s);
  return m ? [Number(m[1]), Number(m[2])] : undefined;
};
const showLanes = (v: number[]) => v.join(', ');
const parseLanes = (s: string): number[] | undefined => {
  const parts = s.split(/[,\s]+/).filter(Boolean);
  return parts.every((p) => /^\d+$/.test(p) && Number(p) >= 1) ? parts.map(Number) : undefined;
};

interface RowExtra {
  tree: string;
  home: [number, number] | null;
  lanes: number[] | null;
}

type NumKey = { [K in keyof Settings]: Settings[K] extends number ? K : never }[keyof Settings];

type Field = [NumKey, string, string, number];
const WAREHOUSE: Field[] = [
  ['lanes', 'lanes', 'how many lanes the warehouse has (6 in the real one); the tree chooses which to sweep: Lanes − + in the toolbar', 1],
  ['row_length', 'row length (m)', '', 0.1],
  ['path_width', 'lane width (m)', 'free width between the rack faces', 0.1],
];
const MISSION: Field[] = [
  ['altitude', 'altitude (m)', '', 0.1],
  ['sweep_speed', 'sweep speed (m/s)', '', 0.1],
];
const PYTHON_ONLY: Field[] = [
  ['battery', 'start battery (%)', '45 shows the low-battery failsafe', 1],
  ['wind', 'gusts (m/s)', '', 0.1],
  ['seed', 'random seed', 'wind, odometry drift and depth noise', 1],
  ['max_time_s', 'time limit (s)', 'simulated time', 10],
];

function parseDropouts(s: string): [number, number][] | null {
  if (!s.trim()) return [];
  const out: [number, number][] = [];
  for (const part of s.split(',')) {
    const m = /^\s*(\d+(?:\.\d+)?)\s*:\s*(\d+(?:\.\d+)?)\s*$/.exec(part);
    if (!m) return null;
    out.push([Number(m[1]), Number(m[2])]);
  }
  return out;
}

const AGV = 'agv';
const DRONE_ANY = '__drone';
const kindOf = (r: string): Robot => (r === AGV ? 'agv' : 'drone');

export default function RunPanel({
  settings,
  onChange,
  run,
  simulators,
  saved = [],
  layout,
  layoutError,
  say = () => undefined,
}: Props) {
  const fileInput = useRef<HTMLInputElement>(null);
  const [dropText, setDropText] = useState(settings.vo_dropouts.map(([a, b]) => `${a}:${b}`).join(', '));
  const dropOk = parseDropouts(dropText) !== null;
  const s = run.summary;
  const agv = settings.robot === 'agv';
  const gz = agv ? simulators?.gazebo_agv : simulators?.gazebo;
  const isaac = simulators?.isaac;
  const gazebo = settings.simulator === 'gazebo' || settings.simulator === 'isaac'; // the full chain
  const onIsaac = settings.simulator === 'isaac';
  const simName = onIsaac ? 'Isaac Sim' : 'Gazebo';
  // The drones: robot profiles (robots/<name>/robot.yaml, and any on ROWPILOT_ROBOTS)
  const [drones, setDrones] = useState<RobotProfile[]>([]);
  useEffect(() => {
    api.robots().then(setDrones, () => setDrones([]));
  }, []);
  const running = run.phase === 'running';
  // The robots: a drone profile or the AGV each; several are a fleet, the lanes split round-robin
  // (rowpilot.fleet). Alone, Settings.robot says which kind (the AGV alone: fleet ['agv']).
  const rows = agv && settings.fleet.length < 2 ? [AGV] : settings.fleet;
  const many = rows.length > 1;
  const trees = settings.trees ?? [];
  const names = many ? fleetNames(rows) : [rows[0]];
  const maxRobots = onIsaac ? 1 : Math.min(6, settings.lanes);
  const defaultDrone = drones.find((d) => d.default)?.name ?? 'iris';
  const isaacDrone = drones.find((d) => d.simulators.includes('isaac')); // the Lacewing
  const lastDrone = [...rows].reverse().find((r) => r !== AGV) ?? defaultDrone;
  const share = (k: number) => {
    const own = layout?.lanes_of?.[k];
    if (own && layout?.lanes_of.length === rows.length) return own.map((i) => i + 1); // the server's: overrides too
    const lanes = [];
    for (let i = k; i < settings.lanes; i += rows.length) lanes.push(i + 1);
    return lanes;
  };
  const extras: RowExtra[] = rows.map((_, k) => ({
    tree: trees[k] ?? '',
    home: settings.homes?.[k] ?? null,
    lanes: settings.lanes_of?.[k] ?? null,
  }));
  /** New rows, with their trees, spots and lanes. Alone, the row decides the robot kind (and the canvas loads
   * its tree). */
  const setRows = (f: string[], ex: RowExtra[] = extras) => {
    const robot = f.length === 1 ? kindOf(f[0]) : settings.robot;
    onChange({
      ...settings,
      fleet: f,
      robot,
      trees: f.length > 1 ? ex.map((e) => e.tree) : [],
      homes: ex.map((e) => e.home),
      lanes_of: ex.map((e) => e.lanes),
    });
  };
  const setExtra = (k: number, patch: Partial<RowExtra>) =>
    setRows(rows, extras.map((e, i) => (i === k ? { ...e, ...patch } : e)));
  const setRobot = (k: number, v: string) => setRows(rows.map((x, i) => (i === k ? v : x)));
  const saveScenario = async () => {
    try {
      const { text } = await api.exportScenario(settings);
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([text], { type: 'application/yaml' }));
      a.download = 'scenario.yaml';
      a.click();
      URL.revokeObjectURL(a.href);
    } catch (e) {
      say((e as Error).message, true);
    }
  };
  const loadScenario = async (f: File) => {
    try {
      const r = await api.importScenario(await f.text());
      onChange({ ...settings, ...r.settings });
      say(r.warnings.length ? `loaded ${f.name}; ${r.warnings.join('; ')}` : `loaded ${f.name}`, r.warnings.length > 0);
    } catch (e) {
      say(`${f.name}: ${(e as Error).message}`, true);
    }
  };
  const fits = (d: RobotProfile) => !d.unavailable && (!d.simulators || d.simulators.includes(settings.simulator));
  const choices = drones.length ? drones : [{ name: lastDrone, title: lastDrone } as RobotProfile];
  const numField = ([key, label, help, step]: Field) => (
    <div className="field" key={key}>
      <label htmlFor={`set-${key}`}>{label}</label>
      <input
        id={`set-${key}`}
        type="number"
        step={step}
        value={Math.round(settings[key] * 1000) / 1000}
        onChange={(e) => onChange({ ...settings, [key]: Number(e.target.value) })}
      />
      {help && <small>{help}</small>}
    </div>
  );
  return (
    <div className="runpanel">
      {s && (
        <div className={`summary ${s.outcome === 'completed' ? 'ok' : 'bad'}`}>
          <h4>{s.outcome}</h4>
          <dl>
            <dt>lanes swept</dt>
            <dd>
              {s.lanes_completed.length} / {settings.lanes}
            </dd>
            <dt>flight time</dt>
            <dd>{s.duration_s.toFixed(0)} s</dd>
            <dt>battery left</dt>
            <dd>{s.battery_end_pct.toFixed(0)} %</dd>
            <dt>worst distance from lane centre</dt>
            <dd>{s.max_lane_error_m.toFixed(2)} m</dd>
            {s.min_separation_m != null && (
              <>
                <dt>closest two flying drones came</dt>
                <dd>{s.min_separation_m.toFixed(2)} m</dd>
              </>
            )}
            {!!s.collisions && (
              <>
                <dt>collisions</dt>
                <dd>{s.collisions}</dd>
              </>
            )}
          </dl>
          {s.members && s.members.length > 1 && (
            <table className="fleet-members">
              <thead>
                <tr>
                  <th>robot</th>
                  <th>outcome</th>
                  <th>lanes</th>
                  <th>worst</th>
                </tr>
              </thead>
              <tbody>
                {s.members.map((m, k) => (
                  <tr key={m.robot}>
                    <td>
                      <span className={`robot-tag ${droneClass(k)}`}>{m.robot}</span>
                    </td>
                    <td>{m.outcome}</td>
                    <td>{m.lanes_completed.map((l) => l + 1).join(', ') || '–'}</td>
                    <td>{m.max_lane_error_m.toFixed(2)} m</td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
        </div>
      )}
      {run.error && <p className="issues">{run.error}</p>}
      <h4>Robot (the tree on the canvas)</h4>
      <div className="sim-choice" role="radiogroup" aria-label="Robot">
        <label className={agv ? '' : 'on'}>
          <input
            type="radio"
            name="robot"
            checked={!agv}
            disabled={running}
            onChange={() =>
              onChange({ ...settings, robot: 'drone', fleet: many ? settings.fleet : [lastDrone], trees: settings.trees })
            }
          />
          <b>Drone</b>
          <small>
            Flies the lanes on the centre line its depth camera sees; turns round at the dead end. Which drone, and
            any more robots: under Robots below.
          </small>
        </label>
        <label className={agv ? 'on' : ''}>
          <input
            type="radio"
            name="robot"
            checked={agv}
            disabled={running}
            onChange={() =>
              onChange({
                ...settings,
                robot: 'agv',
                fleet: many ? settings.fleet : [AGV],
                simulator: onIsaac ? 'python' : settings.simulator,
              })
            }
          />
          <b>Warehouse AGV</b>
          <small>
            Follows the guide line painted down each aisle and reverses out; drives on its wheels' odometry in the
            cross-aisle. Plain motor control (no ArduPilot). Changing robot loads its mission tree on the canvas.
          </small>
        </label>
      </div>
      <h4>Simulator</h4>
      <div className="sim-choice" role="radiogroup" aria-label="Simulator">
        <label className={settings.simulator === 'python' ? 'on' : ''}>
          <input
            type="radio"
            name="simulator"
            checked={settings.simulator === 'python'}
            disabled={running}
            onChange={() => onChange({ ...settings, simulator: 'python' })}
          />
          <b>Python simulator</b>
          <small>
            Fast, any speed. The tree, lane perception and control against a modelled {agv ? 'AGV' : 'drone'};
            no Gazebo, ArduPilot or OpenVINS.
          </small>
        </label>
        <label className={`${settings.simulator === 'gazebo' ? 'on' : ''} ${gz?.available === false ? 'off' : ''}`}>
          <input
            type="radio"
            name="simulator"
            checked={settings.simulator === 'gazebo'}
            disabled={running || !gz?.available}
            onChange={() => onChange({ ...settings, simulator: 'gazebo' })}
          />
          <b>{agv ? 'Gazebo + OpenVINS' : 'Gazebo + ArduPilot + OpenVINS'}</b>
          <small>
            {agv
              ? 'The Gazebo window with the AGV and its cameras, OpenVINS on the D435i images, the tree driving ' +
                'the motors and a line follower on the guide lines. Real time; about a minute to start.'
              : 'The full chain, as on the drone: the Gazebo window with the drone and its cameras, ArduCopter SITL ' +
                'arming and flying, OpenVINS on its stereo camera. Real time; about a minute to start.'}
          </small>
          {gz && !gz.available && (
            <small className="warn-text">
              Not set up on this computer: missing {gz.missing.join('; ')}. See docs/setup.md, level 2.
            </small>
          )}
        </label>
        <label className={`${onIsaac ? 'on' : ''} ${isaac?.available === false ? 'off' : ''}`}>
          <input
            type="radio"
            name="simulator"
            checked={onIsaac}
            disabled={running || !isaac?.available || agv || !!isaacDrone?.unavailable}
            onChange={() => onChange({ ...settings, simulator: 'isaac', fleet: ['lacewing'], trees: [] })}
          />
          <b>Isaac Sim + ArduPilot + OpenVINS</b>
          <small>
            The same full chain with NVIDIA Isaac Sim in place of Gazebo: the same warehouse, ArduCopter SITL and
            OpenVINS. The Lacewing only (its CAD on this computer); needs an RTX GPU. The first start compiles shaders (several minutes).
          </small>
          {agv && <small className="warn-text">The drone only.</small>}
          {isaacDrone?.unavailable && <small className="warn-text">{isaacDrone.unavailable}</small>}
          {!agv && many && <small className="warn-text">One drone only: choosing it keeps the Lacewing.</small>}
          {isaac && !isaac.available && (
            <small className="warn-text">
              Not set up on this computer: missing {isaac.missing.join('; ')}. See docs/setup.md, Isaac Sim.
            </small>
          )}
        </label>
      </div>
      {gazebo && (
        <>
          <div className="field field-inline">
            <label htmlFor="set-window">{onIsaac ? 'Isaac Sim window' : 'Gazebo window'}</label>
            <input
              id="set-window"
              type="checkbox"
              checked={settings.gazebo_window}
              onChange={(e) => onChange({ ...settings, gazebo_window: e.target.checked })}
            />
            <small>the 3D view following the {agv ? 'AGV' : 'drone'}, with live screens of its cameras; off runs headless</small>
          </div>
        </>
      )}
      <h4>Robots</h4>
      <div className="fleet-list">
        {rows.map((name, k) => {
          const d = drones.find((x) => x.name === name);
          const isAgv = name === AGV;
          return (
            <div key={k}>
              <div className="fleet-row">
                <span className={`robot-tag ${droneClass(k)}`} title="its name in the log and on the map">
                  {many ? names[k] : isAgv ? 'AGV' : 'drone'}
                </span>
                <select
                  aria-label={`robot ${k + 1}`}
                  value={isAgv || gazebo ? name : DRONE_ANY}
                  disabled={running}
                  onChange={(e) => setRobot(k, e.target.value === DRONE_ANY ? lastDrone : e.target.value)}
                >
                  {gazebo ? (
                    choices.map((c) => (
                      <option key={c.name} value={c.name} disabled={drones.length > 0 && !fits(c)}>
                        {c.title}
                        {c.unavailable ? ' (not on this computer)' : ''}
                        {c.simulators && !c.simulators.includes(settings.simulator) ? ` (not in ${simName})` : ''}
                      </option>
                    ))
                  ) : (
                    <option value={DRONE_ANY}>Drone (the modelled one)</option>
                  )}
                  <option value={AGV} disabled={onIsaac || (gazebo && !simulators?.gazebo_agv?.available)}>
                    Warehouse AGV
                  </option>
                </select>
                {many && (
                  <button
                    title="remove this robot"
                    aria-label={`remove robot ${k + 1}`}
                    disabled={running}
                    onClick={() =>
                      setRows(
                        rows.filter((_, i) => i !== k),
                        extras.filter((_, i) => i !== k),
                      )
                    }
                  >
                    ×
                  </button>
                )}
              </div>
              {many && (
                <div className="fleet-row fleet-sub">
                  <select
                    aria-label={`robot ${k + 1}'s tree`}
                    title="the tree this robot flies"
                    value={trees[k] ?? ''}
                    disabled={running}
                    onChange={(e) => setExtra(k, { tree: e.target.value })}
                  >
                    <option value="">
                      {kindOf(name) === settings.robot ? 'the tree on the canvas' : `the ${kindOf(name)}'s mission tree`}
                    </option>
                    {saved.map((t) => (
                      <option key={t} value={t}>
                        saved: {t}
                      </option>
                    ))}
                  </select>
                  <span className="muted small" title="the lanes this robot sweeps">
                    {trees[k] ? 'every lane in its tree' : `lanes ${share(k).join(', ') || 'none'}`}
                  </span>
                </div>
              )}
              <div className="fleet-row fleet-sub">
                <RowText
                  aria-label={`robot ${k + 1}'s start`}
                  title="its take-off spot (an AGV: its dock), x, y in m: x < 0 is the cross-aisle; lane k's centre line is at y = 2 (k - 1) in the default warehouse. Empty: the default"
                  placeholder="start x, y: default"
                  value={extras[k].home}
                  show={showXY}
                  parse={parseXY}
                  disabled={running}
                  onCommit={(home) => setExtra(k, { home })}
                />
                <RowText
                  aria-label={`robot ${k + 1}'s lanes`}
                  title="the lanes it sweeps (from 1), e.g. 1, 2, 3. Empty: round-robin"
                  placeholder="lanes: round-robin"
                  value={extras[k].lanes}
                  show={showLanes}
                  parse={parseLanes}
                  disabled={running || !!trees[k]}
                  onCommit={(lanes) => setExtra(k, { lanes })}
                />
                {layout?.homes?.[k] && (
                  <span className="muted small" title="where it starts">
                    at ({layout.homes[k][0]}, {layout.homes[k][1]})
                  </span>
                )}
              </div>
              {gazebo && d?.unavailable && <small className="warn-text">{d.unavailable}</small>}
            </div>
          );
        })}
      </div>
      <button
        disabled={running || rows.length >= maxRobots}
        onClick={() => setRows([...rows, rows[rows.length - 1]], [...extras, { tree: '', home: null, lanes: null }])}
        title={onIsaac ? 'Isaac Sim flies one drone' : 'another robot, starting beside the last'}
      >
        + Add a robot
      </button>{' '}
      <button onClick={saveScenario} title="these settings as a scenario file (YAML): the warehouse, mission and robots">
        Save scenario
      </button>{' '}
      <button
        disabled={running}
        onClick={() => fileInput.current?.click()}
        title="run settings from a scenario file (YAML, docs/scenarios.md)"
      >
        Load scenario…
      </button>
      <input
        ref={fileInput}
        type="file"
        accept=".yaml,.yml"
        hidden
        onChange={(e) => {
          const f = e.target.files?.[0];
          if (f) loadScenario(f);
          e.target.value = '';
        }}
      />
      {layoutError && <p className="warn-text small">{layoutError}</p>}
      <small className="muted block">
        {many
          ? 'Each robot flies its tree: the tree on the canvas (for robots of its kind) or its kind\'s mission tree, ' +
            'with its share of the lanes (the Lane subtrees of the others left out); or a saved tree of its own, as ' +
            'drawn. They share where they are, stop for each other and wait at the lane mouths.' +
            (gazebo ? ` Each has its own simulation stack; ${simName} costs about as much per robot as for the first.` : '')
          : gazebo
            ? (drones.find((x) => x.name === rows[0])?.description ?? '')
            : 'Add robots for a fleet (drones, AGVs, or both): the lanes are split between them. Which drone ' +
              'applies in Gazebo; here every drone is the modelled one.'}
      </small>
      <h4>Warehouse</h4>
      <div className="field field-inline">
        <label htmlFor="open-ends">lanes open at both ends</label>
        <input
          id="open-ends"
          type="checkbox"
          checked={settings.open_ends}
          onChange={(e) => onChange({ ...settings, open_ends: e.target.checked })}
        />
        <small>off: dead-end lanes, as in the real warehouse (in, turn round, back out)</small>
      </div>
      <div className="field field-inline">
        <label htmlFor="overhang">things sticking out</label>
        <select
          id="overhang"
          value={settings.overhang ?? 'none'}
          onChange={(e) => onChange({ ...settings, overhang: e.target.value as Settings['overhang'] })}
        >
          <option value="none">none</option>
          <option value="light">light</option>
          <option value="heavy">heavy</option>
        </select>
        <small>from the top of the racks into the lane, some hanging to 1.85 m (no lower)</small>
      </div>
      {WAREHOUSE.map(numField)}
      <h4>Mission</h4>
      {MISSION.filter(([k]) => !(agv && k === 'altitude')).map(numField)}
      <h4>Python simulator only</h4>
      {gazebo && <p className="muted small">In Gazebo, the battery, wind and camera come from the simulation itself.</p>}
      <fieldset disabled={gazebo}>
        {PYTHON_ONLY.filter(([k]) => !(agv && k === 'wind')).map(numField)}
        <div className="field">
          <label htmlFor="set-dropouts">visual odometry dropouts</label>
          <input
            id="set-dropouts"
            className={dropOk ? '' : 'invalid'}
            placeholder="start:seconds, e.g. 60:1.5, 200:10"
            value={dropText}
            onChange={(e) => {
              setDropText(e.target.value);
              const d = parseDropouts(e.target.value);
              if (d) onChange({ ...settings, vo_dropouts: d });
            }}
          />
          <small>
            {agv
              ? 'off a line: a short one is waited out, one longer than 3 s stops the AGV; on a guide line it does not matter'
              : 'a short one is waited out (hover); one longer than 3 s lands the drone'}
          </small>
        </div>
      </fieldset>
    </div>
  );
}

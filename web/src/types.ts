// Shapes shared with the Python server (rowpilot/editor). See server.py for the API.

export type Category = 'composite' | 'decorator' | 'condition' | 'action';
export type ParamKind = 'int' | 'float' | 'bool' | 'choice' | 'lane';
export type ParamValue = number | boolean | string;

export interface ParamSpec {
  name: string;
  kind: ParamKind;
  default: ParamValue;
  help: string;
  choices?: string[];
  min?: number;
  max?: number;
}

export interface NodeTypeSpec {
  type: string;
  category: Category;
  group: string;
  robots: Robot[];
  help: string;
  params: ParamSpec[];
  min_children: number;
  max_children: number | null;
}

export interface GraphNode {
  id: string;
  type: string;
  name: string;
  params: Record<string, ParamValue>;
  position?: { x: number; y: number };
}

export interface GraphEdge {
  source: string;
  target: string;
}

export interface Graph {
  version: number;
  nodes: GraphNode[];
  edges: GraphEdge[];
}

export interface GraphIssue {
  node: string | null;
  message: string;
}

export type Status = 'RUNNING' | 'SUCCESS' | 'FAILURE' | 'INVALID';

export type Simulator = 'python' | 'gazebo' | 'isaac';

/** A drone (which ones: Settings.fleet), or the warehouse AGV. */
export type Robot = 'drone' | 'agv';

export interface Settings {
  simulator: Simulator;
  robot: Robot;
  /** The robots, a drone profile's name (robots/<name>/robot.yaml; GET /api/robots) or 'agv' each. Several:
   * a fleet, the lanes split between them. The Python simulator models one kind of drone. */
  fleet: string[];
  /** Each robot's tree, by position in fleet: '' its kind's tree (the canvas tree for robots of the canvas
   * tree's kind, Settings.robot; else that kind's mission tree), shared out by lanes; or a saved tree's name,
   * its own, flown as drawn. */
  trees: string[];
  /** Each robot's take-off spot [x, y] (m), or null: the default (by position in fleet; a scenario sets them). */
  homes: ([number, number] | null)[];
  /** Each robot's lanes (from 1), or null: round-robin. */
  lanes_of: (number[] | null)[];
  /** The mission's other parameters (MissionParams), e.g. from a scenario file. */
  mission_params: Record<string, number>;
  gazebo_window: boolean;
  lanes: number;
  open_ends: boolean;
  row_length: number;
  path_width: number;
  /** Things sticking out into the lanes from the top of the racks (rowpilot/overhang.py). */
  overhang: 'none' | 'light' | 'heavy';
  seed: number;
  battery: number;
  wind: number;
  vo_dropouts: [number, number][];
  altitude: number;
  sweep_speed: number;
  speed: number;
  max_time_s: number;
}

export interface EventMsg {
  kind: 'event';
  t: number;
  type: 'status' | 'log' | 'end' | 'system';
  node: string;
  source?: string; // system messages: ardupilot, mavlink, ekf, vio, sim, setup, editor
  id?: string;
  status?: Status;
  msg?: string;
  robot?: string; // a fleet: which drone (lacewing_0 ...)
}

export interface TickMsg {
  kind: 'tick';
  t: number;
  x: number;
  y: number;
  z: number;
  yaw: number;
  est_x: number;
  est_y: number;
  battery: number;
  vo_ok: boolean;
  node: string;
  robot?: string; // a fleet: which drone
}

export interface Summary {
  outcome: string;
  duration_s: number;
  battery_end_pct: number;
  lanes_completed: number[];
  lane_rms_error_m: Record<string, number>;
  max_lane_error_m: number;
  obstacle_stops?: number;
  /** A fleet: each drone's own summary. */
  members?: (Summary & { robot: string })[];
  collisions?: number;
  min_separation_m?: number | null;
}

export interface EndMsg {
  kind: 'end';
  status: 'finished' | 'stopped' | 'error';
  summary: Summary | null;
  error: string | null;
}

export type RunMessage = EventMsg | TickMsg | EndMsg;

export interface LayoutInfo {
  n_lanes: number;
  row_length: number;
  rack_depth: number;
  pitch: number;
  cross_aisle: number;
  closed_end: boolean;
  far_x: number;
  home: [number, number];
  rack_centers_y: number[];
  lane_centers_y: number[];
  planned_route: [number, number][];
  /** Each drone's take-off spot (one, without a fleet). */
  homes: [number, number][];
  /** Which robot sweeps each lane: its index in Settings.fleet (-1: nobody). */
  lane_drone: number[];
  /** Each robot's lanes (from 0). */
  lanes_of: number[][];
}

export interface SimAvailability {
  available: boolean;
  missing: string[];
}

/** Which simulators can run here; gazebo_agv: Gazebo for the AGV (it needs no ArduPilot). */
/** A drone's profile, as GET /api/robots gives it. */
export interface RobotProfile {
  name: string;
  title: string;
  description: string;
  simulators: Simulator[];
  private: boolean;
  /** Why it cannot fly on this computer (its private files are missing), or null. */
  unavailable: string | null;
  /** The drone flown when none is named (the Lacewing where its CAD is, else the Iris). */
  default?: boolean;
}

export type Simulators = Record<Simulator, SimAvailability> & { gazebo_agv?: SimAvailability };

export interface RunInfo {
  id: string;
  status: string;
  summary: Summary | null;
  error: string | null;
}

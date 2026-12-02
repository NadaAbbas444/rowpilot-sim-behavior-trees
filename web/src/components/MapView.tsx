import { memo } from 'react';
import type { DroneTrack } from '../runState';
import type { LayoutInfo, Robot } from '../types';

export interface MapDrone extends DroneTrack {
  name: string;
}

interface Props {
  layout: LayoutInfo | null;
  /** Every robot of the run (one without a fleet), in Settings.fleet's order. */
  drones: MapDrone[];
  /** The one followed: its estimated path is drawn too. */
  focus?: string;
  robot?: Robot;
}

/** A drone's colour on the map, by its index in the fleet (CSS --drone-k). */
export const droneClass = (k: number) => `drone-${k % 6}`;

/** The warehouse from above: racks, the planned path, where each robot went and where the followed one
 * thought it was. With several drones, each lane's number has the colour of the drone that sweeps it. */
function MapView({ layout: L, drones, focus, robot = 'drone' }: Props) {
  if (!L) return <div className="map muted">loading the warehouse…</div>;
  const fleet = (L.homes?.length ?? 1) > 1 || drones.length > 1;
  const x0 = L.home[0] - 1;
  const x1 = L.far_x + (L.closed_end ? 0.6 : -1);
  const ys = [...L.rack_centers_y, ...(L.homes ?? []).map(([, y]) => y)];
  const y0 = Math.min(...ys) - 0.6;
  const y1 = Math.max(...ys) + 0.6;
  const Y = (y: number) => y1 - y; // map y points left/up; SVG y points down
  const pts = (p: { x: number; y: number }[]) => p.map((q) => `${q.x.toFixed(2)},${Y(q.y).toFixed(2)}`).join(' ');
  const route = L.planned_route.map(([x, y]) => ({ x, y }));
  const homes = L.homes?.length ? L.homes : [L.home];
  return (
    <svg
      className="map"
      viewBox={`${x0} 0 ${x1 - x0} ${y1 - y0}`}
      preserveAspectRatio="xMidYMid meet"
      role="img"
      aria-label="warehouse map"
    >
      {L.rack_centers_y.map((c) => (
        <rect
          key={c}
          className="map-rack"
          x={0}
          y={Y(c + L.rack_depth / 2)}
          width={L.row_length}
          height={L.rack_depth}
        />
      ))}
      {L.closed_end && (
        <line className="map-wall" x1={L.far_x} x2={L.far_x} y1={Y(L.rack_centers_y[0] - 0.4)} y2={Y(L.rack_centers_y[L.rack_centers_y.length - 1] + 0.4)} />
      )}
      {L.lane_centers_y.map((y, i) => (
        <text
          key={i}
          className={`map-label ${fleet && (L.lane_drone?.[i] ?? 0) >= 0 ? `map-lane-owned ${droneClass(L.lane_drone?.[i] ?? 0)}` : ''}`}
          x={-0.45}
          y={Y(y) + 0.18}
          textAnchor="middle"
        >
          {i + 1}
        </text>
      ))}
      {!fleet && <polyline className="map-planned" points={pts(route)} />}
      {drones.map((d) =>
        d.name === (focus ?? drones[0]?.name) ? (
          <polyline key={`est-${d.name}`} className="map-est" points={pts(d.estPath)} />
        ) : null,
      )}
      {drones.map((d, k) => (
        <polyline key={`true-${d.name}`} className={`map-true ${fleet ? droneClass(k) : ''}`} points={pts(d.truePath)} />
      ))}
      {homes.map(([hx, hy], k) => (
        <rect
          key={k}
          className={`map-home ${fleet ? droneClass(k) : ''}`}
          x={hx - 0.2}
          y={Y(hy) - 0.2}
          width={0.4}
          height={0.4}
        />
      ))}
      {drones.map((d, k) =>
        d.last ? (
          <g
            key={`at-${d.name}`}
            className={fleet ? droneClass(k) : ''}
            transform={`translate(${d.last.x} ${Y(d.last.y)}) rotate(${(-d.last.yaw * 180) / Math.PI})`}
          >
            {(d.name ? d.name.startsWith('agv') : robot === 'agv') ? (
              <>
                <rect className="map-drone" x={-0.75} y={-0.3} width={1.5} height={0.6} rx={0.06} />
                <polygon className="map-heading" points="0.75,0 0.45,0.18 0.45,-0.18" />
              </>
            ) : (
              <polygon className={`map-drone ${d.name === focus ? 'map-focus' : ''}`} points="0.45,0 -0.3,0.3 -0.15,0 -0.3,-0.3" />
            )}
          </g>
        ) : null,
      )}
    </svg>
  );
}

export default memo(MapView);

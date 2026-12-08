// Measured sector projection only. Empty/unobserved sectors never mean free space.
const finite = (v) => typeof v === 'number' && Number.isFinite(v);
export function validateDetection(d) {
  if (!d || d.version !== 1 || !['controller_perception','ground_preview'].includes(d.source) || d.flight_authorized !== false) throw new Error('检测来源无效');
  if (!Array.isArray(d.orientation_xyzw) || d.orientation_xyzw.length !== 4 || !d.orientation_xyzw.every(finite)
      || Math.abs(d.orientation_xyzw.reduce((a,x) => a+x*x,0)-1) > .01) throw new Error('检测姿态无效');
  for (const key of ['valid_for_s','max_range_m','warning_distance_m','emergency_distance_m']) {
    if (!finite(d[key]) || d[key] <= 0 || d[key] > 100) throw new Error('检测边界无效');
  }
  if (d.valid_for_s !== (d.source === 'controller_perception' ? .6 : 2) || d.emergency_distance_m > d.warning_distance_m) throw new Error('检测时效无效');
  if (!Array.isArray(d.current_points_ned_m) || d.current_points_ned_m.length > 1800 || d.current_points_ned_m.length % 3
      || !d.current_points_ned_m.every((x) => finite(x) && Math.abs(x) <= 1e6)) throw new Error('当前扫描点无效');
  if (!Array.isArray(d.sectors) || d.sectors.length > 32) throw new Error('扇区数量无效');
  for (const s of d.sectors) {
    if (!s || typeof s.name !== 'string' || s.name.length > 64 || typeof s.has_return !== 'boolean' || typeof s.observable !== 'boolean'
        || !Number.isInteger(s.point_count) || s.point_count < 0 || s.point_count > 1000000) throw new Error('扇区观测无效');
    for (const key of ['azimuth_min_rad','azimuth_max_rad','elevation_min_rad','elevation_max_rad']) {
      if (!finite(s[key]) || Math.abs(s[key]) > Math.PI+.001) throw new Error('扇区角度无效');
    }
    if (s.has_return ? (!finite(s.distance_m) || s.distance_m < 0 || s.distance_m > d.max_range_m) : s.distance_m !== null) throw new Error('扇区距离无效');
  }
  return d;
}

export function detectionState(header, nowMs = Date.now()) {
  const d=header?.detection;
  if (!d) return 'missing';
  validateDetection(d);
  if (header.mode === 'replay') return 'replay';
  const age=nowMs-header.captured_unix_ms;
  if (!finite(age) || age < 0 || age > d.valid_for_s*1000) return 'expired';
  return d.source === 'controller_perception' ? 'live' : 'preview';
}

export function sensorPointToNed(point, origin, q) {
  const [x,y,z,w]=q, [px,py,pz]=point;
  const tx=2*(y*pz-z*py),ty=2*(z*px-x*pz),tz=2*(x*py-y*px);
  return [origin[0]+px+w*tx+y*tz-z*ty,origin[1]+py+w*ty+z*tx-x*tz,origin[2]+pz+w*tz+x*ty-y*tx];
}

export function sectorFan(header, sector, steps=16) {
  const d=validateDetection(header.detection), origin=header.origin_ned_m;
  if (!Array.isArray(origin) || origin.length !== 3 || !origin.every(finite) || !Number.isInteger(steps) || steps < 1 || steps > 64) throw new Error('扇区几何无效');
  let width=sector.azimuth_max_rad-sector.azimuth_min_rad;
  if (width <= 0) width+=2*Math.PI;
  const distance=sector.has_return ? sector.distance_m : d.max_range_m;
  const rim=[];
  for(let i=0;i<=steps;i++){
    const angle=sector.azimuth_min_rad+width*i/steps;
    rim.push(sensorPointToNed([distance*Math.cos(angle),distance*Math.sin(angle),0],origin,d.orientation_xyzw));
  }
  const triangles=[];
  for(let i=0;i<steps;i++)triangles.push(...origin,...rim[i],...rim[i+1]);
  return {triangles,outline:[origin,...rim,origin]};
}

export function sectorColor(d,sector,state) {
  if (state === 'expired' || state === 'replay' || !sector.has_return) return '#8493a7';
  if (sector.distance_m <= d.emergency_distance_m) return '#ff5c65';
  if (sector.distance_m <= d.warning_distance_m) return '#ffbc55';
  return '#41dce8'; // measured return, never a free-space certification
}

export const MAX_POINTS = 24000;
import {validateDetection} from './map3d_detection.mjs';

export function nedToView(point) {
  if (!Array.isArray(point) || point.length !== 3 || !point.every(Number.isFinite)) throw new Error('无效坐标');
  return [point[0], -point[2], point[1]];
}

export function decodeSnapshot(buffer) {
  if (!(buffer instanceof ArrayBuffer) || buffer.byteLength < 4 || buffer.byteLength > 400000) throw new Error('点云包大小无效');
  const headerSize = new DataView(buffer).getUint32(0, true);
  if (headerSize > 65536 || headerSize + 4 > buffer.byteLength) throw new Error('点云包头无效');
  const header = JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(new Uint8Array(buffer, 4, headerSize)));
  if (header.type !== 'mapping.snapshot' || header.version !== 1 || header.frame !== 'world_ned'
      || header.encoding !== 'float32-le-xyz' || !Number.isInteger(header.point_count)
      || header.point_count < 0 || header.point_count > MAX_POINTS
      || !['live', 'replay'].includes(header.mode) || !['live', 'synthetic'].includes(header.source_kind)
      || (header.mode === 'live' && header.source_kind !== 'live')
      || typeof header.session_id !== 'string' || !Number.isInteger(header.revision)
      || header.revision < 0 || header.flight_authorized !== false) throw new Error('不支持的点云协议');
  const offset = 4 + headerSize;
  if (buffer.byteLength !== offset + header.point_count * 12) throw new Error('点云长度不匹配');
  nedToView(header.origin_ned_m);
  if (!Array.isArray(header.scan_trail_ned_m) || header.scan_trail_ned_m.length > 256) throw new Error('无效扫描轨迹');
  header.scan_trail_ned_m.forEach(nedToView);
  if (header.detection !== undefined) validateDetection(header.detection);
  const view = new DataView(buffer, offset);
  const points = new Float32Array(header.point_count * 3);
  for (let i = 0; i < points.length; i++) {
    const value = view.getFloat32(i * 4, true);
    if (!Number.isFinite(value) || Math.abs(value) > 1e6) throw new Error('点云包含无效数值');
    points[i] = value;
  }
  return { header, points };
}

import {test} from 'node:test';
import assert from 'node:assert/strict';
import {validateDetection,detectionState,sectorFan,sensorPointToNed,sectorColor} from '../frontend/static/map3d_detection.mjs';
function header(){
  return {mode:'live',captured_unix_ms:10000,origin_ned_m:[10,20,-2],detection:{version:1,source:'controller_perception',flight_authorized:false,
    orientation_xyzw:[0,0,0,1],valid_for_s:.6,max_range_m:40,warning_distance_m:2.5,emergency_distance_m:.8,current_points_ned_m:[13,20,-2],
    sectors:[{name:'front',azimuth_min_rad:-Math.PI/8,azimuth_max_rad:Math.PI/8,elevation_min_rad:-.3,elevation_max_rad:.3,
      has_return:true,distance_m:3,point_count:3,observable:true}]}};
}
test('controller expiry uses original scan age; replay cannot become live',()=>{
  const h=header();assert.equal(detectionState(h,10599),'live');assert.equal(detectionState(h,10601),'expired');
  h.mode='replay';assert.equal(detectionState(h,10001),'replay');
});
test('sensor orientation rotates fan with aircraft and preserves NED height',()=>{
  const q=[0,0,Math.sin(Math.PI/4),Math.cos(Math.PI/4)];
  const p=sensorPointToNed([3,0,0],[10,20,-2],q);assert(Math.abs(p[0]-10)<1e-8);assert(Math.abs(p[1]-23)<1e-8);assert.equal(p[2],-2);
  const h=header();h.detection.orientation_xyzw=q;
  const fan=sectorFan(h,h.detection.sectors[0],2);assert(Math.abs(fan.outline[2][1]-23)<1e-8);
});
test('missing returns and stale sectors never show a live obstacle/safe region',()=>{
  const h=header(),s=h.detection.sectors[0];
  assert.equal(sectorColor(h.detection,s,'expired'),'#8493a7');
  s.has_return=false;s.distance_m=null;validateDetection(h.detection);
  assert.equal(sectorColor(h.detection,s,'live'),'#8493a7');
  s.distance_m=40;assert.throws(()=>validateDetection(h.detection));
});
test('oversized points, false authorization and extended age rejected',()=>{
  for(const mutate of [d=>d.flight_authorized=true,d=>d.valid_for_s=2,d=>d.current_points_ned_m=new Array(1803).fill(0)]){
    const h=header();mutate(h.detection);assert.throws(()=>validateDetection(h.detection));
  }
});
test('back sector wraps correctly instead of drawing a 315 degree fan',()=>{
  const h=header(),s={...h.detection.sectors[0],azimuth_min_rad:7*Math.PI/8,azimuth_max_rad:-7*Math.PI/8};
  const fan=sectorFan(h,s,2);assert(Math.abs(fan.outline[2][0]-7)<1e-8);
});

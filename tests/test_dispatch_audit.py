import json
import time

import pytest

from control.dispatch_audit import DispatchAudit


def test_audit_exact_client_boundary_ages_bounded_and_explicit_outcome(tmp_path):
    audit=DispatchAudit(tmp_path/'audit.json','Drone1',capacity=2)
    for i in range(3):audit.record((10.,10.1,10.05,.6,123),10.2+i*.01,10.205+i*.01,.15,'client_submit_returned')
    assert not audit.path.exists()  # callbacks do not write files
    report=audit.save()
    assert report['total']==3 and report['retained']==2 and report['overwritten']==1
    assert report['summary']['lidar_request_age_ms']['maximum']==pytest.approx(220)
    assert report['summary']['state_age_ms']['maximum']==pytest.approx(170)
    assert report['summary']['rpc_submit_ms']['p95']==pytest.approx(5)
    assert report['server_acknowledged'] is False


def test_bad_context_and_submit_failure_cannot_be_reported_as_success(tmp_path):
    audit=DispatchAudit(tmp_path/'audit.json','Drone1')
    audit.record((11.,10.,10.,.6,1),10.2,10.3,.1,'client_submit_returned')
    audit.record((10.,10.,10.,.6,1),10.2,10.3,.1,'client_submit_raised')
    report=audit.save()
    assert report['invalid_contexts']==1
    assert report['summary']['lidar_request_age_ms'] is None


def test_proxy_samples_at_actual_invocation_after_guard_and_keeps_authority(tmp_path):
    from test_swarm_wiring import bridge_fixture
    from test_gateway_freshness import scan
    bridge,raw,_=bridge_fixture()
    audit=DispatchAudit(tmp_path/'audit.json','Drone2')
    bridge.proxy.dispatch_audit=audit
    bridge.raw_lidar_supplier=lambda:scan(2_000_000_000,rpc_age=.3)
    bridge.proxy.moveByVelocityAsync(0.,0.,0.,.15,vehicle_name='Drone2')
    assert len(raw.calls)==1 and audit.total==1
    report=audit.save()
    assert report['summary']['lidar_request_age_ms']['minimum']>=300
    assert report['summary']['budget_after_duration_ms']['minimum']>0


def test_rejected_command_has_no_success_audit_or_rpc(tmp_path):
    from test_swarm_wiring import bridge_fixture
    from test_gateway_freshness import scan
    from control.velocity_controller import VelocityCommandRejected
    bridge,raw,_=bridge_fixture();audit=DispatchAudit(tmp_path/'audit.json','Drone2')
    bridge.proxy.dispatch_audit=audit
    bridge.raw_lidar_supplier=lambda:scan(2_000_000_000,rpc_age=1.)
    with pytest.raises(VelocityCommandRejected):bridge.proxy.moveByVelocityAsync(0.,0.,0.,.15,vehicle_name='Drone2')
    assert not raw.calls and audit.total==0


def test_slow_audit_context_cannot_extend_state_or_scan_deadlines(tmp_path):
    from test_swarm_wiring import bridge_fixture
    from test_gateway_freshness import scan
    from control.velocity_controller import VelocityCommandRejected
    bridge,raw,_=bridge_fixture()
    bridge.proxy.final_motion_guard=bridge.guard_dispatch_boundary
    bridge.proxy.dispatch_audit=DispatchAudit(tmp_path/'audit.json','Drone2')
    bridge.raw_lidar_supplier=lambda:scan(2_000_000_000)
    original=bridge.proxy.motion_audit_context
    def delayed():
        value=original();time.sleep(.65);return value
    bridge.proxy.motion_audit_context=delayed
    with pytest.raises(VelocityCommandRejected):bridge.proxy.moveByVelocityAsync(0.,0.,0.,.15,vehicle_name='Drone2')
    assert not raw.calls and bridge.proxy.dispatch_audit.total==0


def test_audit_callback_cannot_bypass_final_authority_recheck(tmp_path):
    from test_swarm_wiring import bridge_fixture
    bridge,raw,_=bridge_fixture()
    bridge.proxy.dispatch_audit=DispatchAudit(tmp_path/'audit.json','Drone2')
    original=bridge.proxy.motion_audit_context
    def revoked():
        value=original();bridge.authority.release(bridge.name,bridge.controller_id);return value
    bridge.proxy.motion_audit_context=revoked
    with pytest.raises(PermissionError):bridge.proxy.moveByVelocityAsync(0.,0.,0.,.15,vehicle_name='Drone2')
    assert not raw.calls


def test_final_boundary_without_safety_context_rejects_before_rpc():
    from test_swarm_wiring import bridge_fixture
    from control.velocity_controller import VelocityCommandRejected
    bridge,raw,_=bridge_fixture()
    bridge.proxy.motion_guard=lambda api,args,kwargs:(args,kwargs)
    with pytest.raises(VelocityCommandRejected,match='dispatch_safety_context_unavailable'):
        bridge.proxy.moveByVelocityAsync(0.,0.,0.,.15,vehicle_name=bridge.name)
    assert not raw.calls

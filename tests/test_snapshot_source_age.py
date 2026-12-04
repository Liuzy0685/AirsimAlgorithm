"""Source age must survive serialization across unrelated monotonic epochs."""
import json
import pytest
from coordination.wire import (build_swarm_snapshot_envelope, parse_envelope,
    parse_swarm_snapshot, WireError)
from coordination.controller_link import ControllerLink
from coordination.runtime_config import ServiceConfig
from test_wire import _snapshot, _state


def envelope(*, source_now=100.125, collection=.25):
    return build_swarm_snapshot_envelope(
        _snapshot(states={"Drone1": _state()}, collection_duration=collection),
        configured_names=["Drone1"], producer_id="a-state-service", stream_id="s",
        mono_clock=lambda: source_now, wall_clock=lambda: 1.)


def decode(env, received=10.):
    return parse_swarm_snapshot(parse_envelope(json.dumps(env)), received_at=received)


def test_source_collection_and_publish_residence_survive_unrelated_epochs():
    env = envelope()
    assert env["payload"]["freshness_age_s"] == .375
    snap = decode(env)
    assert snap.timestamp == 9.625
    assert snap.acquired_at["Drone1"] == 9.625
    assert snap.states["Drone1"].received_monotonic_seconds == 9.625
    env["sent_at_unix_ms"] = 999999999999
    assert decode(env).timestamp == snap.timestamp


def test_controller_expires_at_original_point_six_boundary():
    now = [10.]
    link = ControllerLink(ServiceConfig(), "Drone1", ["Drone1"], clock=lambda: now[0])
    link._connected = True
    # Collection + publication already consumes .375s of the .6s budget.
    link.ingest(parse_envelope(json.dumps(envelope())))
    assert link.snapshot() is not None
    now[0] = 10.224
    assert link.snapshot() is not None
    now[0] = 10.226
    assert link.snapshot() is None
    assert link.snapshot_diagnostic()["reason"] == "expired"
    # Replayed sequence cannot refresh the anchor.
    link.ingest(parse_envelope(json.dumps(envelope())))
    assert link.snapshot() is None


def test_already_expired_source_is_not_renewed_on_receipt():
    env = envelope(source_now=100.5)
    now = [1000.]
    link = ControllerLink(ServiceConfig(), "Drone1", ["Drone1"], clock=lambda: now[0])
    link._connected = True
    link.ingest(parse_envelope(json.dumps(env)))
    assert link.snapshot() is None
    assert link.snapshot_diagnostic()["age_s"] == .75


def test_legacy_payload_at_least_preserves_collection_age():
    env = envelope()
    del env["payload"]["freshness_age_s"]
    assert decode(env).timestamp == 9.75


@pytest.mark.parametrize("age", [True, None, "0.5", -1., float("nan"), float("inf"), .125])
def test_invalid_or_understated_age_is_rejected(age):
    env = envelope()
    env["payload"]["freshness_age_s"] = age
    with pytest.raises(WireError, match="freshness age"):
        decode(env)


@pytest.mark.parametrize("source_now", [99., float("nan"), float("inf"), True])
def test_invalid_source_clock_is_rejected(source_now):
    with pytest.raises(WireError, match="source snapshot timing"):
        envelope(source_now=source_now)


def test_republishing_same_source_adds_residence_age():
    assert decode(envelope(source_now=100.5)).timestamp < decode(envelope()).timestamp


def test_exact_point_six_boundary_is_rejected():
    link = ControllerLink(ServiceConfig(), "Drone1", ["Drone1"], clock=lambda: 0.)
    link._connected = True
    link.ingest(parse_envelope(json.dumps(envelope(source_now=100., collection=.6))))
    assert link.snapshot() is None
    assert link.snapshot_diagnostic()["age_s"] == .6


@pytest.mark.parametrize("collection, elapsed, valid", [(.25, .125, True), (.5, .125, False), (.6, 0., False)])
def test_ack_admission_uses_source_collection_age(collection, elapsed, valid):
    from dataclasses import replace
    from test_swarm_wiring import fixture, command, send_command, connect_controller
    clock, names, publisher, ingress, service = fixture()
    connect_controller(service, publisher, names)
    publisher._latest_snapshot = replace(publisher.latest_snapshot, collection_duration=collection)
    clock.now += elapsed
    ack, _ = send_command(service, command())
    assert ack["payload"]["accepted"] is valid
    if not valid:
        assert ack["payload"]["reason"] == "no_authoritative_snapshot"


def test_invalid_source_timing_clears_cached_publisher_authority():
    from test_swarm_wiring import fixture
    clock, names, publisher, ingress, service = fixture()
    assert publisher.authoritative
    # Simulate mismatched or regressed publisher clock: fail closed, no old frame.
    publisher._mono_clock = lambda: clock() - 1.
    assert publisher.collect_and_publish() is None
    assert not publisher.authoritative
    assert publisher.latest_envelope is None
    assert publisher.latest_snapshot is None
    assert "source snapshot timing" in publisher.last_error

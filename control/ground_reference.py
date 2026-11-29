"""Server-side preflight evidence for recovery; never supplied by a mission body."""
import hashlib
import copy
import json
import math
from control.ground_contact import is_stationary_ground_contact
from models.collision_state import CollisionState
from models.vehicle_state import VehicleState
from control.local_simulator_identity import valid_identity

REFERENCE_KIND='airsim_ground_preflight_v1'


def profile_fingerprint(profile):
    value=dict(vehicles=profile.settings['Vehicles'],map_revision=profile.map.revision)
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def _vector(values):
    return isinstance(values,(list,tuple)) and len(values)==3 and all(
        type(v) in (int,float) and math.isfinite(v) for v in values)


def valid_ground_reference(profile,name,ref):
    try:
        if (ref.get('reference_kind')!=REFERENCE_KIND or ref.get('reference_vehicle')!=name
                or ref.get('reference_profile_sha256')!=profile_fingerprint(profile)
                or type(ref.get('landed_state')) is not int or ref['landed_state']!=0
                or not _vector(ref.get('position_ned_m')) or not _vector(ref.get('velocity_ned_mps'))
                or math.dist(ref['velocity_ned_mps'],[0,0,0])>=.05):return False
        sim,stamp=ref['sim_timestamp_ns'],ref['collision_timestamp_ns']
        identity=ref.get('reference_simulator_identity')
        if identity is not None and not valid_identity(identity):return False
        if (type(sim) is not int or sim<=0 or type(stamp) is not int or not 0<=stamp<=sim
                or type(ref['collision_has_collided']) is not bool
                or not isinstance(ref['collision_object_name'],str)
                or len(ref['collision_object_name'])>128
                or not _vector(ref['collision_normal_ned'])
                or type(ref['collision_penetration_depth']) not in (int,float)
                or not math.isfinite(ref['collision_penetration_depth'])):return False
        if stamp==0:return ref['collision_has_collided'] is False
        return is_stationary_ground_contact(CollisionState(
            has_collided=ref['collision_has_collided'],raw_timestamp=stamp,
            object_name=ref['collision_object_name'],normal_ned=list(ref['collision_normal_ned']),
            penetration_depth=ref['collision_penetration_depth']),VehicleState(
                landed_state=0,linear_velocity_ned_mps=list(ref['velocity_ned_mps'])))
    except (TypeError,ValueError,KeyError,AttributeError):return False


def capture_ground_reference(profile,name,state,collision,*,simulator_identity=None):
    ref=dict(copy.deepcopy(state),reference_kind=REFERENCE_KIND,reference_vehicle=name,
        reference_profile_sha256=profile_fingerprint(profile),
        reference_simulator_identity=copy.deepcopy(simulator_identity),
        collision_timestamp_ns=collision.time_stamp,collision_has_collided=collision.has_collided,
        collision_object_name=collision.object_name,
        collision_normal_ned=[collision.normal.x_val,collision.normal.y_val,collision.normal.z_val],
        collision_penetration_depth=collision.penetration_depth)
    if not valid_ground_reference(profile,name,ref):
        raise ValueError(f'{name}: preflight ground/collision evidence is invalid')
    return ref

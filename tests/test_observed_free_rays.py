import math
import numpy as np
from mapping.occupancy_grid import OccupancyGridMap,OccupancyGridParams,FREE,OCCUPIED,UNKNOWN
from mapping.distance_field import DistanceField
from planners.route_subgoals import RouteSubgoalSelector
from flight_modes.automatic_mode import _build_occupancy_grid_params


def grid(clip=True):
    return OccupancyGridMap(OccupancyGridParams(clip_observed_free_rays=clip,max_range_m=15,
        min_range_m=.1,self_filter_radius_m=.1,inflation_cells=0,map_radius_m=50))


def test_real_far_return_certifies_only_its_bounded_prefix_and_no_fake_wall():
    g=grid();g.update(np.array([[30.,0.,0.]]),(0,0,-2),0.)
    assert g.state_at(10.,0.)==FREE
    assert g.state_at(15.,0.)==FREE
    assert g.state_at(20.,0.)==UNKNOWN
    assert g.get_occupied_points()==[]


def test_legacy_default_still_discards_far_returns():
    g=grid(False);g.update(np.array([[30.,0.,0.]]),(0,0,-2),0.)
    assert g.state_at(10.,0.)==UNKNOWN


def test_near_hit_stays_occupied_and_no_cells_behind_it_are_invented_free():
    g=grid();g.update(np.array([[5.,0.,0.]]),(0,0,-2),0.)
    assert g.state_at(4.,0.)==FREE and g.state_at(5.,0.)==OCCUPIED
    assert g.state_at(8.,0.)==UNKNOWN


def test_invalid_and_out_of_band_returns_never_clear_space():
    g=grid();g.update(np.array([[float('nan'),0.,0.],[float('inf'),0.,0.],[30.,0.,2.]]),(0,0,-2),0.)
    assert g.state_at(5.,0.)==UNKNOWN


def test_far_prefix_uses_pose_and_heading_and_unblocks_street_subgoal():
    g=grid();g.update(np.array([[30.,0.,0.]]),(10,10,-2),math.pi/2)
    assert g.state_at(10.,20.)==FREE
    guide=RouteSubgoalSelector().select((10,10,-2),[(10,10),(10,40)],(10,40),1,
        DistanceField(),lambda x,y:g.state_at(x,y)==FREE,clearance=.9,lookahead=3,max_deviation=2)
    assert guide.valid and guide.target_xy==(10.,13.)


def test_far_ray_work_is_bounded_by_clipped_endpoint_cells():
    g=grid();count=[];original=g._raycast_update
    def cast(*a,**kw):count.append(1);return original(*a,**kw)
    g._raycast_update=cast
    g.update(np.repeat([[30.,0.,0.]],8000,axis=0),(0,0,-2),0.)
    assert len(count)==1


def test_only_explicit_city_setting_enables_clipping():
    assert not _build_occupancy_grid_params({}).clip_observed_free_rays
    assert _build_occupancy_grid_params({'occupancy_grid':{'clip_observed_free_rays':True}}).clip_observed_free_rays

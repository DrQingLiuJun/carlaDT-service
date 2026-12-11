from types import SimpleNamespace as NS

import pytest

from backend.traffic_rules import LaneRules


class Location:
    def __init__(self,x,y,z=0.):
        self.x,self.y,self.z=x,y,z


class Waypoint:
    lane_type='Driving'
    lane_width=4.
    road_id=1
    is_junction=False

    def __init__(self,x,y):
        self.lane_id=-1 if y<2. else 1
        self.transform=NS(location=Location(x,0. if y<2. else 4.),rotation=NS(yaw=0. if y<2. else 180.))
        self.left_lane_marking=self.right_lane_marking=NS(type='Solid')

    def get_left_lane(self):
        return Waypoint(self.transform.location.x,4. if self.lane_id==-1 else 0.)

    def get_right_lane(self):
        return None


class Map:
    name='HAUT_Map'

    def get_waypoint(self,location,project_to_road=True):
        if not project_to_road and not -2.<=location.y<=6.:
            return None
        return Waypoint(location.x,location.y)


def policy():
    settings=dict(map_name='HAUT_Map',bidirectional_regions=[[[-20.,-5.],[-10.,-5.],[-10.,8.],[-20.,8.]]])
    return LaneRules(Map(),Waypoint(0.,0.),settings,(-50.,-50.,0.),(50.,50.,0.))


def test_marked_lanes_accept_their_direction_and_reject_wrong_way_fallbacks():
    rules=policy()
    assert rules.allows_heading(0.,0.,0.)
    assert not rules.allows_heading(0.,0.,180.)
    assert rules.allows_heading(0.,4.,180.)
    with pytest.raises(ValueError,match='逆行'):
        rules.validate([(3.,0.,0.),(2.,0.,0.),(1.,0.,0.)])


def test_unmarked_left_region_supports_both_directions():
    rules=policy()
    assert rules.allows_heading(-15.,0.,0.) and rules.allows_heading(-15.,0.,180.)
    assert rules.validate([(-13.,0.,180.),(-15.,0.,180.)])['wrong_way_distance']==0.


def test_road_centerline_is_preferred_to_a_parallel_offset():
    rules=policy()
    assert rules.route_cost([(0.,0.,0.),(5.,0.,0.)])<rules.route_cost([(0.,1.,0.),(5.,1.,0.)])


def test_solid_divider_cannot_be_crossed_for_a_shorter_route():
    rules=policy()
    assert not rules.transition_allowed(rules.reference(0.,0.),rules.reference(0.,4.))


def test_no_network_region_remains_available_for_hybrid_connectors():
    rules=policy()
    rules.goal=(0.,20.,120.)
    assert rules.reference(0.,20.) is None
    assert rules.allows_heading(0.,20.,120.)


def test_network_endpoints_do_not_allow_a_shortcut_through_unmapped_interior():
    rules=policy()
    rules.start,rules.goal=(0.,0.,0.),(10.,4.,180.)
    assert not rules.allows_heading(5.,20.,0.)

#!/usr/bin/env python3
"""
mission_upload_inflight_test.py

The test everything so far has been building toward: does pushing a NEW
mission while the aircraft is ALREADY FLYING AUTO on an existing one work
cleanly -- continuous navigation, no reset-to-home, no stall/circle -- or
does it disrupt the flight.

⚠️ FIX (post first run): the landing point is now PINNED to actual home
(HOME_LAT/HOME_LON below, overridable via --home-lat/--home-lon), separate
from the live-position-based cruise start. First run conflated the two --
the VTOL-land item ended up ~1000m from home because the replan happened
near the far end of a 1000m line, and the land point was built from the
same live-GPS coordinate as the new cruise origin. It landed correctly
(SIM Hit ground at 0.5 m/s, clean disarm) just in the wrong place.

Does NOT arm, does NOT change mode. Meant to be run WHILE the aircraft is
already armed, in AUTO, and flying an uploaded mission -- ideally well
INTO the cruise, not near its end (first run's current_seq was 201/202,
i.e. already at the VTOL-land item -- more "replan as the old mission
finishes" than a true mid-cruise interruption).

Sequence:
1. Reads current_seq BEFORE the second push (mission A, in progress).
2. Reads the vehicle's ACTUAL live position -- per Elijah's confirmation
   that ia-tigris replans starting from wherever the plane currently is.
3. Builds mission B: cruise starts from live position, but the VTOL-land
   item targets true home, not live position.
4. Pushes mission B. Times it.
5. Reads current_seq immediately after the push, BEFORE calling
   set_current -- shows the FC's default mid-flight-push behavior.
6. Explicitly calls set_current(1) (index 0 is always home -- confirmed
   ArduPilot behavior) and reads current_seq again.
7. Samples /mavros/vfr_hud before/during/after to check for any
   airspeed/groundspeed glitch during the push.

Usage (run while armed, AUTO, flying, ideally mid-cruise):
    python3 mission_upload_inflight_test.py --spacing 5 --count 200 --alt 50
"""

import argparse
import math
import time

import rospy
from sensor_msgs.msg import NavSatFix
from mavros_msgs.msg import Waypoint, State, WaypointList, VFR_HUD
from mavros_msgs.srv import (
    WaypointPush,
    WaypointPushRequest,
    WaypointSetCurrent,
    WaypointSetCurrentRequest,
)

MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_VTOL_LAND = 85
FRAME_GLOBAL_RELATIVE_ALT = 3
REPLAN_WINDOW_S = 10.0

# True home/launch point -- matches every other script and session in this
# project (Session 10/11's verified home lat/lon). The landing point must
# stay pinned here regardless of where in the mission a replan triggers.
HOME_LAT = -35.3632622
HOME_LON = 149.1652376


def meters_to_latlon_offset(lat0, dx_m, dy_m):
    lat_rad = math.radians(lat0)
    m_per_deg_lat = 111132.954 - 559.822 * math.cos(2 * lat_rad) + 1.175 * math.cos(4 * lat_rad)
    m_per_deg_lon = (
        111412.84 * math.cos(lat_rad)
        - 93.5 * math.cos(3 * lat_rad)
        + 0.118 * math.cos(5 * lat_rad)
    )
    dlat = dy_m / m_per_deg_lat
    dlon = dx_m / m_per_deg_lon
    return dlat, dlon


def make_nav_waypoint(lat, lon, alt, is_current=False):
    wp = Waypoint()
    wp.frame = FRAME_GLOBAL_RELATIVE_ALT
    wp.command = MAV_CMD_NAV_WAYPOINT
    wp.is_current = is_current
    wp.autocontinue = True
    wp.param1 = 0.0
    wp.param2 = 4.0
    wp.param3 = 0.0
    wp.param4 = float("nan")
    wp.x_lat = lat
    wp.y_long = lon
    wp.z_alt = alt
    return wp


def build_full_mission(cruise_start_lat, cruise_start_lon, alt, spacing, count, land_lat, land_lon):
    # index 0: placeholder. ArduPilot treats mission seq #0 as home
    # regardless of contents -- confirmed, not configurable.
    home_placeholder = make_nav_waypoint(cruise_start_lat, cruise_start_lon, 0.0, is_current=False)

    # index 1..N: cruise, starting from wherever the replan actually
    # triggers (live position) -- this is the part that should move.
    cruise = []
    for idx in range(count):
        dlat, dlon = meters_to_latlon_offset(cruise_start_lat, idx * spacing, 0.0)
        cruise.append(
            make_nav_waypoint(
                cruise_start_lat + dlat, cruise_start_lon + dlon, alt, is_current=(idx == 0)
            )
        )

    # final index: VTOL landing -- pinned to true home/land_lat/land_lon,
    # NOT cruise_start_lat/lon. This is the fix.
    vtol_land = Waypoint()
    vtol_land.frame = FRAME_GLOBAL_RELATIVE_ALT
    vtol_land.command = MAV_CMD_NAV_VTOL_LAND
    vtol_land.is_current = False
    vtol_land.autocontinue = True
    vtol_land.param1 = 0.0
    vtol_land.param2 = 0.0
    vtol_land.param3 = 0.0
    vtol_land.param4 = float("nan")
    vtol_land.x_lat = land_lat
    vtol_land.y_long = land_lon
    vtol_land.z_alt = 0.0

    return [home_placeholder] + cruise + [vtol_land]


_state = {"value": None}
_gps = {"value": None}
_hud = {"value": None}


def _state_cb(msg):
    _state["value"] = msg


def _gps_cb(msg):
    _gps["value"] = msg


def _hud_cb(msg):
    _hud["value"] = msg


def wait_for(store, timeout=5.0):
    start = time.time()
    while store["value"] is None and (time.time() - start) < timeout:
        rospy.sleep(0.05)
    return store["value"]


def get_current_seq(timeout=3.0):
    box = {"value": None}

    def cb(msg):
        box["value"] = msg.current_seq

    sub = rospy.Subscriber("/mavros/mission/waypoints", WaypointList, cb)
    start = time.time()
    while box["value"] is None and (time.time() - start) < timeout:
        rospy.sleep(0.05)
    sub.unregister()
    return box["value"]


def log_hud(label):
    hud = _hud["value"]
    if hud is not None:
        rospy.loginfo(
            "  [%s] airspeed=%.1f groundspeed=%.1f altitude=%.1f"
            % (label, hud.airspeed, hud.groundspeed, hud.altitude)
        )
    else:
        rospy.logwarn("  [%s] no vfr_hud data yet" % label)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spacing", type=float, default=5.0)
    parser.add_argument("--count", type=int, default=200)
    parser.add_argument("--alt", type=float, default=50.0)
    parser.add_argument("--home-lat", type=float, default=HOME_LAT, help="landing point latitude, defaults to known SITL home")
    parser.add_argument("--home-lon", type=float, default=HOME_LON, help="landing point longitude, defaults to known SITL home")
    args = parser.parse_args()

    rospy.init_node("mission_upload_inflight_test", anonymous=True)
    rospy.Subscriber("/mavros/state", State, _state_cb)
    rospy.Subscriber("/mavros/global_position/global", NavSatFix, _gps_cb)
    rospy.Subscriber("/mavros/vfr_hud", VFR_HUD, _hud_cb)

    rospy.loginfo("mission_upload_inflight_test: waiting for state/gps/vfr_hud...")
    state = wait_for(_state)
    gps = wait_for(_gps)
    wait_for(_hud)

    if state is None or gps is None:
        rospy.logerr("mission_upload_inflight_test: didn't get state/gps in time -- aborting")
        return

    rospy.loginfo(
        "mission_upload_inflight_test: state armed=%s guided=%s mode=%s"
        % (state.armed, state.guided, state.mode)
    )
    if state.mode != "AUTO":
        rospy.logwarn(
            "mission_upload_inflight_test: mode is '%s', not AUTO -- this test is meant to "
            "run while flying AUTO on an existing mission. Proceeding anyway, but results "
            "won't reflect the intended scenario." % state.mode
        )

    rospy.wait_for_service("/mavros/mission/push")
    rospy.wait_for_service("/mavros/mission/set_current")
    push_srv = rospy.ServiceProxy("/mavros/mission/push", WaypointPush)
    set_current_srv = rospy.ServiceProxy("/mavros/mission/set_current", WaypointSetCurrent)

    rospy.loginfo("=" * 60)
    rospy.loginfo("LIVE IN-FLIGHT REPLAN TEST")
    rospy.loginfo("=" * 60)

    log_hud("before push")
    seq_before = get_current_seq()
    rospy.loginfo("  current_seq BEFORE push (mission A, in progress): %s" % seq_before)

    cur_lat = gps.latitude
    cur_lon = gps.longitude
    rospy.loginfo(
        "  building mission B: cruise starts from LIVE position lat=%.7f lon=%.7f; "
        "landing point pinned to home lat=%.7f lon=%.7f"
        % (cur_lat, cur_lon, args.home_lat, args.home_lon)
    )
    mission_b = build_full_mission(
        cur_lat, cur_lon, args.alt, args.spacing, args.count, args.home_lat, args.home_lon
    )

    req = WaypointPushRequest()
    req.start_index = 0
    req.waypoints = mission_b

    t0 = time.time()
    resp = push_srv(req)
    elapsed = time.time() - t0

    if not resp.success:
        rospy.logerr("  push FAILED (success=False) after %.2fs -- aborting" % elapsed)
        return

    margin = REPLAN_WINDOW_S - elapsed
    rospy.loginfo(
        "  push SUCCESS -- %d items transferred in %.2fs (window ~%.1fs, margin %.2fs%s)"
        % (resp.wp_transfered, elapsed, REPLAN_WINDOW_S, margin, " -- OVER BUDGET" if margin < 0 else "")
    )

    log_hud("immediately after push")
    seq_after_push_no_set_current = get_current_seq()
    rospy.loginfo(
        "  current_seq AFTER push, BEFORE set_current: %s (FC's default mid-flight-push "
        "behavior, unmodified)" % seq_after_push_no_set_current
    )

    set_req = WaypointSetCurrentRequest()
    set_req.wp_seq = 1
    set_resp = set_current_srv(set_req)
    rospy.loginfo("  set_current(1): success=%s" % set_resp.success)

    rospy.sleep(0.5)
    seq_final = get_current_seq()
    rospy.loginfo("  current_seq AFTER set_current(1): %s" % seq_final)

    log_hud("after set_current")
    rospy.sleep(2.0)
    log_hud("+2s settle")

    rospy.loginfo("=" * 60)
    if seq_after_push_no_set_current in (0, None):
        rospy.logwarn(
            "  RESULT: mid-flight push did NOT preserve a sane current_seq on its own "
            "(%s) -- set_current(1) is REQUIRED after every in-flight push."
            % seq_after_push_no_set_current
        )
    else:
        rospy.loginfo(
            "  RESULT: mid-flight push left current_seq at %s without any explicit call -- "
            "compare against set_current(1)'s forced value of %s."
            % (seq_after_push_no_set_current, seq_final)
        )
    rospy.loginfo(
        "  Check P2 for AP: Mission / waypoint log lines and watch the map for any visible "
        "jump, circle, or dive during this push -- that's the real pass/fail signal."
    )
    rospy.loginfo(
        "  Landing point in this mission: lat=%.7f lon=%.7f -- verify against P2 map, should "
        "be at/near actual home, not near wherever this push happened to trigger."
        % (args.home_lat, args.home_lon)
    )


if __name__ == "__main__":
    main()

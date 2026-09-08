#!/usr/bin/env python3
"""
mission_upload_test.py

⚠️ MISSION STRUCTURE (per Brayden's design):
- Launch and landing are VTOL. Everything else -- the point-to-point
  cruise -- flies in fixed-wing plane mode. Confirmed this already happens
  automatically the moment AUTO picks up a mission of plain NAV_WAYPOINT
  items ("Transition started" -> "Transition airspeed reached" ->
  "Transition done" in yesterday's flight), no special handling needed.
- Launch stays MANUAL (GUIDED arm + takeoff) -- unchanged, per the existing
  safety decision in guidance_node.py. This script does not arm or change
  mode, same as before.
- Landing is NEW here: previously the mission had no landing item and
  ended via RTL. This version appends a MAV_CMD_NAV_VTOL_LAND (85) item --
  the same command SITL's own default 7-item mission uses as its final
  item ("WP: item #6 F:3 C: 85", confirmed in the P1 bring-up log).

⚠️ ARDUPILOT RESERVES MISSION SEQ #0 FOR HOME -- CONFIRMED EMPIRICALLY:
Ground test pushed 200 real NAV_WAYPOINT items starting at array index 0,
set is_current=True on index 0, called set_current(0) explicitly after the
push -- current_seq still came back 1, is_current landed on the SECOND
point in the line, not the first. This is ArduPilot's standard convention,
not a MAVROS quirk or something set_current/is_current can override.

Consequence: this script now prepends a placeholder item at array index 0
(its contents don't matter -- the FC treats slot 0 as home regardless) and
the REAL first waypoint starts at array index 1. set_current(1), not
set_current(0), is what actually starts the mission where intended.

⚠️ STILL NOT TESTED: a live in-flight replan (pushing a new mission while
AUTO is already flying an existing one). Everything measured so far --
1.18s push time, the current_seq behavior -- was ground-tested or a single
pre-flight push. Brayden wants pushes roughly every ~10s in flight,
matching ia-tigris's corrected replan cadence. That's the next test, not
this script.

Deliberately does NOT arm and does NOT change flight mode. Does not modify
or depend on guidance_node.py.

Usage:
    python3 mission_upload_test.py --start-lat -35.3632622 --start-lon 149.1652376 \
        --shape line --spacing 5 --count 200
"""

import argparse
import math
import time

import rospy
from mavros_msgs.msg import Waypoint
from mavros_msgs.srv import (
    WaypointPush,
    WaypointPushRequest,
    WaypointSetCurrent,
    WaypointSetCurrentRequest,
)

MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_VTOL_LAND = 85  # same command SITL's own default mission item #6 uses
FRAME_GLOBAL_RELATIVE_ALT = 3
REPLAN_WINDOW_S = 10.0


def meters_to_latlon_offset(lat0, dx_m, dy_m):
    """Same longitude series as guidance_node.py line 165 (Session 10 fix)."""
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


def build_cruise_waypoints(start_lat, start_lon, alt, shape, spacing, count):
    if shape == "line":
        offsets = [(i * spacing, 0.0) for i in range(count)]
    elif shape == "square":
        side = max(1, count // 4)
        offsets = []
        for i in range(side):
            offsets.append((i * spacing, 0.0))
        for i in range(side):
            offsets.append((side * spacing, i * spacing))
        for i in range(side):
            offsets.append(((side - i) * spacing, side * spacing))
        for i in range(side):
            offsets.append((0.0, (side - i) * spacing))
    else:
        raise ValueError("shape must be 'line' or 'square'")

    waypoints = []
    for idx, (dx, dy) in enumerate(offsets):
        dlat, dlon = meters_to_latlon_offset(start_lat, dx, dy)
        waypoints.append(
            make_nav_waypoint(start_lat + dlat, start_lon + dlon, alt, is_current=(idx == 0))
        )
    return waypoints


def build_full_mission(start_lat, start_lon, alt, shape, spacing, count, land_lat, land_lon):
    # index 0: placeholder. ArduPilot treats mission seq #0 as home
    # regardless of contents -- confirmed, not configurable.
    home_placeholder = make_nav_waypoint(start_lat, start_lon, 0.0, is_current=False)

    # index 1..N: the real cruise, fixed-wing plane mode (auto-transitions
    # the moment airspeed builds -- proven yesterday).
    cruise = build_cruise_waypoints(start_lat, start_lon, alt, shape, spacing, count)

    # final index: VTOL landing. Same command SITL's own default mission
    # uses (C: 85).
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start-lat", type=float, required=True)
    parser.add_argument("--start-lon", type=float, required=True)
    parser.add_argument("--alt", type=float, default=50.0)
    parser.add_argument("--shape", choices=["line", "square"], default="line")
    parser.add_argument("--spacing", type=float, default=5.0, help="meters between cruise waypoints")
    parser.add_argument("--count", type=int, default=200, help="number of CRUISE waypoints (home + land added on top)")
    parser.add_argument("--land-lat", type=float, default=None, help="defaults to --start-lat if omitted")
    parser.add_argument("--land-lon", type=float, default=None, help="defaults to --start-lon if omitted")
    args = parser.parse_args()

    land_lat = args.land_lat if args.land_lat is not None else args.start_lat
    land_lon = args.land_lon if args.land_lon is not None else args.start_lon

    rospy.init_node("mission_upload_test", anonymous=True)

    rospy.loginfo("mission_upload_test: waiting for mavros mission services...")
    rospy.wait_for_service("/mavros/mission/push")
    rospy.wait_for_service("/mavros/mission/set_current")
    push_srv = rospy.ServiceProxy("/mavros/mission/push", WaypointPush)
    set_current_srv = rospy.ServiceProxy("/mavros/mission/set_current", WaypointSetCurrent)
    rospy.loginfo("mission_upload_test: services up")

    waypoints = build_full_mission(
        args.start_lat, args.start_lon, args.alt, args.shape, args.spacing, args.count,
        land_lat, land_lon,
    )
    rospy.loginfo(
        "mission_upload_test: built %d items (1 home-placeholder + %d cruise + 1 VTOL-land), pushing..."
        % (len(waypoints), args.count)
    )

    req = WaypointPushRequest()
    req.start_index = 0
    req.waypoints = waypoints

    t0 = time.time()
    resp = push_srv(req)
    elapsed = time.time() - t0

    if resp.success:
        margin = REPLAN_WINDOW_S - elapsed
        rospy.loginfo(
            "mission_upload_test: SUCCESS -- %d items transferred in %.2fs"
            % (resp.wp_transfered, elapsed)
        )
        rospy.loginfo(
            "mission_upload_test: replan window ~%.1fs -- upload used %.2fs, margin %.2fs%s"
            % (REPLAN_WINDOW_S, elapsed, margin, " -- OVER BUDGET" if margin < 0 else "")
        )

        set_req = WaypointSetCurrentRequest()
        set_req.wp_seq = 1  # real first waypoint -- index 0 is the home placeholder
        set_resp = set_current_srv(set_req)
        rospy.loginfo(
            "mission_upload_test: set_current(1) after push: success=%s "
            "(index 0 is home, ArduPilot convention -- confirmed, not a choice)"
            % set_resp.success
        )

        rospy.loginfo(
            "mission_upload_test: uploaded but NOT armed, NOT switched to AUTO -- "
            "type 'mode auto' by hand in MAVProxy when ready to test. Landing item "
            "is VTOL (85) -- mission end should now VTOL-land instead of RTL."
        )
    else:
        rospy.logerr("mission_upload_test: push FAILED (success=False) after %.2fs" % elapsed)


if __name__ == "__main__":
    main()

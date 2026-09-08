#!/usr/bin/env python3
"""
mission_upload_repeat_test.py

Follow-up to mission_upload_test.py (UPDATE 2/3). Two things the single-push
test didn't answer:

1. Timing consistency -- is ~1.18s for 200 waypoints typical, or one lucky
   run? Repeats the push N times back-to-back and logs each.

2. THE open question from Elijah's answer -- if ia-tigris keeps replanning
   and each new plan gets pushed as a fresh mission (his stated mental
   model), what happens to the vehicle's position *in* the mission when a
   new push lands on top of an active one? Does WaypointPush reset
   current_seq to 0, or preserve wherever the vehicle was?

   Tested directly: push mission A, manually set current_seq partway in
   (via /mavros/mission/set_current, simulating "vehicle is mid-mission"),
   confirm that took, then push mission B and check whether current_seq
   snapped back to 0 or held.

Caveat: unarmed, not in AUTO -- this tests the mission plugin's bookkeeping,
not necessarily behavior of a real flying aircraft mid-mission. Good signal,
not final proof.

Still does NOT arm and does NOT change flight mode -- same boundary as
mission_upload_test.py and guidance_node.py.

Usage:
    python3 mission_upload_repeat_test.py --start-lat -35.3632622 --start-lon 149.1652376 \
        --repeats 5 --count 200 --mid-seq 50
"""

import argparse
import math
import time

import rospy
from mavros_msgs.msg import Waypoint, WaypointList
from mavros_msgs.srv import WaypointPush, WaypointPushRequest, WaypointSetCurrent, WaypointSetCurrentRequest

MAV_CMD_NAV_WAYPOINT = 16
FRAME_GLOBAL_RELATIVE_ALT = 3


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


def build_waypoints(start_lat, start_lon, alt, spacing, count, offset_x=0.0):
    waypoints = []
    for idx in range(count):
        dx = offset_x + idx * spacing
        dy = 0.0
        dlat, dlon = meters_to_latlon_offset(start_lat, dx, dy)
        wp = Waypoint()
        wp.frame = FRAME_GLOBAL_RELATIVE_ALT
        wp.command = MAV_CMD_NAV_WAYPOINT
        wp.is_current = (idx == 0)
        wp.autocontinue = True
        wp.param1 = 0.0
        wp.param2 = 4.0
        wp.param3 = 0.0
        wp.param4 = float("nan")
        wp.x_lat = start_lat + dlat
        wp.y_long = start_lon + dlon
        wp.z_alt = alt
        waypoints.append(wp)
    return waypoints


_latest_current_seq = {"value": None}


def _wp_list_cb(msg):
    _latest_current_seq["value"] = msg.current_seq


def get_current_seq(timeout=3.0):
    """Read current_seq off the latched /mavros/mission/waypoints topic."""
    _latest_current_seq["value"] = None
    sub = rospy.Subscriber("/mavros/mission/waypoints", WaypointList, _wp_list_cb)
    start = time.time()
    while _latest_current_seq["value"] is None and (time.time() - start) < timeout:
        rospy.sleep(0.05)
    sub.unregister()
    return _latest_current_seq["value"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start-lat", type=float, required=True)
    parser.add_argument("--start-lon", type=float, required=True)
    parser.add_argument("--alt", type=float, default=50.0)
    parser.add_argument("--spacing", type=float, default=5.0)
    parser.add_argument("--count", type=int, default=200)
    parser.add_argument("--repeats", type=int, default=5, help="how many back-to-back pushes for the timing test")
    parser.add_argument("--mid-seq", type=int, default=50, help="index to fake-set as current before the reset test")
    args = parser.parse_args()

    rospy.init_node("mission_upload_repeat_test", anonymous=True)

    rospy.loginfo("mission_upload_repeat_test: waiting for mavros mission services...")
    rospy.wait_for_service("/mavros/mission/push")
    rospy.wait_for_service("/mavros/mission/set_current")
    push_srv = rospy.ServiceProxy("/mavros/mission/push", WaypointPush)
    set_current_srv = rospy.ServiceProxy("/mavros/mission/set_current", WaypointSetCurrent)
    rospy.loginfo("mission_upload_repeat_test: services up")

    # ---- Part 1: timing consistency ----
    rospy.loginfo("=" * 60)
    rospy.loginfo("PART 1: repeated push timing (%d runs, %d waypoints each)" % (args.repeats, args.count))
    rospy.loginfo("=" * 60)

    times = []
    for i in range(args.repeats):
        # shift the line slightly each time so each push is a genuinely
        # different mission, closer to what a real replan would send
        waypoints = build_waypoints(
            args.start_lat, args.start_lon, args.alt, args.spacing, args.count,
            offset_x=i * 1.0,
        )
        req = WaypointPushRequest()
        req.start_index = 0
        req.waypoints = waypoints

        t0 = time.time()
        resp = push_srv(req)
        elapsed = time.time() - t0

        if resp.success:
            times.append(elapsed)
            rospy.loginfo("  push %d/%d: SUCCESS, %d wp, %.2fs" % (i + 1, args.repeats, resp.wp_transfered, elapsed))
        else:
            rospy.logerr("  push %d/%d: FAILED after %.2fs" % (i + 1, args.repeats, elapsed))

        rospy.sleep(0.5)  # brief settle between pushes, not a required delay

    if times:
        rospy.loginfo(
            "PART 1 SUMMARY: min=%.2fs max=%.2fs avg=%.2fs (n=%d, window~10s)"
            % (min(times), max(times), sum(times) / len(times), len(times))
        )

    # ---- Part 2: does a re-push reset current_seq? ----
    rospy.loginfo("=" * 60)
    rospy.loginfo("PART 2: does WaypointPush reset current_seq mid-mission?")
    rospy.loginfo("=" * 60)

    mission_a = build_waypoints(args.start_lat, args.start_lon, args.alt, args.spacing, args.count)
    req = WaypointPushRequest()
    req.start_index = 0
    req.waypoints = mission_a
    resp = push_srv(req)
    rospy.loginfo("  pushed mission A: success=%s, %d wp" % (resp.success, resp.wp_transfered))

    set_req = WaypointSetCurrentRequest()
    set_req.wp_seq = args.mid_seq
    set_resp = set_current_srv(set_req)
    rospy.loginfo("  set_current(%d): success=%s" % (args.mid_seq, set_resp.success))

    rospy.sleep(0.5)
    seq_before = get_current_seq()
    rospy.loginfo("  current_seq BEFORE second push: %s (expected %d)" % (seq_before, args.mid_seq))

    mission_b = build_waypoints(
        args.start_lat, args.start_lon, args.alt, args.spacing, args.count, offset_x=25.0
    )
    req = WaypointPushRequest()
    req.start_index = 0
    req.waypoints = mission_b
    resp = push_srv(req)
    rospy.loginfo("  pushed mission B: success=%s, %d wp" % (resp.success, resp.wp_transfered))

    rospy.sleep(0.5)
    seq_after = get_current_seq()
    rospy.loginfo("  current_seq AFTER second push: %s" % seq_after)

    if seq_after == 0 and seq_before != 0:
        rospy.logwarn(
            "  RESULT: push RESET current_seq to 0 -- a live replan would yank the "
            "vehicle back to the start of the new list, not continue smoothly. "
            "This matters directly for Elijah's question."
        )
    elif seq_after == seq_before:
        rospy.loginfo(
            "  RESULT: current_seq HELD at %s across the push -- no reset observed." % seq_after
        )
    else:
        rospy.loginfo(
            "  RESULT: current_seq changed from %s to %s -- inspect manually, not a clean reset-to-0 or hold."
            % (seq_before, seq_after)
        )


if __name__ == "__main__":
    main()

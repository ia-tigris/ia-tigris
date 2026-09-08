#!/usr/bin/env python3
"""
guidance_node.py

ROS1 real-time guidance node for the phragmites/hyperspectral VTOL track.

Subscribes to the ia-tigris planner's live path output (planner_map_interfaces/Plan,
local ENU frame, meters) and drives the vehicle toward each waypoint in sequence by
issuing MAV_CMD_DO_REPOSITION (192) commands through MAVROS's CommandInt service,
in GUIDED mode.

Design notes (see project handoff docs for full history):
  - Continuous streamed position setpoints do NOT work for Plane/QuadPlane GUIDED
    mode. Discrete MAV_CMD_DO_REPOSITION goto commands are the proven approach
    (confirmed via live SITL testing on the ROS2 track). Do not switch to
    setpoint_position streaming.
  - The planner's local_enu frame is anchored to a `local_origin` GeoPoint set at
    plan-request time. This node assumes that origin matches the vehicle's actual
    home position (i.e. /mavros/home_position/home) -- this is the fix for the
    known home-position anchoring bug seen on the ROS2 track (which incorrectly
    used first-GPS-fix instead). If plans are ever requested with a different
    local_origin, the geodetic conversion here will be wrong.
  - This node requires GUIDED mode to already be set externally (e.g. via MAVProxy
    console: `mode guided`). It will NOT switch modes itself. If not in GUIDED,
    it logs a throttled warning and does not send commands. This is a deliberate
    safety choice, not an oversight -- see project discussion before changing it.
  - Shared state written by subscriber callbacks (current_plan, current_target_idx,
    home_utm_*, mavros_state, current_global_pos) is protected by self._lock.
    step() snapshots what it needs under the lock, then releases it before doing
    any blocking work (the CommandInt service call). Callbacks acquire the lock
    only for the duration of their writes.
"""

import math
import threading

import rospy
import utm
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import HomePosition, State
from mavros_msgs.srv import CommandInt, CommandIntRequest
from planner_map_interfaces.msg import Plan
from sensor_msgs.msg import NavSatFix

# MAVLink constants (avoiding a pymavlink dependency for just two integers)
MAV_CMD_DO_REPOSITION = 192
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3


class GuidanceNode(object):
    def __init__(self):
        rospy.init_node("guidance_node")

        # ---- Parameters ----
        self.plan_topic = rospy.get_param("~plan_topic", "/uav1/global_path")
        self.waypoint_threshold = rospy.get_param("~waypoint_threshold", 4.0)
        self.rate_hz = rospy.get_param("~rate_hz", 2.0)
        self.default_speed = -1.0  # SAFETY: hardcoded, must never be overridable from a companion computer

        # ---- State (all fields below are shared with callback threads;
        #      protected by self._lock, see class docstring) ----
        self._lock = threading.Lock()
        self.current_plan = None          # planner_map_interfaces/Plan, or None
        self.current_target_idx = 0
        self.home_utm_easting = None
        self.home_utm_northing = None
        self.home_utm_zone_number = None
        self.home_utm_zone_letter = None
        self.home_ready = False
        self.mavros_state = None          # mavros_msgs/State, or None
        self.current_global_pos = None    # sensor_msgs/NavSatFix, or None

        # ---- Subscribers ----
        rospy.Subscriber(self.plan_topic, Plan, self._plan_cb, queue_size=1)
        rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber(
            "/mavros/global_position/global",
            NavSatFix,
            self._global_pos_cb,
            queue_size=1,
        )
        rospy.Subscriber(
            "/mavros/home_position/home",
            HomePosition,
            self._home_cb,
            queue_size=1,
        )

        # ---- Services ----
        rospy.loginfo("guidance_node: waiting for /mavros/cmd/command_int service...")
        rospy.wait_for_service("/mavros/cmd/command_int")
        self.command_int_srv = rospy.ServiceProxy(
            "/mavros/cmd/command_int", CommandInt
        )
        rospy.loginfo("guidance_node: command_int service is up")

        rospy.loginfo(
            "guidance_node: subscribed to %s, waiting for home position...",
            self.plan_topic,
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _home_cb(self, msg):
        """Latch the home position once and derive a UTM origin from it.

        Only runs once (on the first valid message) -- home position shouldn't
        change mid-mission, and re-deriving it would shift the coordinate frame
        under a plan that's already in progress.
        """
        if self.home_ready:
            return
        lat = msg.geo.latitude
        lon = msg.geo.longitude
        if lat == 0.0 and lon == 0.0:
            # HomePosition can publish a zeroed message before the FCU has a
            # real fix. Don't latch onto that.
            return
        easting, northing, zone_number, zone_letter = utm.from_latlon(lat, lon)
        with self._lock:
            if self.home_ready:
                # Another home message won the race while we were computing
                # UTM above -- don't re-latch or log twice.
                return
            self.home_utm_easting = easting
            self.home_utm_northing = northing
            self.home_utm_zone_number = zone_number
            self.home_utm_zone_letter = zone_letter
            self.home_ready = True
        rospy.loginfo(
            "guidance_node: home position latched at lat=%.7f lon=%.7f "
            "(UTM zone %d%s, easting=%.2f northing=%.2f)",
            lat, lon, zone_number, zone_letter, easting, northing,
        )

    def _plan_cb(self, msg):
        rospy.loginfo(
            "guidance_node: received new Plan with %d waypoints", len(msg.plan)
        )
        with self._lock:
            self.current_plan = msg
            self.current_target_idx = 0

    def _state_cb(self, msg):
        with self._lock:
            self.mavros_state = msg

    def _global_pos_cb(self, msg):
        with self._lock:
            self.current_global_pos = msg

    # ------------------------------------------------------------------
    # Geometry helpers
    # ------------------------------------------------------------------

    def _local_enu_to_latlon(self, x, y, home_easting, home_northing, zone_number, zone_letter):
        """Convert a planner-local ENU (x=East, y=North) offset, in meters,
        from the given home origin into (lat, lon) degrees.

        Takes the home origin as arguments (rather than reading self.home_utm_*
        directly) so callers can pass in a lock-protected snapshot instead of
        risking a read that races a concurrent home-latch update."""
        target_easting = home_easting + x
        target_northing = home_northing + y
        lat, lon = utm.to_latlon(
            target_easting,
            target_northing,
            zone_number,
            zone_letter,
        )
        return lat, lon

    @staticmethod
    def _haversine_ish_distance(lat1, lon1, lat2, lon2):
        """Flat-earth approximate distance in meters between two close lat/lon
        points. Good enough for a waypoint-arrival threshold at these scales
        (tens of meters); not meant for long-range navigation math."""
        lat_mid = math.radians((lat1 + lat2) / 2.0)
        m_per_deg_lat = 111132.954 - 559.822 * math.cos(2 * lat_mid) + 1.175 * math.cos(4 * lat_mid)
        m_per_deg_lon = 111412.84 * math.cos(lat_mid) - 93.5 * math.cos(3 * lat_mid) + 0.118 * math.cos(5 * lat_mid)
        dx = (lon2 - lon1) * m_per_deg_lon
        dy = (lat2 - lat1) * m_per_deg_lat
        return math.sqrt(dx * dx + dy * dy)

    # ------------------------------------------------------------------
    # Main control step
    # ------------------------------------------------------------------

    def _send_reposition(self, lat, lon, alt_relative, target_idx):
        req = CommandIntRequest()
        req.broadcast = False
        req.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT
        req.command = MAV_CMD_DO_REPOSITION
        req.current = 0
        req.autocontinue = 0
        req.param1 = self.default_speed
        req.param2 = 0
        req.param3 = 0
        req.param4 = float("nan")  # yaw: NaN = no change / use default
        req.x = int(round(lat * 1e7))
        req.y = int(round(lon * 1e7))
        req.z = alt_relative

        try:
            resp = self.command_int_srv(req)
            if not resp.success:
                rospy.logwarn(
                    "guidance_node: command_int service reported success=False "
                    "for waypoint %d (lat=%.7f lon=%.7f alt=%.1f)",
                    target_idx, lat, lon, alt_relative,
                )
            return resp.success
        except rospy.ServiceException as e:
            rospy.logerr("guidance_node: command_int service call failed: %s", e)
            return False

    def step(self):
        # Snapshot everything we need under the lock, then release it before
        # doing any computation or blocking service calls.
        with self._lock:
            home_ready = self.home_ready
            home_easting = self.home_utm_easting
            home_northing = self.home_utm_northing
            zone_number = self.home_utm_zone_number
            zone_letter = self.home_utm_zone_letter
            plan = self.current_plan
            target_idx = self.current_target_idx
            mavros_state = self.mavros_state
            global_pos = self.current_global_pos

        if not home_ready:
            rospy.logwarn_throttle(
                5.0, "guidance_node: step() blocked -- waiting for home position"
            )
            return  # still waiting for a valid home position

        if plan is None:
            rospy.logwarn_throttle(
                5.0, "guidance_node: step() blocked -- no plan received yet"
            )
            return  # no plan received yet

        if target_idx >= len(plan.plan):
            return  # plan fully consumed, nothing left to send

        in_guided = mavros_state is not None and mavros_state.mode == "GUIDED"
        if not in_guided:
            current_mode = mavros_state.mode if mavros_state else "UNKNOWN"
            rospy.logwarn_throttle(
                5.0,
                "guidance_node: vehicle is not in GUIDED mode (current mode: %s)"
                % current_mode,
            )
            return

        if global_pos is None:
            rospy.logwarn_throttle(
                5.0, "guidance_node: no /mavros/global_position/global yet"
            )
            return

        target_wp = plan.plan[target_idx]
        target_lat, target_lon = self._local_enu_to_latlon(
            target_wp.position.position.x, target_wp.position.position.y,
            home_easting, home_northing, zone_number, zone_letter,
        )
        target_alt_relative = target_wp.position.position.z

        # Check arrival against the *current* vehicle position before
        # (re)issuing the command for this target.
        dist = self._haversine_ish_distance(
            global_pos.latitude,
            global_pos.longitude,
            target_lat,
            target_lon,
        )
        if dist <= self.waypoint_threshold:
            rospy.loginfo(
                "guidance_node: waypoint %d reached (dist=%.2fm), advancing to %d",
                target_idx, dist, target_idx + 1,
            )
            with self._lock:
                # Only advance if current_plan is still the exact object we
                # snapshotted -- if a new plan arrived in the meantime, it
                # already reset current_target_idx to 0, and we must not
                # stomp that with a stale increment.
                if self.current_plan is plan:
                    self.current_target_idx = target_idx + 1
            return  # next step() call will send the new target

        self._send_reposition(target_lat, target_lon, target_alt_relative, target_idx)

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


if __name__ == "__main__":
    try:
        node = GuidanceNode()
        node.run()
    except rospy.ROSInterruptException:
        pass

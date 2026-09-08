import argparse
import math

import rospy
from planner_map_interfaces.msg import Plan, Waypoint


def build_line(count, spacing, start_x, start_y, alt):
    """Straight line heading east from (start_x, start_y)."""
    pts = []
    for i in range(count):
        pts.append((start_x + i * spacing, start_y, alt))
    return pts


def build_square(count, spacing, start_x, start_y, alt):
    """Square loop -- forces heading changes, which a straight line won't."""
    per_side = max(1, count // 4)
    pts = []
    x, y = start_x, start_y
    for dx, dy in ((spacing, 0), (0, spacing), (-spacing, 0), (0, -spacing)):
        for _ in range(per_side):
            pts.append((x, y, alt))
            x += dx
            y += dy
    return pts[:count] if count <= len(pts) else pts


def build_plan_msg(points, frame_id="local_enu"):
    msg = Plan()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = frame_id
    msg.extend_only = False
    msg.pursuing_target_id = 0
    msg.scenario = 0

    for (x, y, z) in points:
        wp = Waypoint()
        wp.stamp.stamp = msg.header.stamp
        wp.stamp.frame_id = frame_id
        wp.waypoint_type = Waypoint.WAYPOINT_FLYBY
        wp.position.position.x = float(x)
        wp.position.position.y = float(y)
        wp.position.position.z = float(z)
        wp.position.orientation.w = 1.0
        wp.command_speed = -1.0
        msg.plan.append(wp)

    return msg


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/uav1/global_path")
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--spacing", type=float, default=1.0)
    parser.add_argument("--shape", choices=["line", "square"], default="line")
    parser.add_argument("--start-x", type=float, default=0.0)
    parser.add_argument("--start-y", type=float, default=0.0)
    parser.add_argument("--alt", type=float, default=50.0)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()

    rospy.init_node("pub_test_plan", anonymous=True)

    if args.shape == "line":
        points = build_line(args.count, args.spacing,
                            args.start_x, args.start_y, args.alt)
    else:
        points = build_square(args.count, args.spacing,
                              args.start_x, args.start_y, args.alt)

    pub = rospy.Publisher(args.topic, Plan, queue_size=1, latch=True)

    msg = build_plan_msg(points)

    rospy.loginfo("pub_test_plan: %d waypoints, %.2fm spacing, shape=%s",
                  len(points), args.spacing, args.shape)
    rospy.loginfo("pub_test_plan: first=(%.2f, %.2f, %.2f)  last=(%.2f, %.2f, %.2f)",
                  points[0][0], points[0][1], points[0][2],
                  points[-1][0], points[-1][1], points[-1][2])
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(points[i][0] - points[i - 1][0],
                            points[i][1] - points[i - 1][1])
    rospy.loginfo("pub_test_plan: total path length %.1fm", total)
    rospy.loginfo("pub_test_plan: publishing to %s (latched)", args.topic)

    rospy.sleep(1.0)
    pub.publish(msg)

    if args.once:
        rospy.loginfo("pub_test_plan: published once, exiting")
        rospy.sleep(0.5)
        return

    rospy.loginfo("pub_test_plan: holding (Ctrl+C to stop). Republishing at %.1f Hz",
                  args.rate)
    rate = rospy.Rate(args.rate)
    while not rospy.is_shutdown():
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
EOF
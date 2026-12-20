"""RViz overlay driven by the simulator odometry. Used only while recording."""
import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class FlightMarkers:
    def __init__(self, scene, mode):
        self.pub = rospy.Publisher("/ugp/flight", MarkerArray, queue_size=1)
        self.hue = (1., 0.68, 0.21) if mode == "base" else (0.17, 0.91, 0.76)
        self.start = scene["start"]
        self.goal = scene["goal"]
        self.path = []
        self.since = None
        self.previous = -1e20

    def begin(self, t):
        self.since = t

    def feed(self, msg):
        now = msg.header.stamp.to_sec()
        if now - self.previous < .025:
            return
        self.previous = now
        markers = []

        def new(kind, color, size, body=False):
            m = Marker()
            m.header.frame_id = "world"
            m.header.stamp = msg.header.stamp
            m.ns, m.id, m.type, m.action = "flight", len(markers), kind, Marker.ADD
            m.pose.orientation.w = 1.
            if body:
                m.pose = msg.pose.pose
            m.scale.x, m.scale.y, m.scale.z = size
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.
            markers.append(m)
            return m

        if self.since is not None and now >= self.since:
            self.path.append(msg.pose.pose.position)
        trail = new(Marker.LINE_STRIP, self.hue, (.055, .055, .055))
        trail.points = self.path[:] if len(self.path) > 1 else []
        arms = new(Marker.LINE_LIST, (.97, .98, 1.), (.055, .055, .055), True)
        for dx, dy in [(.26, 0.), (-.26, 0.), (0., .26), (0., -.26)]:
            arms.points.extend([Point(), Point(dx, dy, 0.)])
        hub = new(Marker.SPHERE_LIST, self.hue, (.27, .21, .13), True)
        hub.points = [Point()]
        for dx, color in [(.26, (1., .23, .13)), (-.26, (.98, .99, 1.))]:
            rotor = new(Marker.SPHERE_LIST, color, (.21, .21, .042), True)
            rotor.points = [Point(dx, 0., .04), Point(0., dx, .04)]
        origin = new(Marker.SPHERE_LIST, self.hue, (.17, .17, .17))
        origin.points = [Point(*self.start)]
        self.pub.publish(MarkerArray(markers=markers))

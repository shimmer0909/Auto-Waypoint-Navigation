import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
import numpy as np
from std_msgs.msg import Bool

# from sklearn.cluster import KMeans

class WaypointGenerator(Node):
    def __init__(self):
        super().__init__('waypoint_generator')
        self.map = None
        self.initialized = False

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.wp_pub = self.create_publisher(PoseStamped, '/next_waypoint', 10)
        self.create_subscription(Bool, "/waypoint_reached", self.reached_callback, 10)

        # memory for previously visited waypoints
        self.visited_points = []

    def map_callback(self, msg):
        self.map = msg
        self.get_logger().info("updated Map Received!")
        if not self.initialized:
            self.initialized = True
            self.tick()

    def is_far_enough(self, cx, cy):
        min_dist = 1.0  # meters — reduced from 2.0 to match 25-cell block spacing
        for vx, vy in self.visited_points:
            dist = np.hypot(cx - vx, cy - vy)
            world_dist = dist * self.map.info.resolution
            if world_dist < min_dist:
                return False
        return True

    def reached_callback(self, msg):
        if msg.data:       # only trigger on True
            self.tick()

    def tick(self):
        if self.map is None:
            return

        grid = np.array(self.map.data).reshape((self.map.info.height,
                                                self.map.info.width))

        # Find unexplored cells (-1)
        unexplored = np.argwhere(grid == -1)
        if unexplored.size == 0:
            self.get_logger().info("No unexplored cells left.")
            return

        # Downsample: cluster using kmeans
        # kmeans = KMeans(n_clusters=5, n_init='auto').fit(unexplored)
        # centroids = kmeans.cluster_centers_

        # Cluster via fine grid — 25-cell blocks (1.25m each) give 4x more
        # candidates than 50-cell blocks, covering more of the restaurant.
        block_size = 25
        h, w = grid.shape

        centroids = []
        for i in range(0, h, block_size):
            for j in range(0, w, block_size):
                block = grid[i:i+block_size, j:j+block_size]
                if np.any(block == -1):
                    cx = i + block.shape[0] // 2
                    cy = j + block.shape[1] // 2
                    centroids.append((cx, cy))

        if len(centroids) == 0:
            self.get_logger().info("Map fully explored.")
            return

        # Filter out centroids too close to previously visited points
        filtered = [c for c in centroids if self.is_far_enough(c[0], c[1])]

        if len(filtered) == 0:
            # All blocks have been visited — reset and re-explore instead of stopping.
            self.get_logger().info(
                f"All {len(centroids)} blocks visited. Resetting to re-explore."
            )
            self.visited_points = []
            filtered = centroids

        # Choose farthest-from-visited among filtered
        if len(self.visited_points) == 0:
            cx, cy = filtered[0]
        else:
            cx, cy = max(
                filtered,
                key=lambda p: min(np.hypot(p[0] - v[0], p[1] - v[1]) for v in self.visited_points)
            )

        # store for future avoidance
        self.visited_points.append((cx, cy))
        self.get_logger().info(f"Visited Points: {self.visited_points}")

        # Snap centroid to nearest free cell with sufficient clearance from walls.
        # Uses pure-NumPy 8-connectivity dilation (avoids scipy / NumPy 2.x issues).
        # Clearance = inflation_radius + robot_radius = (0.30 + 0.25) / 0.05 = 11 cells.
        MIN_CLEARANCE = 11
        inflated = (grid > 0)
        for _ in range(MIN_CLEARANCE):
            padded = np.pad(inflated, 1, constant_values=False)
            inflated = (
                padded[1:-1, 1:-1] | padded[:-2, 1:-1] | padded[2:, 1:-1] |
                padded[1:-1, :-2]  | padded[1:-1, 2:]  |
                padded[:-2, :-2]   | padded[:-2, 2:]   |
                padded[2:, :-2]    | padded[2:, 2:]
            )
        safe_cells = np.argwhere((grid == 0) & ~inflated)

        if safe_cells.size == 0:
            # Narrow corridor — relax to any free cell
            safe_cells = np.argwhere(grid == 0)

        if safe_cells.size > 0:
            dists = np.hypot(safe_cells[:, 0] - cx, safe_cells[:, 1] - cy)
            nearest = safe_cells[np.argmin(dists)]
            cx, cy = int(nearest[0]), int(nearest[1])

        # Convert grid → world coordinates
        row = cx
        col = cy

        # Clamp to map bounds with a 2-cell margin so Nav2 costmap never gets
        # an out-of-bounds goal when the SLAM map grows between tick and plan.
        margin = 2
        row = int(np.clip(row, margin, self.map.info.height - margin - 1))
        col = int(np.clip(col, margin, self.map.info.width  - margin - 1))

        wx = col * self.map.info.resolution + self.map.info.origin.position.x
        wy = row * self.map.info.resolution + self.map.info.origin.position.y

        # Create waypoint message
        wp = PoseStamped()
        wp.header.frame_id = "map"
        wp.header.stamp = self.get_clock().now().to_msg()
        wp.pose.position.x = float(wx)
        wp.pose.position.y = float(wy)
        wp.pose.orientation.w = 1.0

        self.wp_pub.publish(wp)
        self.get_logger().info(f"Published waypoint: {wx:.2f}, {wy:.2f}")

def main(args=None):
    rclpy.init(args=args)

    node = WaypointGenerator()
    rclpy.spin(node)

    rclpy.shutdown()

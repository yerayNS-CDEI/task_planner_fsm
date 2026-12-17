import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetBool
from oliwall_pokeye_interfaces.srv import SendPokeyeTargets
import time

class MockServer(Node):
    def __init__(self):
        super().__init__('mock_server')
        self.srv = self.create_service(SetBool, '/start_mapping', self.handle_request_mapping)
        self.get_logger().info("Server /start_mapping ready.")
        self.get_logger().info("\033[1;32mUse: ros2 service call /start_mapping example_interfaces/srv/SetBool \"{data: true}\"\033[0m")

        self.srv = self.create_service(SetBool, '/start_geometry_reconstruction', self.handle_request_geometry_reconstruction)
        self.get_logger().info("Server /start_geometry_reconstruction ready.")
        self.get_logger().info("\033[1;32mUse: ros2 service call /start_geometry_reconstruction example_interfaces/srv/SetBool \"{data: true}\"\033[0m")

        self.srv = self.create_service(SetBool, '/compute_areas_of_interest', self.handle_request_areas_of_interest)
        self.get_logger().info("Server /compute_areas_of_interest ready.")
        self.get_logger().info("\033[1;32mUse: ros2 service call /compute_areas_of_interest example_interfaces/srv/SetBool \"{data: true}\"\033[0m")

        self.srv = self.create_service(SetBool, '/object_id_sim', self.handle_request_object_id_sim)
        self.get_logger().info("Server /object_id_sim ready.")
        self.get_logger().info("\033[1;32mUse: ros2 service call /object_id_sim example_interfaces/srv/SetBool \"{data: true}\"\033[0m")

        self.srv = self.create_service(SetBool, '/wall_lines_computation', self.handle_request_wall_lines_computation)
        self.get_logger().info("Server /wall_lines_computation ready.")
        self.get_logger().info("\033[1;32mUse: ros2 service call /wall_lines_computation example_interfaces/srv/SetBool \"{data: true}\"\033[0m")

        self.srv = self.create_service(SetBool, '/sensor_data_processing', self.handle_request_sensor_data_processing)
        self.get_logger().info("Server /sensor_data_processing ready.")
        self.get_logger().info("\033[1;32mUse: ros2 service call /sensor_data_processing example_interfaces/srv/SetBool \"{data: true}\"\033[0m")

        # Stands in for the real POKEYE side: accepts every target it is handed.
        self.srv = self.create_service(SendPokeyeTargets, '/send_data_to_pokeye', self.handle_request_send_data_to_pokeye)
        self.get_logger().info("Server /send_data_to_pokeye ready (oliwall_pokeye_interfaces/srv/SendPokeyeTargets).")

    def handle_request_mapping(self, request, response):
        self.get_logger().info("Received request to start mapping.")
        delay = 1   # seconds
        self.get_logger().info(f"Waiting {delay} seconds.")
        time.sleep(delay)
        response.success = True
        response.message = "Map generated succesfully."
        return response
    
    def handle_request_geometry_reconstruction(self, request, response):
        self.get_logger().info("Received request to start geometry reconstruction.")
        delay = 1   # seconds
        self.get_logger().info(f"Waiting {delay} seconds.")
        time.sleep(delay)
        response.success = True
        response.message = "Geometry reconstructed succesfully."
        return response
    
    def handle_request_areas_of_interest(self, request, response):
        self.get_logger().info("Received request to start areas of interest computation.")
        delay = 1   # seconds
        self.get_logger().info(f"Waiting {delay} seconds.")
        time.sleep(delay)
        response.success = True
        response.message = "Areas of interest computed succesfully."
        return response
    
    def handle_request_object_id_sim(self, request, response):
        self.get_logger().info("Received request to start object ID.")
        delay = 1   # seconds
        self.get_logger().info(f"Waiting {delay} seconds.")
        time.sleep(delay)
        response.success = True
        response.message = "Object ID completed succesfully."
        return response

    def handle_request_wall_lines_computation(self, request, response):
        self.get_logger().info("Received request to start wall lines computation.")
        delay = 1   # seconds
        self.get_logger().info(f"Waiting {delay} seconds.")
        time.sleep(delay)
        response.success = True
        response.message = "Wall lines computed succesfully."
        return response
    
    def handle_request_sensor_data_processing(self, request, response):
        self.get_logger().info("Received request to start sensor data processing.")
        delay = 1   # seconds
        self.get_logger().info(f"Waiting {delay} seconds.")
        time.sleep(delay)
        response.success = True
        response.message = "Sensor data processed succesfully."
        return response

    def handle_request_send_data_to_pokeye(self, request, response):
        n = len(request.positions)
        self.get_logger().info(
            f"Received {n} Pokeye target(s) for wall {request.wall_index} "
            f"(session {request.session_id}, frame {request.frame_id}).")
        for tid, pos, reason in zip(request.target_ids, request.positions, request.reasons):
            self.get_logger().info(f"  {tid}: ({pos.x:.2f}, {pos.y:.2f}, {pos.z:.2f}) [{reason}]")
        n_zones = len(request.no_drill_positions)
        if n_zones or request.n_no_drill_unlocated:
            self.get_logger().info(
                f"  {n_zones} NO_DRILL zone(s), {request.n_no_drill_unlocated} "
                f"hyperbola(e) that could not be placed")
            for zid, pos, radius in zip(request.no_drill_ids, request.no_drill_positions,
                                        request.no_drill_radii):
                self.get_logger().info(
                    f"    NO_DRILL {zid}: ({pos.x:.2f}, {pos.y:.2f}, {pos.z:.2f}) r={radius:.2f} m")
        n_lines = len(request.scanned_line_starts)
        self.get_logger().info(
            f"  drillable region: {n_lines} scanned line(s), "
            f"tolerance {request.scanned_line_tolerance:.2f} m"
            + ("" if n_lines else " -- RANDOM drilling not permitted on this wall"))
        for lid, start, end in zip(request.scanned_line_ids, request.scanned_line_starts,
                                   request.scanned_line_ends):
            self.get_logger().info(
                f"    line {lid}: ({start.x:.2f}, {start.y:.2f}, {start.z:.2f}) -> "
                f"({end.x:.2f}, {end.y:.2f}, {end.z:.2f})")
        if request.request_json_path:
            self.get_logger().info(f"  detail: {request.request_json_path}")
        delay = 1   # seconds
        time.sleep(delay)
        response.success = True
        response.accepted_count = n
        response.message = f"Mock Pokeye accepted {n} target(s)."
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MockServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

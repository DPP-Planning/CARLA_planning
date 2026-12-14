import carla
import random
import time
import threading
from queue import PriorityQueue

obstacles = []

def euclidean_heuristic(waypoint, end_waypoint):
    return waypoint.transform.location.distance(end_waypoint.transform.location)

def manhattan_heuristic(waypoint, end_waypoint):
    dx = abs(waypoint.transform.location.x - end_waypoint.transform.location.x)
    dy = abs(waypoint.transform.location.y - end_waypoint.transform.location.y)
    dz = abs(waypoint.transform.location.z - end_waypoint.transform.location.z)
    return dx + dy + dz

class ThreadedAStar:
    def __init__(self, goal, vehicle, world, metrics=None):
        self.goal = goal
        self.world = world
        self.map = self.world.get_map()
        self.vehicle = vehicle

        self._needs_replan = threading.Event()
        self._stop_event = threading.Event()
        self._planner_idle = threading.Event()
        self._lock = threading.RLock()
        self._planner_thread = None

        self._plan = []
        self._obstacle_snapshot = []

        self._metrics = metrics

    # Public API

    def start(self):
        print("[ThreadedAStar] Starting A Star")
        self._stop_event.clear()
        self._needs_replan.set()
        self._planner_thread = threading.Thread(target=self._planner_loop, name="AStarThread", daemon=True)
        self._planner_thread.start()

    def done(self):
        return self._stop_event.is_set()

    def get_best_successor(self, waypoint: carla.Waypoint):
        with self._lock:
            if len(self._plan) == 0:
                print("[ThreadedAStar] Returning 'None' because there is no plan.")
                return None

            resolved_wp, resolved_idx = self._closest_plan_waypoint(waypoint)

            if resolved_idx == len(self._plan) - 1:
                print("[ThreadedAStar] Returning 'None' because requested waypoint is goal.")
                return None
            
            return self._plan[resolved_idx + 1]

    def set_obstacles(self, seen_obstacles_snapshot):
        self._obstacle_snapshot = seen_obstacles_snapshot
        self._needs_replan.set()
        
    # Private API

    def _closest_plan_waypoint(self, target):
        best = None
        best_idx = None

        best_cost = float('inf')

        for p in range(len(self._plan)):
            cost = self._plan[p].transform.location.distance(target.transform.location)
            if cost < best_cost:
                best = self._plan[p]
                best_idx = p
                best_cost = cost
    
        return (best, best_idx)

    def _planner_loop(self):
        while not self._stop_event.is_set():
            try:
                distance_from_goal = self.vehicle.get_location().distance(self.goal.transform.location)
            except Exception as e:
                print("[ThreadedAStar] Vehicle destroyed. Stopping")
                break

            if distance_from_goal < 3.5:
                print("[ThreadedAStar] Vehicle reached destination. Stopping")
                self._stop_event.set()
                continue

            if self._needs_replan.is_set():
                print("[ThreadedAStar] Planning...")
                self._needs_replan.clear()
                self._planner_idle.clear()

                try:
                    start_wp = self.map.get_waypoint(
                        self.vehicle.get_location()
                    )
                except Exception as e:
                    print("[ThreadedAStar] Vehicle destroyed. Exiting.")
                    self._stop_event.set()

                goal_wp = self.goal
                
                print("[ThreadedAStar] Entering tracing.")
                new_plan = a_star(
                        start_wp, 
                        goal_wp, 
                        self.world, 
                        self._obstacle_snapshot,
                        metrics=self._metrics
                    )
                if new_plan: 
                    print(f"[ThreadedAStar] Acquired plan of length {len(new_plan)}.")
                else:
                    print("[ThreadedAStar] Could not find route.")
                
                with self._lock:
                    self._plan = new_plan if new_plan else []
                    
                self._planner_idle.set()

        if self._metrics: self._metrics.save("astar.csv")
                        
class AStarNode:
    def __init__(self, waypoint, g_cost, h_cost, parent=None):
        self.waypoint = waypoint
        self.g_cost = g_cost
        self.h_cost = h_cost
        self.f_cost = g_cost + h_cost
        self.parent = parent

def get_legal_neighbors(waypoint, resolution=1.0):
    neighbors = []
    # Forward neighbor
    forward = waypoint.next(resolution)
    if forward:
        neighbors.extend(forward)
    
    # Legal left lane change
    if waypoint.lane_change & carla.LaneChange.Left:
        left_lane = waypoint.get_left_lane()
        if left_lane and left_lane.lane_type == carla.LaneType.Driving:
            neighbors.append(left_lane)
            neighbors.append(left_lane.next(resolution)[0])
    
    # Legal right lane change
    if waypoint.lane_change & carla.LaneChange.Right:
        right_lane = waypoint.get_right_lane()
        if right_lane and right_lane.lane_type == carla.LaneType.Driving:
            neighbors.append(right_lane)
            neighbors.append(right_lane.next(resolution)[0])
    
    return neighbors

def _near_obstacle(current_waypoint, seen_obstacles_snapshot, min_distance = 0.2):

    agents_info = seen_obstacles_snapshot or []

    for agent in agents_info:
        actor = agent['actor']

        if not actor.is_alive:
            continue

        obs_mesh = agent.get('mesh')
        if obs_mesh and obs_mesh.contains_waypoint(current_waypoint, radius_m=min_distance):
            return True

    return False

def _near_goal(current_waypoint, goal, min_distance = 30.0):
    distance = goal.transform.location.distance(
        current_waypoint.transform.location)
    if distance < min_distance:
        return True

    return False

def a_star(start_waypoint, end_waypoint, world, seen_obstacles_snapshot=None, heuristic_func=euclidean_heuristic, max_distance=5000, metrics=None):
    global obstacles

    world.debug.draw_string(start_waypoint.transform.location, "start", color=carla.Color(r=0, b=255, g=110), life_time=60.0)
    world.debug.draw_string(end_waypoint.transform.location, "goal", color=carla.Color(r=110, b=255, g=0), life_time=60.0)

    start_node = AStarNode(start_waypoint, 0, heuristic_func(start_waypoint, end_waypoint))
    open_set = PriorityQueue()
    open_set.put((start_node.f_cost, id(start_node), start_node))
    came_from = {}
    g_score = {start_waypoint.id: 0}
    f_score = {start_waypoint.id: start_node.f_cost}
    nodes_expanded = 0
    goal_threshold = 1.0
    goal_threshold_increased = goal_threshold * 1.0
    nodes_limit = 10000
    visited = set()

    if metrics: metrics.record_replan()
    
    while not open_set.empty():
        current_node = open_set.get()[2]

        if _near_goal(current_node.waypoint, end_waypoint) and _near_obstacle(current_node.waypoint, seen_obstacles_snapshot):
            goal_threshold = goal_threshold_increased
        
        # Early exit if we have reached near the goal
        if current_node.waypoint.transform.location.distance(end_waypoint.transform.location) < goal_threshold:
            path = []

            path.append(end_waypoint)

            while current_node:
                path.append(current_node.waypoint)
                current_node = came_from.get(current_node.waypoint.id)
            # for k, v in f_score.items():
            #     print (k, ",", v)

            # i = 0
            # for w in list(reversed(path)):
            #         # print(w[0].transform.location.x, ",",w[0].transform.location.y, w[1])
            #     if i % 10 == 0:
            #         world.debug.draw_string(w.transform.location, f'{g_score[w.id]}', draw_shadow=True,
            #         color=carla.Color(r=255, g=255, b=255), life_time=120.0,
            #         persistent_lines=True)
            #     else:
            #         world.debug.draw_string(w.transform.location, f'{g_score[w.id]}', draw_shadow=True,
            #         color = carla.Color(r=255, g=255, b=255), life_time=60.0,
            #         persistent_lines=True)
            #     i += 1
            return list(reversed(path))
        
        # Unlikely to happen. left here for debugging purposes
        # if g_score[current_node.waypoint.id] > max_distance:
        #     print(f"A* search stopped: exceeded max distance of {max_distance}m")
        #     return None
        
        for next_waypoint in get_legal_neighbors(current_node.waypoint):
            if next_waypoint.id in visited: continue
            visited.add(next_waypoint.id)
            nodes_expanded += 1
            if metrics: metrics.record_expansion()
            if nodes_expanded > nodes_limit:
                return None
            # world.debug.draw_string(next_waypoint.transform.location, '^', draw_shadow=False, color=carla.Color(r=220, g=0, b=220), life_time=60.0, persistent_lines=True)
            # Add a small cost for lane changes
            lane_change_cost = 0  if next_waypoint.lane_id != current_node.waypoint.lane_id else 0

            # tentative = g score + heuristic + lane change cost
            # This sum gives us the total cost to reach the next waypoint from the start,
            # which is the definition of the g_score for that waypoint.
            # The f_score is considered at the end of the algorithm.
            # Therefore, this is g_score and not f_score
            tentative_g_score = g_score[current_node.waypoint.id] + euclidean_heuristic(current_node.waypoint, next_waypoint) + lane_change_cost

            #Distance to determine how far obstacles are
            if _near_obstacle(next_waypoint, seen_obstacles_snapshot):
                tentative_g_score = float('inf')
            # If the next waypoint is already in the open set, we can skip it
            # Comparing g_score for the reason above tentative_g_score.
            if next_waypoint.id not in g_score or tentative_g_score < g_score[next_waypoint.id] or tentative_g_score == float('inf'):
                # Draws the possible routes A* checked
                # world.debug.draw_string(next_waypoint.transform.location, '^', draw_shadow=False, color=carla.Color(r=0, g=220, b=0), life_time=25.0, persistent_lines=True)
                
                came_from[next_waypoint.id] = current_node
                
                g_score[next_waypoint.id] = tentative_g_score
                f_score[next_waypoint.id] = tentative_g_score + heuristic_func(next_waypoint, end_waypoint)
                new_node = AStarNode(next_waypoint, tentative_g_score, heuristic_func(next_waypoint, end_waypoint), current_node)
                open_set.put((f_score[next_waypoint.id], id(new_node), new_node))
                # In this implementation, the f_score is implicitly used to determine the next waypoint through the PriorityQueue.
                # Therefure, the f_score is used to determine the next waypoint through the PriorityQueue.
    print("A* search failed to find a path")
    return None

def main():
    try:
        # Connect to the CARLA server
        client = carla.Client('localhost', 4000)
        client.set_timeout(10.0)
        # world = client.load_world('Town05') # Use this to switch towns
        # Get the world and map
        world = client.get_world()
        carla_map = world.get_map()

        # Spawn a firetruck at a random location (point A)
        blueprint_library = world.get_blueprint_library()
        firetruck_bp = blueprint_library.filter('vehicle.carlamotors.firetruck')[0]
        spawn_points = carla_map.get_spawn_points()


        # Choose a random starting location (point A)
        point_a = random.choice(spawn_points)
        firetruck = world.spawn_actor(firetruck_bp, point_a)

        # Choose a random destination (point B)
        point_b = random.choice(spawn_points)
        while point_b.location == point_a.location:
            point_b = random.choice(spawn_points)

        start_waypoint = carla_map.get_waypoint(point_a.location)
        end_waypoint = carla_map.get_waypoint(point_b.location)

        print("Firetruck starting at", point_a.location)
        print(f"Destination: {point_b.location}")


        # Manual waypoint selection
        # Uncomment below to manually test with 2 points

        # # These two points are used to test lane changes
        # point_a = carla.Location(x=-52.133560, y=-40.180298, z=0.600000)
        # point_b = carla.Location(x=-111.120361, y=72.898865, z=0.600000)

        # # Another 2 points to test if vehicle should stop nearby destination
        # point_a = carla.Location(x=-64.581863, y=-65.167366, z=0.600000)
        # point_b = carla.Location(x=-27.022133, y=69.714005, z=0.600000)

        # # Another 2 points to test if vehicle should stop nearby destination
        # # point_a = carla.Location(x=109.946968, y=-17.187952, z=0.599999)
        # # point_b = carla.Location(x=26.382587, y=-57.401386, z=0.600000)

        # # Get the waypoint closest to point_a and point_b
        # waypoint_a = carla_map.get_waypoint(point_a, project_to_road=True)
        # waypoint_b = carla_map.get_waypoint(point_b, project_to_road=True)

        # start_waypoint = waypoint_a
        # end_waypoint = waypoint_b
        # End of manual waypoint selection
        print(f"Point A wp: {start_waypoint}")
        print(f"Point B wp: {end_waypoint}")
        


        # Run A*
        route = a_star(start_waypoint, end_waypoint)

        if route is None:
            # To prevent infinite loop
            print("Failed to find a path. Try adjusting the max_distance in the a_star function.")
            firetruck.destroy()
            return

        print(f"Route found with {len(route)} waypoints")

        # Keeping for debugging purposes
        # start_time = time.time()
        # timeout = 300  # 5 minutes timeout
        # route = carla_map.generate_waypoints(2.0)
        # Draws the route the vehicle will follow (red)
        for waypoint in route:
            world.debug.draw_string(waypoint.transform.location, '^', draw_shadow=False, color=carla.Color(r=220, g=0, b=0), life_time=25.0, persistent_lines=True)

        # Follow the route
        for i, waypoint in enumerate(route):
            # Keeping for debugging purposes
            # if time.time() - start_time > timeout:
            #     print(f"Timeout reached after {timeout} seconds")
            #     break

            firetruck.set_transform(waypoint.transform)
            if i % 10 == 0:  # Print progress every 10 waypoints
                print(f"Waypoint {i}/{len(route)}")
            time.sleep(0.05)  # Reduced delay for faster execution

        print("Firetruck has reached its destination or the route has ended!")

    finally:
        # Clean up
        firetruck.destroy()

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nCancelled by user. Bye!')

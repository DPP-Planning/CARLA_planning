import sys

sys.path.insert(0, "/home/ubuntu/persistent/CARLA_LATEST/PythonAPI/carla")

from agents.navigation.basic_agent import BasicAgent, vec_to_loc, loc_to_vec, cubic_bz
from agents.navigation.controller import VehiclePIDController
from agents.navigation.Generate_map import gen_map_initial
from agents.navigation.metrics_collector import MetricsCollector
from agents.tools.misc import get_speed

from queue import Queue
from collections import deque
import carla
import random
import threading
import time
import numpy as np

from dLite.dlite import ThreadedDStarLite, DStarLite
from astar import ThreadedAStar

position_update_frequency = 5

class DPP_Controller():
    def __init__(self, vehicle: carla.Vehicle, destination: carla.Location, waypoints, search_module="dlite", agent_module="basic"):
        self._vehicle = vehicle
        self._destination = destination
        self._world = self._vehicle.get_world()
        self._map = self._world.get_map()
        self._metrics = MetricsCollector(search_module)

        map_data = gen_map_initial(
            self._map,
            start_waypoint=self._map.get_waypoint(self._vehicle.get_location()),
            goal_waypoint=self._map.get_waypoint(self._destination),
        )

        self._all_waypoints = map_data.all_waypoints
        self._wp_pts = map_data.wp_pts

        self._search = None
        self._agent = None

        goal_waypoint = self._map.get_waypoint(self._destination)

        if search_module == "dlite":
            self._search = ThreadedDStarLite(DStarLite(
                self._world,
                self._map.get_waypoint(self._vehicle.get_location()),
                goal_waypoint,
                self._all_waypoints,
                self._wp_pts,
                self._vehicle,
                waypoint_graph=map_data.waypoint_graph,
                waypoint_lookup=map_data.waypoint_lookup,
                metrics=self._metrics
            ))
        elif search_module == "astar":
            self._search = ThreadedAStar(
                goal_waypoint,
                self._vehicle,
                self._world,
                metrics=self._metrics         
            )
        else:
            self._search = None

        if agent_module == "basic":
            self._agent = BasicAgentD(
                self._vehicle, 
                self._destination, 
                self._search
            )
        else:
            self._agent = None

    def done(self):
        return self._agent.done() or self._search.done()

    def start(self):
        """
        Initalize threads and run agent.

        Agent and Search modules must implement:
            start()
                - start the agent thread
            done()
                - check if thread is finished 
        
        Search must implement:
            get_best_successor(waypoint: carla.Waypoint) -> successor: carla.Waypoint
                - Return the next waypoint the agent should go to.
            set_obstacles(obstacle_snapshot: [obstacle_data])
                - Update obstacle environment for search.
        """

        if self._search: self._search.start()
        if self._agent: self._agent.start()

class BasicAgentD(BasicAgent):
    def __init__(self, vehicle, destination, search, target_speed=20, opt_dict={}, map_inst=None, grp_inst=None, debug=False):
        super().__init__(vehicle, target_speed, opt_dict, map_inst, grp_inst)

        self.last_wp = None

        self._agent_thread = None
        self._stop_event = threading.Event()
        self._blocked = threading.Event()

        self._dt = 1.0 / 20.0
        self._target_speed = 20.0
        self._sampling_radius = 2.0
        self._args_lateral_dict = {'K_P': 1.95, 'K_I': 0.05, 'K_D': 0.2, 'dt': self._dt}
        self._args_longitudinal_dict = {'K_P': 1.0, 'K_I': 0.05, 'K_D': 0, 'dt': self._dt}
        self._max_throt = 0.75
        self._max_brake = 1.0
        self._max_steer = 0.8
        self._offset = 0
        self._base_min_distance = 3.0
        self._distance_ratio = 0.5
        self._follow_speed_limits = False

        self._vehicle_controller = None
        self._q_max = 25
        self._q_min = 5
        self._queue = deque()

        self._debug = debug

        self._blockers = dict()

        self._set_route = False
        self._destination = destination
        self._search = search
        self._last_snap = None
        self._perception_change_delay = 2

    def start(self, start_thread=True):
        self._init_controller()
        self._stop_event.clear()
        self._blocked.clear()
        if start_thread:
            self._agent_thread = threading.Thread(target=self._agent_loop, name="MotionPlannerThread", daemon=True)
            self._agent_thread.start()

    def done(self):
        return self._stop_event.is_set()

    def run_step(self):
        """
        Modified run_step from Basic Agent which feeds waypoints from D*
        directly into Vehicle Controller.

        Executes one step of navigation.
        """
        self._debug = False

        in_junction = self._map.get_waypoint(self._vehicle.get_location()).is_junction
        obey_traffic_lights = False
        obs_radius_padding = 1.5
        cons_radius_padding = 1.0
        consumption_range = self._sampling_radius + cons_radius_padding
        vehicle_extent_x = self._vehicle.bounding_box.extent.x 
        vehicle_extent_y = self._vehicle.bounding_box.extent.y
        hazard_obstacle = False
        hazard_light = False
        changed_perception = False
        vehicle_speed = get_speed(self._vehicle) / 5

        if self._debug: print("entered run_step")
        if self._vehicle.get_location().distance(self._destination) < 3.5: self._stop_event.set()

        self._tick_seen_obstacles()
        snapshot = self._get_seen_obstacles_snapshot()

        new_hash = self._hash_snapshot(snapshot)

        if new_hash != self._last_snap or self._last_snap is None:
            changed_perception = True
            self._search.set_obstacles(self._snapshot_filter_stationary(snapshot))
            self._blocked.clear()
            print("[BasicAgentD] Cleared Blocked Flag")
            
        self._last_snap = new_hash

        if not self._blocked.is_set():
            if self.last_wp is None:
                self.last_wp = self._map.get_waypoint(self._vehicle.get_location())

            if len(self._queue) <= self._q_max // 2 and not self._blocked.is_set():
                self._get_next_waypoints()

            if len(self._queue) == 0:
                control = carla.VehicleControl()
                self.add_emergency_stop(control)
                return control
        
            target_wp = self._queue[0]
            target_distance = self._vehicle.get_location().distance(target_wp.transform.location)

            control = self._vehicle_controller.run_step(
                self._target_speed,
                target_wp
            )

            if target_distance < consumption_range:
                #print("[BasicAgentD] Consumed a Waypoint")
                if target_wp.transform.location.distance(self._destination) < 3.5:
                    print("[BasicAgentD] Consumed Goal")
                    self._stop_event.set()
                    self.add_emergency_stop(control)
                    return control
                self.last_wp = target_wp
                self._queue.popleft()

            plan_waypoints = [wp for wp in self._queue]

            if len(plan_waypoints) > 0:
                for obs_data in snapshot:
                    velocity = obs_data['velocity']

                    if abs(velocity.x) >= vehicle_speed  or abs(velocity.y) >= vehicle_speed:
                        continue

                    actor = obs_data['actor']
                    if not actor.is_alive:
                        continue

                    obs_mesh = obs_data['mesh']
                    obs_wpt = self._map.get_waypoint(obs_mesh.center.location)  

                    closest = min(plan_waypoints, key=lambda x: x.transform.location.distance(obs_wpt.transform.location))

                    obs_extent_x = actor.bounding_box.extent.x
                    obs_extent_y = actor.bounding_box.extent.y

                    if closest.lane_id != obs_wpt.lane_id and not closest.is_junction:
                        obs_extent = obs_extent_y
                        vehicle_extent = vehicle_extent_y
                    else:
                        obs_extent = obs_extent_x
                        vehicle_extent = vehicle_extent_x

                    obstacle_dist = closest.transform.location.distance(obs_wpt.transform.location)
                    if obstacle_dist < vehicle_extent + obs_extent:
                        self._world.debug.draw_string(closest.transform.location, "*", life_time=0.0)
                        hazard_obstacle = True
                        break
                
            max_tlight_distance = self._base_tlight_threshold + self._speed_ratio * vehicle_speed
            affected_by_tlight, _ = self._affected_by_traffic_light(self._lights_list, max_tlight_distance)
            if affected_by_tlight and obey_traffic_lights: 
                hazard_light = True

            if hazard_obstacle and hazard_light: 
                control = self.add_emergency_stop(control)
            elif hazard_obstacle:
                control = self.add_emergency_stop(control)

            # if changed_perception:
            #     self._queue.clear()

            return control

    def stop_vehicle(self):
        control = carla.VehicleControl()
        control.throttle = 0.0
        control.steer = 0.0
        control.brake = 1.0
        self._vehicle.apply_control(control)

    def get_lane_predecessors(self, waypoint, r=1):
        candidates = []
        last_pred = waypoint

        for i in range(r):
            preds = self._search._dstar.predecessors(last_pred)
            candidate = list(filter(lambda x : x.lane_id == waypoint.lane_id, preds))[0]
            candidates.append(candidate)
            last_pred = candidate

        return candidates

    # --- Private Methods --- #

    def _init_controller(self):
        """
        Initalizes the vehicle controller
        """

        self._vehicle_controller = VehiclePIDController(self._vehicle,
                                                        args_lateral=self._args_lateral_dict,
                                                        args_longitudinal=self._args_longitudinal_dict,
                                                        offset=self._offset,
                                                        max_throttle=self._max_throt,
                                                        max_brake=self._max_brake,
                                                        max_steering=self._max_steer)

    def _agent_loop(self):
        """
        Thread function for the motion planner agent.
        """

        print("[BasicAgentD] motion planner started")

        #try:
        while not self._stop_event.is_set():
            distance_from_goal = self._vehicle.get_location().distance(self._destination)

            if distance_from_goal < 3.5:
                self._stop_event.set()
                continue

            if not self._vehicle.is_alive:
                self._stop_event.set()
                print("[BasicAgentD] agent vehicle died unexpectedly")
                continue

            control_signal = self.run_step()
            if control_signal:
                self._vehicle.apply_control(control_signal)
            else:
                self.stop_vehicle()

        #except Exception as e:
        #        self._stop_event.set()
        #        print(f"[BasicAgentD] run_step error {e}. Terminating.")

        print("[BasicAgentD] motion planner terminated")

    def _get_next_waypoints(self):
        """
        Keep getting current best route successors until the queue is full.
        """

        if self._search._needs_replan.is_set(): 
            print("[BasicAgentD] Search is still planning")
            return

        current_waypoint = self._queue[-1] if len(self._queue) > 0 else self.last_wp
        if current_waypoint.transform.location.distance(self._destination) < 3.5:
            # self._blocked.set()
            return

        print("[BasicAgentD] Getting next waypoints")

        visited = {wp.id for wp in self._queue}
        visited.add(current_waypoint.id)

        i = 0
        succ = None

        while len(self._queue) < self._q_max:
            succ = self._search.get_best_successor(current_waypoint)

            if succ is None:
                break

            if succ.id in visited:
                break

            if self._edge_id(succ)!= self._edge_id(current_waypoint):
                print("[BasicAgentD] Computing BZ")
                route_augment = self._compute_bz(current_waypoint, succ)
                self._queue += route_augment

            self._queue.append(succ)

            self._world.debug.draw_string(succ.transform.location, "*", color=carla.Color(r=0, g=255, b=0), life_time=0.0)

            visited.add(succ.id)
            current_waypoint = succ

            i += 1

            if succ.transform.location.distance(self._destination) < 3.5:
                print("[BasicAgentD] Exiting GWP Early: Last WP is at goal.")
                break

        # if len(self._queue) != self._q_max:
        #     print("[BasicAgentD] Setting Blocked Flag.")
        #     self._blocked.set()

        print(f"[BasicAgentD] Added {i} waypoints")

    def _compute_bz(self, wp1, wp2):
        """
        Creates a lane augment based on the cubic Bezier
        to smooth out the transition between two waypoints on
        different network edges within the route

        Based on BasicAgent Bezier implementation.

        """

        augment = []

        x_1, y_1 = wp1.transform.location.x, wp1.transform.location.y
        x_2, y_2 = wp2.transform.location.x, wp2.transform.location.y

        p0 = loc_to_vec(wp1.transform.location)
        p1 = np.array([x_1 + (x_2 - x_1) * 0.75, y_1 + (y_2 - y_1) * 0.0, 0.0]) # control point
        p2 = np.array([x_2 - (x_2 - x_1) * 0.75, y_2 - (y_2 - y_1) * 0.0, 0.0]) # control point
        p3 = loc_to_vec(wp2.transform.location)

        for t in np.linspace(0.0, 1.0, 30, endpoint=True):
            pt = cubic_bz(p0, p1, p2, p3, t)
            loc = vec_to_loc(pt)
            augment.append(self._map.get_waypoint(loc))

        return augment

    def _edge_id(self, waypoint):
        """
        Identifies waypoints by their edge on the node network, defined as
        an edge entry and edge exit tuple (n1, n2)

        Used for determining when to implement Bezier optimizations

        """

        return self._global_planner._road_id_to_edge[waypoint.road_id][waypoint.section_id][waypoint.lane_id]

    def _hash_snapshot(self, snapshot): 
        return hash(frozenset([(entry['actor'].id, entry['position_changed']) for entry in snapshot]))

    def _snapshot_filter_stationary(self, snapshot):
        vehicle_speed = get_speed(self._vehicle) / 5

        def abs_velocity(velocity):
            return max(abs(velocity.x), abs(velocity.y))

        return [entry for entry in snapshot if abs_velocity(entry['velocity']) <= vehicle_speed]

if __name__ == "__main__":
    print("Entering main.")

    client = carla.Client("localhost", 2000)
    client.set_timeout(10)
    world = client.get_world()

    print("Connected to CARLA.")

    blueprint_library = world.get_blueprint_library()
    vehicle_bp = random.choice(blueprint_library.filter('vehicle.audi.a2')) #vehicle blueprint
    spawn_points = world.get_map().generate_waypoints(1.0)

    point_a = spawn_points[50]
    point_b = spawn_points[100]

    vehicle = None

    try:
        vehicle = world.spawn_actor(vehicle_bp, point_a.transform)
        destination = carla.Location(point_b.transform.location)

        print("main: building Controller")
        controller = DPP_Controller(vehicle, destination, spawn_points, agent_module="basic", search_module="dlite")

        print("main: starting agent")
        controller.start()

        while not controller.done():
            current_loc = vehicle.get_location()
            time.sleep(position_update_frequency)

    finally:
        if vehicle is not None and vehicle.is_alive:
            print("main: destroying vehicle")
            destroyed_successfully = vehicle.destroy()

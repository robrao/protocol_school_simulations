"""
Oval Road Traffic Simulation

This script models multiple vehicles traveling around an oval road with two lanes using the Mesa agent-based modeling framework.
"""

import math
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
from mesa import Agent, Model
from mesa.space import ContinuousSpace
from mesa.datacollection import DataCollector

class Vehicle(Agent):
    """Agent representing a vehicle on the oval road."""
    
    def __init__(self, model, position, speed, lane, 
                 max_speed=1.0, acceleration=0.1, deceleration=0.3, 
                 safe_distance=3.0, lane_change_threshold=0.7):
        """
        Initialize a vehicle agent.
        
        Args:
            unique_id: Unique identifier for the agent
            model: The model instance the agent belongs to
            position: Initial position (theta value on the oval)
            direction: 1 for clockwise, -1 for counterclockwise
            speed: Initial speed
            lane: Initial lane (0 for inner, 1 for outer)
            max_speed: Maximum speed the vehicle can travel
            acceleration: How quickly the vehicle can speed up
            deceleration: How quickly the vehicle can slow down
            safe_distance: Minimum safe distance between vehicles
            lane_change_threshold: Probability threshold for changing lanes
        """
        super().__init__(model)
        self.position = position  # Angle in radians (0 to 2π)
        self.direction = 1
        self.speed = speed # start with max speed
        self.lane = lane
        self.max_speed = max_speed
        self.acceleration = acceleration
        self.deceleration = deceleration
        self.safe_distance = safe_distance
        self.lane_change_threshold = lane_change_threshold
        
        # Calculate actual (x, y) coordinates based on position (theta) and lane
        self.update_coordinates()
        
    def update_coordinates(self):
        """Calculate (x, y) coordinates based on position angle and lane."""
        # Get oval dimensions
        a = self.model.a  # Major axis (width/2)
        b = self.model.b  # Minor axis (height/2)
        
        # Lane offsets (inner lane vs outer lane)
        lane_offset = self.model.lane_width * self.lane
        
        # Calculate coordinates based on parametric equation of an ellipse
        # Add lane_offset to create concentric ovals
        a_with_offset = a - lane_offset if self.direction == 1 else a + lane_offset
        b_with_offset = b - lane_offset if self.direction == 1 else b + lane_offset
        
        # Center of the oval
        center_x = self.model.width / 2
        center_y = self.model.height / 2
        
        # Calculate coordinates
        self.x = center_x + a_with_offset * math.cos(self.position)
        self.y = center_y + b_with_offset * math.sin(self.position)
        
    def get_ahead_vehicle(self):
        """Find the vehicle ahead in the same lane."""
        min_distance = float('inf')
        ahead_vehicle = None
        
        for vehicle in self.model.vehicles:
            if vehicle.unique_id == self.unique_id or vehicle.lane != self.lane:
                continue
                
            # Calculate angular distance
            distance = (vehicle.position - self.position) % (2 * math.pi)
            
            if distance < min_distance:
                min_distance = distance
                ahead_vehicle = vehicle
        
        return ahead_vehicle, min_distance
    
    def get_adjacent_vehicle(self):
        min_distance = float('inf')
        adjacent_vehicle = None
        
        for vehicle in self.model.vehicles:
            if vehicle.unique_id == self.unique_id or vehicle.lane == self.lane:
                continue
                
            # Calculate angular distance
            distance = (vehicle.position - self.position) % (2 * math.pi)
            
            if distance < min_distance:
                min_distance = distance
                adjacent_vehicle = vehicle
        
        return adjacent_vehicle, min_distance

    # Additional helper method to add to the Vehicle class
    def get_vehicle_behind_in_lane(self, target_lane=None):
        """Find the closest vehicle behind in the specified lane (or current lane)."""
        if target_lane is None:
            target_lane = self.lane

        min_distance = float('inf')
        behind_vehicle = None

        for vehicle in self.model.vehicles:
            if vehicle.unique_id == self.unique_id or vehicle.lane != target_lane:
                continue

            # Calculate if vehicle is behind us
            behind_distance = (self.position - vehicle.position) % (2 * math.pi)

            # Only consider vehicles that are actually behind (not ahead)
            if behind_distance < math.pi and behind_distance < min_distance:
                min_distance = behind_distance
                behind_vehicle = vehicle

        return behind_vehicle, min_distance




    
    def calculate_arc_distance(self, angle1, angle2):
        """Calculate the arc distance between two positions."""
        # Normalize angles
        angle1 = angle1 % (2 * math.pi)
        angle2 = angle2 % (2 * math.pi)
        
        # Calculate the smaller angle between the two
        diff = abs(angle1 - angle2)
        if diff > math.pi:
            diff = 2 * math.pi - diff
            
        # Convert angular distance to arc length (approximation)
        avg_radius = (self.model.a + self.model.b) / 2
        return diff * avg_radius
        
    def step_uncoord(self):
        """Move the vehicle and adjust speed."""
        # Find vehicle ahead in the same lane
        ahead_vehicle, angular_distance = self.get_ahead_vehicle()
        adjacnet_vehicle, angular_distance = self.get_adjacent_vehicle()
        
        # Adjust speed based on vehicle ahead
        if ahead_vehicle:
            arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
            adj_arc_distance = self.calculate_arc_distance(self.position, adjacnet_vehicle.position)
            
            if arc_distance < self.safe_distance:
                # Consider changing lanes
                if adj_arc_distance > self.safe_distance:
                    # Check if we can change lanes (simplified)
                    self.lane = 1 - self.lane  # Switch lanes
                else:
                    # Slow down
                    self.speed = max(0, self.speed - self.deceleration)
                
            else:
                # Speed up if possible
                self.speed = min(self.max_speed, self.speed + self.acceleration)
        else:
            # No vehicle ahead, speed up if possible
            self.speed = min(self.max_speed, self.speed + self.acceleration)
        
        # Move the vehicle
        # Update position (angle) based on speed and direction
        # Adjust speed by oval size to normalize movement
        avg_radius = (self.model.a + self.model.b) / 2
        angular_speed = self.speed / avg_radius
        self.position = (self.position + self.direction * angular_speed) % (2 * math.pi)
        
        # Update (x, y) coordinates
        self.update_coordinates()

    def step_coord(self):
        """
        Autobahn-style coordinated movement with lane discipline and aggressive driving.
        
        Key autobahn behaviors implemented:
        1. Lane discipline: Stay right except when passing
        2. Aggressive acceleration and higher speed targets
        3. Cooperative passing behavior
        4. Dynamic safe following distance based on speed
        5. Quick lane changes when opportunities arise
        """
        
        # Find vehicles in both lanes
        ahead_vehicle, ahead_distance = self.get_ahead_vehicle()
        adjacent_vehicle, adjacent_distance = self.get_adjacent_vehicle()
        
        # Calculate dynamic safe distance based on current speed (higher speed = more distance)
        # Autobahn rule: 3-second rule at minimum, but scaled by speed
        dynamic_safe_distance = max(self.safe_distance, self.speed * 3.0)
        
        # Autobahn behavior: Higher speed targets and more aggressive acceleration
        autobahn_max_speed = self.max_speed * 1.2  # Allow 20% over "normal" max speed
        aggressive_acceleration = self.acceleration * 1.5
        
        # LANE DISCIPLINE: Prefer right lane (lane 0) when possible
        target_lane = self.lane
        should_change_lanes = False
        
        # Check if we should move to the right lane (lane discipline)
        if self.lane == 1:  # Currently in left (passing) lane
            # Look for vehicles behind in left lane to see if we're blocking faster traffic
            faster_behind = False
            min_behind_distance = float('inf')
            
            for vehicle in self.model.vehicles:
                if (vehicle.unique_id != self.unique_id and 
                    vehicle.lane == self.lane and 
                    vehicle.speed > self.speed * 1.1):  # 10% faster
                    
                    # Calculate if vehicle is behind us
                    behind_distance = (self.position - vehicle.position) % (2 * math.pi)
                    if behind_distance < math.pi and behind_distance < min_behind_distance:
                        faster_behind = True
                        min_behind_distance = behind_distance

            faster_close = min_behind_distance <= dynamic_safe_distance
            
            # Move right if: no vehicle ahead in right lane OR right lane is clear enough
            right_lane_clear = True
            if adjacent_vehicle:
                adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                right_lane_clear = adj_arc_distance > dynamic_safe_distance * 0.8
            
            # Lane discipline: move right if possible, especially if faster traffic behind
            # if right_lane_clear and (not ahead_vehicle or (faster_behind)):
            if right_lane_clear and not (faster_behind and faster_close):
                target_lane = 0
                should_change_lanes = True
        
        # Check if we should move to the left lane for passing
        else:  # Currently in right lane
            if ahead_vehicle:
                ahead_arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
                
                # Consider passing if:
                # 1. Vehicle ahead is significantly slower
                # 2. We're being held up (distance is decreasing)
                # 3. Left lane has sufficient space
                if (ahead_arc_distance < dynamic_safe_distance * 1.5 and 
                    ahead_vehicle.speed < self.speed * 0.85):  # 15% slower threshold
                    
                    left_lane_clear = True
                    if adjacent_vehicle:
                        adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                        left_lane_clear = adj_arc_distance > dynamic_safe_distance * 1.2
                    
                    if left_lane_clear:
                        target_lane = 1
                        should_change_lanes = True
        
        # Execute lane change if decided
        if should_change_lanes:
            self.lane = target_lane
            # Slight acceleration boost when changing lanes (aggressive autobahn behavior)
            self.speed = min(autobahn_max_speed, self.speed + aggressive_acceleration)
        
        # SPEED ADJUSTMENT based on traffic conditions
        if ahead_vehicle:
            ahead_arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
            
            if ahead_arc_distance < dynamic_safe_distance * 0.7:
                # Emergency braking scenario
                self.speed = max(0, self.speed - self.deceleration * 2.0)
            elif ahead_arc_distance < dynamic_safe_distance:
                # Adaptive following: match speed of vehicle ahead with slight reduction
                target_speed = min(ahead_vehicle.speed * 0.95, self.speed - self.deceleration)
                self.speed = max(0, target_speed)
            elif ahead_arc_distance < dynamic_safe_distance * 2.0:
                # Moderate following: slight deceleration to maintain safe distance
                self.speed = max(0, self.speed - self.deceleration * 0.5)
            else:
                # Clear road ahead: accelerate aggressively toward max speed
                if self.speed < autobahn_max_speed:
                    self.speed = min(autobahn_max_speed, self.speed + aggressive_acceleration)
        else:
            # No vehicle ahead: full acceleration to autobahn speed
            if self.speed < autobahn_max_speed:
                self.speed = min(autobahn_max_speed, self.speed + aggressive_acceleration)
        
        # AUTOBAHN COURTESY: Slight speed boost when being passed
        # Check if a vehicle in the other lane is passing us
        if adjacent_vehicle:
            adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
            if (adj_arc_distance < dynamic_safe_distance * 0.5 and 
                adjacent_vehicle.speed > self.speed and 
                self.lane == 0):  # We're in right lane being passed
                # Slight deceleration to help the passing vehicle
                self.speed = max(0, self.speed - self.deceleration * 0.2)
        
        # Update position based on new speed
        avg_radius = (self.model.a + self.model.b) / 2
        angular_speed = self.speed / avg_radius
        self.position = (self.position + self.direction * angular_speed) % (2 * math.pi)
        
        # Update coordinates
        self.update_coordinates()

    def step_lane(self):
        """
        Move the vehicle with lane discipline behavior only.

        Lane discipline implementation:
        - Stay in right lane (lane 0) unless actively passing
        - Move to left lane (lane 1) only when blocked by slower vehicle
        - Return to right lane after passing is complete

        All other behavior (speed control, following distance) remains unchanged from original.
        """
        # Find vehicle ahead in the same lane and adjacent lane
        ahead_vehicle, angular_distance = self.get_ahead_vehicle()
        adjacent_vehicle, adj_angular_distance = self.get_adjacent_vehicle()

        # LANE DISCIPLINE LOGIC ONLY
        target_lane = self.lane
        should_change_lanes = False

        if self.lane == 1:  # Currently in left (passing) lane
            # Check if we can move back to right lane (lane discipline)
            right_lane_clear = True

            if adjacent_vehicle:
                adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                # Only move right if there's sufficient space in right lane
                right_lane_clear = adj_arc_distance > self.safe_distance

            # Move to right lane if it's clear (lane discipline)
            if right_lane_clear:
                target_lane = 0
                should_change_lanes = True

        elif self.lane == 0:  # Currently in right lane
            # Only move to left lane if blocked by slower vehicle in right lane
            if ahead_vehicle:
                ahead_arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)

                # Consider moving to left lane if:
                # 1. Vehicle ahead is close enough to be problematic
                # 2. Left lane has sufficient space
                if ahead_arc_distance < self.safe_distance * 1.5:  # Anticipate need to pass
                    left_lane_clear = True

                    if adjacent_vehicle:
                        adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                        left_lane_clear = adj_arc_distance > self.safe_distance

                    # Move to left lane only if it's clear
                    if left_lane_clear:
                        target_lane = 1
                        should_change_lanes = True

        # Execute lane change if needed
        if should_change_lanes:
            self.lane = target_lane

        # ORIGINAL SPEED CONTROL LOGIC (unchanged)
        # Adjust speed based on vehicle ahead in current lane
        if ahead_vehicle:
            arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)

            if arc_distance < self.safe_distance:
                # Slow down if too close
                self.speed = max(0, self.speed - self.deceleration)
            else:
                # Speed up if possible
                self.speed = min(self.max_speed, self.speed + self.acceleration)
        else:
            # No vehicle ahead, speed up if possible
            self.speed = min(self.max_speed, self.speed + self.acceleration)

        # ORIGINAL MOVEMENT LOGIC (unchanged)
        # Update position (angle) based on speed and direction
        avg_radius = (self.model.a + self.model.b) / 2
        angular_speed = self.speed / avg_radius
        self.position = (self.position + self.direction * angular_speed) % (2 * math.pi)

        # Update (x, y) coordinates
        self.update_coordinates()

    def step_coord_eff(self):
        """
        Efficient lane discipline that prioritizes flow over strict lane rules.

        Key improvements:
        - More aggressive/confident lane changes
        - Reduced safety margins to increase throughput
        - Smarter lane selection based on traffic flow
        - Less rigid "return to right" behavior
        """
        # Find vehicle ahead in the same lane and adjacent lane
        ahead_vehicle, angular_distance = self.get_ahead_vehicle()
        adjacent_vehicle, adj_angular_distance = self.get_adjacent_vehicle()

        # EFFICIENT LANE DISCIPLINE LOGIC
        target_lane = self.lane
        should_change_lanes = False

        # Calculate current and potential speeds in each lane
        current_lane_speed = self.speed
        if ahead_vehicle:
            ahead_arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
            if ahead_arc_distance < self.safe_distance * 2:  # If we're being held up
                current_lane_speed = min(ahead_vehicle.speed, self.speed)

        # Check if other lane offers better speed opportunity
        other_lane_speed = self.max_speed  # Assume max speed if no vehicle ahead in other lane
        if adjacent_vehicle:
            adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
            # Only consider adjacent vehicle if it's actually ahead of us
            relative_position = (adjacent_vehicle.position - self.position) % (2 * math.pi)
            if relative_position < math.pi and adj_arc_distance < self.safe_distance * 2:
                other_lane_speed = min(adjacent_vehicle.speed, self.max_speed)

        # PRAGMATIC LANE SELECTION: Choose lane with better speed potential
        if self.lane == 1:  # Currently in left lane
            # Move right if: right lane is clear OR right lane offers similar/better speed
            right_lane_clear = True
            if adjacent_vehicle:
                adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                # More aggressive: smaller safety margin
                right_lane_clear = adj_arc_distance > self.safe_distance * 0.8

            # Move right if it's safe and doesn't significantly hurt our speed
            if right_lane_clear and other_lane_speed >= current_lane_speed * 0.9:
                target_lane = 0
                should_change_lanes = True

        elif self.lane == 0:  # Currently in right lane
            # Move left if significantly blocked and left lane offers better flow
            if ahead_vehicle:
                ahead_arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)

                # More aggressive passing decision
                if (ahead_arc_distance < self.safe_distance * 1.2 and 
                    current_lane_speed < self.max_speed * 0.8):  # Being significantly held up

                    left_lane_clear = True
                    if adjacent_vehicle:
                        adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                        # More aggressive: smaller safety margin
                        left_lane_clear = adj_arc_distance > self.safe_distance * 0.8

                    # Only change if left lane offers meaningfully better speed
                    if left_lane_clear and other_lane_speed > current_lane_speed * 1.1:
                        target_lane = 1
                        should_change_lanes = True

        # Execute lane change
        if should_change_lanes:
            self.lane = target_lane

        # OPTIMIZED SPEED CONTROL - More efficient than original
        if ahead_vehicle:
            arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)

            if arc_distance < self.safe_distance * 0.8:  # Closer threshold for braking
                # More gradual deceleration to avoid chain reactions
                self.speed = max(0, self.speed - self.deceleration * 0.7)
            elif arc_distance < self.safe_distance * 1.5:
                # Adaptive following: try to match ahead vehicle's speed
                target_speed = (ahead_vehicle.speed + self.speed) / 2
                if target_speed < self.speed:
                    self.speed = max(target_speed, self.speed - self.deceleration * 0.5)
                else:
                    self.speed = min(self.max_speed, self.speed + self.acceleration * 0.5)
            else:
                # Clear ahead: accelerate normally
                self.speed = min(self.max_speed, self.speed + self.acceleration)
        else:
            # No vehicle ahead: full acceleration
            self.speed = min(self.max_speed, self.speed + self.acceleration)

        # ORIGINAL MOVEMENT LOGIC
        avg_radius = (self.model.a + self.model.b) / 2
        angular_speed = self.speed / avg_radius
        self.position = (self.position + self.direction * angular_speed) % (2 * math.pi)

        # Update coordinates
        self.update_coordinates()


    # Alternative: Even simpler "smart but minimal" lane discipline
    def step_coord_minimal(self):
        """
        Minimal lane discipline that barely changes the original efficiency.

        Only implements:
        - Slight preference for right lane when speeds are equal
        - Slightly smarter lane change decisions
        """
        # Find vehicles
        ahead_vehicle, angular_distance = self.get_ahead_vehicle()
        adjacent_vehicle, adj_angular_distance = self.get_adjacent_vehicle()

        # MINIMAL LANE DISCIPLINE: Only change lanes if it clearly helps
        if ahead_vehicle and adjacent_vehicle:
            ahead_arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
            adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)

            # Only change lanes if:
            # 1. Current lane is problematic (vehicle too close)
            # 2. Other lane is clearly better (more space)
            # 3. Safe to change
            if (ahead_arc_distance < self.safe_distance * 1.3 and 
                adj_arc_distance > ahead_arc_distance * 1.5 and
                adj_arc_distance > self.safe_distance):
                self.lane = 1 - self.lane  # Switch lanes

        # Slight right-lane preference: if both lanes equally good, prefer right
        elif not ahead_vehicle and self.lane == 1:  # Left lane clear
            if not adjacent_vehicle:  # Right lane also clear
                self.lane = 0  # Move to right lane
            elif adjacent_vehicle:
                adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)
                if adj_arc_distance > self.safe_distance * 1.5:  # Plenty of space
                    self.lane = 0

        # ORIGINAL SPEED CONTROL (completely unchanged)
        if ahead_vehicle:
            arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)

            if arc_distance < self.safe_distance:
                self.speed = max(0, self.speed - self.deceleration)
            else:
                self.speed = min(self.max_speed, self.speed + self.acceleration)
        else:
            self.speed = min(self.max_speed, self.speed + self.acceleration)

        # ORIGINAL MOVEMENT LOGIC
        avg_radius = (self.model.a + self.model.b) / 2
        angular_speed = self.speed / avg_radius
        self.position = (self.position + self.direction * angular_speed) % (2 * math.pi)

        self.update_coordinates()

    def step_courtesy(self):
        """
        Move the vehicle with original logic plus yielding to faster traffic from behind in left lane.

        Only addition: If in left lane and faster vehicle approaching from behind, 
        consider moving right to yield.
        """
        # Find vehicle ahead in the same lane and adjacent lane
        ahead_vehicle, angular_distance = self.get_ahead_vehicle()
        adjacent_vehicle, adj_angular_distance = self.get_adjacnet_vehicle()

        # NEW: Check for faster vehicles behind in left lane
        should_yield_left_lane = False
        if self.lane == 1:  # Only applies when in left lane
            for vehicle in self.model.vehicles:
                if (vehicle.unique_id != self.unique_id and 
                    vehicle.lane == self.lane and 
                    vehicle.speed > self.speed * 1.1):  # 10% faster threshold

                    # Check if vehicle is behind us
                    behind_distance = (self.position - vehicle.position) % (2 * math.pi)

                    # If faster vehicle is behind and getting close
                    if behind_distance < math.pi and behind_distance < math.pi * 0.3:  # Within 30% of track
                        should_yield_left_lane = True
                        break
                    
        # ORIGINAL LOGIC: Adjust speed based on vehicle ahead
        if ahead_vehicle:
            arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
            adj_arc_distance = self.calculate_arc_distance(self.position, adjacent_vehicle.position)

            if arc_distance < self.safe_distance:
                # NEW: If we should yield AND right lane is safe, move right instead of slowing
                if should_yield_left_lane and adj_arc_distance > self.safe_distance:
                    self.lane = 1 - self.lane  # Switch to right lane
                # ORIGINAL: Consider changing lanes if adjacent lane is clear
                elif adj_arc_distance > self.safe_distance:
                    self.lane = 1 - self.lane  # Switch lanes
                else:
                    # ORIGINAL: Slow down
                    self.speed = max(0, self.speed - self.deceleration)
            else:
                # ORIGINAL: Speed up if possible
                self.speed = min(self.max_speed, self.speed + self.acceleration)
        else:
            # NEW: Even if no vehicle ahead, yield left lane to faster traffic
            if should_yield_left_lane and adj_arc_distance > self.safe_distance:
                self.lane = 1 - self.lane  # Move to right lane

            # ORIGINAL: No vehicle ahead, speed up if possible
            self.speed = min(self.max_speed, self.speed + self.acceleration)

        # ORIGINAL: Move the vehicle
        # Update position (angle) based on speed and direction
        avg_radius = (self.model.a + self.model.b) / 2
        angular_speed = self.speed / avg_radius
        self.position = (self.position + self.direction * angular_speed) % (2 * math.pi)

        # Update (x, y) coordinates
        self.update_coordinates()



class OvalRoadModel(Model):
    """Model representing vehicles on an oval road."""
    
    def __init__(self, width=100, height=80, num_vehicles=10, lane_width=5, seed=42):
        """
        Initialize the oval road model.
        
        Args:
            width: Width of the space
            height: Height of the space
            num_vehicles: Number of vehicles to create
            lane_width: Width of each lane
        """
        super().__init__(seed=seed)
        self.num_vehicles = num_vehicles
        self.width = width
        self.height = height
        self.lane_width = lane_width
        
        # Oval dimensions (semi-major and semi-minor axes)
        self.a = width / 2 - 10  # Horizontal radius
        self.b = height / 2 - 10  # Vertical radius
        
        # Create a continuous space for the oval road
        self.space = ContinuousSpace(width, height, True)
        
        # Keep track of vehicles
        self.vehicles = []
        total_max_speed = 0
        
        # Create vehicles
        for _ in range(self.num_vehicles):
            # Random position on the oval (angle in radians)
            position = np.random.uniform(0, 2 * math.pi)
            
            # Random speed
            speed = np.random.uniform(0.5, 2.0)
            max_speed = np.random.uniform(1.0, 5.0)
            total_max_speed += max_speed
            safe_distance = np.random.uniform(7.0, 10.0)
            acc = np.random.uniform(0.5, 1.0)
            dec = np.random.uniform(0.5, 2.0)
            
            # Random lane (0 for inner, 1 for outer)
            lane = np.random.choice([0, 1])
            
            # Create the vehicle
            vehicle = Vehicle(self, position, speed, lane, acceleration=acc, deceleration=dec, max_speed=max_speed, safe_distance=safe_distance)
            
            # Add the vehicle to the scheduler and space
            self.space.place_agent(vehicle, (vehicle.x, vehicle.y))
            self.vehicles.append(vehicle)

        avg_max_speed = total_max_speed / self.num_vehicles
        self.avg_max_speed = avg_max_speed
            
        # Data collector for model statistics
        self.datacollector = DataCollector(
            model_reporters={
                "Average Speed": lambda m: sum(v.speed for v in m.vehicles) / len(m.vehicles),
                "Lane Distribution": lambda m: {
                    "Inner Lane": sum(1 for v in m.vehicles if v.lane == 0),
                    "Outer Lane": sum(1 for v in m.vehicles if v.lane == 1)
                },
            },
            agent_reporters={
                "position": "position",
                "speed": "speed",
                "lane": "lane"
            }
        )
        
    def step(self):
        """Advance the model by one step."""
        self.datacollector.collect(self)
        self.agents.shuffle_do("step_coord_minimal")

def get_data(num_vehicles=5, steps=100, plot_name="Test"):
    """Run the model and return the data"""
    model = OvalRoadModel(num_vehicles=num_vehicles)

    for _ in range(steps):
        model.step()

    model_data = model.datacollector.get_model_vars_dataframe()
    agent_data = model.datacollector.get_agent_vars_dataframe()

    # Max average speed possible
    print(f"Average Max Speed: {model.avg_max_speed}")

    # Total average speed over full cycle
    avg_total_speed = np.mean(model_data["Average Speed"])
    print(f"Total Average Speed: {avg_total_speed}")

    percentage_of_max_achieved = (avg_total_speed / model.avg_max_speed) * 100
    print(f"{percentage_of_max_achieved}% of max achieved")

    # Plot average speed over time
    plt.figure(figsize=(10, 5))
    plt.subplot(1, 2, 2)
    plt.plot(model_data["Average Speed"])
    plt.title("Average Vehicle Speed")
    plt.xlabel("Step")
    plt.ylabel("Speed")
    
    # Plot lane distribution over time
    plt.subplot(1, 2, 2)
    lane_data = model_data["Lane Distribution"].apply(pd.Series)
    lane_data.plot(kind='line')
    plt.title("Lane Distribution")
    plt.xlabel("Step")
    plt.ylabel("Number of Vehicles")
    plt.tight_layout()
    plt.show()

    return (model_data, agent_data)

def run_model(num_vehicles=10):
    """Run the model with visualization."""
    model = OvalRoadModel(num_vehicles=num_vehicles)
    
    # Run the model for a specified number of steps
    for _ in range(100):
        model.step()
    
    # Get the data from the data collector
    model_data = model.datacollector.get_model_vars_dataframe()
    agent_data = model.datacollector.get_agent_vars_dataframe()
    
    # Plot average speed over time
    plt.figure(figsize=(10, 5))
    plt.subplot(1, 2, 2)
    plt.plot(model_data["Average Speed"])
    plt.title("Average Vehicle Speed")
    plt.xlabel("Step")
    plt.ylabel("Speed")
    
    # Plot lane distribution over time
    plt.subplot(1, 2, 2)
    lane_data = model_data["Lane Distribution"].apply(pd.Series)
    lane_data.plot(kind='line')
    plt.title("Lane Distribution")
    plt.xlabel("Step")
    plt.ylabel("Number of Vehicles")
    plt.tight_layout()
    plt.show()


    # time.sleep(5)


import time
if __name__ == "__main__":
    # For running the model without visualization
    run_model(num_vehicles=20)
    
    
    # model_params = {
    #     "num_vehicles": Slider("Number of Vehicles", 3, 30, 1),
    #     "width": 100,
    #     "height": 80,
    #     "lane_width": 5
    # }
    
    # page = SolaraViz(
    #     OvalRoadModel,
    #     [
    #         make_space_component(agent_portrayal),
    #         make_plot_component("Average Speed")
    #     ], 
    #     name="Oval Road Traffic Simulation",
    #     model_params=model_params
    # )
    # print("DONE")

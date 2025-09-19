"""
Oval Road Traffic Simulation

This script models multiple vehicles traveling around an oval road with two lanes using the Mesa agent-based modeling framework.
"""

import math
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
from mesa import Agent, Model
from mesa.datacollection import DataCollector

# Try different import paths for Mesa components based on version
try:
    from mesa.time import RandomActivation
except ImportError:
    try:
        from mesa.scheduling import RandomActivation
    except ImportError:
        from mesa import RandomActivation

try:
    from mesa.space import ContinuousSpace
except ImportError:
    from mesa import ContinuousSpace

# For visualization (optional - only needed if running with GUI)
try:
    from mesa.visualization.ModularVisualization import ModularServer
    from mesa.visualization.UserParam import UserSettableParameter
    from mesa.visualization.modules import CanvasGrid, ChartModule
    VISUALIZATION_AVAILABLE = True
except ImportError:
    print("Mesa visualization modules not available. Running in headless mode.")
    VISUALIZATION_AVAILABLE = False

class Vehicle(Agent):
    """Agent representing a vehicle on the oval road."""
    
    def __init__(self, unique_id, model, position, direction, speed, lane, 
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
        super().__init__(unique_id, model)
        self.position = position  # Angle in radians (0 to 2π)
        self.direction = direction
        self.speed = speed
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
            
            # Check if it's ahead based on direction
            is_ahead = (self.direction == 1 and distance > 0 and distance < math.pi) or \
                       (self.direction == -1 and (distance > math.pi or distance == 0))
            
            if is_ahead and distance < min_distance:
                min_distance = distance
                ahead_vehicle = vehicle
        
        return ahead_vehicle, min_distance
    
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
        
    def step(self):
        """Move the vehicle and adjust speed."""
        # Find vehicle ahead in the same lane
        ahead_vehicle, angular_distance = self.get_ahead_vehicle()
        
        # Adjust speed based on vehicle ahead
        if ahead_vehicle:
            arc_distance = self.calculate_arc_distance(self.position, ahead_vehicle.position)
            
            if arc_distance < self.safe_distance:
                # Slow down
                self.speed = max(0, self.speed - self.deceleration)
                
                # Consider changing lanes
                if np.random.random() < self.lane_change_threshold:
                    # Check if we can change lanes (simplified)
                    self.lane = 1 - self.lane  # Switch lanes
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


class OvalRoadModel(Model):
    """Model representing vehicles on an oval road."""
    
    def __init__(self, width=100, height=80, num_vehicles=10, lane_width=5):
        """
        Initialize the oval road model.
        
        Args:
            width: Width of the space
            height: Height of the space
            num_vehicles: Number of vehicles to create
            lane_width: Width of each lane
        """
        self.num_vehicles = num_vehicles
        self.width = width
        self.height = height
        self.lane_width = lane_width
        
        # Oval dimensions (semi-major and semi-minor axes)
        self.a = width / 2 - 10  # Horizontal radius
        self.b = height / 2 - 10  # Vertical radius
        
        # Create a continuous space for the oval road
        self.space = ContinuousSpace(width, height, True)
        
        # Scheduler for agent activation
        self.schedule = RandomActivation(self)
        
        # Keep track of vehicles
        self.vehicles = []
        
        # Create vehicles
        for i in range(self.num_vehicles):
            # Random position on the oval (angle in radians)
            position = np.random.uniform(0, 2 * math.pi)
            
            # Random direction (1 for clockwise, -1 for counterclockwise)
            direction = np.random.choice([1, -1])
            
            # Random speed
            speed = np.random.uniform(0.2, 0.8)
            
            # Random lane (0 for inner, 1 for outer)
            lane = np.random.choice([0, 1])
            
            # Create the vehicle
            vehicle = Vehicle(i, self, position, direction, speed, lane)
            
            # Add the vehicle to the scheduler and space
            self.schedule.add(vehicle)
            self.space.place_agent(vehicle, (vehicle.x, vehicle.y))
            self.vehicles.append(vehicle)
            
        # Data collector for model statistics
        self.datacollector = DataCollector(
            model_reporters={
                "Average Speed": lambda m: sum(v.speed for v in m.vehicles) / len(m.vehicles) if len(m.vehicles) > 0 else 0,
                "Inner Lane": lambda m: sum(1 for v in m.vehicles if v.lane == 0),
                "Outer Lane": lambda m: sum(1 for v in m.vehicles if v.lane == 1)
            }
        )
        
    def step(self):
        """Advance the model by one step."""
        self.datacollector.collect(self)
        self.schedule.step()


# Visualization functions
def agent_portrayal(agent):
    """Define how agents are portrayed in the visualization."""
    portrayal = {
        "Shape": "circle",
        "Filled": "true",
        "r": 1.5,
        "Layer": 0,
        "Color": "red" if agent.lane == 0 else "blue",
        "text": f"{agent.unique_id}",
        "text_color": "white"
    }
    return portrayal


def run_headless_simulation(num_vehicles=10, steps=100):
    """Run the simulation without visualization and show plots."""
    print(f"Running simulation with {num_vehicles} vehicles for {steps} steps...")
    
    model = OvalRoadModel(num_vehicles=num_vehicles)
    
    # Run the simulation
    for step in range(steps):
        model.step()
        if step % 20 == 0:
            print(f"Step {step}/{steps}")
    
    print("Simulation complete!")
    
    # Get and plot the data
    if hasattr(model, 'datacollector') and model.datacollector is not None:
        model_data = model.datacollector.get_model_vars_dataframe()
        
        # Create plots
        fig, axes = plt.subplots(2, 1, figsize=(12, 8))
        
        # Plot average speed
        axes[0].plot(model_data.index, model_data["Average Speed"], 'b-', linewidth=2)
        axes[0].set_title("Average Vehicle Speed Over Time")
        axes[0].set_xlabel("Step")
        axes[0].set_ylabel("Speed")
        axes[0].grid(True, alpha=0.3)
        
        # Plot lane distribution
        axes[1].plot(model_data.index, model_data["Inner Lane"], 'r-', label="Inner Lane", linewidth=2)
        axes[1].plot(model_data.index, model_data["Outer Lane"], 'b-', label="Outer Lane", linewidth=2)
        axes[1].set_title("Lane Distribution Over Time")
        axes[1].set_xlabel("Step")
        axes[1].set_ylabel("Number of Vehicles")
        axes[1].legend()
        axes[1].grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.show()
        
        # Print final statistics
        print(f"\nFinal Statistics:")
        print(f"Average Speed: {model_data['Average Speed'].iloc[-1]:.3f}")
        print(f"Inner Lane Vehicles: {model_data['Inner Lane'].iloc[-1]}")
        print(f"Outer Lane Vehicles: {model_data['Outer Lane'].iloc[-1]}")
    else:
        print("No data collected during simulation.")


if __name__ == "__main__":
    if VISUALIZATION_AVAILABLE:
        print("Mesa visualization available. Choose mode:")
        print("1. Run with web visualization")
        print("2. Run headless simulation with plots")
        
        choice = input("Enter choice (1 or 2, default=2): ").strip()
        
        if choice == "1":
            # Set up the visualization components
            grid = CanvasGrid(agent_portrayal, 100, 80, 800, 640)
            
            # Set up charts
            chart = ChartModule([{"Label": "Average Speed", "Color": "Black"},
                                 {"Label": "Inner Lane", "Color": "Red"},
                                 {"Label": "Outer Lane", "Color": "Blue"}],
                                data_collector_name='datacollector')
            
            # Set up model parameters
            model_params = {
                "num_vehicles": UserSettableParameter("slider", "Number of Vehicles", 10, 1, 50, 1),
                "width": 100,
                "height": 80,
                "lane_width": 5
            }
            
            # Create and launch the server
            server = ModularServer(
                OvalRoadModel, [grid, chart], "Oval Road Traffic Simulation", model_params
            )
            server.port = 8521
            print("Starting server on http://127.0.0.1:8521")
            server.launch()
        else:
            # Run headless simulation
            run_headless_simulation(num_vehicles=20, steps=100)
    else:
        print("Mesa visualization not available. Running headless simulation...")
        run_headless_simulation(num_vehicles=20, steps=100)
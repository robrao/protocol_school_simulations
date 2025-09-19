from manim import *
import numpy as np

from traffic_model import get_data

class DriveAroundOval(Scene):
    def construct(self):
        model_data, agent_data = get_data(14, 600)

        # TODO: Implement coordination in traffic_model
        # TODO: ensure no collisions
        def get_positions(agent_id):
            positions = []
            max_steps = agent_data.index.get_level_values('Step').max()
            for step in range(1, max_steps+1):
                data = agent_data.loc[(step, agent_id)]
                position = data["position"]
                if int(data["lane"]) == 1:
                    x = (4.3 * np.cos(position))
                    y = (2.3 * np.sin(position))
                else:
                    x = ((4.3 + 0.5) * np.cos(position))
                    y = ((2.3 + 0.5) * np.sin(position))
                positions.append([x, y, 0])
            
            return positions


        agent1_positions = get_positions(1)
        agent2_positions = get_positions(2)
        agent3_positions = get_positions(3)
        agent4_positions = get_positions(4)
        agent5_positions = get_positions(5)
        agent6_positions = get_positions(6)
        agent7_positions = get_positions(7)
        agent8_positions = get_positions(8)
        agent9_positions = get_positions(9)
        agent10_positions = get_positions(10)
        agent11_positions = get_positions(11)
        agent12_positions = get_positions(12)
        agent13_positions = get_positions(13)
        agent14_positions = get_positions(14)


        # # Create the oval path (ellipse)
        oval = Ellipse(width=8, height=4, color=WHITE, stroke_opacity=0.3)
        oval2 = Ellipse(width=9, height=5, color=WHITE, stroke_opacity=0.3)
        oval3 = Ellipse(width=10, height=6, color=WHITE, stroke_opacity=0.3)
        self.add(oval, oval2, oval3)

        circle1 = Circle(radius=0.2, color=RED, fill_opacity=0.8)
        circle2 = Circle(radius=0.2, color=BLUE, fill_opacity=0.8)
        circle3 = Circle(radius=0.2, color=GREEN, fill_opacity=0.8)
        circle4 = Circle(radius=0.2, color=YELLOW, fill_opacity=0.8)
        circle5 = Circle(radius=0.2, color=ORANGE, fill_opacity=0.8)
        circle6 = Circle(radius=0.2, color=GRAY, fill_opacity=0.8)
        circle7 = Circle(radius=0.2, color=PURPLE, fill_opacity=0.8)
        circle8 = Circle(radius=0.2, color=GOLD, fill_opacity=0.8)
        circle9 = Circle(radius=0.2, color=MAROON, fill_opacity=0.8)
        circle10 = Circle(radius=0.2, color=TEAL, fill_opacity=0.8)
        circle11 = Circle(radius=0.2, color=LOGO_BLUE, fill_opacity=0.8)
        circle12 = Circle(radius=0.2, color=LOGO_RED, fill_opacity=0.8)
        circle13 = Circle(radius=0.2, color=PINK, fill_opacity=0.8)
        circle14 = Circle(radius=0.2, color=LOGO_GREEN, fill_opacity=0.8)


        circle1.move_to(agent1_positions[0])
        circle2.move_to(agent2_positions[0])
        circle3.move_to(agent3_positions[0])
        circle4.move_to(agent4_positions[0])
        circle5.move_to(agent5_positions[0])
        circle6.move_to(agent6_positions[0])
        circle7.move_to(agent7_positions[0])
        circle8.move_to(agent8_positions[0])
        circle9.move_to(agent9_positions[0])
        circle10.move_to(agent10_positions[0])
        circle11.move_to(agent11_positions[0])
        circle12.move_to(agent12_positions[0])
        circle13.move_to(agent13_positions[0])
        circle14.move_to(agent14_positions[0])

        self.add(
            circle1,
            circle2,
            circle3,
            circle4,
            circle5,
            circle6,
            circle7,
            circle8,
            circle9,
            circle10,
            circle11,
            circle12,
            circle13,
            circle14,
        )

        t_tracker = ValueTracker(1) 

        circle1.add_updater(
            lambda mob: mob.move_to(agent1_positions[int(t_tracker.get_value())])
        )
        circle2.add_updater(
            lambda mob: mob.move_to(agent2_positions[int(t_tracker.get_value())])
        )
        circle3.add_updater(
            lambda mob: mob.move_to(agent3_positions[int(t_tracker.get_value())])
        )
        circle4.add_updater(
            lambda mob: mob.move_to(agent4_positions[int(t_tracker.get_value())])
        )
        circle5.add_updater(
            lambda mob: mob.move_to(agent5_positions[int(t_tracker.get_value())])
        )
        circle6.add_updater(
            lambda mob: mob.move_to(agent6_positions[int(t_tracker.get_value())])
        )
        circle7.add_updater(
            lambda mob: mob.move_to(agent7_positions[int(t_tracker.get_value())])
        )
        circle8.add_updater(
            lambda mob: mob.move_to(agent8_positions[int(t_tracker.get_value())])
        )
        circle9.add_updater(
            lambda mob: mob.move_to(agent9_positions[int(t_tracker.get_value())])
        )
        circle10.add_updater(
            lambda mob: mob.move_to(agent10_positions[int(t_tracker.get_value())])
        )
        circle11.add_updater(
            lambda mob: mob.move_to(agent11_positions[int(t_tracker.get_value())])
        )
        circle12.add_updater(
            lambda mob: mob.move_to(agent12_positions[int(t_tracker.get_value())])
        )
        circle13.add_updater(
            lambda mob: mob.move_to(agent13_positions[int(t_tracker.get_value())])
        )
        circle14.add_updater(
            lambda mob: mob.move_to(agent14_positions[int(t_tracker.get_value())])
        )
        
        # Animate the tracker to make circles orbit continuously
        self.play(
            t_tracker.animate.set_value(len(agent1_positions)-1),  # Two complete rotations
            rate_func=linear,
            run_time=50
        )
        
        # # Optional: Add a brief pause at the end
        # self.wait(1)


class CirclesAroundOval(Scene):
    def construct(self):
        # Create the oval path (ellipse)
        oval = Ellipse(width=8, height=4, color=WHITE, stroke_opacity=0.3)
        oval2 = Ellipse(width=9, height=5, color=WHITE, stroke_opacity=0.3)
        oval3 = Ellipse(width=10, height=6, color=WHITE, stroke_opacity=0.3)
        self.add(oval, oval2, oval3)
        # self.add(oval2)
        # self.add(oval3)
        
        # Create three circles with different colors
        circle1 = Circle(radius=0.2, color=RED, fill_opacity=0.8)
        circle2 = Circle(radius=0.2, color=BLUE, fill_opacity=0.8)
        circle3 = Circle(radius=0.2, color=GREEN, fill_opacity=0.8)
        circle4 = Circle(radius=0.2, color=YELLOW, fill_opacity=0.8)
        
        # Function to get position on the oval at parameter t
        def oval_position1(t):
            # Parametric equations for ellipse
            # x = a * cos(t), y = b * sin(t) where a=3, b=2
            x = (4.3 * np.cos(t))
            y = (2.3 * np.sin(t))
            return np.array([x, y, 0])
        
        def oval_position2(t):
            x = (4.8 * np.cos(t))
            y = (2.8 * np.sin(t))
            return np.array([x, y, 0])
        
        # Set initial positions with 120-degree spacing (2π/3 radians apart)
        initial_t1 = 0
        initial_t2 = 2 * PI / 3
        initial_t3 = 4 * PI / 3
        initial_t4 = np.random.uniform(0, 2 * PI)
        
        circle1.move_to(oval_position1(initial_t1))
        circle2.move_to(oval_position1(initial_t2))
        circle3.move_to(oval_position1(initial_t3))
        circle4.move_to(oval_position2(initial_t4))
        
        # Add circles to the scene
        self.add(circle1, circle2, circle3, circle4)
        
        # Create a ValueTracker to control the animation parameter
        t_tracker = ValueTracker(0)
        
        # Add updater functions for each circle
        circle1.add_updater(
            lambda mob: mob.move_to(oval_position1(t_tracker.get_value()))
        )
        
        circle2.add_updater(
            lambda mob: mob.move_to(oval_position1(t_tracker.get_value() + 2 * PI / 3))
        )
        
        circle3.add_updater(
            lambda mob: mob.move_to(oval_position1(t_tracker.get_value() + 4 * PI / 3))
        )
        
        circle4.add_updater(
            lambda mob: mob.move_to(oval_position2(t_tracker.get_value() + 4 * PI / 3))
        )

        # Animate the tracker to make circles orbit continuously
        self.play(
            t_tracker.animate.set_value(4 * PI),  # Two complete rotations
            rate_func=linear,
            run_time=8
        )
        
        # Optional: Add a brief pause at the end
        self.wait(1)


class CirclesAroundOval(Scene):
    def construct(self):
        # Create the oval path (ellipse)
        oval = Ellipse(width=8, height=4, color=WHITE, stroke_opacity=0.3)
        oval2 = Ellipse(width=9, height=5, color=WHITE, stroke_opacity=0.3)
        oval3 = Ellipse(width=10, height=6, color=WHITE, stroke_opacity=0.3)
        self.add(oval, oval2, oval3)
        # self.add(oval2)
        # self.add(oval3)
        
        # Create three circles with different colors
        circle1 = Circle(radius=0.2, color=RED, fill_opacity=0.8)
        circle2 = Circle(radius=0.2, color=BLUE, fill_opacity=0.8)
        circle3 = Circle(radius=0.2, color=GREEN, fill_opacity=0.8)
        circle4 = Circle(radius=0.2, color=YELLOW, fill_opacity=0.8)
        
        # Function to get position on the oval at parameter t
        def oval_position1(t):
            # Parametric equations for ellipse
            # x = a * cos(t), y = b * sin(t) where a=3, b=2
            x = (4.3 * np.cos(t))
            y = (2.3 * np.sin(t))
            return np.array([x, y, 0])
        
        def oval_position2(t):
            x = (4.8 * np.cos(t))
            y = (2.8 * np.sin(t))
            return np.array([x, y, 0])
        
        # Set initial positions with 120-degree spacing (2π/3 radians apart)
        initial_t1 = 0
        initial_t2 = 2 * PI / 3
        initial_t3 = 4 * PI / 3
        initial_t4 = np.random.uniform(0, 2 * PI)
        
        circle1.move_to(oval_position1(initial_t1))
        circle2.move_to(oval_position1(initial_t2))
        circle3.move_to(oval_position1(initial_t3))
        circle4.move_to(oval_position2(initial_t4))
        
        # Add circles to the scene
        self.add(circle1, circle2, circle3, circle4)
        
        # Create a ValueTracker to control the animation parameter
        t_tracker = ValueTracker(0)
        
        # Add updater functions for each circle
        circle1.add_updater(
            lambda mob: mob.move_to(oval_position1(t_tracker.get_value()))
        )
        
        circle2.add_updater(
            lambda mob: mob.move_to(oval_position1(t_tracker.get_value() + 2 * PI / 3))
        )
        
        circle3.add_updater(
            lambda mob: mob.move_to(oval_position1(t_tracker.get_value() + 4 * PI / 3))
        )
        
        circle4.add_updater(
            lambda mob: mob.move_to(oval_position2(t_tracker.get_value() + 4 * PI / 3))
        )

        # Animate the tracker to make circles orbit continuously
        self.play(
            t_tracker.animate.set_value(4 * PI),  # Two complete rotations
            rate_func=linear,
            run_time=8
        )
        
        # Optional: Add a brief pause at the end
        self.wait(1)

# Alternative version with ValueTracker for more control
class CirclesAroundOvalAdvanced(Scene):
    def construct(self):
        # Create the oval path (ellipse)
        oval = Ellipse(width=6, height=4, color=WHITE, stroke_opacity=0.3)
        self.add(oval)
        
        # Create three circles with different colors and add glow effect
        circle1 = Circle(radius=0.25, color=RED, fill_opacity=1.0)
        circle1.set_stroke(RED, width=3)
        
        circle2 = Circle(radius=0.25, color=BLUE, fill_opacity=1.0)
        circle2.set_stroke(BLUE, width=3)
        
        circle3 = Circle(radius=0.25, color=GREEN, fill_opacity=1.0)
        circle3.set_stroke(GREEN, width=3)
        
        # Create a ValueTracker to control the animation
        tracker = ValueTracker(0)
        
        # Function to get position on the oval at parameter t
        def oval_position(t):
            x = 3 * np.cos(t)
            y = 2 * np.sin(t)
            return np.array([x, y, 0])
        
        # Add updater functions for each circle
        circle1.add_updater(
            lambda mob: mob.move_to(oval_position(tracker.get_value()))
        )
        
        circle2.add_updater(
            lambda mob: mob.move_to(oval_position(tracker.get_value() + 2 * PI / 3))
        )
        
        circle3.add_updater(
            lambda mob: mob.move_to(oval_position(tracker.get_value() + 4 * PI / 3))
        )
        
        # Add circles to the scene
        self.add(circle1, circle2, circle3)
        
        # Animate the tracker to make circles orbit
        self.play(
            tracker.animate.set_value(4 * PI),  # Two complete rotations
            rate_func=linear,
            run_time=10
        )
        
        # Optional: Add a brief pause at the end
        self.wait(1)
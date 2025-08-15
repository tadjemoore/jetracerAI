import math
import time

class OdometryEstimator:
    def __init__(self, wheel_radius, wheel_base, ticks_per_rev):
        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base
        self.ticks_per_rev = ticks_per_rev

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left = None
        self.prev_right = None
        self.last_time = time.time()

    def update(self, left_ticks, right_ticks, now):
        delta_time = now - self.last_time

        if delta_time <= 0:
            return self.x, self.y, self.theta, 0.0, 0.0
        
        self.last_time = now

        if self.prev_left is None:
            self.prev_left = left_ticks
            self.prev_right = right_ticks
            return self.x, self.y, self.theta, 0.0, 0.0
        
        # delta ticks
        delta_left = left_ticks - self.prev_left
        delta_right = right_ticks - self.prev_right
        self.prev_left = left_ticks
        self.prev_right = right_ticks

        # distances
        dist_left = 2 * math.pi * self.wheel_radius * (delta_left / self.ticks_per_rev)
        dist_right = 2 * math.pi * self.wheel_radius * (delta_right / self.ticks_per_rev)
        dist_center = (dist_left + dist_right) / 2.0
        dist_theta = (dist_right - dist_left) / self.wheel_base

        # update pose
        self.theta += dist_theta
        # wrap andgle between +- pi
        self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi
        self.x += dist_center * math.cos(self.theta)
        self.y += dist_center * math.sin(self.theta)

        # velocities
        linear_velocity = dist_center / delta_time
        angular_velocity = dist_theta / delta_time

        return self.x, self.y, self.theta, linear_velocity, angular_velocity
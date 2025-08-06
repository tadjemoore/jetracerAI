import math

class AckermannController:
    def __init__(self, wheelbase: float, track_width:float):
        self.wheelbase = wheelbase
        self.track_width = track_width

    def compute_wheel_speeds(self, speed: float, yaw_rate: float):
        # yaw to steering angle
        if abs(speed) < 1e-3:
            steering_angle = 0.0
        else:
            steering_angle = math.atan((yaw_rate *self.wheelbase) / speed) #convert yaw to steering angle for servo

        if abs(steering_angle) < 1e-3:
            return speed, speed, steering_angle
        
        # compute turning radius
        radius = self.wheelbase / math.tan(steering_angle)
        velocity_left = speed * (radius - self.track_width / 2) / radius
        velocity_right = speed * (radius + self.track_width / 2) / radius
        return velocity_left, velocity_right, steering_angle
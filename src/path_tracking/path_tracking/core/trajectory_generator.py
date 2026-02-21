import math
from typing import List, Tuple

class TrajectoryGenerator:
    """
    Time-parameterizes a sequence of spatial coordinates (x, y, yaw).
    Generates a velocity profile (constant or trapezoidal).
    """

    def __init__(self, max_v: float = 0.5, max_w: float = 1.0, max_a: float = 0.5):
        """
        Args:
            max_v (float): Maximum linear velocity (m/s).
            max_w (float): Maximum angular velocity (rad/s).
            max_a (float): Maximum linear acceleration (m/s^2).
        """
        self.max_v = max_v
        self.max_w = max_w
        self.max_a = max_a

    def generate_trajectory(self, path: List[Tuple[float, float, float]], profile: str = 'trapezoidal') -> List[Tuple[float, float, float, float, float, float]]:
        """
        Assigns timestamps and velocities to a geometric path.
        
        Args:
            path: List of (x, y, yaw) coordinates.
            profile: 'constant' or 'trapezoidal'.
            
        Returns:
            List of (x, y, yaw, v, w, t) where:
            - v is linear velocity
            - w is angular velocity
            - t is time in seconds from the start
        """
        if not path:
            return []
            
        if len(path) == 1:
            return [(path[0][0], path[0][1], path[0][2], 0.0, 0.0, 0.0)]
            
        distances = [0.0]
        for i in range(1, len(path)):
            dx = path[i][0] - path[i-1][0]
            dy = path[i][1] - path[i-1][1]
            dist = math.hypot(dx, dy)
            distances.append(distances[-1] + dist)
            
        total_distance = distances[-1]
        
        trajectory = []
        
        # Calculate timestamps and velocities
        for i in range(len(path)):
            x, y, yaw = path[i]
            s = distances[i]
            
            if profile == 'constant':
                v = self.max_v
                t = s / v if v > 0 else 0.0
            elif profile == 'trapezoidal':
                v, t = self._trapezoidal_profile(s, total_distance)
            else:
                raise ValueError(f"Unknown velocity profile: {profile}")
                
            # Angular velocity (w) is the rate of change of yaw over time
            # For simplicity, we assign w based on the required heading change to the next point
            v = max(0.0, min(v, self.max_v))
            
            w = 0.0
            if i < len(path) - 1:
                dyaw = path[i+1][2] - path[i][2]
                # Normalize dyaw to [-pi, pi]
                dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
                ds = distances[i+1] - distances[i]
                if ds > 0:
                    dt = ds / v if v > 1e-3 else 0.1
                    w = dyaw / dt
                    
            w = max(-self.max_w, min(w, self.max_w))
            
            # End points should have zero velocity
            if i == len(path) - 1 and profile == 'trapezoidal':
                v = 0.0
                w = 0.0
                
            trajectory.append((x, y, yaw, float(v), float(w), float(t)))
            
        return trajectory
        
    def _trapezoidal_profile(self, s: float, total_s: float) -> Tuple[float, float]:
        """
        Calculates velocity and time for a given distance s along a path of total length total_s
        using a trapezoidal velocity profile.
        """
        a = self.max_a
        v_max = self.max_v
        
        # Acceleration/Deceleration distance
        d_acc = (v_max**2) / (2 * a)
        
        if 2 * d_acc > total_s:
            # Triangular profile (doesn't reach v_max)
            d_acc = total_s / 2
            v_peak = math.sqrt(2 * a * d_acc)
            
            if s <= d_acc:
                # Accelerating
                v = math.sqrt(2 * a * s)
                t = v / a if a > 0 else 0
            else:
                # Decelerating
                s_dec = total_s - s
                v = math.sqrt(max(0, 2 * a * s_dec))
                t_acc = v_peak / a
                d_dec = s - d_acc
                # t = t_acc + (-v_peak + sqrt(v_peak^2 - 2*(-a)*d_dec)) / (-a)
                # simpler: total time to peak = v_peak/a. from s_dec we can find remaining time
                t_rem = v / a
                total_t = 2 * (v_peak / a)
                t = total_t - t_rem
                
        else:
            # Trapezoidal profile (reaches v_max)
            if s <= d_acc:
                # Accelerating phase
                v = math.sqrt(2 * a * s)
                t = v / a if a > 0 else 0
            elif s > total_s - d_acc:
                # Decelerating phase
                s_dec = total_s - s
                v = math.sqrt(max(0, 2 * a * s_dec))
                
                t_acc = v_max / a
                d_const = total_s - 2 * d_acc
                t_const = d_const / v_max
                
                t_rem = v / a
                total_t = 2 * t_acc + t_const
                t = total_t - t_rem
            else:
                # Constant velocity phase
                v = v_max
                t_acc = v_max / a
                d_const_current = s - d_acc
                t_const = d_const_current / v_max
                t = t_acc + t_const
                
        return float(v), float(t)

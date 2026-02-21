import math
from typing import List, Tuple

class PurePursuitController:
    """
    Pure Pursuit controller for path tracking with Artificial Potential Fields
    (APF) for obstacle avoidance.
    """

    def __init__(self, lookahead_distance: float = 0.5, 
                 wheelbase: float = 0.2, 
                 max_v: float = 0.5, 
                 max_w: float = 1.0,
                 k_rep: float = 0.5,
                 obs_radius: float = 0.3):
        """
        Args:
            lookahead_distance (float): Lookahead distance for tracking.
            wheelbase (float): Distance between the wheels (meters).
            max_v (float): Maximum linear velocity.
            max_w (float): Maximum angular velocity.
            k_rep (float): Repulsive gain for APF obstacle avoidance.
            obs_radius (float): Radius of influence for obstacles.
        """
        self.lookahead = lookahead_distance
        self.wheelbase = wheelbase
        self.max_v = max_v
        self.max_w = max_w
        self.k_rep = k_rep
        self.obs_radius = obs_radius
        self.last_target_idx = 0

    def compute_cmd(self, 
                    current_pose: Tuple[float, float, float], 
                    trajectory: List[Tuple[float, float, float, float, float, float]],
                    obstacles: List[Tuple[float, float]] = None) -> Tuple[float, float]:
        """
        Computes velocity commands to track the trajectory.
        
        Args:
            current_pose: (x, y, yaw) of the robot.
            trajectory: List of (x, y, yaw, v, w, t) target states.
            obstacles: List of (x, y) obstacle positions.
            
        Returns:
            A tuple of (linear_velocity, angular_velocity).
        """
        if not trajectory:
            return 0.0, 0.0
            
        x, y, yaw = current_pose
        
        # 1. Find the path point closest to the robot
        min_dist = float('inf')
        closest_idx = self.last_target_idx
        
        # Search starting from the last index to avoid going backwards
        for i in range(self.last_target_idx, len(trajectory)):
            px, py = trajectory[i][0], trajectory[i][1]
            dist = math.hypot(px - x, py - y)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
                
        # 2. Find the lookahead point
        target_idx = closest_idx
        for i in range(closest_idx, len(trajectory)):
            px, py = trajectory[i][0], trajectory[i][1]
            dist = math.hypot(px - x, py - y)
            if dist >= self.lookahead:
                target_idx = i
                break
                
        # At the end of the path
        if target_idx == len(trajectory) - 1:
            # If we're very close to the final point, stop
            px, py = trajectory[-1][0], trajectory[-1][1]
            if math.hypot(px - x, py - y) < 0.1:
                return 0.0, 0.0
                
        self.last_target_idx = target_idx
        
        # Lookahead point
        tx, ty = trajectory[target_idx][0], trajectory[target_idx][1]
        
        # Target velocity from trajectory profile
        tr_v = trajectory[target_idx][3]
        if tr_v < 0.01:
            tr_v = 0.1 # Minimum forward speed so we don't get stuck entirely 
                       # if not exactly at goal (stop logic handled above)
            
        # 3. Calculate Pure Pursuit steering angle
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha)) # Normalize [-pi, pi]
        
        L = math.hypot(tx - x, ty - y)
        if L < 1e-4:
            w = 0.0
        else:
            w = (2.0 * tr_v * math.sin(alpha)) / L

        v = min(self.max_v, tr_v)
        
        # 4. Integrate Artificial Potential Field (APF) for extra credit
        if obstacles:
            f_rep_x = 0.0
            f_rep_y = 0.0
            
            for ox, oy in obstacles:
                dist = math.hypot(ox - x, oy - y)
                if dist < self.obs_radius and dist > 0.01:
                    # Repulsive force inversely proportional to distance squared
                    rep_magnitude = self.k_rep * (1.0 / dist - 1.0 / self.obs_radius) * (1.0 / (dist**2))
                    angle_to_obs = math.atan2(oy - y, ox - x)
                    f_rep_x += rep_magnitude * math.cos(angle_to_obs)
                    f_rep_y += rep_magnitude * math.sin(angle_to_obs)
            
            # Combine pursuit vector with repulsive vector
            if f_rep_x != 0.0 or f_rep_y != 0.0:
                # Base pursuit vector heading
                v_x = v * math.cos(yaw)
                v_y = v * math.sin(yaw)
                
                # Combine
                f_total_x = v_x - f_rep_x # Subtract since it's repulsive
                f_total_y = v_y - f_rep_y
                
                # Desired new heading
                desired_yaw = math.atan2(f_total_y, f_total_x)
                yaw_err = desired_yaw - yaw
                yaw_err = math.atan2(math.sin(yaw_err), math.cos(yaw_err))
                
                # Simple P controller for mixed APF heading
                w = 2.0 * yaw_err
                
                # Slow down if obstacle is near
                v = v * 0.5
                
        v = max(0.0, min(self.max_v, v))
        w = max(-self.max_w, min(self.max_w, w))
        
        return v, w

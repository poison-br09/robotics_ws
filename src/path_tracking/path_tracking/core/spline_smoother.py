import numpy as np
from scipy.interpolate import splprep, splev
from typing import List, Tuple

class SplineSmoother:
    """
    A utility class to create a smooth, continuous path from a set of discrete 2D waypoints.
    It uses B-Spline interpolation provided by SciPy.
    """

    def __init__(self, smoothing_factor: float = 0.0, resolution: float = 0.05):
        """
        Args:
            smoothing_factor (float): The amount of smoothing (s parameter in splprep). 
                                      0.0 means the spline will pass through all data points.
            resolution (float): The desired spatial resolution (distance between points) in meters.
        """
        self.smoothing_factor = smoothing_factor
        self.resolution = resolution

    def smooth_path(self, waypoints: List[Tuple[float, float]]) -> List[Tuple[float, float, float]]:
        """
        Generates a smooth path from a list of waypoints.
        
        Args:
            waypoints: A list of (x, y) coordinates representing the coarse path.
            
        Returns:
            A list of (x, y, yaw) representing the smoothed trajectory, where yaw is
            the tangent angle at each point.
            Returns an empty list if there are fewer than 2 waypoints.
        """
        if len(waypoints) < 2:
            return []
            
        # If there are exactly 2 points, we can't do a full cubic spline, fallback to linear.
        k = min(3, len(waypoints) - 1)
            
        points = np.array(waypoints)
        x = points[:, 0]
        y = points[:, 1]
        
        try:
            # Fit B-spline
            tck, u = splprep([x, y], s=self.smoothing_factor, k=k)
        except Exception as e:
            # Fallback if spline fitting fails (e.g. duplicate points)
            return self._linear_interpolation(points)

        # Estimate the totally length of the curve to determine the number of samples
        # A simple estimate is the sum of straight-line distances between original waypoints
        chord_lengths = np.sqrt(np.diff(x)**2 + np.diff(y)**2)
        total_length_estimate = np.sum(chord_lengths)
        
        # Determine number of sampling points
        num_points = max(2, int(total_length_estimate / self.resolution))
        
        # Sample the spline evenly
        u_new = np.linspace(0, 1.0, num_points)
        x_smooth, y_smooth = splev(u_new, tck)
        
        # Compute orientations (yaw)
        dx, dy = splev(u_new, tck, der=1)
        yaw_smooth = np.arctan2(dy, dx)
        
        smoothed_path = list(zip(float_list(x_smooth), float_list(y_smooth), float_list(yaw_smooth)))
        return smoothed_path
        
    def _linear_interpolation(self, points: np.ndarray) -> List[Tuple[float, float, float]]:
        """Fallback linear interpolation for 2 points or duplicate point issues."""
        if len(points) == 0:
            return []
            
        path = []
        for i in range(len(points) - 1):
            p1 = points[i]
            p2 = points[i+1]
            dist = np.linalg.norm(p2 - p1)
            if dist < 1e-6:
                continue
                
            num_samples = max(2, int(dist / self.resolution))
            x_vals = np.linspace(p1[0], p2[0], num_samples)
            y_vals = np.linspace(p1[1], p2[1], num_samples)
            yaw = np.arctan2(p2[1] - p1[1], p2[0] - p1[0])
            
            # Avoid duplicating the end point for intermediate segments
            if i < len(points) - 2:
                x_vals = x_vals[:-1]
                y_vals = y_vals[:-1]
                
            for x, y in zip(x_vals, y_vals):
                path.append((float(x), float(y), float(yaw)))
                
        if len(points) == 1:
            # Just a single point, 0 yaw
            path.append((float(points[0][0]), float(points[0][1]), 0.0))
            
        return path

def float_list(arr: np.ndarray) -> List[float]:
    return [float(x) for x in arr]

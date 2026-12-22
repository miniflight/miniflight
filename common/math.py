from array import array
import math


class Vector3D:
    def __init__(self, x=0, y=0, z=0):
        import numpy as np
        self.v = np.array([x, y, z], dtype=float)

    def __add__(self, other):
        return Vector3D(*(self.v + other.v))

    def __sub__(self, other):
        return Vector3D(*(self.v - other.v))

    def __mul__(self, scalar):
        return Vector3D(*(self.v * scalar))

    def __rmul__(self, scalar):
        return self.__mul__(scalar)

    def __truediv__(self, scalar):
        return Vector3D(*(self.v / scalar))

    def __iadd__(self, other):
        self.v += other.v
        return self

    def __isub__(self, other):
        self.v -= other.v
        return self

    def __imul__(self, scalar):
        self.v *= scalar
        return self

    def __itruediv__(self, scalar):
        self.v /= scalar
        return self

    def __neg__(self):
        return Vector3D(*(-self.v))

    def dot(self, other):
        """Return scalar dot‐product between two vectors."""
        return float(self.v.dot(other.v))

    def cross(self, other):
        import numpy as np
        return Vector3D(*np.cross(self.v, other.v))

    def magnitude(self):
        return math.hypot(*self.v)

    def apply_rotation(self, quaternion):
        # Rotates this vector by the given quaternion
        # Rotate vector using rotation matrix for speed
        R = quaternion.as_rotation_matrix()
        self.v = R @ self.v

    def __repr__(self):
        return f"Vector3D({self.v[0]}, {self.v[1]}, {self.v[2]})"


class Quaternion:
    def __init__(self, w=1.0, x=0.0, y=0.0, z=0.0):
        self.q = array("d", (w, x, y, z))

    def __add__(self, other):
        if isinstance(other, Quaternion):
            w1, x1, y1, z1 = self.q
            w2, x2, y2, z2 = other.q
            return Quaternion(w1 + w2, x1 + x2, y1 + y2, z1 + z2)
        else:
            raise TypeError("Addition is only defined for Quaternion objects.")

    def __mul__(self, other):
        if isinstance(other, Quaternion):
            w1, x1, y1, z1 = self.q
            w2, x2, y2, z2 = other.q
            w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
            x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
            y = w1 * y2 + y1 * w2 + z1 * x2 - x1 * z2
            z = w1 * z2 + z1 * w2 + x1 * y2 - y1 * x2
            return Quaternion(w, x, y, z)
        elif isinstance(other, (int, float)):
            w, x, y, z = self.q
            return Quaternion(w * other, x * other, y * other, z * other)
        else:
            raise TypeError("Multiplication is only defined for Quaternion objects and scalars.")

    def __rmul__(self, other):
        return self.__mul__(other)

    def to_euler(self):
        w, x, y, z = self.q

        # Roll (x-axis rotation)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (w * y - z * x)
        pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    def conjugate(self):
        w, x, y, z = self.q
        return Quaternion(w, -x, -y, -z)

    def normalize(self):
        norm = math.hypot(*self.q)
        if not norm or not math.isfinite(norm):
            raise ValueError("a rotation requires a finite, nonzero quaternion")
        for i in range(4):
            self.q[i] /= norm

    def as_rotation_matrix(self):
        import numpy as np
        w, x, y, z = self.q
        return np.array([
            [1 - 2*y*y - 2*z*z, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x*x - 2*y*y]
        ], dtype=float)

    def rotate(self, vector):
        """Rotate a Vector3D by this quaternion and return a new Vector3D."""
        # Rotate vector using rotation matrix for speed
        R = self.as_rotation_matrix()
        rotated_v = R @ vector.v
        return Vector3D(*rotated_v)

    @staticmethod
    def from_axis_angle(axis, angle):
        x, y, z = axis
        norm = math.hypot(x, y, z)
        if not norm or not math.isfinite(norm):
            raise ValueError("a rotation axis must be finite and nonzero")
        scale = math.sin(angle / 2) / norm
        return Quaternion(math.cos(angle / 2), x * scale, y * scale, z * scale)

    @staticmethod
    def from_euler(roll, pitch, yaw):
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)

        w = cy * cp * cr + sy * sp * sr
        x = cy * cp * sr - sy * sp * cr
        y = sy * cp * sr + cy * sp * cr
        z = sy * cp * cr - cy * sp * sr

        return Quaternion(w, x, y, z)

    def __repr__(self):
        return f"Quaternion({self.q[0]}, {self.q[1]}, {self.q[2]}, {self.q[3]})"

    def to_rotation_vector(self):
        """Return rotation vector (axis-angle) representation avoiding singularities."""
        w, x, y, z = self.q
        # clamp scalar part for numerical safety
        w = max(min(w, 1.0), -1.0)
        # ensure shortest rotation (angle <= pi)
        if w < 0.0:
            w = -w
            x = -x; y = -y; z = -z
        v_norm = math.hypot(x, y, z)
        if v_norm < 1e-6:
            return Vector3D(0.0, 0.0, 0.0)
        scale = 2 * math.acos(w) / v_norm
        return Vector3D(x * scale, y * scale, z * scale)

def wrap_angle(x: float) -> float:
    """Normalize angle x to the range [-pi, pi)."""
    return (x + math.pi) % (2 * math.pi) - math.pi

GRAVITY = 9.8

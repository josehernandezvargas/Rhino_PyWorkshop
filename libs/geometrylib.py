import bisect
import math
import Rhino
import rhinoscriptsyntax as rs
import iolib as io


def lerp(a, b, t):
    """
    Creates a linear interpolation between two values
    Returns the value for a parameter t in the range a - b"""
    return((1 - t) * a + b * t)

def lerp_bias(a, b, t, factor=1.0, min_factor=0.1, max_factor=2.0):
    """
    Interpolates between a and b with a bias factor.
    factor = 1.0 gives linear interpolation.
    factor > 1.0 bends upward (toward b).
    factor < 1.0 bends downward (toward a).
    """
    f = min(max(factor, min_factor), max_factor)
    t = min(1.0, max(0.0, t))
    t_biased = t ** (1.0 / f)
    return lerp(a, b, t_biased)


def invlerp(a, b, v):
    """
    Returns the parameter t for a given value v in the range a - b"""
    return((v - a) / (b - a))


def remap(imin, imax, omin, omax, v):
    """ remaps a parameter v from input domain imin to imax 
    to output domain omin to omax
    """
    t = invlerp(imin, imax, v)
    return(lerp(omin, omax, t))

def lerppts( a , b , t):
    """
    Creates a linear interpolation between two points
    Returns the value for a parameter t in the range a - b"""
    ax, ay, az = a[0], a[1], a[2]
    bx, by, bz = b[0], b[1], b[2]
    x = ( 1 - t ) * ax + bx * t
    y = ( 1 - t ) * ay + by * t
    z = ( 1 - t ) * az + bz * t
    return (rs.AddPoint(x,y,z))

def minmaxcaplist(lo, hi, t):
    """Clamps a list between two limits"""
    results = []
    for item in t:
        newitem = min(hi, max(lo, item))
        results.append(newitem)
    return(results)


def minmaxcap(lo, hi, t):
    """Clamps a value between two limits"""
    newitem = min(hi, max(lo, t))
    return(newitem)


def value_at(positions, values, x):
    """Value at x from values sampled at increasing positions.

    Linear between the two neighbouring samples and held at the ends. A value
    may be a number or a tuple of numbers (e.g. an (A, R, G, B) colour), which
    is blended per element; tuples come back as tuples of floats.
    positions and values must have the same length (at least 1).
    """
    if len(positions) != len(values) or not values:
        raise io.ValidationError("value_at needs as many positions as values (at least 1).")
    if len(values) == 1 or x <= positions[0]:
        return values[0]
    if x >= positions[-1]:
        return values[-1]
    i = bisect.bisect_right(positions, x) - 1
    span = positions[i + 1] - positions[i]
    if span <= 0:
        return values[i + 1]
    t = (x - positions[i]) / span
    a, b = values[i], values[i + 1]
    if isinstance(a, (tuple, list)):
        return tuple(lerp(ca, cb, t) for ca, cb in zip(a, b))
    return lerp(a, b, t)


def bbox_bounds(geometry):
    """
    Computes the axis-aligned bounding box extent of the input geometry.

    Returns
        (minx, miny, minz, maxx, maxy, maxz), or None if the bounding box
        could not be computed.
    """
    bbox = rs.BoundingBox(geometry)
    if not bbox:
        return None
    return (bbox[0][0], bbox[0][1], bbox[0][2], bbox[6][0], bbox[6][1], bbox[6][2])


def flattenlist(list):
    """flattens a nested list into a simple list"""
    flatlist = []
    for i in list:
        for j in i:
            point = rs.CreatePoint(j)
            flatlist.append(point)
    return(flatlist)

def normalize_pattern(pattern):
    if not pattern:
        return [False]
    normalized = []
    for p in pattern:
        if p in [0, False, '0', 'A', 'a']:
            normalized.append(False)
        elif p in [1, True, '1', 'B', 'b']:
            normalized.append(True)
        else:
            raise ValueError(f"Invalid pattern value: {p}")
    return normalized


def shortestangle(a1, a2):
    """ 
    Returns the lowest angle between two points
    the result is negative for angles > 180
    Arguments
        a1: first angle
        a2: second angle
    Returns
        angle in degrees
    """
    angle = ((a2 % 360) - (a1 % 360) + 360) % 360
    if angle > 180:
        angle = 360 - angle
        return -angle
    return (angle)


def absoluteangle(pt1, pt2):
    """
    calculates the absolute angle for two points to the X axis
    Arguments
        pt1: first point
        pt2: second point
    Returns
        the absolute angle in degrees
    """
    dx = pt1[0] - pt2[0]
    dy = pt1[1] - pt2[1]
    a = math.atan2(dy, dx) * (180.0 / math.pi)
    a = -a + 90
    a = a % 360
    if a == 360:
        a = 0
    angle = a
    # angle = rs.Angle(pt,prevpt)
    if angle:
        return angle
    else:
        return 0

def timestamp(format=0):
    """
    Returns a timestamp without having to import time in the header
    """
    import time 
    timestamp = time.strftime("%Y%m%d")  # adds a timestamp with the date
    hourstamp = " at " + time.strftime("%X")  # a timestamp with the hour
    if format:
        if format == 1:
            return "_" + time.strftime("%Y%m%d")
        elif format == 2:
            return timestamp + hourstamp
        elif format == 3:
            return time.strftime("%X")
    else:
        return timestamp

def plane_to_abc(origin, x_vector, y_vector):
    # Calculate the Z vector as the cross product of X and Y vectors
    z_vector = (x_vector[1] * y_vector[2] - x_vector[2] * y_vector[1],
                x_vector[2] * y_vector[0] - x_vector[0] * y_vector[2],
                x_vector[0] * y_vector[1] - x_vector[1] * y_vector[0])

    # Normalize the Z vector
    z_length = math.sqrt(z_vector[0] ** 2 + z_vector[1] ** 2 + z_vector[2] ** 2)
    z_vector = (z_vector[0] / z_length, z_vector[1] / z_length, z_vector[2] / z_length)

    # Calculate the rotation matrix
    rotation_matrix = [[x_vector[0], y_vector[0], z_vector[0]],
                       [x_vector[1], y_vector[1], z_vector[1]],
                       [x_vector[2], y_vector[2], z_vector[2]]]

    # Extract the Euler angles
    roll = math.atan2(rotation_matrix[2][1], rotation_matrix[2][2])
    pitch = math.atan2(-rotation_matrix[2][0], math.sqrt(rotation_matrix[2][1] ** 2 + rotation_matrix[2][2] ** 2))
    yaw = math.atan2(rotation_matrix[1][0], rotation_matrix[0][0])

    # Convert angles to degrees
    roll = math.degrees(roll)
    pitch = math.degrees(pitch)
    yaw = math.degrees(yaw)

    # Adjust angle ranges
    roll = roll % 360
    pitch = pitch % 360
    yaw = yaw % 360

    if roll > 185:
        roll -= 360
    if pitch > 135:
        pitch -= 360
    if yaw > 350:
        yaw -= 360

    return yaw, pitch, roll



def validate_input(name, value, expected_type, component, allow_none=False, coercer=None):
    """Validate a Grasshopper component input's type, with optional coercion.

    Thin wrapper around iolib.validate_type, kept for backward compatibility
    with existing gl.validate_input(...) call sites.
    """
    return io.validate_type(
        name, value, expected_type, component=component, allow_none=allow_none, coercer=coercer
    )

import numpy as np
from numpy import linalg as LA
from numpy.linalg import matrix_rank


def line(t, p, d):
    return p + t * d


def plane(a, b, p, e1, e2):
    return p + a * e1 + b * e2


def calculate_center_radius(a, b, c):
    ba = b - a
    ca = c - a
    d11 = np.dot(ba, ba)
    d12 = np.dot(ba, ca)
    d22 = np.dot(ca, ca)
    det = d11 * d22 - d12 * d12
    beta = (d11 * (d22 - d12)) / (2 * det)
    alpha = 0.5 * (1 - ((d12 * (d22 - d12)) / (det)))
    center = a + ba * alpha + ca * beta
    radius = LA.vector_norm(a - center)
    return center, radius


def normalize(v):
    return v / LA.vector_norm(v)


def calculate_plane_basis(a, b, c, center):
    v_e1 = a - center
    v_e1 = normalize(v_e1)
    v_e2 = b - center
    v_e2 = v_e2 - v_e1 * np.dot(v_e2, v_e1)
    if LA.vector_norm(v_e2) < 1e-12:
        v_e2 = c - center
        v_e2 = v_e2 - v_e1 * np.dot(v_e2, v_e1)

    v_e2 = normalize(v_e2)
    return v_e1, v_e2


def calculate_plane_basis(a, b):
    v_e1 = normalize(a)
    v_e2 = b - v_e1 * np.dot(b, v_e1)
    if LA.vector_norm(v_e2) < 1e-12:
        raise

    v_e2 = normalize(v_e2)
    return v_e1, v_e2


def circle(t, c, r, e1, e2):
    return c + r * np.sin(t) * e1 + r * np.sin(t) * e2


p = np.array([0, 1, 1, 2])
e1_1 = np.array([1, 0, 0, 0])
e2_1 = np.array([0, 0, 0, 1])
d = normalize(plane(1, 0, p, e1_1, e2_1) - p)

center_1 = line(1, p, d)
center_2 = line(1.5, p, d)
print("Circle 1")
print(f"center: {center_1} radius: {1}")
print(f"e1: {e1_1} e2: {e2_1}")
# print(f"p1: {i1} p2: {i2} p3: {c_1}")

print("Circle 2")
print(f"center: {center_2} radius: {0.5}")
# print(f"e1: {e1_2} e2: {e2_2}")
# print(f"p1: {i1} p2: {i2} p3: {c_2}")
print(f"Intersection: {line(2, p, d)}")


# M = np.matrix_transpose(np.array([[0, 1, 1, 2, 0], [1, 0, 0, 2, 1], [0, 0, 1, 2, 3]]))
# matrix_rank(M)

# a = plane(1, 1, np.array([0, 1, 2, 1, 3]), np.array([1, 0, 0, 2, 1]), np.array([0, 0, 1, 2, 3]))
# b = plane(-1, 1, np.array([0, 1, 2, 1, 3]), np.array([1, 0, 0, 2, 1]), np.array([0, 0, 1, 2, 3]))
# c = plane(0, 2, np.array([0, 1, 2, 1, 3]), np.array([1, 0, 0, 2, 1]), np.array([0, 0, 1, 2, 3]))
# print("Plane")
# print(f"point={c}")
# print(f"e1={a - c}")
# print(f"e2={b - c}")
# print()
# print("Line")
# print(f"start={line(1,np.array([0, 1, 2, 1, 3]), np.array([0, 1, 1, 2, 0]))}")
# print(f"end={line(3,np.array([0, 1, 2, 1, 3]), np.array([0, 1, 1, 2, 0]))}")
# print()
# print(f"Intersection p={np.array([0, 1, 2, 1, 3])}")

"""Transformaciones rígidas de nubes de puntos con NumPy (sin ROS)."""

import numpy as np


def transform_points(points: np.ndarray, transform: np.ndarray) -> np.ndarray:
    """
    Transforma un conjunto de puntos 3D usando una matriz de transformación 4x4.

    Parameters
    ----------
    points : np.ndarray
        Matriz N×3 de puntos 3D.
    transform : np.ndarray
        Matriz de transformación homogénea 4x4.

    Returns
    -------
    np.ndarray
        Matriz N×3 de puntos transformados.

    """
    # Convertir los puntos a coordenadas homogéneas (N×4)
    ones = np.ones((points.shape[0], 1))
    points_homogeneous = np.hstack([points, ones])

    # Aplicar la transformación
    transformed_points_homogeneous = points_homogeneous @ transform.T

    # Convertir de nuevo a coordenadas 3D (N×3)
    transformed_points = transformed_points_homogeneous[:, :3]

    return transformed_points


# ------------- Rotaciones elementales (3×3) ------------- #
# El eje sobre el que se gira se queda fijo: su fila y su columna son 1, 0, 0.

def rot_x(angle: float) -> np.ndarray:
    """Rotación de `angle` rad alrededor del eje X (roll)."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0],
                     [0.0, c, -s],
                     [0.0, s, c]])


def rot_y(angle: float) -> np.ndarray:
    """Rotación de `angle` rad alrededor del eje Y (pitch)."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0, c]])


def rot_z(angle: float) -> np.ndarray:
    """Rotación de `angle` rad alrededor del eje Z (yaw)."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0],
                     [s, c, 0.0],
                     [0.0, 0.0, 1.0]])


# ------------- Matriz homogénea 4×4 ------------- #

def make_transform(roll: float, pitch: float, yaw: float,
                   translation: np.ndarray) -> np.ndarray:
    """
    Construye la matriz 4×4 [R t; 0 0 0 1] a partir de ángulos rpy y una traslación.

    Mismo convenio que static_transform_publisher y el URDF: R = Rz · Ry · Rx
    (ejes fijos). Las columnas de R son los ejes del frame hijo vistos desde el padre.
    """
    rotation = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
    transform = np.eye(4)
    transform[:3, :3] = rotation     # arriba a la izquierda: rotación
    transform[:3, 3] = translation   # última columna: traslación
    return transform

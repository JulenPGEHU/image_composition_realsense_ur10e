"""
Genera una nube sintética: un plano delante de la cámara, guardado en .pcd.

Sirve para probar cloud_acquisition sin cámara. Los puntos están en camera_link
(X hacia delante): el plano es perpendicular a X, a `distance` m de la cámara.

Uso:
    python3 make_plane_pcd.py                       # → ../data/plane.pcd
    python3 make_plane_pcd.py --distance 0.45 --size 0.3 --noise 0.001
"""

import argparse
from pathlib import Path

import numpy as np
import open3d as o3d


def make_plane(distance: float, size: float, step: float, noise: float) -> np.ndarray:
    """Devuelve una matriz N×3 con los puntos de un plano x = distance en camera_link."""
    # rejilla regular en Y y Z, centrada en el eje óptico
    coords = np.arange(-size / 2, size / 2 + step / 2, step)
    y, z = np.meshgrid(coords, coords)
    x = np.full_like(y, distance)
    points = np.column_stack([x.ravel(), y.ravel(), z.ravel()])
    # ruido gaussiano en las tres coordenadas, como el de un sensor real
    rng = np.random.default_rng(seed=0)
    points += rng.normal(0.0, noise, points.shape)
    return points


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--distance', type=float, default=0.45, help='distancia en X (m)')
    parser.add_argument('--size', type=float, default=0.30, help='lado del plano (m)')
    parser.add_argument('--step', type=float, default=0.005, help='separación entre puntos (m)')
    parser.add_argument('--noise', type=float, default=0.001, help='desviación del ruido (m)')
    default_out = Path(__file__).resolve().parent.parent / 'data' / 'plane.pcd'
    parser.add_argument('--out', type=Path, default=default_out, help='archivo de salida')
    args = parser.parse_args()

    points = make_plane(args.distance, args.size, args.step, args.noise)
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    o3d.io.write_point_cloud(str(args.out), cloud)
    print(f'{len(points)} puntos guardados en {args.out}')


if __name__ == '__main__':
    main()

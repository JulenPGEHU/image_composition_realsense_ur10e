"""
Nodo de fusión de nubes.

Acumula las nubes de /cloud/filtered (ya en base_link) de la secuencia actual.
/fusion/reset empieza una secuencia nueva y /fusion/compose las junta en una
sola nube y la publica en /cloud/fused con el stamp de la última captura.
"""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger


class CloudFusionNode(Node):
    """Fusión: junta en una sola nube las capturas de la secuencia actual."""

    def __init__(self) -> None:
        super().__init__('cloud_fusion')

        # ------------------ Estado ------------------ #
        self.clouds = []  # nubes (PointCloud2) de la secuencia actual, en orden de llegada

        # ------------------ Comunicaciones ------------------ #
        # Suscripción a /cloud/filtered y publisher de /cloud/fused (reliable, profundidad 10)
        self.filtered_cloud_sub = self.create_subscription(
            PointCloud2, '/cloud/filtered', self.cloud_callback, 10
        )
        self.fused_cloud_pub = self.create_publisher(
            PointCloud2, '/cloud/fused', 10
        )

        # Servicios /fusion/reset y /fusion/compose
        self.reset_srv = self.create_service(
            Trigger, '/fusion/reset', self.reset_callback
        )
        self.compose_srv = self.create_service(
            Trigger, '/fusion/compose', self.compose_callback
        )

    def cloud_callback(self, msg: PointCloud2) -> None:
        """Añade la nube a la secuencia actual si está en base_link."""
        frame_id = msg.header.frame_id
        if frame_id != 'base_link':
            self.get_logger().warn(
                f'Nube recibida en {frame_id} (se esperaba base_link); se ignora'
            )
            return
        self.clouds.append(msg)

    def compose_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Junta las nubes de la secuencia en una, la publica en /cloud/fused y la vacía."""
        if not self.clouds:
            response.success = False
            response.message = 'No hay ninguna nube de la secuencia actual'
            self.get_logger().warn(response.message)
            return response

        # 1. Cada mensaje → array N×3 (igual que en cloud_acquisition)
        arrays = []
        for cloud in self.clouds:
            points = point_cloud2.read_points_numpy(
                cloud, field_names=['x', 'y', 'z'], skip_nans=True
            )
            arrays.append(points)

        # 2. Todas están en base_link: juntar es apilar las filas
        fused_points = np.vstack(arrays)

        # 3. Header nuevo con el stamp de la última captura (el que sigue el orquestador)
        stamp = self.clouds[-1].header.stamp
        fused_cloud = point_cloud2.create_cloud_xyz32(
            Header(stamp=stamp, frame_id='base_link'), fused_points
        )
        self.fused_cloud_pub.publish(fused_cloud)

        response.success = True
        response.message = (
            f'Nube fusionada publicada en /cloud/fused: {len(self.clouds)} nubes, '
            f'{fused_points.shape[0]} puntos'
        )
        self.get_logger().info(response.message)

        # 4. Secuencia terminada: la siguiente empieza vacía
        self.clouds = []
        return response

    def reset_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Descarta las nubes acumuladas y empieza una secuencia nueva."""
        discarded = len(self.clouds)
        self.clouds = []
        response.success = True
        response.message = f'Secuencia reiniciada ({discarded} nubes descartadas)'
        self.get_logger().info(response.message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CloudFusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

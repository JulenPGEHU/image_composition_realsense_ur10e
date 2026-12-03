"""
Nodo de adquisición de nubes.

Se suscribe a /camera/points y ofrece el servicio /acquisition/capture. En cada
llamada toma la última nube recibida, consulta con TF la pose de la cámara en el
instante de esa nube (base_link ← frame de la nube, con su stamp), transforma los
puntos a base_link y los publica en /cloud/raw conservando el stamp original.
"""

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scan_interfaces.srv import Capture
from scan_perception.algorithms.transforms import transform_points
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
import tf2_ros
from tf2_ros import TransformException
import tf_transformations


class CloudAcquisitionNode(Node):
    """Adquisición: en cada captura deja la última nube de la cámara en base_link."""

    def __init__(self) -> None:
        super().__init__('cloud_acquisition')

        # ------------------ Parámetros ------------------ #
        self.max_cloud_age: float = self.declare_parameter(
            'max_cloud_age', 2.0,  # segundos
            ParameterDescriptor(
                description='Edad máxima (s) de la nube al capturar; si es más vieja, se rechaza'
            )
        ).value
        self.tf_timeout: float = self.declare_parameter(
            'tf_timeout', 0.5,  # segundos
            ParameterDescriptor(
                description='Tiempo máximo (s) que se espera a que llegue la TF del instante '
                            'de la nube'
            )
        ).value

        # ------------------ TF ------------------ #
        # Buffer: la "memoria" de TF (últimos 10 s); el listener lo rellena desde /tf y /tf_static
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ------------------ Estado ------------------ #
        self.last_cloud = None       # última nube recibida de la cámara
        self.last_transform = None   # TF base_link ← cámara de la última captura correcta

        # ------------------ Comunicaciones ------------------ #
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/camera/points', self.cloud_callback, qos_profile_sensor_data
        )
        # Reliable (profundidad 10): solo se publica una nube por captura y no debe perderse
        self.cloud_raw_pub = self.create_publisher(PointCloud2, '/cloud/raw', 10)
        self.capture_srv = self.create_service(
            Capture, '/acquisition/capture', self.capture_callback
        )

    def cloud_callback(self, msg: PointCloud2) -> None:
        """Guarda la última nube recibida (la conversión se hace solo al capturar)."""
        self.last_cloud = msg

    def capture_callback(
        self, request: Capture.Request, response: Capture.Response
    ) -> Capture.Response:
        """Transforma la última nube a base_link, la publica en /cloud/raw y responde."""
        # Se trabaja con una referencia local: toda la captura usa la misma nube
        cloud = self.last_cloud

        # 1. Comprobar que hay una nube reciente
        if cloud is None:
            return self.fail(response, 'No se ha recibido ninguna nube de puntos todavía.')
        stamp = cloud.header.stamp
        cloud_age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
        if cloud_age > self.max_cloud_age:
            return self.fail(response, f'La nube es demasiado antigua (hace {cloud_age:.3f} s).')

        # 2. Pose de la cámara en el instante de la nube (nunca Time(0)).
        #    El timeout espera a que llegue esa TF (necesita MultiThreadedExecutor).
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame='base_link',
                source_frame=cloud.header.frame_id,
                time=Time.from_msg(stamp),
                timeout=Duration(seconds=self.tf_timeout)
            )
        except TransformException as ex:
            return self.fail(response, f'No se pudo obtener la transformación: {ex}')

        # 3. Nube → NumPy N×3 (solo posiciones; sin los NaN de los píxeles sin profundidad)
        points_camera = point_cloud2.read_points_numpy(
            cloud, field_names=['x', 'y', 'z'], skip_nans=True
        )
        if points_camera.shape[0] == 0:
            return self.fail(response, 'La nube no tiene puntos válidos.')

        # 4. TransformStamped → matriz 4×4: rotación desde el cuaternión (x, y, z, w)
        #    y traslación en las tres primeras filas de la última columna
        q = transform.transform.rotation
        t = transform.transform.translation
        matrix = tf_transformations.quaternion_matrix([q.x, q.y, q.z, q.w])
        matrix[:3, 3] = [t.x, t.y, t.z]

        # 5. Puntos a base_link (transform_points devuelve float64;
        #    create_cloud_xyz32 los guarda como float32)
        points_base = transform_points(points_camera, matrix)

        # 6. Publicar con un Header nuevo: stamp original y frame base_link.
        #    No se reutiliza cloud.header: sería el mismo objeto y se modificaría también.
        cloud_raw = point_cloud2.create_cloud_xyz32(
            Header(stamp=stamp, frame_id='base_link'), points_base
        )
        self.cloud_raw_pub.publish(cloud_raw)
        self.last_transform = transform

        self.get_logger().info(
            f'Captura: {points_base.shape[0]} puntos ({cloud.header.frame_id} → base_link), '
            f'cámara en ({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) m, '
            f'stamp {stamp.sec}.{stamp.nanosec:09d}'
        )
        response.success = True
        response.message = f'Nube publicada en /cloud/raw con {points_base.shape[0]} puntos.'
        response.stamp = stamp
        return response

    def fail(self, response: Capture.Response, message: str) -> Capture.Response:
        """Rellena la respuesta de una captura fallida y deja un aviso en el log."""
        self.get_logger().warning(message)
        response.success = False
        response.message = message
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CloudAcquisitionNode()
    # Varios hilos: mientras capture_callback espera la TF (timeout), las suscripciones
    # del TransformListener (en su propio ReentrantCallbackGroup) siguen llenando el buffer
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

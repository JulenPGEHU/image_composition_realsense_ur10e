"""
Nodo orquestador del escaneo.

Recorre las poses de escaneo (articulares, cargadas desde parámetros) con MoveIt,
captura una nube en cada una y, al terminar, pide a cloud_fusion que las junte.
Todo avanza en tick(), una máquina de estados que se ejecuta con un timer:

    IDLE       Espera a MoveIt. Antes de la primera pose reinicia la fusión.
               Envía la pose actual → MOVING.
    MOVING     Espera el resultado de MoveIt. Si va bien → SETTLING.
    SETTLING   Espera settle_time con el robot quieto y pide la captura → CAPTURING.
    CAPTURING  Espera la respuesta de /acquisition/capture. Si quedan poses → VALIDATING
               (o IDLE si confirm_each_pose es False); si era la última, pide
               /fusion/compose → COMPOSE.
    VALIDATING Espera a que el operador llame a /orchestrator/continue → IDLE.
               Con confirm_each_pose también se empieza aquí (antes de la primera pose).
    COMPOSE    Espera la respuesta de /fusion/compose → DONE.
    DONE       Escaneo y fusión terminados (estado final).
    FAILED     Algo ha fallado (estado final).

Los callbacks solo guardan resultados; las decisiones se toman siempre en tick().
Pendiente: el resto de estados (PROCESSING, EVALUATING...).
"""

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scan_interfaces.srv import Capture
from scan_orchestrator.scan_poses import joint_goal_to_constraints
from std_srvs.srv import Trigger


class OrchestratorNode(Node):
    """Orquestador: recorre las poses de escaneo, captura en cada una y fusiona."""

    def __init__(self) -> None:
        super().__init__('scan_orchestrator')

        # ------------------ Estado ------------------ #
        self.state: str = 'IDLE'   # estado actual de la máquina de estados
        self.pose_index: int = 0   # índice de la pose de escaneo actual
        self.settle_start_time: float = 0.0  # instante (s) en que el robot llegó a la pose
        # Últimos resultados que dejan los callbacks; tick() los consume y los vuelve a None
        self.move_result: int | None = None                  # error_code de MoveIt
        self.capture_result: Capture.Response | None = None  # respuesta de la captura
        self.compose_result: Trigger.Response | None = None  # respuesta de la fusión
        self.continue_requested: bool = False  # el operador ha llamado a /orchestrator/continue

        # ------------------ Parámetros ------------------ #
        # Movimiento con MoveIt: fracción (0..1] de la velocidad y aceleración máximas
        # de cada articulación, y tolerancia con la que se considera alcanzada la pose.
        self.velocity_scaling: float = self.declare_parameter(
            'velocity_scaling', 0.2,
            ParameterDescriptor(description='Fracción (0..1] de la velocidad máxima')).value
        self.acceleration_scaling: float = self.declare_parameter(
            'acceleration_scaling', 0.2,
            ParameterDescriptor(description='Fracción (0..1] de la aceleración máxima')).value
        self.joint_tolerance: float = self.declare_parameter(
            'joint_tolerance', 0.01,
            ParameterDescriptor(description='Tolerancia por articulación en la pose (rad)')).value
        # Espera en cada pose antes de capturar
        self.settle_time: float = self.declare_parameter(
            'settle_time', 0.5,
            ParameterDescriptor(description='Espera (s) en cada pose antes de capturar')).value
        # Modo paso a paso: antes de cada movimiento se espera la confirmación del operador
        self.confirm_each_pose: bool = self.declare_parameter(
            'confirm_each_pose', False,
            ParameterDescriptor(
                description='Esperar a /orchestrator/continue antes de cada movimiento')).value
        if self.confirm_each_pose:
            self.state = 'VALIDATING'  # también se confirma antes de la primera pose

        # Nombres de las poses, en el orden en que se visitarán
        pose_names: list[str] = self.declare_parameter(
            'scan_pose_names', ['pose_1', 'pose_2', 'pose_3', 'pose_4', 'pose_5', 'pose_6'],
            ParameterDescriptor(description='Nombres de las poses de escaneo, en orden')).value

        # Un parámetro por pose (6 ángulos articulares en rad), porque los
        # parámetros de ROS 2 no admiten listas de listas.
        self.scan_poses: list[list[float]] = []
        for name in pose_names:
            self.declare_parameter(
                name, [0.0] * 6,
                ParameterDescriptor(description=f'Pose de escaneo {name} (6 articulaciones, rad)'))
            self.scan_poses.append(self.get_parameter(name).value)

        # Comprobación al arrancar de que el YAML se ha leído bien
        # (zip empareja cada nombre con su lista de 6 ángulos)
        self.get_logger().info(f'Cargadas {len(self.scan_poses)} poses de escaneo')
        for name, pose in zip(pose_names, self.scan_poses):
            self.get_logger().info(f'  {name}: {pose}')

        # ------------------ Comunicaciones ------------------ #
        # Aquí no se espera a ningún servidor: tick() comprueba que estén listos
        # (server_is_ready / service_is_ready) justo antes de usarlos.
        self.moveit_client = ActionClient(self, MoveGroup, '/move_action')
        self.capture_client = self.create_client(Capture, '/acquisition/capture')
        self.reset_client = self.create_client(Trigger, '/fusion/reset')
        self.compose_client = self.create_client(Trigger, '/fusion/compose')
        self.continue_srv = self.create_service(
            Trigger, '/orchestrator/continue', self.continue_callback)

        # Timer de la máquina de estados (50 ms = 20 Hz)
        self.create_timer(0.05, self.tick)

    # ================== Movimiento (MoveIt) ================== #

    def send_scan_pose(self, pose: list[float]) -> None:
        """Envía un goal de MoveIt para mover el robot a la pose de escaneo indicada."""
        goal = MoveGroup.Goal()
        goal.request.group_name = 'ur_manipulator'
        goal.request.goal_constraints.append(
            joint_goal_to_constraints(pose, tolerance=self.joint_tolerance))
        goal.request.max_velocity_scaling_factor = self.velocity_scaling
        goal.request.max_acceleration_scaling_factor = self.acceleration_scaling
        goal.planning_options.plan_only = False  # planificar y ejecutar

        goal_future = self.moveit_client.send_goal_async(goal)
        goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future) -> None:
        """Comprueba si MoveIt aceptó el goal y, si es así, pide el resultado."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rechazado por el servidor de acción')
            self.move_result = MoveItErrorCodes.FAILURE
            return
        self.get_logger().info('Goal aceptado, esperando resultado...')
        # El resultado llegará cuando el robot termine de moverse
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future) -> None:
        """Guarda el error_code de MoveIt (SUCCESS = 1, no 0)."""
        # future.result() envuelve .status y .result; el error_code está en .result
        self.move_result = future.result().result.error_code.val

    # ================== Captura (/acquisition/capture) ================== #

    def send_capture(self) -> None:
        """Pide una captura a cloud_acquisition."""
        # tick() ya ha comprobado service_is_ready() antes de llamar aquí
        future = self.capture_client.call_async(Capture.Request())
        future.add_done_callback(self.capture_response_callback)

    def capture_response_callback(self, future) -> None:
        """Guarda siempre una Capture.Response (tick() decide qué hacer con ella)."""
        response = Capture.Response()  # si hay excepción se guarda esta: success = False
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f'Captura realizada con éxito: {response.message}')
            else:
                self.get_logger().warn(f'Captura fallida: {response.message}')
        except Exception as e:
            self.get_logger().error(f'Error al llamar al servicio de captura: {e}')
        self.capture_result = response

    # ================== Fusión (/fusion/reset y /fusion/compose) ================== #

    def send_reset(self) -> None:
        """Vacía la secuencia de cloud_fusion sin esperar la respuesta (opción A)."""
        # tick() ya ha comprobado service_is_ready() antes de llamar aquí
        future = self.reset_client.call_async(Trigger.Request())
        future.add_done_callback(self.reset_response_callback)

    def reset_response_callback(self, future) -> None:
        """Solo avisa si el reset ha fallado: tick() no espera esta respuesta."""
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warn(f'Reset de la fusión fallido: {response.message}')
        except Exception as e:
            self.get_logger().error(f'Error al llamar al servicio de reset: {e}')

    def send_compose(self) -> None:
        """Pide a cloud_fusion que junte las nubes de la secuencia."""
        # tick() ya ha comprobado service_is_ready() antes de llamar aquí
        future = self.compose_client.call_async(Trigger.Request())
        future.add_done_callback(self.compose_response_callback)

    def compose_response_callback(self, future) -> None:
        """Guarda siempre una Trigger.Response (tick() decide qué hacer con ella)."""
        response = Trigger.Response()  # si hay excepción se guarda esta: success = False
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().error(f'Error al llamar al servicio de compose: {e}')
        self.compose_result = response

    # ================== Confirmación del operador (/orchestrator/continue) ================== #

    def continue_callback(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Guarda la confirmación del operador, solo si tick() la está esperando."""
        # Fuera de VALIDATING se rechaza: así una llamada de más no deja una
        # confirmación "guardada" que haría saltarse la siguiente espera
        if self.state != 'VALIDATING':
            response.success = False
            response.message = f'No se está esperando confirmación (estado {self.state})'
            return response
        self.continue_requested = True
        response.success = True
        response.message = f'Siguiente pose: {self.pose_index + 1}/{len(self.scan_poses)}'
        return response

    # ================== Máquina de estados ================== #

    def tick(self) -> None:
        """
        Ejecuta un paso de la máquina de estados.

        Se llama desde el timer; nunca bloquea. Cada estado mira si ha llegado lo
        que espera y, si no, sale y lo vuelve a mirar en el siguiente tick.
        """
        if self.state == 'IDLE':
            if not self.moveit_client.server_is_ready():
                self.get_logger().warn(
                    'Servidor /move_action no disponible, esperando...', throttle_duration_sec=2.0)
                return

            # Antes de la primera pose se vacía la secuencia de cloud_fusion.
            # Solo ocurre una vez por secuencia: en este mismo tick se pasa a MOVING.
            if self.pose_index == 0:
                if not self.reset_client.service_is_ready():
                    self.get_logger().warn(
                        'Servicio /fusion/reset no disponible, esperando...',
                        throttle_duration_sec=2.0)
                    return
                self.send_reset()
                self.get_logger().info('Secuencia de fusión reiniciada')

            self.get_logger().info(
                f'Enviando pose de escaneo {self.pose_index + 1}/{len(self.scan_poses)}')
            self.send_scan_pose(self.scan_poses[self.pose_index])
            self.state = 'MOVING'

        elif self.state == 'MOVING':
            if self.move_result is None:
                return  # el robot aún se está moviendo
            # Se consume el resultado (copiar y volver a None), haya éxito o fallo,
            # para que el siguiente movimiento no lea uno antiguo
            result = self.move_result
            self.move_result = None

            if result != MoveItErrorCodes.SUCCESS:
                self.get_logger().warn(f'Movimiento fallido con error {result}')
                self.state = 'FAILED'
                return
            self.get_logger().info('Movimiento completado con éxito')

            # Se guarda el instante de llegada para medir la espera en SETTLING
            self.settle_start_time = self.get_clock().now().nanoseconds / 1e9
            self.state = 'SETTLING'

        elif self.state == 'SETTLING':
            # Se espera settle_time con el robot parado para que se amortigüen las
            # vibraciones y la última nube de la cámara sea de después del movimiento
            elapsed_time = self.get_clock().now().nanoseconds / 1e9 - self.settle_start_time
            if elapsed_time < self.settle_time:
                return  # el robot aún se está asentando

            # La captura se pide aquí, una sola vez, y se espera en CAPTURING
            if not self.capture_client.service_is_ready():
                self.get_logger().warn('Servicio /acquisition/capture no disponible')
                self.state = 'FAILED'
                return
            self.send_capture()
            self.state = 'CAPTURING'

        elif self.state == 'CAPTURING':
            if self.capture_result is None:
                return  # la captura aún no ha respondido
            result = self.capture_result
            self.capture_result = None

            if not result.success:
                self.get_logger().warn('Captura fallida')
                self.state = 'FAILED'
                return
            self.get_logger().info('Captura completada con éxito')

            # La pose se avanza después de capturar (no al terminar de moverse)
            self.pose_index += 1
            if self.pose_index < len(self.scan_poses):
                # Quedan poses: a por la siguiente, antes confirmada por el operador si se pide
                self.state = 'VALIDATING' if self.confirm_each_pose else 'IDLE'
                return

            # Era la última pose: se deja pose_index listo para otra secuencia
            # y se pide la fusión aquí, una sola vez, para esperarla en COMPOSE
            self.pose_index = 0
            self.get_logger().info(
                f'Escaneo terminado: {len(self.scan_poses)} poses recorridas')
            if not self.compose_client.service_is_ready():
                self.get_logger().warn('Servicio /fusion/compose no disponible')
                self.state = 'FAILED'
                return
            self.send_compose()
            self.state = 'COMPOSE'

        elif self.state == 'VALIDATING':
            if not self.continue_requested:
                self.get_logger().info(
                    f'Esperando confirmación para ir a la pose '
                    f'{self.pose_index + 1}/{len(self.scan_poses)}: ros2 service call '
                    f'/orchestrator/continue std_srvs/srv/Trigger',
                    throttle_duration_sec=5.0)
                return
            self.continue_requested = False  # se consume, igual que los resultados
            self.get_logger().info('Confirmado por el operador')
            self.state = 'IDLE'

        elif self.state == 'COMPOSE':
            if self.compose_result is None:
                return  # la fusión aún no ha respondido
            result = self.compose_result
            self.compose_result = None

            if not result.success:
                self.get_logger().warn(f'Fusión fallida: {result.message}')
                self.state = 'FAILED'
                return
            self.get_logger().info(f'Fusión completada: {result.message}')
            self.state = 'DONE'

        # DONE y FAILED son estados finales: tick() no hace nada en ellos


def main(args=None) -> None:
    """Arranca el nodo y lo mantiene vivo hasta Ctrl+C."""
    rclpy.init(args=args)
    node = OrchestratorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

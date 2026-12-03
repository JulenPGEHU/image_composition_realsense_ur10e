"""
Consola del operador para el modo paso a paso del orquestador.

ros2 launch no pasa el teclado a los nodos, así que esto se ejecuta en otra terminal:
    ros2 run scan_orchestrator operator_console
Al escribir "next" (o "n") llama a /orchestrator/continue y el robot va a la siguiente pose.
"q" o Ctrl+C para salir.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger


def main(args=None) -> None:
    """Lee órdenes del teclado y llama a /orchestrator/continue con cada "next"."""
    rclpy.init(args=args)
    node = Node('operator_console')
    client = node.create_client(Trigger, '/orchestrator/continue')
    try:
        while rclpy.ok():
            command = input('Escribe "next" para ir a la siguiente pose ("q" para salir): ')
            command = command.strip().lower()
            if command in ('q', 'quit', 'exit'):
                break
            if command not in ('next', 'n'):
                print(f'Orden desconocida: "{command}"')
                continue
            if not client.wait_for_service(timeout_sec=2.0):
                print('El orquestador no está en marcha (/orchestrator/continue no disponible)')
                continue
            # Aquí sí se puede esperar bloqueando: esto no es un callback, es un script de consola
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            response = future.result()
            if response is None:
                print('Sin respuesta del orquestador')
            elif response.success:
                print(f'OK: {response.message}')
            else:
                print(f'Rechazado: {response.message}')
    except (KeyboardInterrupt, EOFError, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

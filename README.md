# image_composition_realsense_ur10e

Escaneo multivista con un **UR10e** y una **Intel RealSense D435** en la muñeca (eye-in-hand), con ROS 2 y Docker.
El robot recorre varias poses con MoveIt y en cada una captura una nube de puntos. Cada nube se pasa a `base_link`
con la TF del robot en el instante de la captura, y al final todas se juntan en una sola nube (`/cloud/fused`):
una geometría más completa de la pieza, con menos oclusiones que una sola vista.

Funciona en simulación (Gazebo + cámara falsa) y con el robot y la cámara reales del digilab.

> 📷 **Imagen pendiente:** foto del montaje real: UR10e con la D435 en la muñeca y la mesa del digilab.
> Guárdala en `docs/images/montaje_real.jpg` y descomenta la línea de debajo (y borra este aviso).

<!-- ![UR10e con la RealSense D435 en la muñeca](docs/images/montaje_real.jpg) -->

## Cómo funciona

```
scan_orchestrator ──/move_action (MoveIt)──▶ robot va a la pose i
        │  espera settle_time
        ├──srv /acquisition/capture──▶ cloud_acquisition ── nube de la cámara + TF → /cloud/raw (en base_link)
        │                                                            │
        │                                                            ▼
        └──srv /fusion/reset, /fusion/compose──────────────────▶ cloud_fusion ──▶ /cloud/fused
```

1. `scan_orchestrator` mueve el robot a cada pose de `scan_bringup/config/orchestrator.yaml` (articulares, vía MoveIt).
2. En cada pose espera `settle_time` y llama a `/acquisition/capture`.
3. `cloud_acquisition` coge la última nube de la cámara, busca la TF `base_link ← cámara` con el stamp de la nube
   y publica la nube transformada en `/cloud/raw`.
4. `cloud_fusion` acumula las nubes de la secuencia; con `/fusion/compose` las apila y publica `/cloud/fused`.
5. Opcional: modo paso a paso, en el que el robot no se mueve hasta que el operador lo confirma (`operator_console`).

Resultado con el robot y la cámara reales (03/12/2026): la superficie de la mesa vista desde las 6 poses,
ya en `base_link`:

![Nube fusionada real de 6 capturas](docs/images/fused_cloud_real.png)

> 📷 **Imagen pendiente:** captura de RViz durante un escaneo real, con el robot y `/cloud/raw` (Decay Time alto) acumulando las capturas. Si puede ser, un GIF de las 6 poses.
> Guárdala en `docs/images/rviz_escaneo.gif` y descomenta la línea de debajo (y borra este aviso).

<!-- ![Escaneo en RViz: el robot recorre las poses y se acumulan las capturas](docs/images/rviz_escaneo.gif) -->

## Estructura

```
setup.bash                  preparación (una vez): .env, carpetas de datos, imágenes
docker-compose.yaml         servicios ur_bringup, realsense y scan
.env.example                plantilla de configuración (setup.bash genera .env)
docker/Dockerfile           imagen del contenedor scan (ROS 2 Jazzy)
config/
  rs_params.yaml            parámetros de la cámara (resolución, láser, preset, filtros)
  cyclonedds_uri.xml        DDS solo en localhost
scripts/
  shell.bash                terminal en el contenedor scan (ROS y workspace ya cargados)
  ros_shell.bash            terminal en el contenedor del robot (Humble)
  ur_command.bash           arranque del contenedor del robot
  rs_command.bash           arranque del contenedor de la cámara
  ver_urdf.bash             visor del URDF con deslizadores en el VNC
src/                        paquetes ROS 2 (se montan en el contenedor scan)
  scan_interfaces/          srv/Capture.srv
  scan_perception/          cloud_acquisition, cloud_fusion, algorithms/transforms.py (+ tests)
  scan_orchestrator/        scan_orchestrator (poses + MoveIt), operator_console, scan_poses.py (+ tests)
  scan_bringup/             launch/scan_sim.launch.py, launch/scan_real.launch.py,
                            config/orchestrator.yaml (poses), config/hand_eye.yaml (calibración),
                            data/plane.pcd (cámara falsa)
ur_custom/                  paquetes del robot (URDF, MoveIt, launch del driver) y cam_flange_support,
                            montados encima de los de la imagen del UR y compilados al arrancar
```

| Servicio | Contenedor | Imagen | Qué hace |
|---|---|---|---|
| `ur_bringup` | `<STACK_NAME>_ur` | `ur/ur_complete:humble` (registro interno) | Driver del UR o Gazebo, MoveIt, RViz por VNC |
| `realsense` | `<STACK_NAME>_rs` | `cameras/realsense/d435:jazzy` (registro interno) | Driver de la D435 (solo robot real) |
| `scan` | `<STACK_NAME>_scan` | se construye (`docker/Dockerfile`) | Paquetes de `src/`; compila solo al arrancar |

Todos en el mismo `ROS_DOMAIN_ID`, con CycloneDDS solo en localhost.

## Requisitos

- PC Linux con Docker, el plugin Docker Compose y `nvidia-container-toolkit` (el PC del laboratorio ya los tiene).
  Tu usuario en el grupo `docker`.
- Acceso al registro `ker-aiprism-ws.ikerlan.es:5000` (red de Ikerlan) para las imágenes del robot y la cámara.
- ROS no hace falta en el host.

## Puesta en marcha

```bash
git clone <url-de-esta-repo> ~/workspaces/image_composition_realsense_ur10e
cd ~/workspaces/image_composition_realsense_ur10e
./setup.bash
```

`setup.bash` crea `.env` con tu usuario como prefijo (`STACK_NAME`), elige un `ROS_DOMAIN_ID` y un display y puerto
VNC que no usen otros contenedores del PC, crea `~/scan_data/{clouds,bags}` y construye la imagen del escaneo.
Antes de usar el robot real, revisa en `.env` `CAMERA_SERIAL` (el número de serie de **tu** D435: en el PC hay
otras RealSense conectadas) y `UR_ROBOT_IP`.

Todos los `docker compose` se lanzan **desde la raíz de la repo** (ahí está el `.env`).

## 1. Simulación (Gazebo + cámara falsa)

En `.env`: `UR_USE_SIM=true` (por defecto).

```bash
docker compose up -d ur_bringup scan
docker logs -f <STACK_NAME>_ur        # esperar a "You can start planning now!" y Ctrl+C
docker logs <STACK_NAME>_scan         # debe acabar en "=== colcon build terminado ===" sin errores
scripts/shell.bash ros2 launch scan_bringup scan_sim.launch.py
```
Resultado esperado: el robot recorre las 6 poses y sale `Fusión completada: ... 6 nubes`.
RViz: `http://localhost:<VNC_PORT>/vnc.html`. La cámara falsa publica un plano (`data/plane.pcd`) delante de la brida.

> 📷 **Imagen pendiente:** captura del escaneo simulado: Gazebo o RViz (VNC) con el UR10e y la nube `/cloud/fused` de la cámara falsa.
> Guárdala en `docs/images/simulacion.png` y descomenta la línea de debajo (y borra este aviso).

<!-- ![Escaneo simulado en Gazebo con la cámara falsa](docs/images/simulacion.png) -->

Modo paso a paso: `scan_sim.launch.py confirm_each_pose:=true` y, en otra terminal,
`scripts/shell.bash ros2 run scan_orchestrator operator_console` → `n` + Enter para ir a cada pose.

## 2. Robot y cámara reales

**Antes de nada**
- Avisa a quien esté usando el robot: solo admite un driver a la vez.
- En `.env`: `UR_USE_SIM=false`, `UR_ROBOT_IP` y `CAMERA_SERIAL` correctos.
- Cámara en el soporte de la brida (`cam_flange_support`), conectada por USB 3.
- Seta de emergencia a mano. **El URDF no incluye el soporte ni la cámara como colisión**: MoveIt no evita sus choques.
- Las 6 poses de `src/scan_bringup/config/orchestrator.yaml` miran al punto `(0.22, -0.975, -0.35)` de `base_link`
  (superficie de la mesa del digilab) desde ~0.70 m, y se comprobaron sin colisiones con la escena del digilab.
  Para otra pieza u otra posición, hay que cambiarlas.

Soporte de la cámara (`ur_custom/cam_flange_support`): va entre la brida del robot y la herramienta.

| Soporte | En el robot | Detalle |
|---|---|---|
| ![Soporte de la cámara](ur_custom/cam_flange_support/rsc/full_piece.png) | ![UR10e con el soporte](ur_custom/cam_flange_support/rsc/ur_robotiq_far.png) | ![Soporte en la brida](ur_custom/cam_flange_support/rsc/ur_robotiq_close.png) |

> 📷 **Imagen pendiente:** foto real de la D435 montada en el soporte, en la muñeca del robot.
> Guárdala en `docs/images/camara_en_soporte.jpg` y descomenta la línea de debajo (y borra este aviso).

<!-- ![D435 montada en el soporte de la brida](docs/images/camara_en_soporte.jpg) -->

```bash
docker compose up -d ur_bringup realsense scan
docker logs -f <STACK_NAME>_ur        # "You can start planning now!"
docker logs -f <STACK_NAME>_rs        # "RealSense Node Is Up!" (~1 min)
```
**Consola del UR:** programa con el URCap **External Control** (Host IP = IP del PC, `172.16.7.25`) → **Play**.
En el log de `<STACK_NAME>_ur` debe salir `Robot connected to reverse interface`.

**Comprobar y lanzar**
```bash
scripts/shell.bash
ros2 topic echo /io_and_status_controller/robot_program_running --once   # data: true
ros2 topic hz /camera/camera/depth/color/points                         # ~15 Hz
ros2 launch scan_bringup scan_real.launch.py                             # velocidad y aceleración al 10 %
```
Va **paso a paso** por defecto: el robot no se mueve hasta que se le da permiso desde otra terminal:
```bash
scripts/shell.bash ros2 run scan_orchestrator operator_console
```
`n` + Enter → va a la siguiente pose, espera, captura y se para. Antes de cada `n`, mirar en RViz que el camino es seguro.

> 📷 **Imagen pendiente:** captura de las dos terminales: el launch esperando confirmación y `operator_console` con `n`.
> Guárdala en `docs/images/operator_console.png` y descomenta la línea de debajo (y borra este aviso).

<!-- ![Modo paso a paso con operator_console](docs/images/operator_console.png) -->

Cuando las poses estén comprobadas: `scan_real.launch.py confirm_each_pose:=false velocity_scaling:=0.2 acceleration_scaling:=0.2`.

Parámetros de la cámara: `config/rs_params.yaml` y después `docker compose restart realsense`.

## Guardar y ver el resultado

`/cloud/fused` se publica **una sola vez**, al final: arranca esto **antes** del launch.

```bash
# nube fusionada → ~/scan_data/clouds/fused_<stamp>.pcd (en base_link)
scripts/shell.bash ros2 run pcl_ros pointcloud_to_pcd --ros-args -r input:=/cloud/fused -p prefix:=/scan_ws/clouds/fused_
# rosbag con las capturas (ya en base_link), la fusionada y las TF → ~/scan_data/bags
scripts/shell.bash 'cd /scan_ws/bags && ros2 bag record -o scan_$(date +%Y%m%d_%H%M) /cloud/raw /cloud/fused /tf /tf_static /joint_states'
```
`DATA_DIR` (por defecto `~/scan_data`) está en el disco del PC y sobrevive a `docker compose down`.
Los archivos los crea `root`: para borrarlos, `scripts/shell.bash rm /scan_ws/clouds/<archivo>`.
El `.pcd` se abre sin ROS (CloudCompare, `pcl_viewer`, Open3D).

En RViz: `Fixed Frame` = `base_link` → `Add` → `PointCloud2` en `/cloud/fused` (añadirlo antes de que acabe).
Para ver cada captura, otro `PointCloud2` en `/cloud/raw` con `Decay Time` = 1000.

## Calibración hand-eye

> **Nota:** la calibración está en `src/scan_bringup/config/hand_eye.yaml` (TF `tool0 → camera_link`, calibrada el
> 03/12/2026 para la D435 del digilab en el soporte `cam_flange_support`, agujero `vertical_hole_5`, con un error de
> ~3 mm). La publica `scan_real.launch.py`. **Si se cambia, se mueve o se desmonta la cámara, hay que recalibrar** y
> escribir el resultado en ese archivo. Para recalibrar se recomienda usar **CamCalib**.

Agujeros del soporte donde se puede montar la cámara (frames TF de `cam_flange_support`; la calibración actual es
para `vertical_hole_5`):

![Frames de los agujeros del soporte](ur_custom/cam_flange_support/rsc/tfs_holes.png)

## Parar

```bash
docker compose stop          # para todo, conserva los contenedores
docker compose down          # los borra (scan recompila solo al volver a arrancar)
docker compose stop ur_bringup && docker compose rm -f ur_bringup   # solo uno, p. ej. para cambiar UR_USE_SIM
```
⚠️ En el PC hay contenedores de otras personas: usa siempre `docker compose` desde esta carpeta (solo toca los
`<STACK_NAME>_*`), nunca `docker rm -f`/`docker kill` con nombres que no sean tuyos.

## Otras utilidades

- Tests: `scripts/shell.bash 'colcon test --packages-select scan_perception scan_orchestrator && colcon test-result --verbose'`.
- `scripts/ros_shell.bash [comando]`: terminal ROS 2 Humble en el contenedor del robot.
- `scripts/ver_urdf.bash [args xacro]`: abre el URDF de `ur_custom/` con deslizadores en el VNC del robot, en otro
  dominio ROS (no molesta al robot). `scripts/ver_urdf.bash cerrar` lo cierra.
- Editar el URDF/SRDF/launch del robot: cambiar `ur_custom/` y `docker compose restart ur_bringup`.

## Origen

Paquetes `scan_*`: Julen Pagalday (UPV/EHU, 2026), Apache-2.0. `ur_custom/` y `cam_flange_support` vienen de los
repos internos de robótica de Ikerlan (`ur_bringup`, `cam_flange_support`), con cambios para este montaje.

# cobraflex_detection

Deteccion de objetos sobre la ZED Mini del CobraFlex: vehiculos y senales de
trafico. Un detector de la familia YOLO procesa la imagen izquierda
rectificada; la posicion metrica de cada deteccion se obtiene del mapa de
profundidad registrado a esa imagen. El mismo nodo funciona sobre la ZED Mini
simulada en Gazebo y sobre la fisica.

```mermaid
flowchart LR
    Z["ZED Mini<br/>zed_wrapper o Gazebo"] -- "imagen, camera_info,<br/>profundidad" --> D["object_detector"]
    D -- "detections<br/>detections_3d" --> C["consumidores"]
    D -- "detections/markers<br/>detections/image/compressed" --> R["RViz en el PC"]
```

El nodo no publica `/cmd_vel` y puede ejecutarse junto a cualquier aplicacion
de la capa 3 (teleoperacion, Nav2, seguimiento de carril).

## Paquete independiente

Igual que `cobraflex_teleop_gui`, el paquete esta separado para mantener el
runtime de inferencia fuera de las dependencias de `cobraflex`. Ningun paquete
del workspace depende de este.

| Maquina | Runtime | Modelo |
| --- | --- | --- |
| PC del laboratorio (Jazzy) | ONNX Runtime (CPU, `pip`) | `.onnx` |
| Robot (Jetson, Humble) | TensorRT de JetPack (GPU) | `.engine`, generado en la propia Jetson |
| Robot sin TensorRT | ONNX Runtime (CPU) | `.onnx`; carga la CPU que usan el wrapper de la ZED y el EKF |

`backends.py` elige el runtime por la extension del fichero. El motor TensorRT
se ejecuta con los bindings de Python de JetPack y `libcudart` mediante
`ctypes`, sin paquetes adicionales. Las versiones GPU de ONNX Runtime para
JetPack 6 solo se distribuyen en indices pip de terceros.

## Modelo

El modelo no forma parte del repositorio. Exportacion de YOLO11n preentrenado
en COCO, una vez, en el PC (entorno virtual propio; Ultralytics no es
necesario para ejecutar el detector):

```bash
python3 -m venv ~/venvs/yolo && source ~/venvs/yolo/bin/activate
pip install ultralytics
mkdir -p ~/models && cd ~/models
python3 -c "from ultralytics import YOLO; YOLO('yolo11n.pt').export(format='onnx', imgsz=(384, 640), opset=17)"
deactivate
```

`imgsz=(384, 640)` (alto, ancho) se ajusta a las imagenes 16:9 de la ZED: una
entrada cuadrada de 640x640 dedica el 44 % de los pixeles al relleno.
`opset=17` es el maximo que admite TensorRT 8.6 de JetPack 6.0; sin el, la
exportacion usa el opset mas reciente de la version de PyTorch instalada. El
fichero `~/models/yolo11n.onnx` lleva en sus metadatos los nombres de las
clases y el tamano de entrada.

Licencia: los pesos YOLO de Ultralytics se distribuyen bajo AGPL-3.0. El
detector no importa Ultralytics y acepta otros modelos con el mismo formato
de salida (`output_format` en `yolo.py`); la eleccion del modelo y de su
licencia corresponde al usuario.

Motor TensorRT en el robot, con el `.onnx` copiado a `~/models` de la Jetson:

```bash
/usr/src/tensorrt/bin/trtexec --onnx=$HOME/models/yolo11n.onnx \
  --saveEngine=$HOME/models/yolo11n.engine --fp16
```

La compilacion tarda varios minutos. El motor depende de la GPU y de la
version de TensorRT: tras una actualizacion de JetPack se vuelve a generar.

## Ejecucion

Simulacion, un solo comando (Gazebo con `traffic_objects.world`, detector y
RViz):

```bash
ros2 launch cobraflex_detection object_detection_gazebo.launch.py
ros2 launch cobraflex_teleop_gui teleop_gui.launch.py max_linear:=0.2   # recorrer la escena
```

Robot, con las capas 1 y 2 en marcha
([3_ROBOT_OPERATION.md](../../docs/3_ROBOT_OPERATION.md#76-object-detection)):

```bash
# [C3] en el robot
ros2 launch cobraflex_detection object_detection.launch.py model:=$HOME/models/yolo11n.engine
# [PC]
rviz2 -d $(ros2 pkg prefix cobraflex_detection)/share/cobraflex_detection/rviz/object_detection.rviz
```

Detector en el PC sobre la imagen comprimida del robot, sin profundidad (sin
`detections_3d`):

```bash
ros2 launch cobraflex_detection object_detection.launch.py \
  image_topic:=/zed/zed_node/rgb/color/rect/image/compressed \
  compressed_input:=true use_depth:=false
```

Argumentos del launch: `platform` (`robot`, `sim`), `model`, `class_map`,
`params_file`, `image_topic`, `camera_info_topic`, `depth_topic`, `use_depth`,
`compressed_input`, `target_frame`, `use_sim_time`, `rviz`. Un topico vacio
toma el valor de la plataforma:

| Plataforma | Imagen | Profundidad | Reloj |
| --- | --- | --- | --- |
| `robot` | `/zed/zed_node/rgb/color/rect/image` | `/zed/zed_node/depth/depth_registered` | Real |
| `sim` | `/camera/left/image` | `/camera/left/depth_image` | `/clock` |

Los nombres del robot son los del wrapper de la ZED desde la version 5.1; un
wrapper anterior publica `rgb/image_rect_color` y se ajusta con `image_topic:=`
y `camera_info_topic:=`. Comprobacion: `ros2 topic list | grep zed_node`.

## Topicos de salida

| Topico | Tipo | Contenido |
| --- | --- | --- |
| `detections` | `vision_msgs/Detection2DArray` | Todas las detecciones; caja en pixeles de la imagen; `class_id` = etiqueta del modelo (`car`, `stop sign`) |
| `detections_3d` | `vision_msgs/Detection3DArray` | Detecciones con profundidad valida, en `target_frame` (por defecto `base_footprint`) |
| `detections/markers` | `visualization_msgs/MarkerArray` | Cajas y etiquetas con distancia, para RViz |
| `detections/image/compressed` | `sensor_msgs/CompressedImage` | Imagen anotada en JPEG; se codifica solo con suscriptores |

En `detections_3d` el centro de la caja es el punto de la superficie visible
en el centro de la caja de imagen: mediana de la profundidad en la zona
central de la caja (`depth_roi_fraction`), retroproyectada con la `camera_info`.
Tamano en `base_footprint`: `x` 0 (la extension en la direccion de vision no se
observa), `y` ancho, `z` alto. Sin seguimiento entre imagenes: los campos `id`
estan vacios. `vision_msgs` tiene la version 4.1.1 en Humble y en Jazzy, de
modo que los mensajes son identicos en el robot y en el PC.

## Parametros

`config/object_detector.yaml`; los principales:

| Parametro | Defecto | Efecto |
| --- | --- | --- |
| `confidence_threshold` | 0.35 | Puntuacion minima de una deteccion publicada |
| `iou_threshold` | 0.45 | Solapamiento a partir del cual se fusionan dos cajas de la misma clase |
| `max_rate_hz` | 10.0 | Frecuencia maxima de inferencia; las imagenes intermedias se descartan |
| `output_format` | `auto` | `ultralytics`, `yolov5` o `end2end`; `auto` lo deduce de la forma de la salida |
| `intra_op_threads` | 0 | Hilos de CPU de ONNX Runtime; 2 a 3 en la Jetson sin TensorRT |
| `depth_roi_fraction` | 0.4 | Fraccion central de la caja usada para la profundidad |
| `min_depth` / `max_depth` | 0.1 / 15.0 m | Profundidades validas |
| `target_frame` | `base_footprint` | Marco de `detections_3d`; vacio = marco optico de la camara |

## Clases

`config/coco_traffic.yaml` selecciona de las 80 clases de COCO:

| Categoria | Clases |
| --- | --- |
| `vehicle` | `bicycle`, `car`, `motorcycle`, `bus`, `truck` |
| `traffic_sign` | `stop sign` |
| `traffic_light` | `traffic light` |

COCO solo contiene una senal de trafico, `stop sign`. Las clases no listadas
se descartan aunque sean la mejor clase de una caja.

## Modelo propio

Los vehiculos del laboratorio (otros CobraFlex) y las senales distintas de STOP
requieren un modelo entrenado con ellos:

1. **Imagenes.** Grabacion en el robot del topico comprimido, con la capa 2 en
   marcha: `ros2 bag record /zed/zed_node/rgb/color/rect/image/compressed`;
   extraccion de una imagen de cada pocas para evitar duplicados.
2. **Etiquetado** en formato YOLO (CVAT, Label Studio u otra herramienta), con
   las condiciones de luz y las distancias de uso.
3. **Entrenamiento y exportacion** en el PC, partiendo de los pesos COCO:

   ```bash
   yolo detect train data=lab.yaml model=yolo11n.pt imgsz=640 epochs=100
   python3 -c "from ultralytics import YOLO; YOLO('runs/detect/train/weights/best.pt').export(format='onnx', imgsz=(384, 640), opset=17)"
   ```

4. **Mapa de clases** con las etiquetas del modelo, por ejemplo `lab.yaml`
   junto al modelo, y `class_map:=` en el launch:

   ```yaml
   categories:
     vehicle: [cobraflex]
     traffic_sign: [stop, give_way, priority_road, speed_limit_30]
   ```

   La lista `labels` se omite para un `.onnx` de Ultralytics, que lleva los
   nombres en sus metadatos; para un `.engine` es obligatoria, en el orden de
   salida del modelo. Un mapa de clases con un numero de etiquetas distinto
   del del modelo detiene el nodo al arrancar.

## Limitaciones

- Alcance: un vehiculo de 0.2 m de ancho ocupa unos 30 pixeles a 2 m en la
  imagen de 640x360 de la ZED; la deteccion fiable de objetos a escala del
  laboratorio se limita a unos 2 m.
- La profundidad de la ZED Mini es valida desde unos 0.1 m; superficies sin
  textura o reflectantes dan huecos, y la deteccion queda entonces sin
  posicion 3D.
- Sin seguimiento: cada imagen se procesa de forma independiente.
- El mundo `traffic_objects.world` descarga sus modelos de Gazebo Fuel en el
  primer arranque.

## Pruebas

```bash
colcon test --packages-select cobraflex_detection
colcon test-result --verbose
```

`test_yolo.py`, `test_class_map.py` y `test_geometry.py` no requieren ROS ni
runtime de inferencia; `test_image_conversion.py` requiere `rclpy` y OpenCV.

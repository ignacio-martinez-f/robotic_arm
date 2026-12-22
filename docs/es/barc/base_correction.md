> English version: [../../en/barc/base_correction.md](../../en/barc/base_correction.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Corrección de la base

Cómo decirle a BARC dónde está realmente la primera junta de este brazo, cuando
el brazo se construyó un poco desviado de su CAD. El paquete que guarda el
modelo es [`barc_description`](../packages/barc_description.md); el código que
lee el archivo es [`barc_utils`](../packages/barc_utils.md). El índice de todo el
manual es [`../index.md`](../index.md).

## Qué corrige

Cada brazo construido difiere un poco de su CAD. La corrección mueve el origen
de `joint_1`, la base del brazo, a lo largo de los ejes X, Y y Z de `base_link`,
en milímetros. Todo modelo que BARC construye la lleva: el del planificador, el
cuerpo del simulador y el `robot_state_publisher` de ambos puertos. Es cero en
el repositorio, así que el modelo allí sigue siendo el CAD.

## Cómo medirla

Con la [torre palpadora](../probe_tower.md), toca una referencia conocida con la
herramienta y compara dónde cree el brazo que está la punta con dónde está
realmente. La diferencia a lo largo de cada eje es la corrección: por ejemplo,
la punta 3.10 mm más alta que el modelo da `z_mm: 3.1`.

## El archivo

`~/.local/share/barc/base_correction.yaml`, o `$BARC_DATA_DIR/base_correction.yaml`
cuando esa variable está definida. Vive fuera del repositorio, así que un
`git pull` nunca lo toca y cada instalación parte de cero.

```yaml
# Where this arm's first joint really is, against the CAD model [mm].
x_mm: 0.0
y_mm: 0.0
z_mm: 3.1
```

- Las claves son `x_mm`, `y_mm` y `z_mm`, en milímetros, a lo largo de los ejes
  de `base_link`: cuánto dista el origen real de `joint_1` del del CAD.
- Una clave ausente vale 0. Un archivo ausente, un archivo vacío o tres ceros
  significan que no hay corrección, y no se dice nada.
- El archivo se ignora completo, y el modelo sigue siendo el del CAD, cuando no
  se puede leer (salvo que falte), no es YAML válido, no es un mapeo, tiene una
  clave distinta de las tres (un error de tipeo como `z: 3.1` daría cero en
  silencio), tiene un valor que no es un número finito (un booleano no lo es), o
  tiene un valor mayor de 20 mm en cualquier sentido.
- Se ignora y no se recorta porque un valor recortado o aplicado a medias es un
  modelo que no coincide ni con el CAD ni con el brazo. El CAD es sobre lo que
  corría el brazo antes de que existiera el archivo, y la advertencia en el
  registro de eventos envía al operador al archivo. El límite de 20 mm está muy
  por encima de cualquier error de ensamblaje y atrapa los errores que
  desplazarían todas las metas: centímetros escritos como milímetros, un punto
  decimal omitido.
- El archivo se lee cuando arranca una pila, porque sus archivos de lanzamiento
  construyen los modelos en ese momento. Después de editarlo, desconecta y
  vuelve a conectar.

## Cómo comprobar que surtió efecto

Al conectar, el registro de eventos dice una de dos cosas (los textos en español
son de `barc_translator`):

- `base correction from <path>: x <x> mm, y <y> mm, z <z> mm`, cuando se aplica.
- `base correction in <path> ignored, the arm model stays the CAD's: <reason>`,
  como advertencia, cuando el archivo se ignoró.

En un sistema en marcha, la traslación del origen de `joint_1` es de `base_link`
a `shoulder`: z es 0.158 m más la corrección (`tf2_echo` redondea a 3
decimales).

```
ros2 run tf2_ros tf2_echo base_link shoulder
ros2 param get /move_group robot_description | grep -A1 'name="joint_1"'
ros2 param get /robot_state_publisher robot_description | grep -A1 'name="joint_1"'
```

En el simulador, el modelo del cuerpo generado se comprueba de la misma manera
con `ros2 param get /sim_description robot_description`. El planificador y el
simulador coinciden porque todos expanden la misma aritmética de xacro, con
argumentos del mismo archivo.

## Lo que no hace

- Una pila se construye con el archivo tal como estaba cuando arrancó: una
  edición se aplica en el siguiente arranque.
- La copia del URDF de MATLAB sigue siendo el CAD.
- Los lanzamientos del asistente de `barc_moveit_config` (`demo.launch.py` y
  similares) siguen siendo el CAD.

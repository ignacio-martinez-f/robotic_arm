> English version: [../en/repository.md](../en/repository.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# El repositorio

Cómo llega el árbol a una máquina, por qué se clona y nunca se copia, y cómo
tomar un proyecto solo. El índice de todo el manual es [`index.md`](index.md).

## Llevar el árbol a otra máquina

El remoto es un repositorio público de GitHub:
<https://github.com/ignacio-martinez-f/robotic_arm>. Cualquiera puede clonarlo
por https, sin cuenta; para hacer push se necesita acceso de escritura: por ssh,
una llave registrada en la cuenta o una llave de despliegue en el repositorio;
por https, un token de acceso personal en lugar de la contraseña. Todo
`git clone <repo-url>` de este manual es este:

```bash
git clone https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
```

GitHub solo guarda lo que se ha subido con push. La máquina donde se trabaja va
por delante de `origin/main` entre un commit y su push, y hasta entonces es el
único lugar donde ese trabajo existe; y una máquina nueva puede no tener llave
todavía. Ambos casos tienen la misma respuesta: git habla su propio protocolo
sobre un inicio de sesión ssh corriente en la máquina que ya tiene el árbol, sin
instalar ni servir nada allí:

```bash
# Clone over ssh, from the machine that has it
git clone ssh://<host>/~/<path-to>/robotic_arm robotic_arm

# The scp-like spelling of the same thing
git clone <host>:<path-to>/robotic_arm robotic_arm
```

Cuando las dos máquinas nunca están encendidas al mismo tiempo (una memoria USB,
un archivo adjunto), un bundle lleva todo el repositorio, cada rama y cada
commit, en un solo archivo:

```bash
# on the machine that has the repo (read-only: it changes nothing there)
git bundle create /tmp/robotic_arm.bundle --all

# on the new machine, once the file is across
git clone /tmp/robotic_arm.bundle robotic_arm
cd robotic_arm
git remote remove origin    # apunta al archivo bundle, que no es un
                            # repositorio desde el cual hacer pull después
```

## No copies el árbol de trabajo

Los comandos de arriba reconstruyen el árbol a partir de lo que está
versionado. Lo versionado son unos pocos megabytes; el directorio que lo
contiene, ya compilado, mide gigabytes. Tres comandos lo dicen, sea cual sea el
aspecto del árbol hoy:

    git ls-files | wc -l                          # files under version control
    git ls-files -z | xargs -0 du -cb | tail -1   # what they weigh, in bytes
    du -sh .                                      # what the directory weighs

La diferencia entre el segundo y el tercero es salida de compilación e índices
del editor, nada de ello versionado.

El tamaño, sin embargo, no es la razón para evitar `rsync` o `cp`. La razón es
`projects/barc/ros2_ws/install/`. `colcon build --symlink-install` la llena de
enlaces simbólicos cuyos destinos son rutas absolutas de la máquina que
compiló:

    find projects/barc/ros2_ws/install -type l | wc -l
    find projects/barc/ros2_ws/install -type l -lname '/home/*' | wc -l

Una copia lleva los enlaces sin cambios: en la máquina nueva apuntan a una ruta
que no es de nadie. Entre ellos está la entrada que hace visible cada paquete
para ROS:

    install/barc_gazebo/share/ament_index/resource_index/packages/barc_gazebo
        -> /home/<the-other-user>/.../build/barc_gazebo/ament_cmake_index/...

Nada lo detecta, porque el único archivo que verifican los scripts es un
archivo real y sobrevive a la copia. `projects/barc/scripts/launch_barc.sh` se
guarda con esto y nada más:

    if [ ! -f "$WS/install/setup.bash" ]; then

Así que la guarda pasa, se carga una capa superpuesta rota y el lanzador
arranca. La falla aparece cuando se abre el puerto del simulador:
`ros2 launch barc_gazebo ...` no encuentra tal paquete, `move_action` nunca
aparece, `sim_stack.sh` se rinde con

    Gazebo/MoveIt did not come up in 2 minutes. The log:

y `link_manager` pasa a FAILED y nombra `/tmp/arm_link_manager.log`. Eso parece
una máquina lenta y es un `install/` copiado. Si el árbol llegó con `rsync` o
`cp`, antes que cualquier otra cosa en la máquina nueva, tira la salida de
compilación y deja que se compile allí:

```bash
rm -rf projects/barc/ros2_ws/{build,install,log}
```

Las tres están en `.gitignore`, así que un clon nunca las tiene.

## Tomar un proyecto solo

Cada proyecto guarda su código, sus scripts y su configuración en su propia
carpeta bajo `projects/`, así que un sparse checkout toma solo esa carpeta. El
manual de cada proyecto está en `docs/`: agrégalo a la misma línea.

```bash
git clone --sparse https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm

# BARC (the arm's program; the simulator is one of its ports)
git sparse-checkout set projects/barc docs

# the test bench
git sparse-checkout set projects/test_bench docs

# the MATLAB sizing study
git sparse-checkout set projects/matlab_sizing docs
```

BARC y el banco de pruebas no comparten nada: `barc_description` vive dentro de
`projects/barc/ros2_ws/src/barc_description`, y las herramientas del agente
micro-ROS y `bootstrap.sh` existen una vez por proyecto. La torre palpadora es
la excepción: su paquete se compila sobre el espacio de trabajo de BARC, así que
necesita también `projects/barc` (véase [`probe_tower.md`](probe_tower.md)).

Las instrucciones de sparse-checkout suelen combinar `--sparse` con
`--filter=blob:none`. GitHub lo respeta. Un inicio de sesión ssh simple en otra
máquina no: eso necesita `uploadpack.allowFilter` del lado que sirve, y sin él
la respuesta es

    warning: filtering not recognized by server, ignoring

y el clon pasa a ser completo. Toda la historia son unos pocos megabytes, así
que el filtro se omite arriba.

Desde ahí es igual que un checkout completo: el
[`barc/getting_started.md`](barc/getting_started.md) de BARC, el
[`test_bench/index.md`](test_bench/index.md) del banco, el
[`matlab_sizing.md`](matlab_sizing.md) del estudio.

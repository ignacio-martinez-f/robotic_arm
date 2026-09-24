"""The only node that moves the arm.

Everything else asks. mode_manager authorises, input_router translates, the GUI
requests, route_manager stores. This node is where a permitted request becomes
motion, which is what keeps "who moved the arm" answerable with one name.

WHAT IT SERVES
  * MoveToPosition action  - one destination: joint values or a cartesian pose
  * /jog_step topic        - small increments while an operator holds a gesture

WHAT IT TALKS TO
  * /system_state          - read before every request; no flag, no motion
  * /move_action           - MoveIt plans destinations here (OMPL, collisions)
  * /compute_ik            - poses become joint values before planning
  * arm_controller         - FollowJointTrajectory, the same call in sim and real
                             Stopping issues the order only: the deceleration
                             ramp belongs to the driver, which on the real arm
                             is the firmware and its playback clock.
  * /execution_state       - what the arm is doing, so mode_manager can report it

IT REPORTS THE STATE, IT DOES NOT ASK FOR ONE
  mode_manager does not grant MOVE and then wait for it to be used. This node
  publishes what it is executing on /execution_state and mode_manager reports
  the state that follows, the way a CNC shows Run because a line is running.
  Asking for the work is what selects the state, and finishing it returns the
  system to IDLE.

  That also puts MUTUAL EXCLUSION here rather than in mode_manager. Only this
  node knows the instant a motion starts, and a permission read from a topic is
  always at least one message out of date: two goals arriving together would
  both see allow_goal true. _claim() settles it under a lock.

TWO PATHS ON PURPOSE
  A destination goes through MoveIt: free planning, collision aware, seconds of
  work for a move across the workspace. A jog step does NOT: half a millimetre
  does not need obstacle avoidance, and paying tens of milliseconds of planning
  per stick tick would make jogging feel like wading. Steps resolve through IK
  and go straight to the controller.

ROUTES ARE SEGMENTED BY THEIR TOOL ACTIONS
  A route is not sent as one long plan. It is cut wherever a tool action sits,
  and each run of consecutive moves goes to Pilz as ONE MotionSequenceRequest,
  which blends the corners so the arm does not stop at every point. The action
  then happens with the arm already still, which it has to be to close a gripper
  on something. The stop between segments is required, not a shortcoming.

  Sending the whole segment at once is also why there is no lookahead machinery
  here: MoveIt plans the run together, so there is nothing to overlap by hand.

WHAT IT DOES NOT DO
  It does not judge its servers. A move_group that is not there is not reported
  as degraded here: with no port open that is the expected state, and an alarm
  on top of it would teach that alarms are noise. Whether the stack should be
  up is link_manager's to know, and it relaunches whatever dies (D11 in the
  connection note).

  What it does do is not hang on one. A goal, a route segment or a tool action
  waiting on a server that died with the answer pending would wait forever --
  rclpy's client does not see the server go -- and leave the arm "busy", the
  mode stuck in MOVE or AUTO and Close refused until somebody restarted this
  node. So a wait whose server has been missing for two seconds is given up:
  the arm is told to hold and the request ends as ENDED_FAILED, "move_group
  desaparecio". So is one whose server is still there but has not answered a
  stop in two seconds, which is what a move_group hung in its own shutdown
  looks like. That is not a verdict on the server, only the end of one
  request; the next one finds whatever link_manager brought back.
"""

import math
import threading
import time
from xml.etree import ElementTree

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup, MoveGroupSequence
from moveit_msgs.msg import MotionSequenceItem, MotionSequenceRequest
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import GetPositionIK
from rclpy.duration import Duration as RclDuration
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc.heartbeat import Heartbeat
from barc_interfaces.action import ExecuteRoute, MoveToPosition
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import (EventLog, JogStep, PlaybackState, RouteStep,
                                SystemState, Waypoint)
from barc_interfaces.srv import LoadRoute, SetPlayback, ToolCommand


class ServidorPerdido(Exception):
    """El servidor al que se esperaba desaparecio con la respuesta pendiente.

    Es lo que lanza el `await` de una espera que _vigilar_espera da por
    perdida. Se captura en el sitio que esperaba y se convierte en su fallo de
    siempre, con el motivo dentro; no debe salir del nodo.
    """


def quat_to_matrix(q):
    """Rotation matrix from a geometry_msgs Quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(m):
    """Quaternion (x, y, z, w) from a rotation matrix."""
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


# =============================================================================
# CONGELADO: coordenadas cilindricas y esfericas          (2026-08-30)
# =============================================================================
# QUE ES ESTO
#   Las conversiones entre cartesianas y los dos sistemas curvilineos, y todo
#   lo que las usa: el jog curvilineo, las metas escritas en cyl/sph y los
#   puntos de ruta guardados en esos sistemas.
#
# POR QUE ESTA COMENTADO Y NO BORRADO
#   Se implemento demasiado pronto. El sistema todavia no tiene una beta, y
#   sostener tres sistemas de coordenadas en cada capa -- mensaje, router,
#   controlador e interfaz -- multiplica por tres el trabajo de cada cambio en
#   la unica que se usa de verdad. La decision fue del usuario y es correcta:
#   primero que funcione bien en cartesianas.
#
#   No se borra porque el trabajo esta hecho y probado. El jog cilindrico se
#   comprobo contra el brazo, y `move cyl:320,30,400` aterrizo en
#   (0.277, 0.161, 0.399) contra (0.277, 0.160, 0.400) calculado a mano.
#   Volverlo a escribir seria volver a pagarlo.
#
# PARA QUE SIRVE, CUANDO SE RETOME
#   base_link esta SOBRE el eje de la cintura, asi que el angulo cilindrico phi
#   ES el giro de ese eje: jogear en phi mueve el hombro como el mecanismo se
#   mueve de verdad, rho extiende y retrae, y z sube. Los tres coinciden con los
#   gestos que un operador tiene en la cabeza, y cada uno es barato para la
#   maquina. Esfericas anaden r, que se acerca y se aleja por la linea de
#   alcance. Ahi es donde esto gana su sitio.
#
# QUE HAY QUE DESCONGELAR A LA VEZ
#   - aqui: las cuatro conversiones, _curvilinear_step, _warn_near_axis y las
#     tres ramas marcadas mas abajo (jog, meta y punto de ruta);
#   - input_router: los ejes rho/phi/r/theta de _act_jog y los prefijos cyl/sph
#     de _act_move;
#   - barc_gui: el selector de sistema de la pestana de movimiento.
#   Las constantes de los mensajes (JogStep.SPACE_*, COORD_*) se dejan VIVAS a
#   proposito: son vocabulario, no codigo, y quitarlas obligaria a recompilar
#   media capa para no ganar nada. Lo que se rechaza es usarlas.
# =============================================================================

# def cyl_to_cart(rho, phi, z):
#     return np.array([rho * math.cos(phi), rho * math.sin(phi), z])
#
#
# def cart_to_cyl(p):
#     return math.hypot(p[0], p[1]), math.atan2(p[1], p[0]), p[2]
#
#
# def sph_to_cart(r, theta, phi):
#     st = math.sin(theta)
#     return np.array([r * st * math.cos(phi), r * st * math.sin(phi),
#                      r * math.cos(theta)])
#
#
# def cart_to_sph(p):
#     r = float(np.linalg.norm(p))
#     if r < 1e-9:
#         return 0.0, 0.0, 0.0
#     return r, math.acos(max(-1.0, min(1.0, p[2] / r))), math.atan2(p[1], p[0])
# ------------------------------- fin del bloque congelado --------------------


def punto_intermedio(p0, p1, barrido, alfa, horario):
    """El punto por el que pasa el arco, o un motivo por el que no lo hay.

    Devuelve (punto, motivo, nota).

    `barrido` es cuanto de circunferencia se recorre, entre 0 y 2*pi. `alfa` es
    la inclinacion del PLANO del arco respecto de la horizontal, sin signo.
    `horario` dice hacia que lado se gira.

    EL SENTIDO SE ELIGE, NO SE TRADUCE. Antes lo decidia el signo de alfa, que no
    le dice nada a quien mira el brazo. Ahora se calculan los cuatro planos que
    cumplen la inclinacion, se mide hacia donde gira cada uno y se coge el que
    coincide con lo pedido. Asi la palabra no puede desmentir al movimiento.

    EL RADIO NO SE PIDE: SALE. El principio y el final ya estan puestos, y dos
    puntos con el angulo que abarcan dan el radio solos, R = (L/2)/sin(b/2).
    Pedir el radio en su lugar obligaba a respetar un minimo -- media cuerda --
    que se mueve cada vez que se mueve el destino, y a un signo para decir si se
    iba por el lado corto o por el largo. El barrido no tiene ninguna de las
    dos cosas: por debajo de media vuelta es el lado corto, por encima el largo,
    y cualquier valor del rango describe un arco que existe.

    LO QUE NO SE PUEDE DERIVAR ES EL PLANO. Fijar la forma y fijar el plano son
    dos grados de libertad distintos, y ningun numero sobre el arco da los dos:
    dentro de un plano dado el centro sigue deslizando por la mediatriz de la
    cuerda. Un CNC saca el plano de G17/G18/G19; aqui hay que decirlo.

    Se resuelve entero aqui y sale un PUNTO INTERMEDIO, que es lo que Pilz sabe
    recibir. Asi lo ambiguo se convierte en lo inequivoco en un solo sitio.
    """
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    cuerda = p1 - p0
    largo = float(np.linalg.norm(cuerda))
    if largo < 1e-6:
        return None, "el arco empieza y acaba en el mismo punto", None

    if not 1e-3 < barrido < 2.0 * math.pi - 1e-3:
        return None, "el barrido va entre 0 y 360 grados, sin llegar a ninguno", None

    c = cuerda / largo
    medio = (p0 + p1) / 2.0
    # El radio y de que lado cae el centro, los dos del barrido. Pasada media
    # vuelta la tangente cambia de signo sola y el centro se pasa al otro lado
    # sin que haya que decirlo: por eso sobra el signo que llevaba el radio.
    r = (largo / 2.0) / math.sin(barrido / 2.0)
    d = (largo / 2.0) / math.tan(barrido / 2.0)

    # Una base ortonormal con la cuerda de primer eje. El vector de arranque se
    # elige lejos de la cuerda para que el producto vectorial no salga diminuto.
    lejos = np.array([1.0, 0.0, 0.0]) if abs(c[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(c, lejos)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(c, e1)          # c, e1, e2 a derechas

    # El plano del arco lo forman la cuerda y u(phi), y su normal es n = c x u.
    # Con u = cos(phi) e1 + sin(phi) e2 sale n = cos(phi) e2 - sin(phi) e1, asi
    # que la inclinacion pedida es una ecuacion en phi:
    #     n . z = a cos(phi) + b sin(phi) = cos(alfa)
    z = np.array([0.0, 0.0, 1.0])
    a = float(np.dot(e2, z))
    b = -float(np.dot(e1, z))
    amplitud = math.hypot(a, b)

    # LA CUERDA LIMITA CUANTO PUEDE TUMBARSE EL PLANO, porque el plano tiene que
    # contenerla: una cuerda inclinada no admite un plano horizontal, y una
    # vertical solo admite planos de canto. Se dice el minimo posible en vez de
    # un "no se puede" seco.
    objetivo = math.cos(abs(alfa))
    minimo = math.degrees(math.acos(min(1.0, amplitud)))
    nota = None

    # SI LO PEDIDO SE QUEDA JUSTO POR DEBAJO DEL MINIMO, se sube al minimo y se
    # dice. El brazo nunca esta exactamente donde cree: pedir un arco horizontal
    # entre dos puntos que difieren un milimetro en Z da un minimo de un grado, y
    # negarse por eso seria negarse por el error de asentamiento y no por lo que
    # se pidio. Pasado un margen, el plano inclinado ya no es ruido sino la
    # geometria de los dos puntos, y entonces se dice que no.
    if objetivo > amplitud + 1e-9 and minimo - math.degrees(abs(alfa)) <= 5.0:
        nota = (f"el plano del arco no puede bajar de {minimo:.1f} grados con "
                f"estos dos puntos; se usa ese")
        objetivo = amplitud

    if amplitud < 1e-9:
        if objetivo > 1e-6:
            return None, (f"con estos dos puntos el plano del arco solo puede "
                          f"quedar vertical ({minimo:.0f} grados)"), None
        candidatos = [0.0, math.pi]
    else:
        if objetivo > amplitud + 1e-9:
            return None, (f"con estos dos puntos el plano del arco no puede bajar "
                          f"de {minimo:.0f} grados sobre la horizontal"), None
        phi0 = math.atan2(b, a)
        delta = math.acos(max(-1.0, min(1.0, objetivo / amplitud)))
        candidatos = [phi0 + delta, phi0 - delta]
    # Y los mismos con media vuelta: u y -u dan EL MISMO PLANO con el centro al
    # otro lado de la cuerda, que es exactamente el cambio de sentido. Sin
    # ellos, un arco horizontal solo tendria una direccion posible.
    candidatos = candidatos + [f + math.pi for f in candidatos]

    for phi in candidatos:
        u = math.cos(phi) * e1 + math.sin(phi) * e2
        # u apunta del medio de la cuerda al centro cuando d es positivo. Con el
        # barrido pasado de media vuelta d sale negativo y la misma cuenta
        # coloca el punto intermedio al otro lado, que es donde va.
        m = medio + (d - r) * u
        centro = medio + d * u
        # Por la regla de la mano derecha, el eje de giro al ir de p0 a m.
        w = np.cross(p0 - centro, m - centro)
        largo_w = float(np.linalg.norm(w))
        if largo_w < 1e-12:
            continue
        w /= largo_w
        # Visto desde arriba, salvo que el plano este de canto: entonces desde el
        # eje que quede. Es una convencion, y con el boton delante se comprueba
        # de un vistazo y se cambia.
        eje = next((k for k in (2, 1, 0) if abs(w[k]) > 1e-6), 2)
        if (w[eje] < 0.0) == bool(horario):
            return m, None, nota
    return None, "no sale un arco que gire hacia ese lado", None


def matrix_to_rpy(m):
    """Los tres angulos de una rotacion, en el mismo orden que rpy_to_matrix.

    Hace falta para poder sustituir UN angulo y dejar los otros dos: una
    orientacion viaja como cuaternion, y en un cuaternion no hay "el pitch" al
    que meter mano. Se baja a angulos, se cambia el que toque y se vuelve a
    subir.

    En la singularidad de cabeceo -- pitch a +-90 grados -- el balanceo y la
    guinada dejan de ser distinguibles y se reparte todo en la guinada. Es la
    convencion de siempre y no hay una mejor: alli los dos angulos nombran el
    mismo giro.
    """
    sy = -m[2][0]
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(sy) > 0.999999:
        return (0.0, pitch, math.atan2(-m[0][1], m[1][1]))
    return (math.atan2(m[2][1], m[2][2]), pitch, math.atan2(m[1][0], m[0][0]))


def rpy_to_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


class MotionController(Node):

    def __init__(self):
        super().__init__("motion_controller")

        self.declare_parameter("group_name", "arm")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tip_frame", "end_efector")
        self.declare_parameter("controller_action",
                               "/arm_controller/follow_joint_trajectory")
        self.declare_parameter("planning_time", 5.0)
        self.declare_parameter("planning_attempts", 5)
        # 0.2, not the 0.3 that single moves manage fine. Blending is what sets
        # this: cutting a corner adds deceleration on top of the move itself, and
        # J5 is the joint with the least margin in this arm. Measured against
        # Gazebo, 0.3 makes Pilz refuse to blend ("joint deceleration limit of
        # joint_5 violated", 2.11 against a limit of 2.0) while 0.2 goes through.
        #
        # The 2.0 rad/s^2 limit is not arbitrary: it is the design figure from
        # the MATLAB sizing study, so this is the arm saying it cannot chain
        # motions as hard as it can perform them one at a time.
        self.declare_parameter("default_velocity_scaling", 0.2)
        self.declare_parameter("default_acceleration_scaling", 0.2)
        # THE LIMITS DECIDE HOW LONG A JOG TAKES. Nothing here prescribes a
        # duration: the time comes out of the distance and these two bounds, so
        # a small increment is quick because it is small and a large one takes
        # longer because it has further to go. A fixed duration would do the
        # opposite -- force every increment into the same time and therefore
        # command whatever speed that implied.
        #
        # Deliberately below the arm's design limits, because a jog is what
        # happens with a person standing next to the arm. A goal or a route runs
        # against the design profile in joint_limits.yaml; this does not.
        self.declare_parameter("jog_max_joint_speed", 0.5)    # [rad/s]
        self.declare_parameter("jog_max_joint_accel", 1.0)    # [rad/s^2]
        # A floor for VALIDITY, not for shaping: a trajectory point at time zero
        # is an instantaneous jump, and the controller cannot act between its
        # own update ticks anyway. One tick at 200 Hz.
        self.declare_parameter("jog_min_duration", 0.005)
        # How long the JOG state survives the last increment. The stick emits at
        # around 25 Hz, so a gap this long means the operator let go rather than
        # that two increments happened to be spaced out. Without it the reported
        # state would flicker IDLE<->JOG at the rate of the gesture; with it,
        # releasing the stick is a single transition back to IDLE.
        self.declare_parameter("jog_idle_timeout", 0.3)
        # Below this radius the cylindrical/spherical angle is ill-conditioned:
        # the TCP sits almost on the waist axis, where a given d_phi moves it by
        # rho*d_phi and the gesture fades to nothing. Reported once rather than
        # silently doing very little.
        self.declare_parameter("jog_min_radius", 0.02)

        # GIRAR SOBRE EL EJE DE UNA JUNTA, sin pasar por la cinematica inversa.
        #
        # Cuando el giro que se pide cae justo sobre el eje de una junta y ese
        # eje pasa por el TCP, el movimiento ES esa junta: girarla da la
        # rotacion pedida y no mueve la punta de sitio. Preguntarselo a la IK en
        # ese caso no solo sobra, sale mal -- ver `_jog_por_eje`.
        #
        # Las dos tolerancias dicen cuando se considera que "cae sobre el eje".
        # No pueden ser cero: el brazo nunca esta exactamente donde cree, y en
        # el simulador el error de asentamiento ya son un par de milimetros.
        self.declare_parameter("jog_axis_tol_deg", 2.0)
        self.declare_parameter("jog_axis_dist", 0.005)   # [m] del eje al TCP

        # EL TOPE DE LO QUE UN JOG PUEDE MOVER UNA JUNTA.
        #
        # Un jog es un incremento pequeno; si la solucion que vuelve mueve una
        # junta media vuelta, lo que ha encontrado no es el incremento pedido
        # sino OTRA postura que acaba en el mismo sitio -- una reconfiguracion
        # de muneca o de codo. En una pantalla eso es un brazo que pega un
        # latigazo por pulsar una flecha.
        #
        # PROPORCIONADO AL PASO, NO UN CUARTO DE VUELTA PARA TODO.
        #
        # Un tope unico no puede servir a la vez a un paso de un milimetro y a
        # uno de cien: o deja pasar un barrido de muneca de un cuarto de vuelta
        # en el pequeno -- en el brazo de verdad, por pulsar una flecha con
        # alguien al lado -- o rechaza el trabajo normal del grande.
        #
        # Asi que el tope de cada paso sale de su tamano:
        #
        #     tope = jog_max_joint_jump
        #            + jog_max_joint_jump_per_m   * |desplazamiento del TCP|
        #            + jog_max_joint_jump_per_rad * |giro del TCP|
        #
        # 20 grados de suelo, que ningun incremento de pulsador o de palanca
        # necesita y que ya para un cuarto de vuelta. La parte proporcional deja
        # pasar el trabajo legitimo de un paso grande, medido: un jog lineal de
        # 100 mm en Z cuesta 43 grados de J3, y con 10 rad/m el tope de ese paso
        # es 20 + 57 = 77. Un giro cuesta en las juntas del orden de lo que se
        # gira, y el factor 2 le deja margen.
        #
        # Y cerca de la singularidad no vale la parte proporcional -- ver
        # `_jog_targets`: ahi el par de la muneca se queda con el suelo solo.
        self.declare_parameter("jog_max_joint_jump", 0.35)          # [rad] = 20 grados
        self.declare_parameter("jog_max_joint_jump_per_m", 10.0)    # [rad/m]
        self.declare_parameter("jog_max_joint_jump_per_rad", 2.0)   # [rad/rad]

        # CARTESIAN JOG WITH THE WRIST STRAIGHT: FULL ORIENTATION IF THE WRIST
        # CAN; IF NOT, THE PLANE.
        #
        # With J5 at zero the axes of J4 and J6 are one line and the wrist has
        # no vertical axis left, so it cannot yaw. Moving the TCP sideways
        # needs J1, and J1 yaws the tool with it: keeping the full orientation
        # from there takes J4 and J6 a quarter turn each, a wrist sweep for a
        # 15 mm step.
        #
        # So at that singularity a translation keeps pitch and roll and lets
        # the yaw go: the target orientation is the current one turned about
        # the J1 axis by exactly what J1 is about to turn, which leaves J4, J5
        # and J6 where they are (J5 only takes up the small pitch that J2 and
        # J3 add). Each such step says so in /ui/event_log. A rotation that
        # asks for yaw there has no answer without the sweep and is refused.
        # Away from the singularity nothing changes: full orientation.
        #
        # False refuses the translation instead, like any other step that
        # needs the sweep.
        self.declare_parameter("jog_free_yaw_at_singularity", True)
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])

        g = self.get_parameter
        self._group = g("group_name").value
        self._base = g("base_frame").value
        self._tip = g("tip_frame").value
        self._plan_time = g("planning_time").value
        self._plan_attempts = g("planning_attempts").value
        self._def_vel = g("default_velocity_scaling").value
        self._def_acc = g("default_acceleration_scaling").value
        self._jog_v = g("jog_max_joint_speed").value
        self._jog_a = g("jog_max_joint_accel").value
        self._jog_min_dt = g("jog_min_duration").value
        self._jog_linger = g("jog_idle_timeout").value
        # Solo lo usaba _warn_near_axis, congelado. Se deja LEIDO para que el
        # parametro siga existiendo y una configuracion que lo traiga no falle
        # al arrancar por un parametro que nadie declara.
        self._jog_min_r = g("jog_min_radius").value
        self._jog_axis_cos = math.cos(math.radians(g("jog_axis_tol_deg").value))
        self._jog_axis_dist = g("jog_axis_dist").value
        self._jog_max_jump = g("jog_max_joint_jump").value
        self._jog_jump_per_m = g("jog_max_joint_jump_per_m").value
        self._jog_jump_per_rad = g("jog_max_joint_jump_per_rad").value
        self._jog_free_yaw = bool(g("jog_free_yaw_at_singularity").value)
        self._urdf = {}
        self._fin = ExecutionState.ENDED_NONE
        # El punto intermedio del arco de la meta en curso. Se resuelve al
        # decidir el destino -- que es donde se conoce el pose -- y lo lee el
        # planificador. El nodo atiende una meta cada vez, asi que no hay dos
        # arcos vivos a la vez; igual que _jog_why.
        self._arco = None
        self._hombro = None
        self._alcance = 0.0
        self._joint_names = list(g("joint_names").value)

        cb = ReentrantCallbackGroup()

        # --- state read from elsewhere ---
        self._state = None            # last SystemState; None until one arrives
        self._joints = {}             # name -> position, from /joint_states
        self._lock = threading.Lock()

        # A jog step in flight. Steps that arrive meanwhile are DROPPED, never
        # queued: a queue would keep the arm moving after the stick is released,
        # which is exactly the failure incremental jogging exists to avoid.
        self._jog_busy = False
        self._jog_dropped = 0
        self._jog_deadline = 0.0
        self._jog_complaint = 0.0
        self._jog_why = ""
        # Verdadero cuando el paso no se hace por lo que moveria, no porque no
        # se pudiera calcular. Entonces _jog_why es ya la frase entera, "jog
        # rechazado: ...", y no se envuelve en "no se pudo calcular": no es eso, y
        # lo que el operador tiene que leer es por que no se hace.
        self._jog_rechazo = False
        # A step that goes ahead but not quite as asked -- the yaw let go at
        # the wrist singularity -- leaves its notice here for _run_jog, which
        # logs it under the same 2 s brake as the complaints, on a clock of
        # its own so that neither kind hides the other.
        self._jog_aviso = ""
        self._jog_aviso_t = 0.0

        # What the arm is doing, and the lock that makes only one thing do it.
        # This is the mutual exclusion the whole node hangs on: a claim decides
        # whether a request runs at all, and it is taken here rather than read
        # from /system_state because a topic is always a message out of date.
        self._activity = ExecutionState.ACTIVITY_NONE
        self._activity_detail = ""
        self._activity_lock = threading.Lock()

        # The move_group or sequence goal currently executing, so that stop can
        # cancel the trajectory in flight instead of waiting for it to end.
        self._inflight = None

        # LA RESPUESTA QUE SE ESTA ESPERANDO, para no esperarla para siempre.
        # El resultado de una meta o la respuesta de tool_manager no llegan
        # nunca si el proceso que tenia que darlas murio: el cliente de rclpy no
        # ve irse al servidor, y el nodo se quedaba con la meta "en curso",
        # motion_active en verdadero, el modo en MOVE o AUTO y Cerrar rechazado
        # hasta reiniciarlo a mano. Aqui va el future, como saber si su
        # servidor sigue ahi, a quien se espera y desde cuando falta;
        # _vigilar_espera lo mira con cada latido y se rinde pasado el plazo.
        #
        # Dos segundos de PARED, no del reloj del nodo: miden cuanto lleva el
        # servidor sin aparecer en el grafo, y un Gazebo pausado no los debe
        # congelar. Bastan para que un parpadeo del descubrimiento no tire una
        # meta sana.
        #
        # Y el servidor que cuenta es EL QUE RECIBIO LA META, no uno cualquiera
        # con ese nombre (ver _mismo_servidor). Medido: link_manager relanza
        # move_group y el nuevo sirve /move_action 3,3 s despues de matar al
        # viejo, solo un segundo mas tarde que este plazo. Con
        # server_is_ready() a secas, el nuevo taparia al muerto y la meta
        # volveria a quedarse colgada; el nuevo no sabe nada de ella.
        self._espera = None
        self._espera_lock = threading.Lock()
        self._plazo_servidor = 2.0      # [s]

        self.create_subscription(SystemState, "/system_state", self._on_state, 10,
                                 callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=cb)
        self.create_subscription(JogStep, "/jog_step", self._on_jog, 10,
                                 callback_group=cb)

        # El modelo, de la misma fuente que usa el planificador. Aqui hacen
        # falta los EJES de las juntas, no solo los topes: unos ejes copiados a
        # mano en un parametro se quedan viejos el dia que alguien toca el
        # modelo, y el sintoma seria un jog que gira sobre otra cosa.
        self.create_subscription(
            String, "/robot_description", self._on_urdf,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE),
            callback_group=cb)

        # TF gives the live TCP pose, and it is also what makes the tool frame
        # usable as a jog reference: fitting a different tool publishes a
        # different frame, and the maths below follows it with no code change.
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._exec_pub = self.create_publisher(ExecutionState, "/execution_state", 10)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)

        self._move_client = ActionClient(self, MoveGroup, "/move_action",
                                         callback_group=cb)
        self._traj_client = ActionClient(self, FollowJointTrajectory,
                                         g("controller_action").value,
                                         callback_group=cb)
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik",
                                             callback_group=cb)

        self._seq_client = ActionClient(self, MoveGroupSequence,
                                        "/sequence_move_group", callback_group=cb)
        self._route_client = self.create_client(LoadRoute, "/route_manager/load_route",
                                                callback_group=cb)
        self._tool_client = self.create_client(ToolCommand, "/tool_manager/command",
                                               callback_group=cb)

        # Latched, and published once at startup. It is a STATE, and a state
        # that only speaks when it changes leaves whoever arrives later with
        # nothing: a transport panel opened while the arm is idle was blank
        # until somebody happened to run a route.
        self._playback_pub = self.create_publisher(
            PlaybackState, "/playback_state",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))

        self._server = ActionServer(
            self, MoveToPosition, "move_to_position",
            execute_callback=self._execute_goal,
            goal_callback=self._accept_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb)
        self._route_server = ActionServer(
            self, ExecuteRoute, "execute_route",
            execute_callback=self._execute_route,
            goal_callback=self._accept_route,
            cancel_callback=self._on_cancel,
            callback_group=cb)
        self.create_service(SetPlayback, "~/set_playback", self._srv_playback,
                            callback_group=cb)

        # Playback state, shared with whoever is watching. PAUSED still counts as
        # motion in progress: the route is loaded and holding its place.
        self._pb_state = PlaybackState.STATE_IDLE
        self._pb_route = ""
        self._pb_index = 0
        self._pb_total = 0
        self._pb_laps = 0
        self._pb_stop = False
        self._pb_paused = threading.Event()
        self._pb_paused.set()          # set = running, clear = paused

        self._hb = Heartbeat(self, callback_group=cb)

        self._publish_activity()
        self._publish_playback()
        self.create_timer(1.0, self._publish_activity, callback_group=cb)
        # Fast enough that letting go of the stick feels immediate, cheap enough
        # to leave running: it does nothing unless a jog is expiring.
        self.create_timer(0.1, self._expire_jog, callback_group=cb)
        self._log(EventLog.LEVEL_INFO, "motion_controller ready")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_state(self, msg: SystemState):
        previous = self._state
        self._state = msg

        # An estop that waits for the current motion to finish is not an estop.
        # Authority is also rechecked between route segments, but a segment can
        # be seconds long and a goal longer, so the edge is acted on here.
        #
        # On a PHYSICAL estop the arm has already stopped by the time this
        # arrives -- the button is resolved in firmware, without ROS. Sending the
        # order anyway is harmless and keeps one path for both cases; what
        # matters is that whatever was running is abandoned rather than resumed
        # when the arm comes back.
        # Not every alarm stops what is running. A BLOCK refuses new work and
        # lets the current segment finish -- tool_manager dying mid-route does
        # not justify clamping the arm somewhere between two taught points --
        # while a HALT means the position can no longer be trusted and the arm
        # stops where it is. mode_manager already withdrew the permission
        # either way, so the route ends at its next boundary regardless.
        alarm_halts = (msg.mode == SystemState.MODE_ALARM
                       and msg.alarm_severity in (SystemState.SEVERITY_HALT,
                                                  SystemState.SEVERITY_DEENERGISE))
        halted = msg.estop_latched or alarm_halts
        was = previous is not None and (
            previous.estop_latched
            or (previous.mode == SystemState.MODE_ALARM
                and previous.alarm_severity in (SystemState.SEVERITY_HALT,
                                                SystemState.SEVERITY_DEENERGISE)))
        if halted and not was and self._activity != ExecutionState.ACTIVITY_NONE:
            self._pb_stop = True
            self._pb_paused.set()
            self._interrupt()
            self._log(EventLog.LEVEL_WARN,
                      "paro de emergencia: se abandona lo que estaba corriendo")

    def _on_joints(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos

    def _current_positions(self):
        with self._lock:
            if not all(n in self._joints for n in self._joint_names):
                return None
            return [self._joints[n] for n in self._joint_names]

    # ------------------------------------------------------------------
    # Who has the arm
    # ------------------------------------------------------------------
    def _claim(self, activity: int, detail: str = "") -> bool:
        """Take the arm for this activity. False if something else has it.

        Claiming and checking happen under one lock, which is the point: two
        goals arriving in the same instant would both read allow_goal as true
        from /system_state and both start planning. Only the node that executes
        can settle that, and only atomically.
        """
        with self._activity_lock:
            if self._activity not in (ExecutionState.ACTIVITY_NONE, activity):
                return False
            changed = (self._activity != activity or self._activity_detail != detail)
            self._activity = activity
            self._activity_detail = detail
        if changed:
            self._publish_activity()
        return True

    def _release(self):
        """Hand the arm back. mode_manager returns the system to its base state."""
        with self._activity_lock:
            if self._activity == ExecutionState.ACTIVITY_NONE:
                return
            self._activity = ExecutionState.ACTIVITY_NONE
            self._activity_detail = ""
        self._publish_activity()

    def _expire_jog(self):
        """Drop the JOG state once the stick has been quiet long enough.

        A jog is a stream of increments, not one motion, so it has no natural
        end to report. The quiet period is what distinguishes a released stick
        from the gap between two steps, and it is why letting go produces one
        transition back to IDLE instead of one per increment.
        """
        if self._activity != ExecutionState.ACTIVITY_JOG or self._jog_busy:
            return
        # Wall clock, deliberately, not the node clock. This measures how long
        # a hand has been off a stick, which has nothing to do with simulation
        # time: under use_sim_time a paused Gazebo would freeze the deadline and
        # leave the system reporting JOG for as long as the pause lasted.
        if time.monotonic() < self._jog_deadline:
            return
        self._release()

    # ------------------------------------------------------------------
    # Authority
    # ------------------------------------------------------------------
    def _permitted(self, what: str):
        """Return None if allowed, else why not. Absence of state is a refusal:
        without mode_manager there is no authority, and no authority means no
        motion rather than free motion."""
        st = self._state
        if st is None:
            return "no system state yet: is mode_manager running?"
        if getattr(st, f"allow_{what}"):
            return None
        if st.mode == SystemState.MODE_ALARM:
            return f"alarm active: {st.alarm_detail or 'fault'}"
        if st.estop_latched:
            return "estop latched"
        return f"{what} not allowed in the current mode"

    # ------------------------------------------------------------------
    # MoveToPosition
    # ------------------------------------------------------------------
    def _accept_goal(self, goal):
        why = self._permitted("goal")
        if why:
            self._log(EventLog.LEVEL_WARN, f"goal refused: {why}")
            return GoalResponse.REJECT
        if not self._claim(ExecutionState.ACTIVITY_GOAL, "goal"):
            self._log(EventLog.LEVEL_WARN, "goal refused: the arm is already busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_goal(self, handle):
        req = handle.request
        result = MoveToPosition.Result()
        self._pb_stop = False
        self._pb_paused.set()
        self._arco = None
        try:
            targets = await self._resolve_targets(req, result)
            if targets is None:
                # SE DICE. Antes se abortaba en silencio: el registro enseniaba
                # "yendo a ..." y a continuacion el modo pasaba a ARRIVED sin
                # que el brazo se hubiera movido, que desde la pantalla se lee
                # como que llego. El unico sitio donde estaba el motivo era el
                # resultado de la accion, que nadie mira.
                handle.abort()
                self._fin = ExecutionState.ENDED_UNREACHABLE
                self._log(EventLog.LEVEL_WARN, result.message)
                return result

            fb = MoveToPosition.Feedback()
            fb.phase = MoveToPosition.Feedback.PHASE_PLANNING
            handle.publish_feedback(fb)

            # A goal has no segment boundary to pause at, so pausing one cancels
            # the trajectory and holds where the arm stopped; play replans from
            # there to the same target. That is why this is a loop rather than a
            # single call, and why resuming is a fresh plan and not a resumed
            # one: the arm is no longer where the original plan assumed.
            while True:
                ok, code, detail = await self._plan_and_move(req, targets)
                if ok or detail != "preempted":
                    break
                if self._pb_stop or handle.is_cancel_requested:
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "stopped"
                    break
                if self._pb_paused.is_set():
                    # Preempted by neither pause nor stop: somebody else
                    # cancelled it, and retrying would fight them.
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "cancelled"
                    break
                self._log(EventLog.LEVEL_INFO, "paused; play replans from here")
                self._pb_paused.wait()
                if self._pb_stop:
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "stopped"
                    break

            result.success = ok
            result.error_code = self._blame(code)
            result.message = detail
            result.final_joint_positions = self._current_positions() or []
            if ok:
                handle.succeed()
                self._fin = ExecutionState.ENDED_OK
                self._log(EventLog.LEVEL_INFO, "goal reached")
            else:
                handle.abort()
                self._fin = (ExecutionState.ENDED_CANCELLED
                             if code == MoveToPosition.Result.ERROR_CANCELLED
                             else ExecutionState.ENDED_FAILED)
                self._log(EventLog.LEVEL_WARN, f"goal failed: {detail}")
            return result
        finally:
            self._pb_paused.set()
            self._release()

    def _blame(self, code):
        """Report an estop as an estop.

        A goal killed by one fails as ERROR_CANCELLED or ERROR_EXECUTION_FAILED
        otherwise, which reads as a fault in the motion and sends whoever is
        debugging it to look at the planner. The constant existed from the
        start and nothing ever set it.
        """
        st = self._state
        if code != MoveToPosition.Result.ERROR_NONE and st is not None \
                and st.estop_latched:
            return MoveToPosition.Result.ERROR_ESTOP
        return code

    async def _resolve_targets(self, req, result):
        """Every target type becomes joint values before planning.

        Doing the IK here rather than handing MoveIt a pose constraint keeps one
        execution path, and it makes an unreachable pose report ERROR_IK_FAILED
        instead of the generic no-plan that a pose constraint would return."""
        if req.target_type == MoveToPosition.Goal.TARGET_JOINTS:
            if len(req.joint_positions) != len(self._joint_names):
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = (f"expected {len(self._joint_names)} joint values, "
                                  f"got {len(req.joint_positions)}")
                return None
            return list(req.joint_positions)

        if req.target_type == MoveToPosition.Goal.TARGET_POSE:
            pose = self._pose_in_cartesian(req)
            if pose is not None and not self._completar_pose(req, pose):
                result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                result.message = "no hay lectura del TCP de la que copiar"
                return None
            if pose is None:
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = f"unknown coordinate system {req.coordinates}"
                return None
            joints = await self._solve_ik(pose)
            if joints is None:
                # Conservando lo que no se pidio no sale. Se prueba a cederlo,
                # que es lo que se pidio de verdad: el punto.
                joints, nota, motivo = await self._acercarse(req, pose)
                if joints is None:
                    result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                    result.message = motivo
                    return None
                self._log(EventLog.LEVEL_WARN, nota)

            # EL ARCO, DESPUES DE SABER QUE SE LLEGA. Primero se comprueba el
            # destino y luego como ir: al reves, un punto inalcanzable se
            # reportaria como un problema de radio.
            if req.path_type == MoveToPosition.Goal.PATH_CIRC:
                # CONGELADO, igual que en input_router: llegar aqui significa
                # que alguien manda la accion a mano. Se rechaza diciendolo en
                # vez de planificar un arco que en la mitad de las posturas no
                # sale. Todo lo de debajo se queda: esta probado y vuelve entero.
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = "el arco esta congelado; usa ptp o lin"
                return None
                desde = self._tcp_pose()
                if desde is None:
                    result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                    result.message = "no hay lectura del TCP para empezar el arco"
                    return None
                medio, mal, nota = punto_intermedio(
                    [desde.position.x, desde.position.y, desde.position.z],
                    [pose.pose.position.x, pose.pose.position.y,
                     pose.pose.position.z],
                    req.arc_sweep, req.arc_tilt, req.arc_clockwise)
                if medio is None:
                    result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                    result.message = mal
                    return None
                if nota:
                    # El arco sale, pero no exactamente como se pidio. Callarlo
                    # dejaria un plano distinto del que se escribio sin que nada
                    # lo dijera.
                    self._log(EventLog.LEVEL_WARN, nota)
                self._arco = medio
            return joints

        if req.target_type == MoveToPosition.Goal.TARGET_WAYPOINT:
            joints = await self._waypoint_joints(req.waypoint_name)
            if joints is None:
                result.error_code = MoveToPosition.Result.ERROR_UNKNOWN_WAYPOINT
                result.message = f"no reachable waypoint named '{req.waypoint_name}'"
                return None
            return joints

        result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
        result.message = f"unknown target type {req.target_type}"
        return None

    async def _waypoint_joints(self, name):
        """Find a taught point, named `route/point`.

        The route is REQUIRED, and a bare point name resolves to nothing: two
        routes may each have a `p1`, and picking one of them would be a guess
        that looks like a feature until the day it picks wrong.

        Only taught points resolve this way. A programmed one is a pose against
        a work frame, and answering it here would mean guessing which frame the
        caller meant."""
        if "/" in name:
            route_name, point_name = name.split("/", 1)
        else:
            route_name, point_name = "", name
        if not route_name or not self._route_client.wait_for_service(timeout_sec=2.0):
            return None
        req = LoadRoute.Request()
        req.route_name = route_name
        res = await self._route_client.call_async(req)
        if res is None or not res.success:
            return None
        for s in res.steps:
            if (s.kind == RouteStep.KIND_MOVE and s.point.name == point_name
                    and s.point.target_kind == Waypoint.TARGET_JOINTS):
                return list(s.point.joint_positions)
        return None

    def _pose_in_cartesian(self, req):
        """Rewrite the goal pose in cartesian coordinates.

        A destination is a point; the coordinate system only decides which three
        numbers were convenient to type. Converting here means the rest of the
        node has one kind of pose to deal with.

        Curvilinear coordinates are about the base, so the frame is forced to it:
        a radius measured from the tool would not be the radius anyone meant."""
        if req.coordinates == MoveToPosition.Goal.COORD_CARTESIAN:
            return req.pose

        # req.pose es un PoseStamped, asi que los numeros estan un nivel mas
        # adentro. Esto decia `req.pose.position` y reventaba con AttributeError
        # en cuanto alguien pedia una meta curvilinea: nadie lo hacia -- las
        # rutas traen puntos ensenados y la pantalla no tenia por donde pedirlo
        # -- asi que la rama entera era codigo muerto y el fallo no se veia.
        # CONGELADO con las conversiones (ver la cabecera del bloque, arriba).
        # Se devuelve None, que el llamante ya traduce a "unknown coordinate
        # system": una meta curvilinea se RECHAZA, no se calcula a medias.
        return None
        # p = req.pose.pose.position
        # if req.coordinates == MoveToPosition.Goal.COORD_CYLINDRICAL:
        #     xyz = cyl_to_cart(p.x, p.y, p.z)          # rho, phi, z
        # elif req.coordinates == MoveToPosition.Goal.COORD_SPHERICAL:
        #     xyz = sph_to_cart(p.x, p.y, p.z)          # r, theta, phi
        # else:
        #     return None
        #
        # Va comentado ENTERO, y no solo las conversiones. Dejar vivo lo que USA
        # `xyz` mientras lo que lo ASIGNA esta comentado deja un NameError
        # esperando al que descongele esto quitando el `return None` de arriba:
        # no lo ve nadie hasta ese dia, y ese dia parece que la culpa es suya.
        #
        # out = PoseStamped()
        # out.header.frame_id = self._base
        # out.header.stamp = req.pose.header.stamp
        # out.pose.position.x, out.pose.position.y, out.pose.position.z = (
        #     float(v) for v in xyz)
        # out.pose.orientation = req.pose.pose.orientation
        # return out

    async def _solve_ik(self, pose_stamped: PoseStamped, plazo=1.0):
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            return None
        seed = self._current_positions()
        if seed is None:
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        # Los tanteos del diagnostico van con menos plazo: son muchos, corren
        # despues de un fracaso y solo tienen que contestar si o no.
        req.ik_request.timeout = Duration(sec=int(plazo),
                                          nanosec=int((plazo % 1) * 1e9))
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed

        res = await self._ik_client.call_async(req)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            return None
        return [got[n] for n in self._joint_names]

    def _muneca_singular(self):
        """La junta que hay que sacar de cero, o None si la muneca esta bien.

        Dos juntas con el eje paralelo son, para lo que importa, una sola: la
        muneca pierde un grado de libertad y la cinematica inversa se queda sin
        solucion fiable justo ahi. La que deshace el enredo es la que va entre
        las dos, que es la que las separa al girar.

        Se mira asi y no comprobando "J5 en cero" porque lo que hace la
        singularidad es el paralelismo, no un numero concreto: si algun dia el
        modelo cambia, esto sigue siendo verdad y una comparacion contra cero no.
        """
        if not self._urdf:
            return None
        punta = self._tcp_pose()
        if punta is None:
            return None
        p_tcp = np.array([punta.position.x, punta.position.y, punta.position.z])

        ejes, pasa = [], []
        for nombre in self._joint_names:
            datos = self._urdf.get(nombre)
            if datos is None or datos["hijo"] is None:
                return None
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base, datos["hijo"], rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.2))
            except TransformException:
                return None
            eje = quat_to_matrix(tf.transform.rotation) @ datos["eje"]
            ejes.append(eje)
            # Si el eje pasa por la punta, girar esa junta no la mueve de sitio.
            # Es lo que separa las juntas de MUNECA de las del brazo.
            d = p_tcp - np.array([tf.transform.translation.x,
                                  tf.transform.translation.y,
                                  tf.transform.translation.z])
            pasa.append(float(np.linalg.norm(d - np.dot(d, eje) * eje))
                        <= self._jog_axis_dist)

        # NO BASTA CON QUE DOS EJES SEAN PARALELOS. En este brazo J2, J3 y J5 son
        # todas de cabeceo y se ponen paralelas constantemente sin que eso sea
        # una singularidad: mueven la punta de sitio, asi que siguen aportando.
        # La que duele es la de la MUNECA, dos giros de herramienta sobre la
        # misma recta, y lo que los distingue es que su eje pasa por la punta.
        for i in range(len(ejes)):
            j = i + 2
            if (j < len(ejes) and pasa[i] and pasa[j]
                    and abs(float(np.dot(ejes[i], ejes[j]))) > self._jog_axis_cos):
                return self._joint_names[i + 1]
        return None

    def _restriccion_arco(self, medio):
        """El punto intermedio, en la forma en la que Pilz lo espera.

        No viaja como un campo propio sino dentro de `path_constraints`, con el
        nombre "interim" diciendo que es un punto por el que se pasa y no el
        centro. Es la unica manera de darselo, y sin el CIRC se rechaza: es lo
        que le faltaba al CIRC de las rutas, que nombraba el planificador y
        nunca le mandaba el punto.
        """
        c = Constraints()
        c.name = "interim"
        pc = PositionConstraint()
        pc.header.frame_id = self._base
        pc.link_name = self._tip
        pose = Pose()
        pose.position.x = float(medio[0])
        pose.position.y = float(medio[1])
        pose.position.z = float(medio[2])
        pose.orientation.w = 1.0
        pc.constraint_region.primitive_poses = [pose]
        pc.weight = 1.0
        c.position_constraints = [pc]
        return c

    async def _plan_and_move(self, req, targets):
        if not self._move_client.wait_for_server(timeout_sec=3.0):
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group not available"

        goal = MoveGroup.Goal()
        goal.request.group_name = self._group
        goal.request.num_planning_attempts = self._plan_attempts
        goal.request.allowed_planning_time = self._plan_time
        goal.request.max_velocity_scaling_factor = req.velocity_scaling or self._def_vel
        goal.request.max_acceleration_scaling_factor = (
            req.acceleration_scaling or self._def_acc)

        c = Constraints()
        for name, pos in zip(self._joint_names, targets):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints = [c]

        # EL TIPO DE CAMINO SE HONRA. Antes no: `cartesian_path` lo ponia
        # input_router y aqui no lo leia nadie, asi que "recto" planificaba libre
        # y el registro decia lo contrario. PTP se deja al planificador de
        # siempre; recto y arco son de Pilz, que es quien sabe de rectas y
        # circunferencias en el espacio de la herramienta.
        if req.path_type in (MoveToPosition.Goal.PATH_LIN,
                             MoveToPosition.Goal.PATH_CIRC):
            goal.request.pipeline_id = "pilz_industrial_motion_planner"
            goal.request.planner_id = (
                "LIN" if req.path_type == MoveToPosition.Goal.PATH_LIN else "CIRC")
        if req.path_type == MoveToPosition.Goal.PATH_CIRC:
            goal.request.path_constraints = self._restriccion_arco(self._arco)

        goal.planning_options.plan_only = False

        listo = self._mismo_servidor("/move_action", self._move_client)
        try:
            handle = await self._esperar(
                self._move_client.send_goal_async(goal), listo, "move_group")
        except ServidorPerdido as exc:
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, str(exc)
        if not handle.accepted:
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group rejected the goal"

        # Kept where pause and stop can reach it. Without this they could only
        # take effect once the trajectory ended, which for a single goal means
        # "stop when you arrive" and is not a stop at all.
        self._inflight = handle
        try:
            res = await self._esperar(handle.get_result_async(), listo, "move_group")
        except ServidorPerdido as exc:
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, str(exc)
        finally:
            self._inflight = None
        val = res.result.error_code.val
        if val == MoveItErrorCodes.SUCCESS:
            return True, MoveToPosition.Result.ERROR_NONE, "goal reached"
        if val == MoveItErrorCodes.PREEMPTED:
            # Cancelled by us. The caller decides whether that was a pause to
            # replan from or a stop to give up on.
            return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
        # SIN CINEMATICA NO ES LO MISMO QUE SIN SITIO. Que la IK se quede sin
        # solucion en algun punto del camino y que el camino pida a una junta mas
        # de lo que da son fallos distintos y se arreglan de otra manera, pero
        # MoveIt los devuelve como "no se pudo planificar". Mandar a bajar el
        # barrido cuando lo que estorba es la postura es mandar a probar en
        # balde: con un barrido de 30 grados el arco ya es casi una recta.
        if (val == MoveItErrorCodes.NO_IK_SOLUTION
                and req.path_type != MoveToPosition.Goal.PATH_PTP):
            culpable = self._muneca_singular()
            if culpable:
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        f"no hay cinematica en algun punto del camino: {culpable} "
                        "esta en cero y ahi la muneca pierde un eje. Sacala de "
                        "cero y repite")
            return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                    "no hay cinematica en algun punto del camino; prueba otro "
                    "plano o otro destino")

        if val in (MoveItErrorCodes.PLANNING_FAILED,
                   MoveItErrorCodes.INVALID_MOTION_PLAN,
                   MoveItErrorCodes.NO_IK_SOLUTION):
            # CON UN CAMINO IMPUESTO, EL DESTINO NO ES LA CULPA. Ya se comprobo
            # antes que se alcanza; lo que no cabe es la forma de llegar. Recto y
            # arco no buscan alternativas -- esa rigidez es para lo que se piden
            # -- asi que lo util es decir que se puede soltar: la velocidad, el
            # radio, o el camino entero.
            if req.path_type == MoveToPosition.Goal.PATH_LIN:
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        "el camino recto no cabe; usa camino libre")
            if req.path_type == MoveToPosition.Goal.PATH_CIRC:
                # Bajar el barrido abre el radio, que es lo que descarga las
                # juntas. Y si se iba por el lado largo, el corto es la otra
                # salida; si ya se iba por el corto, ofrecerlo no seria una
                # salida sino dar vueltas.
                salida = ("baja el barrido o ve por el lado corto"
                          if req.arc_sweep > math.pi else "baja el barrido")
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        f"el arco no cabe; {salida}")
            return False, MoveToPosition.Result.ERROR_NO_PLAN, f"planning failed ({val})"
        return (False, MoveToPosition.Result.ERROR_EXECUTION_FAILED,
                f"execution failed ({val})")


    # ------------------------------------------------------------------
    # Routes
    # ------------------------------------------------------------------
    def _accept_route(self, goal):
        why = self._permitted("route")
        if why:
            self._log(EventLog.LEVEL_WARN, f"route refused: {why}")
            return GoalResponse.REJECT
        if self._pb_state != PlaybackState.STATE_IDLE:
            self._log(EventLog.LEVEL_WARN, "a route is already loaded")
            return GoalResponse.REJECT
        if not self._claim(ExecutionState.ACTIVITY_ROUTE, goal.route_name):
            self._log(EventLog.LEVEL_WARN, "route refused: the arm is already busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_route(self, handle):
        req = handle.request
        result = ExecuteRoute.Result()
        self._pb_stop = False
        self._pb_paused.set()
        t0 = self.get_clock().now()

        try:
            steps = await self._fetch_route(req.route_name, result)
            if steps is None:
                handle.abort()
                return result

            # Resolve every move to joint values BEFORE starting. A route that
            # cannot be flown should say so up front, with all its bad points at
            # once, instead of stopping halfway through and being discovered one
            # failure per run.
            resolved, bad = await self._resolve_steps(steps)
            if bad:
                result.success = False
                result.error_code = ExecuteRoute.Result.ERROR_NO_PLAN
                result.message = ("route cannot be flown: " + "; ".join(bad))
                self._log(EventLog.LEVEL_ERROR, result.message)
                handle.abort()
                return result

            self._pb_route = req.route_name
            self._pb_total = sum(1 for s in steps if s.kind == RouteStep.KIND_MOVE)
            self._pb_laps = 0
            self._set_playback(PlaybackState.STATE_PLAYING)

            laps = 0
            while True:
                ok, msg, idx = await self._run_once(handle, steps, resolved, req)
                if not ok:
                    result.success = False
                    result.message = msg
                    result.failed_at_index = idx
                    st = self._state
                    result.error_code = (
                        ExecuteRoute.Result.ERROR_ESTOP
                        if st is not None and st.estop_latched
                        else ExecuteRoute.Result.ERROR_CANCELLED if self._pb_stop
                        else ExecuteRoute.Result.ERROR_EXECUTION_FAILED)
                    handle.abort()
                    return result
                laps += 1
                self._pb_laps = laps
                if not req.loop or self._pb_stop:
                    break

            result.success = True
            result.error_code = ExecuteRoute.Result.ERROR_NONE
            result.message = f"route '{req.route_name}' finished"
            result.points_completed = self._pb_total
            result.laps_completed = laps
            result.execution_time = (self.get_clock().now() - t0).nanoseconds / 1e9
            handle.succeed()
            self._log(EventLog.LEVEL_INFO, result.message)
            return result
        finally:
            self._set_playback(PlaybackState.STATE_IDLE)
            self._pb_route = ""
            self._pb_paused.set()
            self._release()

    async def _fetch_route(self, name, result):
        if not self._route_client.wait_for_service(timeout_sec=3.0):
            result.error_code = ExecuteRoute.Result.ERROR_UNKNOWN_ROUTE
            result.message = "route_manager is not running"
            return None
        req = LoadRoute.Request()
        req.route_name = name
        res = await self._route_client.call_async(req)
        if res is None or not res.success:
            result.error_code = ExecuteRoute.Result.ERROR_UNKNOWN_ROUTE
            result.message = res.message if res else "route_manager did not answer"
            return None
        if res.invalid_indices:
            result.error_code = ExecuteRoute.Result.ERROR_NO_PLAN
            result.message = ("route holds unusable steps: "
                              + "; ".join(res.invalid_reasons))
            return None
        if not res.steps:
            result.error_code = ExecuteRoute.Result.ERROR_EMPTY_ROUTE
            result.message = f"route '{name}' has no steps"
            return None
        return list(res.steps)

    async def _resolve_steps(self, steps):
        """Turn every move into joint values, carrying the inheritance forward.

        A point may leave out its position or its orientation, meaning "do not
        move" or "do not turn". The missing half comes from the PREVIOUS point
        rather than from the planner, so the same file flies the same way twice;
        letting the planner choose could reach a point with the tool rolled
        differently on another run."""
        resolved = {}
        bad = []

        pose = self._tcp_pose()          # where the arm is, for the first point
        if pose is None:
            return {}, ["no TF for the arm's current pose"]
        cur_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        cur_rot = quat_to_matrix(pose.orientation)

        for i, s in enumerate(steps):
            if s.kind != RouteStep.KIND_MOVE:
                continue
            w = s.point
            label = w.name or f"step {i}"

            if w.target_kind == Waypoint.TARGET_JOINTS:
                if len(w.joint_positions) != len(self._joint_names):
                    bad.append(f"'{label}': wrong number of joint values")
                    continue
                resolved[i] = list(w.joint_positions)
                # A taught point moves the arm somewhere this loop cannot know
                # without forward kinematics, so inheritance restarts from the
                # next pose the route states explicitly.
                continue

            pos = cur_pos if not w.has_position else self._point_position(w)
            rot = cur_rot if not w.has_orientation else rpy_to_matrix(
                w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z)
            if pos is None:
                bad.append(f"'{label}': unknown coordinate system")
                continue

            target = PoseStamped()
            target.header.frame_id = w.work_frame or self._base
            target.pose.position.x, target.pose.position.y, target.pose.position.z = (
                float(v) for v in pos)
            qx, qy, qz, qw = matrix_to_quat(rot)
            target.pose.orientation.x = qx
            target.pose.orientation.y = qy
            target.pose.orientation.z = qz
            target.pose.orientation.w = qw

            joints = await self._solve_ik(target)
            if joints is None:
                bad.append(f"'{label}': no IK solution")
                continue
            resolved[i] = joints
            cur_pos, cur_rot = pos, rot

        return resolved, bad

    def _point_position(self, w):
        """The point's position in cartesian, whatever system it was written in."""
        p = np.array([w.position.x, w.position.y, w.position.z])
        if w.coordinates == Waypoint.COORD_CARTESIAN:
            return p
        # CONGELADO con las conversiones. Un punto guardado en cyl/sph deja de
        # resolverse y la ruta que lo use se rechaza al cargarla, que es lo
        # correcto: mejor no salir que salir hacia otro sitio. Hoy no hay
        # ninguno guardado asi -- la pantalla no tenia por donde escribirlo.
        # if w.coordinates == Waypoint.COORD_CYLINDRICAL:
        #     return cyl_to_cart(p[0], p[1], p[2])
        # if w.coordinates == Waypoint.COORD_SPHERICAL:
        #     return sph_to_cart(p[0], p[1], p[2])
        return None

    @staticmethod
    def _segments(steps):
        """Cut the route at every tool action.

        Consecutive moves fly as one blended sequence; an action ends a segment
        because the arm has to be still for it."""
        out, run = [], []
        for i, s in enumerate(steps):
            if s.kind == RouteStep.KIND_TOOL:
                if run:
                    out.append(("move", run))
                    run = []
                out.append(("tool", [i]))
            else:
                run.append(i)
        if run:
            out.append(("move", run))
        return out

    async def _run_once(self, handle, steps, resolved, req):
        done = 0
        for kind, idx in self._segments(steps):
            if self._pb_stop or handle.is_cancel_requested:
                return False, "stopped", done

            # Pausing holds BETWEEN segments, not mid-trajectory: interrupting a
            # planned motion would leave the arm somewhere the plan never
            # described.
            self._pb_paused.wait()

            if self._permitted("route"):
                return False, "authority withdrawn mid-route", done

            if kind == "tool":
                s = steps[idx[0]]
                ok, msg = await self._do_tool(s)
                if not ok:
                    return False, msg, done
                continue

            ok, msg = await self._do_segment(steps, resolved, idx, req)
            if not ok:
                return False, msg, done
            done += len(idx)
            self._pb_index = done
            self._publish_playback()
            self._publish_route_feedback(handle, steps, idx[-1], done)

        return True, "", done

    async def _do_segment(self, steps, resolved, idx, req):
        if not self._seq_client.wait_for_server(timeout_sec=3.0):
            return False, "/sequence_move_group is not available"

        seq = MotionSequenceRequest()
        for n, i in enumerate(idx):
            s = steps[i]
            item = MotionSequenceItem()
            item.req.group_name = self._group
            item.req.allowed_planning_time = self._plan_time
            item.req.max_velocity_scaling_factor = (
                s.point.velocity_scaling or req.velocity_scaling or self._def_vel)
            item.req.max_acceleration_scaling_factor = (
                s.point.acceleration_scaling or req.acceleration_scaling or self._def_acc)
            item.req.planner_id = {RouteStep.MOTION_PTP: "PTP",
                                   RouteStep.MOTION_LIN: "LIN",
                                   RouteStep.MOTION_CIRC: "CIRC"}.get(s.motion_type, "PTP")
            item.req.pipeline_id = "pilz_industrial_motion_planner"

            c = Constraints()
            for name, pos in zip(self._joint_names, resolved[i]):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(pos)
                jc.tolerance_above = 0.005
                jc.tolerance_below = 0.005
                jc.weight = 1.0
                c.joint_constraints.append(jc)
            item.req.goal_constraints = [c]

            # Y EL PUNTO INTERMEDIO, si el tramo es un arco. Estaba en el mensaje
            # y route_manager lo leia del fichero, pero aqui no se mandaba: Pilz
            # recibia un CIRC sin por donde pasar y lo rechazaba, asi que ningun
            # arco de ninguna ruta ha llegado a volar.
            if s.motion_type == RouteStep.MOTION_CIRC:
                item.req.path_constraints = self._restriccion_arco(
                    [s.aux_position.x, s.aux_position.y, s.aux_position.z])

            # The LAST item of a sequence must not blend: there is no following
            # motion to blend into, and Pilz rejects the sequence if it does.
            item.blend_radius = 0.0 if n == len(idx) - 1 else float(s.blend_radius)
            seq.items.append(item)

        goal = MoveGroupSequence.Goal()
        goal.request = seq
        listo = self._mismo_servidor("/sequence_move_group", self._seq_client)
        try:
            gh = await self._esperar(
                self._seq_client.send_goal_async(goal), listo, "move_group")
        except ServidorPerdido as exc:
            return False, str(exc)
        if not gh.accepted:
            return False, "sequence rejected by move_group"

        self._inflight = gh
        try:
            res = await self._esperar(gh.get_result_async(), listo, "move_group")
        except ServidorPerdido as exc:
            return False, str(exc)
        finally:
            self._inflight = None
        val = res.result.response.error_code.val
        if val == MoveItErrorCodes.PREEMPTED:
            return False, "stopped"
        if val != MoveItErrorCodes.SUCCESS:
            return False, f"segment failed ({val})"
        return True, ""

    async def _do_tool(self, step):
        if not self._tool_client.wait_for_service(timeout_sec=3.0):
            return False, "tool_manager is not running"
        req = ToolCommand.Request()
        req.action = step.action
        req.value = step.value
        req.wait_for_completion = step.wait_for_completion
        # Con el mismo plazo que una meta: una accion que espera a la
        # herramienta puede durar, pero si tool_manager muere a mitad la
        # respuesta no llega nunca y la ruta se quedaria parada en este paso.
        try:
            res = await self._esperar(self._tool_client.call_async(req),
                                      self._tool_client.service_is_ready,
                                      "tool_manager")
        except ServidorPerdido as exc:
            return False, str(exc)
        if res is None:
            return False, "tool_manager did not answer"
        if not res.success:
            return False, res.message
        self._log(EventLog.LEVEL_INFO, f"tool: {res.message}")
        return True, ""

    # ------------------------------------------------------------------
    # Playback
    # ------------------------------------------------------------------
    def _srv_playback(self, req, res):
        """Play, pause and stop, for whatever is running.

        Deliberately not route-only. A single goal can take as long to cross the
        workspace as a short route, and an operator watching the arm head
        somewhere they did not intend should not have to know which of the two
        they started in order to stop it.
        """
        route = self._activity == ExecutionState.ACTIVITY_ROUTE
        running = route or self._activity == ExecutionState.ACTIVITY_GOAL

        if not running and req.command != SetPlayback.Request.CMD_STOP:
            res.success, res.message = False, "nothing is running"
            res.state = self._pb_state
            return res

        if req.command == SetPlayback.Request.CMD_PAUSE:
            self._pb_paused.clear()
            if route:
                # A route holds at the end of the segment in flight. Pilz plans
                # a blended run as ONE motion and reports no progress inside it,
                # so stopping partway through could not be resumed correctly:
                # nothing says which of its points are done. The real arm has no
                # such limit -- the firmware knows where it is in its own table
                # -- so this is the planner's constraint, not the arm's.
                self._set_playback(PlaybackState.STATE_PAUSED)
            else:
                # A goal has no point along the way to hold at, so it holds
                # where it is and play replans from there.
                self._interrupt()
            res.success, res.message = True, "paused"
        elif req.command == SetPlayback.Request.CMD_PLAY:
            self._pb_paused.set()
            if route:
                self._set_playback(PlaybackState.STATE_PLAYING)
            res.success, res.message = True, "playing"
        elif req.command == SetPlayback.Request.CMD_STOP:
            # Stop is an operating decision, not an estop: what was loaded is
            # dropped and the arm winds down, with no latch to clear. It takes
            # effect NOW, mid-trajectory, because an operator pressing stop does
            # not mean "stop at the next convenient point".
            self._pb_stop = True
            self._pb_paused.set()          # release a paused loop so it can exit
            self._interrupt()
            res.success, res.message = True, "stopping"
        else:
            res.success, res.message = False, f"unknown command {req.command}"
        res.state = self._pb_state
        return res

    def _on_cancel(self, handle):
        """Accept a cancel AND act on it.

        Accepting alone only lets the action report that it was cancelled; the
        coroutine is still blocked on a motion that has no reason to end early,
        so the arm would carry on to wherever it was going.
        """
        self._pb_stop = True
        self._pb_paused.set()
        self._interrupt()
        return CancelResponse.ACCEPT

    def _interrupt(self):
        """Stop what is running, now.

        It issues the order and no more. Bringing the arm down along a
        deceleration ramp is the DRIVER's job, and on this arm that means the
        firmware: it owns a playback clock it can scale from one to zero, which
        holds the programmed path exactly instead of braking off it.

        This node once built that ramp itself, as a JointTrajectory sent to the
        controller. It worked -- measured, a clean monotonic decay from 0.256
        rad/s to zero in 0.25 s -- and it was removed anyway, because it was
        code that could only ever run in the simulator. A ramp computed here
        extrapolates the current joint velocities and therefore leaves the path,
        so pausing needed a replan to resume, while the real arm resumes by
        letting its clock run again. Keeping it meant one behaviour in
        simulation and a different one on the bench, in the node whose whole
        purpose is to be the same in both.

        So the simulated arm stops abruptly: the controller holds position and
        Gazebo does the rest. That is honest about where the ramp lives rather
        than hiding a firmware responsibility inside the application layer. See
        commit 93e782f if the ramp is ever wanted back for a demonstration.
        """
        # "Hold where you are" is the stop order in the dialect this driver
        # speaks. One point, at the position the arm is at: no deceleration
        # profile, no limits, nothing this node has to know about how the arm
        # comes to rest. The driver decides that -- the JTC here, the firmware
        # and its playback clock on the real arm.
        #
        # It has to go as an ACTION goal, and that is not a style choice.
        # ros2_control's JTC ignores its topic interface while an action goal is
        # active, so the empty trajectory that normally means "stop" is dropped
        # on the floor mid-motion; only a new goal preempts the running one.
        #
        # And cancelling the planner is not enough on its own. Measured against
        # Gazebo, cancelling a /move_action goal does stop the arm, but
        # cancelling a /sequence_move_group goal does NOT: the route carried on
        # for six seconds, accelerating, and ended only when it ran out of
        # points. Pilz keeps feeding the controller regardless of the cancel.
        self._orden_de_parar()

        # SIN SERVIDOR NO HAY A QUIEN CANCELAR. Si move_group ya no esta, la
        # cancelacion sale hacia nadie y su respuesta, como el resultado, no
        # llega nunca: la espera se da por perdida aqui mismo en vez de dejar
        # que el plazo de _vigilar_espera la recoja segundos despues.
        if self._rendirse_si_no_hay_servidor(inmediato=True):
            return

        gh = self._inflight
        if gh is None:
            return
        try:
            gh.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warning(f"could not cancel the motion: {exc}")
        # Y SI ESTA PERO NO CONTESTA, tampoco se espera para siempre. Medido: un
        # SIGTERM a move_group con un tramo de Pilz en marcha lo deja colgado al
        # cerrarse, con el proceso vivo y su accion en el grafo, sin contestar
        # ni al resultado ni a la cancelacion. Ni link_manager ni el grafo lo
        # ven morir, y sin esto Parar -- o el paro -- no soltaba la ruta. Se
        # apunta cuando se pidio parar y _vigilar_espera se rinde pasado el
        # mismo plazo; la orden al controlador ya salio arriba.
        with self._espera_lock:
            if self._espera is not None and self._espera[4] is None:
                self._espera[4] = time.monotonic()

    def _orden_de_parar(self):
        """The hold goal of _interrupt, on its own: see the comments there.

        Apart so that a wait given up on can stop the arm without also
        cancelling on a server that is no longer there.
        """
        cur = self._current_positions()
        if cur is not None and self._traj_client.wait_for_server(timeout_sec=0.5):
            hold = JointTrajectory()
            hold.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in cur]
            pt.velocities = [0.0] * len(cur)
            pt.time_from_start = Duration(sec=0, nanosec=int(0.05 * 1e9))
            hold.points = [pt]
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = hold
            self._traj_client.send_goal_async(goal)

    # ------------------------------------------------------------------
    # Esperar a un servidor sin quedarse colgado
    # ------------------------------------------------------------------
    async def _esperar(self, future, listo, quien):
        """`await future`, pero con la espera a la vista de _vigilar_espera.

        `listo` dice si el servidor sigue en el grafo (server_is_ready de una
        accion, service_is_ready de un servicio) y `quien` es el nombre que
        sale en el fallo. Si el servidor falta mas de _plazo_servidor, el
        future se resuelve con ServidorPerdido y este await la lanza.

        Una espera cada vez, igual que _inflight: el nodo atiende una meta o
        una ruta a la vez, y dentro de ellas los pasos van uno tras otro.

        La entrada es [future, listo, quien, desde cuando falta el servidor,
        desde cuando se pidio parar]; las dos marcas, de time.monotonic().
        """
        with self._espera_lock:
            self._espera = [future, listo, quien, None, None]
        try:
            return await future
        finally:
            with self._espera_lock:
                if self._espera is not None and self._espera[0] is future:
                    self._espera = None

    def _mismo_servidor(self, accion, cliente):
        """Un `listo` para _esperar que solo vale el servidor que habia al empezar.

        Una accion se sirve publicando su `_action/status`, y cada publicador
        lleva un GID que no se repite entre procesos. Se apuntan los que hay
        antes de mandar la meta y la espera sigue viva mientras quede alguno de
        ellos: un move_group relanzado sirve el mismo nombre con otro GID, asi
        que no tapa al muerto.

        Si al empezar no hay ninguno a la vista -- el grafo va por detras de
        wait_for_server -- se queda en server_is_ready(), que es lo que hay.
        """
        tema = f"{accion}/_action/status"

        def gids():
            return {tuple(i.endpoint_gid)
                    for i in self.get_publishers_info_by_topic(tema)}

        antes = gids()
        if not antes:
            return cliente.server_is_ready
        return lambda: cliente.server_is_ready() and bool(antes & gids())

    def _vigilar_espera(self):
        """Dar por perdida la espera cuyo servidor lleva el plazo sin aparecer,
        o sin contestar a una parada.

        Va con el latido de _publish_activity, a 1 Hz: la meta muerta acaba
        entre dos y tres segundos despues de que el servidor salga del grafo.
        """
        self._rendirse_si_no_hay_servidor(inmediato=False)

    def _rendirse_si_no_hay_servidor(self, inmediato):
        """Resolver con ServidorPerdido la espera en curso si su servidor falta.

        Con `inmediato` basta con que falte ahora (una parada: nadie va a
        contestar la cancelacion); sin el, tiene que llevar _plazo_servidor
        faltando, o haber pasado ese plazo desde una parada sin respuesta.
        Devuelve True si la dio por perdida.
        """
        with self._espera_lock:
            esp = self._espera
            if esp is None:
                return False
            future, listo, quien, desde, parada = esp
            if future.done():
                return False
            ahora = time.monotonic()
            mudo = (not inmediato and parada is not None
                    and ahora - parada >= self._plazo_servidor)
            if not mudo:
                if listo():
                    esp[3] = None
                    return False
                if not inmediato:
                    if desde is None:
                        esp[3] = ahora
                        return False
                    if ahora - desde < self._plazo_servidor:
                        return False
            self._espera = None
            falta = 0.0 if desde is None else ahora - desde

        if mudo:
            motivo = f"{quien} no contesto a la parada"
            self._log(EventLog.LEVEL_ERROR,
                      f"{motivo} en {ahora - parada:.1f} s: se da por fallado")
        else:
            motivo = f"{quien} desaparecio"
            self._log(EventLog.LEVEL_ERROR,
                      f"{motivo} con la respuesta pendiente "
                      f"({falta:.1f} s sin el en el grafo): se da por fallado")
        # LA ORDEN DE PARAR, como cualquier parada. Sin move_group nadie vigila
        # la trayectoria que ya tenia el controlador, y el brazo seguiria hasta
        # el final de ella con el sistema diciendo que ya no hay movimiento.
        # Solo desde el latido: desde _interrupt la orden ya salio.
        if not inmediato:
            self._orden_de_parar()
        future.set_exception(ServidorPerdido(motivo))
        return True

    def _set_playback(self, state):
        self._pb_state = state
        self._publish_playback()

    def _playback_msg(self):
        m = PlaybackState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = self._pb_state
        m.route_name = self._pb_route
        m.current_index = self._pb_index
        m.total_points = self._pb_total
        m.laps_completed = self._pb_laps
        m.route_progress = (self._pb_index / self._pb_total) if self._pb_total else 0.0
        return m

    def _publish_playback(self):
        self._playback_pub.publish(self._playback_msg())

    def _publish_route_feedback(self, handle, steps, last_idx, done):
        fb = ExecuteRoute.Feedback()
        fb.playback = self._playback_msg()
        fb.current_name = steps[last_idx].point.name
        fb.phase = ExecuteRoute.Feedback.PHASE_EXECUTING
        fb.leg_progress = 1.0
        handle.publish_feedback(fb)

    # ------------------------------------------------------------------
    # Jog
    # ------------------------------------------------------------------
    def _on_jog(self, msg: JogStep):
        why = self._permitted("jog")
        if why:
            return                       # silent: the stick emits continuously

        if self._jog_busy:
            # Dropped on purpose. The stick keeps emitting, so the operator
            # never notices a missing step, and the arm cannot outrun the hand.
            self._jog_dropped += 1
            return

        if not self._claim(ExecutionState.ACTIVITY_JOG, "jog"):
            return                       # a goal or a route has the arm

        self._jog_deadline = time.monotonic() + self._jog_linger
        self._jog_busy = True
        threading.Thread(target=self._run_jog, args=(msg,), daemon=True).start()

    def _run_jog(self, msg: JogStep):
        try:
            targets = self._jog_targets(msg)
            if targets is None:
                # Throttled, because the stick emits continuously and a failing
                # jog would otherwise fill the log faster than it can be read.
                now = time.monotonic()
                if now - self._jog_complaint > 2.0:
                    self._jog_complaint = now
                    self._log(EventLog.LEVEL_WARN,
                              self._jog_why if self._jog_rechazo else
                              f"no se pudo calcular el jog ({self._jog_why})")
                return
            if self._jog_aviso:
                now = time.monotonic()
                if now - self._jog_aviso_t > 2.0:
                    self._jog_aviso_t = now
                    self._log(EventLog.LEVEL_WARN, self._jog_aviso)
            cur = self._current_positions() or targets
            reach = max((abs(t - c) for t, c in zip(targets, cur)), default=0.0)
            dt = self._jog_duration(reach)

            traj = JointTrajectory()
            traj.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in targets]
            sec = int(dt)
            pt.time_from_start = Duration(sec=sec, nanosec=int((dt - sec) * 1e9))
            traj.points = [pt]

            if not self._traj_client.wait_for_server(timeout_sec=1.0):
                return
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            future = self._traj_client.send_goal_async(goal)

            # Polled, never spun. rclpy.spin_until_future_complete() would add
            # this node to the GLOBAL executor while the MultiThreadedExecutor
            # in main() already owns it, and two executors competing for one
            # node's callbacks deadlock it. A single jog step spaced well apart
            # can survive that; a real stick burst wedges the node outright.
            # The executor thread completes the future either way, so waiting
            # for it is all this thread has to do.
            t0 = time.monotonic()
            while not future.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.01)

            # Y AHORA SE ESPERA A QUE TERMINE, no solo a que lo acepten.
            #
            # `send_goal_async` se completa cuando el controlador ADMITE la
            # trayectoria, que es casi al instante. Soltar aqui dejaba el
            # sistema diciendo JOG solo lo que durase el linger y volviendo a
            # REPOSO con el brazo todavia en marcha. Con incrementos de un
            # milimetro no se veia -- el movimiento acaba antes que el linger --
            # y con uno de cien saltaba a la vista.
            #
            # El limite es la duracion calculada mas un margen: si el resultado
            # no llega, se suelta igual. Un jog que se queda agarrado bloquea
            # todos los siguientes, y eso es peor que un cartel que se apaga
            # pronto.
            handle = future.result() if future.done() else None
            if handle is not None and getattr(handle, "accepted", False):
                resultado = handle.get_result_async()
                t1 = time.monotonic()
                while not resultado.done() and time.monotonic() - t1 < dt + 2.0:
                    time.sleep(0.01)
        finally:
            # Counted from the END of the step, not its start: the operator has
            # not let go until the arm has finished the increment they asked for.
            self._jog_deadline = time.monotonic() + self._jog_linger
            self._jog_busy = False

    def _jog_duration(self, reach):
        """How long the furthest joint needs, given the speed and acceleration.

        The shortest time that honours BOTH bounds, starting and ending at rest.
        Short moves never reach the speed limit and are ruled by acceleration
        alone; long ones cruise:

            d <= v^2/a     triangular    t = 2*sqrt(d/a)
            otherwise      trapezoidal   t = d/v + v/a

        This is a TIME, not a profile. Shaping the motion inside it belongs to
        the driver -- the controller here, the firmware on the real arm -- for
        the same reason the braking ramp was taken out of this node. What this
        must not do is hand the driver a deadline it can only meet by exceeding
        the limits, which is exactly what a fixed duration does.
        """
        v, a = max(self._jog_v, 1e-6), max(self._jog_a, 1e-6)
        if reach <= v * v / a:
            t = 2.0 * math.sqrt(reach / a)
        else:
            t = reach / v + v / a
        return max(t, self._jog_min_dt)

    def _jog_targets(self, msg: JogStep):
        """Joint values for one increment, resolved in the requested frame.

        A cartesian step that the IK CAN solve is still refused when the answer
        moves a joint further than the step deserves: the per-step bound grows
        with the size of the step (jog_max_joint_jump + per metre + per radian),
        and at a wrist singularity the two parallel wrist joints get the bare
        floor only. The refusal goes to /ui/event_log as "jog rechazado: ...".

        With the wrist straight a translation keeps pitch and roll and lets
        the yaw follow J1 (jog_free_yaw_at_singularity, see
        `_jog_muneca_recta`); away from it the orientation is kept whole. The
        joint jog is not touched by any of this -- it is the way out of the
        singularity.
        """
        self._jog_why = ""
        self._jog_rechazo = False
        self._jog_aviso = ""
        if msg.space == JogStep.SPACE_JOINT:
            cur = self._current_positions()
            if cur is None or len(msg.joint_delta) != len(cur):
                self._jog_why = "sin lecturas de junta, o el delta no cuadra"
                return None
            return [c + d for c, d in zip(cur, msg.joint_delta)]

        cur_pose = self._tcp_pose()
        if cur_pose is None:
            return None

        R = quat_to_matrix(cur_pose.orientation)
        cur = np.array([cur_pose.position.x, cur_pose.position.y,
                        cur_pose.position.z])
        d = np.array([msg.linear.x, msg.linear.y, msg.linear.z])
        dR = rpy_to_matrix(msg.angular.x, msg.angular.y, msg.angular.z)
        frame = msg.header.frame_id or self._base

        if msg.space in (JogStep.SPACE_CYLINDRICAL, JogStep.SPACE_SPHERICAL):
            # CONGELADO. input_router ya no ofrece ejes curvilineos, asi que
            # llegar aqui significa que alguien publica JogStep a mano. Se
            # rechaza diciendolo, en vez de tratarlo como cartesiano: un delta
            # en rho leido como un delta en x manda el brazo a otro sitio.
            self._jog_why = "las coordenadas curvilineas estan congeladas"
            return None
            # if frame != self._base:
            #     self.get_logger().warning(
            #         f"curvilinear jog asked for in '{frame}'; only "
            #         f"'{self._base}' makes sense", throttle_duration_sec=5.0)
            #     return None
            # new_pos = self._curvilinear_step(msg.space, cur, d)
            # if new_pos is None:
            #     return None
            # # Orientation always moves in the world frame here: the position
            # # convention is what changes between spaces, not the rotation.
            # new_rot = dR @ R
        elif frame == self._base:
            # Absolute: the delta is already world-aligned.
            new_pos = cur + d
            new_rot = dR @ R
        else:
            # Relative: carry the delta through the current orientation, which
            # is what makes jogging follow whatever tool is fitted.
            new_pos = cur + R @ d
            new_rot = R @ dR

        # ANTES DE LA IK: si esto es un giro puro sobre UN eje y ese eje es el
        # de una junta que pasa por el TCP, se resuelve girando esa junta.
        #
        # Se exige una sola componente angular a proposito. Un giro sobre un
        # eje de rpy suelto ES un giro sobre ese eje de la base, exactamente;
        # componiendo dos, el eje resultante ya no es la suma de los dos y el
        # atajo estaria girando sobre algo que no es lo que se pidio. Con dos
        # componentes se va por la IK, que es quien sabe componerlas.
        comp = [msg.angular.x, msg.angular.y, msg.angular.z]
        vivos = [k for k, v in enumerate(comp) if abs(v) > 1e-12]
        if len(vivos) == 1 and float(np.linalg.norm(d)) < 1e-12:
            eje = np.zeros(3)
            eje[vivos[0]] = math.copysign(1.0, comp[vivos[0]])
            if frame != self._base:
                eje = R @ eje
            atajo = self._jog_por_eje(eje, abs(comp[vivos[0]]), cur)
            if atajo == "sin_sitio":
                return None      # _jog_por_eje ya dijo por que
            if atajo is not None:
                return atajo

        # WITH THE WRIST STRAIGHT, THE PLANE: see `_jog_muneca_recta`. Off
        # the singularity the target orientation stays exactly as asked.
        culpable = self._muneca_singular()
        yaw = 0.0
        if culpable in self._joint_names:
            recta = self._jog_muneca_recta(culpable, cur, new_pos, R, new_rot)
            if recta is None:
                return None
            new_rot, yaw = recta

        target = PoseStamped()
        target.header.frame_id = self._base
        target.pose.position.x, target.pose.position.y, target.pose.position.z = new_pos
        qx, qy, qz, qw = matrix_to_quat(new_rot)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        if not self._ik_client.service_is_ready():
            self._jog_why = "/compute_ik no responde"
            return None
        future = self._ik_client.call_async(self._ik_request(target))
        # Polled rather than spun, for the same reason as the trajectory send
        # in _run_jog: this runs in a worker thread and the node already
        # belongs to the executor in main().
        t0 = time.monotonic()
        while not future.done() and time.monotonic() - t0 < 1.5:
            time.sleep(0.005)
        res = future.result()
        if res is None:
            self._jog_why = "/compute_ik no contesto a tiempo"
            return None
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            t = target.pose
            self._jog_why = (
                f"la IK no encontro solucion ({res.error_code.val}) para "
                f"({t.position.x:.4f}, {t.position.y:.4f}, {t.position.z:.4f}) "
                f"q=({t.orientation.x:.3f},{t.orientation.y:.3f},"
                f"{t.orientation.z:.3f},{t.orientation.w:.3f}) "
                f"marco={target.header.frame_id}")
            return None
        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            self._jog_why = "la IK devolvio juntas que no son las del brazo"
            return None
        objetivo = [got[n] for n in self._joint_names]

        # Y AHORA SE MIRA CUANTO SE MUEVE. Un jog es un incremento pequeno: la
        # solucion tiene que estar CERCA de donde esta el brazo. La IK de KDL no
        # busca la mas cercana, busca una cualquiera, y cerca de una
        # singularidad la familia de soluciones es infinita: medido contra este
        # brazo, un grado de RX en la postura de reposo devolvia J4 = -154 y
        # J6 = +155. La rotacion sale, pero eso no es lo que se pidio -- es otra
        # postura que acaba mirando igual -- y ejecutarlo es un latigazo de
        # muneca por haber pulsado una flecha.
        #
        # Se rechaza en vez de recortarlo: media solucion de una IK no es una
        # solucion, y lo unico util que se puede hacer con ella es decirlo.
        #
        # EL TOPE ES DE ESTE PASO, no uno fijo para todos: el suelo mas
        # lo que el tamano del paso justifica. Ver la cabecera del parametro.
        #
        # The yaw let go at the wrist singularity counts as tool rotation.
        actuales = self._current_positions()
        if actuales is not None:
            saltos = [abs(t - c) for t, c in zip(objetivo, actuales)]
            giro = math.acos(max(-1.0, min(1.0, (float(np.trace(dR)) - 1.0) / 2.0)))
            tope = (self._jog_max_jump
                    + self._jog_jump_per_m * float(np.linalg.norm(d))
                    + self._jog_jump_per_rad * (giro + abs(yaw)))

            # Y ANTES DE MANDARLO, LA SINGULARIDAD. Con la muneca singular -- dos
            # juntas de muneca sobre la misma recta, `_muneca_singular` -- el par
            # que gira sobre esa recta NO se lleva la parte proporcional: ahi un
            # paso de cualquier tamano que pida cambiar la orientacion en el
            # plano que la muneca ha perdido solo se consigue girando ese par
            # cerca de un cuarto de vuelta, y eso es justo el barrido que no se
            # quiere. Lo legitimo -- el +x desde reposo, que no toca la muneca --
            # queda muy por debajo del suelo. La salida es la de siempre: sacar
            # la junta del medio de cero con un jog articular.
            #
            # With the yaw let go the pair has nothing to do, so this stays
            # as the safety net: an answer that sweeps the wrist anyway is
            # still refused.
            if culpable in self._joint_names:
                k = self._joint_names.index(culpable)
                par = [i for i in (k - 1, k + 1) if 0 <= i < len(saltos)]
                muneca = max((saltos[i] for i in par), default=0.0)
                if muneca > self._jog_max_jump:
                    self._jog_rechazo = True
                    self._jog_why = (
                        f"jog rechazado: cerca de una singularidad, la muneca "
                        f"giraria {math.degrees(muneca):.0f} grados "
                        f"({' y '.join(self._joint_names[i] for i in par)}; "
                        f"el tope es {math.degrees(self._jog_max_jump):.0f}). "
                        f"{culpable} esta en cero: sacala con un jog articular "
                        f"y repite")
                    return None

            peor = max(range(len(saltos)), key=lambda k: saltos[k])
            if saltos[peor] > tope:
                self._jog_rechazo = True
                self._jog_why = (
                    f"jog rechazado: la IK mueve {self._joint_names[peor]} "
                    f"{math.degrees(saltos[peor]):.0f} grados y este paso admite "
                    f"{math.degrees(tope):.0f}. No es un incremento: es otra "
                    f"postura del brazo o la cercania de una singularidad")
                return None
        # Shown with one decimal: a yaw that rounds to zero is no news.
        if abs(math.degrees(yaw)) >= 0.05:
            self._jog_aviso = (
                f"jog con orientacion libre en yaw: la muneca esta recta; la "
                f"herramienta gira {math.degrees(yaw):+.1f} grados con la base")
        return objetivo

    def _jog_muneca_recta(self, culpable, cur, new_pos, R, new_rot):
        """The target orientation of a cartesian step with the wrist straight.

        Returns (orientation, yaw), yaw [rad] being the turn let go about the
        J1 axis, zero when none was; or None, with the reason in _jog_why.

        With `culpable` at zero the joints on either side of it turn about the
        same line, and the one turn the wrist has lost is about the normal to
        that line and to the axis of `culpable` -- at rest, the vertical. The
        only answer that turn has is a quarter turn of that pair, so a rotation
        that asks for any of it is refused.

        A translation that carries the TCP around the J1 axis turns the tool
        with J1, by as much as J1 turns: keeping the whole orientation would be
        that same quarter turn. With jog_free_yaw_at_singularity the target is
        the current orientation turned about the J1 axis by the angle J1 is
        going to turn, so pitch and roll are kept, J4 and J6 stay put and J5
        only takes up the small pitch that J2 and J3 add. That angle is the
        change of the azimuth of the arm plane, which the TCP lies in: the
        azimuth of the target minus asin(offset / radius), the offset being
        how far the plane passes from the J1 axis. Off, the orientation is
        left whole and the step meets the wrist bound in `_jog_targets`.
        """
        k = self._joint_names.index(culpable)
        lado = self._eje_en_base(self._joint_names[k - 1]) if k > 0 else None
        medio = self._eje_en_base(culpable)
        if lado is None or medio is None:
            self._jog_why = f"sin TF de la muneca ({culpable})"
            return None

        perdido = np.cross(lado[0], medio[0])
        n = float(np.linalg.norm(perdido))
        giro = new_rot @ R.T
        w = np.array([giro[2, 1] - giro[1, 2], giro[0, 2] - giro[2, 0],
                      giro[1, 0] - giro[0, 1]])
        s = float(np.linalg.norm(w))
        # More than about 6 degrees off the plane of the two axes the wrist
        # still has: whatever is left of the rotation is a turn it cannot make.
        if n > 1e-6 and s > 1e-9 and abs(float(np.dot(w / s, perdido / n))) > 0.1:
            self._jog_rechazo = True
            self._jog_why = (
                f"jog rechazado: con la muneca recta, girar en yaw exige un "
                f"cuarto de vuelta de J{k} y J{k + 2}; saca la muneca de recta "
                f"con un jog de J{k + 1} y repite")
            return None

        if not self._jog_free_yaw or float(np.linalg.norm(new_pos - cur)) < 1e-9:
            return new_rot, 0.0
        base = self._eje_en_base(self._joint_names[0])
        hombro = self._eje_en_base(self._joint_names[1])
        if base is None or hombro is None:
            return new_rot, 0.0
        e1, c1 = base

        def en_planta(p):
            v = p - c1
            return v - float(np.dot(v, e1)) * e1

        h0, h1 = en_planta(cur), en_planta(new_pos)
        r0, r1 = float(np.linalg.norm(h0)), float(np.linalg.norm(h1))
        # The offset of the arm plane, measured along the normal that has the
        # TCP in front: the shoulder axis is that normal.
        u = hombro[0] - float(np.dot(hombro[0], e1)) * e1
        off = 0.0
        if float(np.linalg.norm(u)) > 1e-6:
            u = u / float(np.linalg.norm(u))
            if float(np.dot(h0, np.cross(u, e1))) < 0.0:
                u = -u
            off = float(np.dot(h0, u))
        if min(r0, r1) <= abs(off) + 1e-4:
            return new_rot, 0.0      # over the J1 axis: no azimuth to follow
        b1 = h0 / r0
        b2 = np.cross(e1, b1)
        yaw = (math.atan2(float(np.dot(h1, b2)), float(np.dot(h1, b1)))
               - math.asin(off / r1) + math.asin(off / r0))
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        K = np.array([[0.0, -e1[2], e1[1]],
                      [e1[2], 0.0, -e1[0]],
                      [-e1[1], e1[0], 0.0]])
        vuelta = np.eye(3) + math.sin(yaw) * K + (1.0 - math.cos(yaw)) * (K @ K)
        return vuelta @ new_rot, yaw

    def _eje_en_base(self, nombre):
        """(axis, a point on it) of a joint, in the base frame; or None."""
        datos = self._urdf.get(nombre)
        if datos is None or datos["hijo"] is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, datos["hijo"], rclpy.time.Time(),
                timeout=RclDuration(seconds=0.2))
        except TransformException:
            return None
        eje = quat_to_matrix(tf.transform.rotation) @ datos["eje"]
        punto = np.array([tf.transform.translation.x,
                          tf.transform.translation.y,
                          tf.transform.translation.z])
        return eje, punto

    # CONGELADO con las conversiones (cabecera arriba del todo). Lo que hay
    # aqui dentro no es trivial y por eso se guarda: el paso se aplica sobre la
    # posicion ACTUAL del TCP y no sobre el delta suelto -- rho y phi solo
    # significan algo respecto a donde ya esta el brazo -- el radio se acota en
    # cero porque un radio negativo es el mismo punto media vuelta mas alla y
    # haria saltar el brazo cruzando la base, y la colatitud se acota en vez de
    # dar la vuelta porque pasado un polo el azimut gira pi de golpe.
    #
    # def _curvilinear_step(self, space, cur, d):
    #     """Apply one increment in cylindrical or spherical coordinates.
    #
    #     The conversion runs on the CURRENT TCP position, not on the delta
    #     alone: rho and phi only mean something relative to where the arm
    #     already is."""
    #     if space == JogStep.SPACE_CYLINDRICAL:
    #         rho, phi, z = cart_to_cyl(cur)
    #         self._warn_near_axis(rho, d[1])
    #         rho = max(0.0, rho + d[0])
    #         return cyl_to_cart(rho, phi + d[1], z + d[2])
    #
    #     r, theta, phi = cart_to_sph(cur)
    #     self._warn_near_axis(r * math.sin(theta), d[2])
    #     r = max(0.0, r + d[0])
    #     theta = max(0.0, min(math.pi, theta + d[1]))
    #     return sph_to_cart(r, theta, phi + d[2])

    # CONGELADO con el resto de lo curvilineo: sus dos llamadas vivian dentro
    # de _curvilinear_step. Avisaba de que cerca del eje de la cintura un paso
    # angular mueve el TCP muy poco -- el desplazamiento es rho*d_phi -- asi que
    # el jog en phi se apaga en vez de portarse mal, y conviene decirlo antes de
    # que alguien crea que el brazo no responde.
    #
    # def _warn_near_axis(self, radius, d_angle):
    #     if abs(d_angle) > 1e-9 and radius < self._jog_min_r:
    #         self.get_logger().warning(
    #             f"TCP is {radius * 1000:.0f} mm from the waist axis: angular "
    #             "jog moves it very little there", throttle_duration_sec=5.0)

    def _ik_request(self, pose_stamped, plazo=0.5):
        seed = self._current_positions() or []
        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        # Los tanteos del diagnostico van con menos plazo: son muchos y solo
        # tienen que contestar si o no, con el operador esperando delante.
        req.ik_request.timeout = Duration(sec=int(plazo),
                                          nanosec=int((plazo % 1) * 1e9))
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed
        return req

    async def _acercarse(self, req, pose):
        """Suelta lo que no se pidio, lo justo para llegar.

        Devuelve (juntas, nota, motivo): o una solucion con lo que hubo que
        ceder, o un motivo por el que no hay ninguna.

        UNA CASILLA EN BLANCO NO ES UNA EXIGENCIA. Se rellena con donde esta el
        brazo porque eso es lo que se prefiere, pero si conservarlo deja el punto
        fuera de sitio, lo que el operador pidio es el punto: las demas ceden. Lo
        contrario -- negarse a mover por una condicion que nadie escribio -- es
        lo que hacia antes, y desde fuera parecia que el sistema se inventaba
        restricciones de RPY que nunca se le dieron.

        Se cede en orden: primero la orientacion, que es lo que menos suele
        importar cuando no se ha dicho nada de ella, y despues las posiciones
        conservadas. Y siempre SE DICE lo que cedio y cuanto, porque un brazo
        que llega a un sitio con la herramienta girada sin avisar es peor que
        uno que no llega.

        Se prueban unas pocas alternativas y en orden de menos a mas
        desviacion, no todas: esto corre con el operador esperando, y la primera
        que sale es la mas cercana DE LAS PROBADAS -- que no es lo mismo que la
        mas cercana que existe, y por eso no se llama asi.
        """
        mascara = list(req.specified)
        if len(mascara) != 6:
            mascara = [True, True, True, False, False, False]
        pos = np.array([pose.pose.position.x, pose.pose.position.y,
                        pose.pose.position.z])

        # UNO: ¿cabe siquiera? Geometria, sin preguntarle nada a la IK.
        #
        # SE CUENTA EN LOS NUMEROS QUE SE ESCRIBIERON. El hombro es un sitio
        # interno del modelo: decir "queda a 769 mm del hombro" obliga a quien
        # esta delante a situar una pieza que no ve para entender un numero que
        # no puede comparar con nada. Lo que si puede usar es su propio punto, en
        # su propio espacio, y cuanto le sobra.
        if self._hombro is not None and self._alcance > 0.0:
            lejos = float(np.linalg.norm(pos - self._hombro))
            if lejos > self._alcance:
                origen = np.zeros(3)
                espacio = "absoluto"
                if self._state is not None:
                    origen = np.array(self._state.work_origin)
                    espacio = self._nombre_espacio(self._state.active_work_space)
                dicho = (pos - origen) * 1000.0
                frase = (f"fuera de alcance: ({dicho[0]:.1f}, {dicho[1]:.1f}, "
                         f"{dicho[2]:.1f}) en {espacio} se pasa "
                         f"{(lejos - self._alcance) * 1000:.0f} mm de lo que el "
                         "brazo estira")
                tope = self._tope_del_eje(mascara, pos, origen)
                return None, None, (frase if tope is None else frase + "; " + tope)

        libres_ori = [k for k in range(3, 6) if not mascara[k]]
        libres_pos = [k for k in range(3) if not mascara[k]]

        # DOS: SE CEDE LA ORIENTACION. Es lo primero porque es lo que menos
        # suele importar cuando no se ha escrito nada de ella: quien pide un
        # punto sin decir como sujetar la herramienta esta pidiendo el punto.
        if libres_ori:
            base = matrix_to_rpy(quat_to_matrix(pose.pose.orientation))
            for giro in self._tanteos_orientacion(base, libres_ori):
                tanteo = PoseStamped()
                tanteo.header.frame_id = pose.header.frame_id
                tanteo.pose.position = pose.pose.position
                qx, qy, qz, qw = matrix_to_quat(rpy_to_matrix(*giro))
                (tanteo.pose.orientation.x, tanteo.pose.orientation.y,
                 tanteo.pose.orientation.z, tanteo.pose.orientation.w) = (qx, qy, qz, qw)
                juntas = await self._solve_ik(tanteo, plazo=0.15)
                if juntas is not None:
                    # Solo los que de verdad se movieron. El tanteo cambia
                    # uno cada vez, y listar los otros dos con el mismo numero a
                    # los dos lados de la flecha es ruido que tapa el que importa.
                    cambio = ", ".join(
                        f"{'RPY'[k - 3]} {math.degrees(base[k - 3]):.1f} -> "
                        f"{math.degrees(giro[k - 3]):.1f}" for k in libres_ori
                        if abs(giro[k - 3] - base[k - 3]) > 2e-3)
                    return juntas, ("para llegar hubo que mover la orientacion, "
                                    f"que no se pidio: {cambio} grados"), None

        # TRES: SE CEDE UNA POSICION CONSERVADA, si con la orientacion no basto.
        if libres_pos:
            origen = (np.array(self._state.work_origin)
                      if self._state is not None else np.zeros(3))
            for salto in (0.03, 0.06, 0.12):
                for k in libres_pos:
                    for signo in (1.0, -1.0):
                        tanteo = PoseStamped()
                        tanteo.header.frame_id = pose.header.frame_id
                        tanteo.pose.position.x = pos[0] + (salto * signo if k == 0 else 0.0)
                        tanteo.pose.position.y = pos[1] + (salto * signo if k == 1 else 0.0)
                        tanteo.pose.position.z = pos[2] + (salto * signo if k == 2 else 0.0)
                        tanteo.pose.orientation = pose.pose.orientation
                        juntas = await self._solve_ik(tanteo, plazo=0.15)
                        if juntas is not None:
                            antes = (pos[k] - origen[k]) * 1000.0
                            return juntas, (
                                f"para llegar hubo que mover {'XYZ'[k]}, que no se "
                                f"pidio: {antes:.1f} -> "
                                f"{antes + salto * signo * 1000:.1f} mm"), None

        return None, None, "no es alcanzable con las restricciones impuestas"

    @staticmethod
    def _nombre_espacio(cual):
        return "absoluto" if cual == 0 else f"relativo {cual}"

    def _tope_del_eje(self, mascara, pos, origen):
        """Hasta donde llega ese eje, si se pidio UNO solo.

        Es el numero que hace falta para corregir: no cuanto sobra, sino cual si
        vale. Sale de cortar la esfera de alcance con la recta del eje, dejando
        las otras dos coordenadas donde van, y por eso solo tiene sentido con un
        eje pedido: con dos, el limite deja de ser un numero y pasa a ser una
        curva, y una curva no se escribe en una casilla.
        """
        pedidos = [k for k in range(3) if mascara[k]]
        if len(pedidos) != 1:
            return None
        k = pedidos[0]
        aparte = sum((pos[j] - self._hombro[j]) ** 2 for j in range(3) if j != k)
        if aparte >= self._alcance ** 2:
            # Las otras dos ya se salen por su cuenta: no hay valor de este eje
            # que arregle nada, y dar uno seria mandar a probar en balde.
            return None
        brazo = math.sqrt(self._alcance ** 2 - aparte)
        # Al lado en el que se pidio: la esfera corta la recta en dos sitios, y
        # el util es el que esta hacia donde el operador queria ir.
        lado = 1.0 if pos[k] >= self._hombro[k] else -1.0
        tope = self._hombro[k] + lado * brazo
        return (f"con las otras dos donde estan, {'XYZ'[k]} llega como mucho a "
                f"{(tope - origen[k]) * 1000:.0f} mm")

    def _tanteos_orientacion(self, base, libres):
        """Unas pocas orientaciones alternativas, moviendo solo lo que no se pidio."""
        fuera = []
        for paso in (0.35, 0.7, 1.2, 1.9):        # ~20, 40, 70 y 110 grados
            for signo in (1.0, -1.0):
                for k in libres:
                    giro = list(base)
                    giro[k - 3] = base[k - 3] + paso * signo
                    fuera.append(giro)
        return fuera

    def _completar_pose(self, req, pose):
        """Rellena con la postura de AHORA lo que la peticion no pide.

        `specified` dice que componentes trae la peticion. Las que no trae no
        son libres: se quedan donde estan. "Lleva la X a 150" es una instruccion
        entera, y lo que dice de las otras cinco es que no las toque.

        Se hace aqui y no en quien pide porque aqui esta la lectura del brazo.
        input_router no sabe como esta puesto -- y preguntarselo a TF seria una
        segunda fuente de la misma verdad, que se desincroniza el dia que una de
        las dos llegue tarde.

        Devuelve False si no hay de donde copiar.
        """
        mascara = list(req.specified)
        if len(mascara) != 6:
            # Un emisor viejo, de antes de la mascara: pedia las tres de
            # posicion y nada mas. Es lo que decia el has_orientation que
            # habia aqui, asi que se le trata igual que entonces.
            mascara = [True, True, True, False, False, False]
        if all(mascara):
            return True

        cur = self._tcp_pose()
        if cur is None:
            return False

        if not mascara[0]:
            pose.pose.position.x = cur.position.x
        if not mascara[1]:
            pose.pose.position.y = cur.position.y
        if not mascara[2]:
            pose.pose.position.z = cur.position.z

        if not all(mascara[3:]):
            # Los angulos hay que bajarlos del cuaternion para poder cambiar uno
            # solo. Si no se pidio ninguno esto acaba copiando la orientacion
            # entera, que es lo que hacia el has_orientation de antes.
            pedidos = matrix_to_rpy(quat_to_matrix(pose.pose.orientation))
            ahora = matrix_to_rpy(quat_to_matrix(cur.orientation))
            rpy = [pedidos[k] if mascara[3 + k] else ahora[k] for k in range(3)]
            qx, qy, qz, qw = matrix_to_quat(rpy_to_matrix(*rpy))
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
        return True

    def _on_urdf(self, msg):
        """El eje, el eslabon hijo y los topes de cada junta de giro.

        El eje viene expresado en el marco de la junta, que es el del eslabon
        HIJO, y girar sobre el propio eje no lo mueve: por eso el eje en base es
        la rotacion del hijo aplicada al eje del URDF, sin mas.
        """
        try:
            raiz = ElementTree.fromstring(msg.data)
        except ElementTree.ParseError as e:
            self.get_logger().warning(f"no se pudo leer el URDF: {e}")
            return
        juntas = {}
        for j in raiz.findall("joint"):
            nombre = j.get("name")
            if nombre is None or j.get("type") not in ("revolute", "continuous"):
                continue
            eje, hijo, lim = j.find("axis"), j.find("child"), j.find("limit")
            if eje is None or hijo is None or eje.get("xyz") is None:
                continue
            v = np.array([float(x) for x in eje.get("xyz").split()])
            n = float(np.linalg.norm(v))
            if n < 1e-9:
                continue
            datos = {"eje": v / n, "hijo": hijo.get("link"),
                     "lo": None, "hi": None}
            if lim is not None and lim.get("lower") and lim.get("upper"):
                datos["lo"] = float(lim.get("lower"))
                datos["hi"] = float(lim.get("upper"))
            juntas[nombre] = datos
        # EL ALCANCE, sumando los tramos de la cadena. Sirve para separar dos
        # fracasos que se parecen: un punto que no cabe en el brazo -- de eso no
        # hay nada que hacer -- y uno que si cabe pero no en la postura que se
        # pide. Sale del modelo y no de un numero a mano, que envejeceria mal.
        #
        # Da por hecho que el hombro es la SEGUNDA junta, que es lo que es en un
        # brazo de esta forma: la primera gira sobre la vertical y no acerca ni
        # aleja la punta.
        origen = {}
        for j in raiz.findall("joint"):
            o = j.find("origin")
            xyz = [0.0, 0.0, 0.0]
            if o is not None and o.get("xyz"):
                xyz = [float(x) for x in o.get("xyz").split()]
            origen[j.find("child").get("link")] = (
                j.find("parent").get("link"), np.array(xyz))

        def sitio(link):
            if link not in origen:
                return np.zeros(3)
            padre, xyz = origen[link]
            return sitio(padre) + xyz

        cadena = [sitio(datos["hijo"]) for datos in juntas.values()]
        if len(cadena) > 2:
            self._hombro = cadena[1]
            self._alcance = float(sum(
                np.linalg.norm(cadena[k + 1] - cadena[k])
                for k in range(1, len(cadena) - 1)))
            self.get_logger().info(
                f"alcance del modelo: {self._alcance * 1000:.0f} mm desde el hombro")

        if juntas:
            self._urdf = juntas
            self.get_logger().info(
                f"URDF leido: {len(juntas)} juntas con eje y topes")

    def _jog_por_eje(self, eje_pedido, ang, cur_pos):
        """Un giro que cae sobre el eje de una junta se hace girando ESA junta.

        POR QUE EXISTE ESTO. En la postura de reposo J4 y J6 giran las dos sobre
        el mismo eje -- la singularidad de muneca clasica, con J5 en cero -- y
        eso deja infinitas soluciones con J4 + J6 constante. La IK numerica de
        KDL arranca de semillas al azar y devuelve UNA CUALQUIERA de esa
        familia: medido contra este brazo, pedirle un grado de RX contestaba
        J4 = -154 y J6 = +155. La suma sale, pero el brazo pega un latigazo de
        150 grados de muneca por pulsar una flecha. Y la mitad de las veces ni
        converge, y contesta -31 sin decir por que.

        LA CONDICION. No basta con que el eje sea paralelo al giro que se pide:
        tiene que PASAR POR EL TCP. Si pasa, girar esa junta da exactamente la
        rotacion pedida y deja la punta donde estaba, que es lo que se pidio. Si
        no pasa -- J5 tiene el eje a 125 mm de la punta -- girarla tambien
        arrastraria el TCP, y eso ya no es "gira sobre X", asi que se deja para
        la IK, que es quien sabe coordinar varias juntas.

        EL ORDEN. Se prueba de la punta hacia la base. La ultima junta es la que
        menos brazo mueve, y en la singularidad es la que el operador espera que
        gire. Cuando se le acaba el recorrido entra la siguiente que cumple la
        condicion -- aqui J4, no J5: J5 gira sobre otro eje --, y entre las dos
        salen los 360 grados de giro sobre X que el brazo tiene de verdad.
        """
        if not self._urdf:
            return None
        cur = self._current_positions()
        if cur is None:
            return None

        candidatas = []
        for i, nombre in reversed(list(enumerate(self._joint_names))):
            datos = self._urdf.get(nombre)
            if datos is None or datos["hijo"] is None:
                continue
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base, datos["hijo"], rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.2))
            except TransformException:
                continue
            R = quat_to_matrix(tf.transform.rotation)
            eje = R @ datos["eje"]
            proy = float(np.dot(eje, eje_pedido))
            if abs(proy) < self._jog_axis_cos:
                continue
            # Distancia del TCP a la recta del eje. Es lo que separa "girar
            # sobre el eje" de "girar alrededor de otro sitio".
            punto = np.array([tf.transform.translation.x,
                              tf.transform.translation.y,
                              tf.transform.translation.z])
            d = cur_pos - punto
            if float(np.linalg.norm(d - np.dot(d, eje) * eje)) > self._jog_axis_dist:
                continue
            candidatas.append((i, nombre, math.copysign(ang, proy), datos))

        if not candidatas:
            return None

        sin_sitio = []
        for i, nombre, paso, datos in candidatas:
            destino = cur[i] + paso
            if datos["lo"] is not None and not (datos["lo"] <= destino <= datos["hi"]):
                sin_sitio.append(f"{nombre} en el tope")
                continue
            objetivo = list(cur)
            objetivo[i] = destino
            self.get_logger().info(
                f"giro resuelto girando {nombre} {math.degrees(paso):.2f} grados: "
                f"su eje pasa por el TCP", throttle_duration_sec=5.0)
            return objetivo

        self._jog_why = (
            "el giro cae sobre el eje de " + ", ".join(sin_sitio)
            + "; no queda recorrido por ese lado")
        return "sin_sitio"

    def _tcp_pose(self):
        """Current TCP pose in the base frame, read from TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, self._tip, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException as exc:
            self.get_logger().warning(f"no TF {self._base} -> {self._tip}: {exc}",
                                      throttle_duration_sec=5.0)
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    # ------------------------------------------------------------------
    # Housekeeping
    # ------------------------------------------------------------------
    def _publish_activity(self):
        # El latido es tambien el reloj del plazo de las esperas: si la
        # meta en curso espera a un servidor muerto, aqui se la da por perdida
        # y su coroutine acaba en ENDED_FAILED y suelta el brazo.
        self._vigilar_espera()
        if self._state is None:
            self._hb.degraded("sin /system_state: nadie esta autorizando")
        elif self._activity != ExecutionState.ACTIVITY_NONE:
            self._hb.busy(self._activity_detail or "en movimiento")
        else:
            self._hb.ok()

        """Say what the arm is doing. Also on a timer, so that mode_manager
        starting late is not left reporting whatever it last heard."""
        msg = ExecutionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.activity = self._activity
        msg.detail = self._activity_detail
        msg.last_end = self._fin
        self._exec_pub.publish(msg)

    def _log(self, level: int, text: str):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "motion_controller"
        msg.text = text
        self._log_pub.publish(msg)
        if level == EventLog.LEVEL_ERROR:
            self.get_logger().error(text)
        elif level == EventLog.LEVEL_WARN:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

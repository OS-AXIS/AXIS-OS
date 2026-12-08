"""
AXIS-OS — Robot simulé léger, pour tester une app en quelques lignes
=====================================================================
Un G1 simulé (le driver UnitreeG1HAL sans matériel, avec ses garde-fous
d'articulation), posé sur une base qui glisse sans jambes, et entouré des
VRAIS services d'AXIS-OS : locomotion, gardien de proximité, navigation,
manipulation. Seuls le monde (la pose de la base, les objets, les
personnes) et la perception sont simulés, sans physique ni rendu : pas de
GPU, pas d'Isaac Sim, quelques secondes par essai.

    with SimulatedRobot(objects=[SimulatedObject("red box", (1.0, 0.0, 0.9))]) as robot:
        runtime = robot.make_runtime()
        ...

Les services sont cadencés ici, à 50 Hz, par la boucle du robot simulé,
comme sur un vrai robot : une app ne les cadence jamais elle-même.

Ce que ce robot ne simule PAS : l'équilibre, les chocs, la dynamique des
bras chargés (le monde est quasi statique, sans inertie). Le glissement d'un
objet dans les mains l'est avec les mains du G1 (contact_main_m) : quand
leur frottement ne porte plus son poids ; les tables, si on les lui donne
(plateaux). Une app qui marche ici doit encore être essayée en simulation
complète (sim/) avant un vrai robot.

Licence : Apache 2.0 (open-source — SDK public)
"""
from __future__ import annotations

import contextlib
import io
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from axis_os.hal.core.frames import FRAME_WORLD
from axis_os.hal.core.kinematic_normalizer import build_g1_normalizer
from axis_os.hal.core.normalized_robot import NormalizedRobotHAL
from axis_os.hal.core.types import ActuatorCommand, BatteryState, ControlMode, HALStatus, Vector3
from axis_os.hal.drivers.unitree_g1.robot import UnitreeG1HAL
from axis_os.hal.watchdog.system import WatchdogSystem
from axis_os.services.base import ServiceHealth, ServiceResult
from axis_os.services.locomotion.proximite import GardienProximite
from axis_os.services.locomotion.service import (
    BaseState, ILocomotionAdapter, LocomotionService, Twist,
)
from axis_os.services.manipulation.cinematique import ModeleBras
from axis_os.services.manipulation.prise import MesuresBras
from axis_os.services.manipulation.service import Etat, ManipulationService, _rotation_vecteur
from axis_os.services.navigation.service import Carte, NavigationService, Pose2D
from axis_os.services.navigation.site_map import SiteMap
from axis_os.services.notifications import FakeNotificationSink, NotificationCenter
from axis_os.services.health import HardwareHealthService
from axis_os.services.network import FakeNetworkProbe
from axis_os.services.sounds import FakeSoundPlayer
from axis_os.services.navigation.zones import GardienZones
from axis_os.services.people.appearance import appearance_descriptor, synthetic_person_image
from axis_os.services.people.detector import IPersonDetector, PersonDetection
from axis_os.services.people.follow import FollowService
from axis_os.services.people.service import PeopleService
from axis_os.services.speech.service import ISpeechRecognizer, SpeechService


@dataclass
class SimulatedObject:
    """Un objet du monde simulé : son nom (ce que la perception reconnaît),
    son centre dans le repère monde (m) et ses dimensions : largeur (prise
    entre les mains), profondeur, hauteur (m) ; `lacet` : rotation autour
    de la verticale (rad, repère monde ; 0 : la largeur le long de y) ;
    `raideur_n_m` : raideur de ses faces sous une main (N/m) ; `masse_kg` et
    `frottement` (mains caoutchouc sur ses faces) : les siens, ou None pour
    ceux du robot (SimulatedRobot.MASSE_OBJET_KG, FROTTEMENT)."""
    label: str
    position: Tuple[float, float, float]
    size: Tuple[float, float, float] = (0.24, 0.20, 0.20)
    confidence: float = 0.9
    lacet: float = 0.0
    raideur_n_m: float = 20000.0
    masse_kg: Optional[float] = None
    frottement: Optional[float] = None


class SimulatedPerson:
    """Une personne du monde simulé : sa position au sol (m, repère monde),
    les couleurs de son haut et de son bas (RGB, ce que voit l'apparence),
    et un trajet scripté, parcouru à la cadence du robot simulé.

        p = SimulatedPerson(2.0, 0.0, torso=(200, 30, 30))
        p.walk_to(4.0, 0.0, speed_mps=0.4).wait(3.0).walk_to(4.0, 2.0)

    Elle est vue par le lidar du gardien de proximité (une colonne de 0.2 à
    1.7 m), et par la caméra simulée si elle est dans son champ, à portée,
    et pas cachée par un obstacle de la carte ou par une autre personne."""

    RADIUS_M = 0.25

    def __init__(self, x: float, y: float, *, torso=(40, 60, 200), legs=(40, 40, 40)):
        self.x, self.y = float(x), float(y)
        self.torso, self.legs = tuple(torso), tuple(legs)
        self._etapes: List[tuple] = []
        self._attente: Optional[float] = None

    def walk_to(self, x: float, y: float, speed_mps: float = 0.5) -> "SimulatedPerson":
        self._etapes.append(("to", float(x), float(y), float(speed_mps)))
        return self

    def wait(self, seconds: float) -> "SimulatedPerson":
        self._etapes.append(("wait", float(seconds)))
        return self

    @property
    def moving(self) -> bool:
        return bool(self._etapes)

    def _avancer(self, dt: float) -> None:
        while self._etapes and dt > 0:
            e = self._etapes[0]
            if e[0] == "wait":
                reste = e[1] - dt
                if reste > 0:
                    self._etapes[0] = ("wait", reste)
                    return
                dt = -reste
                self._etapes.pop(0)
                continue
            _, tx, ty, v = e
            d = math.hypot(tx - self.x, ty - self.y)
            pas = v * dt
            if pas >= d:
                self.x, self.y = tx, ty
                dt -= d / v if v > 0 else dt
                self._etapes.pop(0)
            else:
                self.x += (tx - self.x) * pas / d
                self.y += (ty - self.y) * pas / d
                return


class SimulatedPersonDetector(IPersonDetector):
    """Détecteur de personnes simulé : la caméra de la tête voit les
    personnes de son champ (FOV_RAD), à moins de RANGE_M, que ni un obstacle
    de la carte ni une personne plus proche ne cache. La position est
    bruitée (comme une vraie mesure) ; l'apparence est calculée par le même
    code que sur une vraie image, à partir d'une silhouette synthétique."""

    FOV_RAD = 1.2
    RANGE_M = 6.0

    def __init__(self, robot: "SimulatedRobot", seed: int = 0):
        self._robot = robot
        self._rng = np.random.default_rng(seed)

    @property
    def needs_frame(self) -> bool:
        return False

    def _cachee(self, p: SimulatedPerson) -> bool:
        rx, ry = self._robot.x, self._robot.y
        for o in self._robot.carte.obstacles:
            if (o.zmax is None or o.zmax > 1.0) and _segment_coupe_rectangle(
                    rx, ry, p.x, p.y, o):
                return True
        d = math.hypot(p.x - rx, p.y - ry)
        for q in self._robot.people:
            if q is p or math.hypot(q.x - rx, q.y - ry) >= d:
                continue
            # Distance de q à la ligne de vue robot -> p.
            ux, uy = (p.x - rx) / d, (p.y - ry) / d
            t = (q.x - rx) * ux + (q.y - ry) * uy
            if 0 < t < d and abs(-(q.x - rx) * uy + (q.y - ry) * ux) < SimulatedPerson.RADIUS_M:
                return True
        return False

    def detect(self, frame) -> List[PersonDetection]:
        out = []
        for p in list(self._robot.people):
            rel = self._robot._vers_robot((p.x, p.y, 0.0))
            d = math.hypot(rel[0], rel[1])
            if d > self.RANGE_M or d < 0.2 or abs(math.atan2(rel[1], rel[0])) > self.FOV_RAD / 2:
                continue
            if self._cachee(p):
                continue
            sigma = 0.03 + 0.02 * d
            image = synthetic_person_image(p.torso, p.legs, noise=6.0, rng=self._rng)
            apparence = appearance_descriptor(image, (0, 0, image.shape[1], image.shape[0]))
            out.append(PersonDetection(
                bbox=(0.0, 0.0, 40.0, 100.0), score=0.9,
                position_world=(p.x + float(self._rng.normal(0, sigma)),
                                p.y + float(self._rng.normal(0, sigma)), 0.0),
                appearance=tuple(float(v) for v in apparence)))
        return out


def _segment_coupe_rectangle(x0, y0, x1, y1, o) -> bool:
    """Le segment (x0, y0) -> (x1, y1) traverse-t-il le rectangle `o` ?"""
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.05))
    return any(o.contient(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n)
               for k in range(1, n))


class _MicroSimule:
    """Micro du robot simulé : capture() rend dès qu'une phrase entendue
    (SimulatedRobot.hear) est due, sinon à la fin de la durée demandée."""

    def __init__(self, robot: "SimulatedRobot"):
        self._robot = robot
        self._ok = False

    def initialize(self) -> HALStatus:
        self._ok = True
        return HALStatus.OK

    def shutdown(self) -> HALStatus:
        self._ok = False
        return HALStatus.OK

    def is_healthy(self) -> bool:
        return self._ok

    def capture(self, duration_s: float):
        from axis_os.hal.core.types import AudioChunk
        fin = self._robot.clock() + max(0.0, duration_s)
        while self._robot.clock() < fin and not self._robot._phrase_due():
            time.sleep(0.005)
        return AudioChunk(sample_rate=16000, channels=1, sample_width=2, data=b"")


class _TranscriptionSimulee(ISpeechRecognizer):
    """Rend la prochaine phrase due (confiance 1), ou rien (silence)."""

    def __init__(self, robot: "SimulatedRobot"):
        self._robot = robot

    def transcribe(self, audio):
        texte = self._robot._prendre_phrase()
        return (texte, 1.0) if texte else ("", 0.0)

    @property
    def language(self) -> str:
        return "fr"


class _HALSimulee(UnitreeG1HAL):
    """Le G1 simulé, avec une batterie dont le test fixe la charge (None :
    le driver ne la mesure pas, comme le G1 simulé ordinaire), et des
    capteurs de température simulés (SimulatedRobot.set_motor_temperature) :
    leur valeur est celle du monde simulé, donc une mesure."""
    batterie: Optional[float] = None
    en_charge: bool = False

    def get_battery(self) -> Optional[BatteryState]:
        if self.batterie is None:
            return None
        return BatteryState(percent=float(self.batterie), charging=self.en_charge)

    def measures_motor_temperature(self) -> bool:
        return True


class _BaseGlissante(ILocomotionAdapter):
    """Adaptateur de locomotion du robot simulé : la base avance de la
    vitesse demandée, sans jambes ; les cibles de bras écrites par la
    manipulation (pose_bras) sont transmises aux articulations quand elles
    changent, jamais réécrites sinon, pour ne pas écraser un geste
    commandé par une app."""

    def __init__(self, robot: "SimulatedRobot", dt: float, max_twist: Twist):
        self._robot, self._dt, self._max = robot, dt, max_twist
        self.pose_bras: Dict[str, float] = {}
        self._envoyees: Dict[str, float] = {}

    @property
    def control_dt(self) -> float:
        return self._dt

    @property
    def max_twist(self) -> Twist:
        return self._max

    @property
    def bande_morte(self) -> float:
        """Aucune (ILocomotionAdapter.bande_morte) : _avancer() intègre la
        vitesse demandée, si petite soit-elle."""
        return 0.0

    def reset(self) -> None:
        self.posture()                      # droit, comme GR00T WBC réinitialisé

    def step(self, state: BaseState, twist: Twist) -> Dict[str, float]:
        self._robot._avancer(twist)
        nouvelles = {j: v for j, v in self.pose_bras.items() if self._envoyees.get(j) != v}
        self._envoyees.update(nouvelles)
        return nouvelles

    def is_fallen(self, state: BaseState) -> bool:
        return self._robot.fallen

    # Consigne de posture, comme GR00T WBC (G1 29 DOF seulement) : le torse
    # penché par la taille, le bassin abaissé ; appliquée telle quelle (le
    # service de marche la borne et y va peu à peu).
    @property
    def posture_disponible(self) -> bool:
        return self._robot.poignets_29dof

    @property
    def hauteur_debout(self) -> float:
        return self._robot.PELVIS_HEIGHT_M

    @property
    def urdf_equilibre(self):
        from axis_os.services.manipulation.cinematique import URDF_G1_29DOF
        return URDF_G1_29DOF

    def posture(self, hauteur=None, rpy=(0.0, 0.0, 0.0)) -> None:
        self._robot.tangage_taille = float(rpy[1])
        self._robot.abaissement_bassin = 0.0 if hauteur is None else \
            self.hauteur_debout - float(hauteur)


class SimulatedPerception:
    """Perception simulée : « voit » les objets du monde dont le nom
    contient la requête, avec leur position exacte (la caméra de profondeur
    idéale), dans le repère demandé. Même interface que PerceptionService
    pour ce qu'en lit le SDK (find, describe_scene)."""

    def __init__(self, robot: "SimulatedRobot"):
        self._robot = robot
        self._demarre = False

    @property
    def service_id(self) -> str:
        return "perception"

    def start(self) -> HALStatus:
        self._demarre = True
        return HALStatus.OK

    def stop(self) -> None:
        self._demarre = False

    def health(self) -> ServiceHealth:
        return ServiceHealth(running=self._demarre, healthy=True, detail="simulée")

    def _visibles(self, query: Optional[str]) -> List[SimulatedObject]:
        q = (query or "").strip().lower()
        return [o for o in self._robot.objects
                if o is not self._robot.held and (not q or q in o.label.lower())]

    def find(self, query: Optional[str], now_ns: Optional[int] = None,
             frame: str = "base") -> ServiceResult:
        from axis_os.services.perception.service import Detection
        if not self._demarre:
            return ServiceResult(ok=False, reason="service non démarré")
        dets = []
        # Caméra idéale : une image neuve à chaque appel, à l'heure du robot.
        self.derniere_image_ns = int(self._robot.clock() * 1e9)
        for o in sorted(self._visibles(query), key=lambda o: -o.confidence):
            p = np.asarray(o.position, dtype=float)
            q = p if frame == FRAME_WORLD else self._robot._vers_robot(p)
            n = float(np.linalg.norm(q)) or 1.0
            d = Detection(label=o.label, confidence=o.confidence, bbox=(0, 0, 1, 1),
                          direction=Vector3(q[0] / n, q[1] / n, q[2] / n),
                          position_3d=Vector3(float(q[0]), float(q[1]), float(q[2])),
                          timestamp_ns=time.monotonic_ns(),
                          frame="world" if frame == FRAME_WORLD else "base")
            dets.append(d)
        return ServiceResult(ok=True, value=dets)

    def describe_scene(self) -> ServiceResult:
        noms = [o.label for o in self._visibles(None)]
        return ServiceResult(ok=True, value=("je vois : " + ", ".join(noms)) if noms
                             else "rien de reconnaissable")


class SimulatedRobot:
    """Robot simulé léger (voir l'en-tête du module).

    Les personnes sont détectées un pas sur PEOPLE_EVERY (10 Hz à 50 Hz).

    carte            : la carte du site (Carte) ; par défaut une pièce vide
                       de 10 m sur 10 m, centrée sur l'origine.
    start            : pose de départ (x, y, cap), repère monde.
    proximity_guard  : avec un gardien de proximité, qui voit les personnes
                       ajoutées par add_person().
    manipulation     : avec le service de manipulation (prendre, poser).
    objects          : objets du monde (SimulatedObject).
    battery_percent  : charge de la batterie, ou None (inconnue).
    grasp_succeeds   : faux pour simuler une prise qui ne tient pas.
    people           : personnes du monde (SimulatedPerson), vues par le
                       gardien de proximité et par la caméra simulée.
    speech           : avec un service de parole ; hear() lui fait entendre
                       une phrase.
    seed             : graine du bruit des mesures simulées.
    site_map         : carte du sens (lieux nommés, zones) ; par défaut une
                       carte vide, que le test complète par publish().
    battery_drain_per_s, battery_drain_per_m : décharge de la batterie (en
                       points de % par seconde du robot, et par mètre
                       parcouru), si battery_percent est connu.
    charge_per_s     : recharge (points de % par seconde) quand le robot est
                       à moins de STATION_RADIUS_M de la station de charge de
                       la carte du sens (pas d'accostage : être là suffit).
    time_scale       : le temps du robot passe `time_scale` fois plus vite
                       que le temps réel (2 : un essai de 20 s en dure 10).
                       Tout ce qui mesure le temps du robot (services, apps
                       par ctx.now() et ctx.sleep()) suit cette horloge.
    horloge          : l'horloge du robot (secondes), à la place de l'heure
                       réelle (et de time_scale). Avec start(fil=False), le
                       test fait lui-même chaque pas de la boucle (pas()) sur
                       cette horloge simulée, et lit l'état entre deux pas :
                       rien ne dépend plus de la charge de la machine, et
                       aucune lecture ne tombe au milieu d'un pas (un bras
                       simulé reçoit sa consigne, puis sa position physique,
                       affaissement compris, dans le même pas).
    contact_main_m   : où les mains touchent, le long de la main (voir
                       CONTACT_MAIN_M) ; 0.11 pour celles du G1.
    poignets_29dof   : tangage et lacet du poignet commandés, comme sur le G1
                       29 DOF du banc Isaac (7 articulations par bras) ; par
                       défaut, comme le HAL 23 DOF : le lacet seul, fixe.
    plateaux         : tables du monde, (xmin, xmax, ymin, ymax, hauteur) en
                       mètres, repère monde : un objet tenu au-dessus de l'une
                       d'elles s'y pose au lieu de la traverser (elle porte
                       alors son poids), et un objet lâché y retombe. Sans
                       plateau, comme avant : seule la place où l'objet a été
                       pris le reçoit.
    """

    PEOPLE_EVERY = 5
    # Hauteur du bassin du G1 debout (m) : mains à 0,90 m en posture de port.
    PELVIS_HEIGHT_M = 0.72
    # Bras : chaque articulation est un ressort autour de sa consigne, de
    # raideur KP_BRAS (N·m/rad, les gains du banc Isaac T1) ; pendant la
    # prise (MesuresBras.raideur), celles de RAIDIS doublent, plafonnées à
    # 100 (le plus grand gain du pilote du G1). Une main ne traverse pas
    # l'objet : elle s'arrête sur sa face (raideur_n_m de l'objet en série),
    # chaque articulation cède selon sa raideur, et son couple est celui du
    # poids du bras (URDF) plus Jᵀ de la force de contact. Demi-épaisseur
    # d'une main (m) ; couple de repos des roulis (N·m, frottement).
    KP_BRAS = {"shoulder_pitch_joint": 90.0, "shoulder_roll_joint": 100.0,
               "shoulder_yaw_joint": 40.0, "elbow_joint": 60.0, "wrist_roll_joint": 40.0,
               "wrist_yaw_joint": 40.0}
    RAIDIS = ("shoulder_yaw_joint", "elbow_joint", "wrist_roll_joint", "wrist_yaw_joint")
    DEMI_MAIN_M = 0.045
    COUPLE_REPOS_NM = 0.4
    # Un objet tenu entre deux mains caoutchouc (frottement 1,2) : 1 kg.
    FROTTEMENT, MASSE_OBJET_KG = 1.2, 1.0
    # Où la main touche, le long de la main depuis son repère : au repère par
    # défaut (mains idéales) ; contact_main_m=0.11 au constructeur, celles du
    # G1 d'Isaac Sim (essai T1 du 5 novembre 2026 ; voir
    # ReglagesPrise.contact_main_m). Les mains caoutchouc touchent presque en
    # un point : autour de la ligne qui les joint, elles ne retiennent que
    # leur frottement en rotation (disques de RAYON_CONTACT_M) ; au-delà,
    # l'objet tenu tourne (VITESSE_ROTATION_DEG_S), et passé
    # ROTATION_CHUTE_DEG, il glisse et tombe. Le torse, plan vertical à
    # TORSE_X_M devant le bassin, de raideur RAIDEUR_TORSE_N_M, arrête
    # l'objet porté qu'on ramène contre lui.
    CONTACT_MAIN_M = 0.0
    # Une main touche une face si son point de contact est sur la face, à
    # BORD_FACE_M près (la paume a une étendue).
    BORD_FACE_M = 0.02
    RAYON_CONTACT_M = 0.015
    VITESSE_ROTATION_DEG_S = 40.0
    ROTATION_CHUTE_DEG = 60.0
    # Au port (mains du G1), l'objet tenu ne suit les mains que par le
    # frottement de leurs contacts (essai GPU du 5 décembre 2026, 10 h 40 ;
    # avant, il restait collé au robot en lacet et ne tournait autour de la
    # ligne des mains que sous son poids, la marche n'y faisant rien : les
    # rejeux de #48 à #50 annonçaient un dépôt).
    #  - Autour de la ligne des mains, un pendule : son poids et ce que la
    #    marche impose aux mains (la poussée de chaque pas, l'accélération
    #    centripète dans les virages) contre le frottement en rotation des
    #    contacts (le couple
    #    retenu, RAYON_CONTACT_M) ; collé tant que le couple à leur faire
    #    passer reste sous lui, il glisse au-delà (I θ̈ = τ − τf) et s'arrête
    #    là où il le retient de nouveau. Les paumes qui tournent l'entraînent.
    #  - En lacet, il suit le robot tant que le frottement des deux contacts, à
    #    une largeur l'un de l'autre, retient l'accélération de lacet de la
    #    base (Iz α) ; au-delà, il glisse.
    # La marche : à chaque pas (MARCHE_PAS_HZ), une poussée brève des mains
    # vers l'avant, MARCHE_ACCEL_M_S2 au plus à MARCHE_VITESSE_REF_M_S (en
    # proportion de la vitesse que la base a prise : elle suit sa consigne en
    # REPONSE_MARCHE_S), et un freinage plus doux (moyenne nulle : cos⁶ de la
    # phase du pas). Calée sur l'essai du 5/12 (test_redressement_port) : carton
    # de 0,5 kg, ligne des mains 8,8 cm au-dessus de son centre et lui 0,3 cm
    # devant, frottement en rotation des contacts retenant 0,058 N·m (au moins
    # 0,031 mesurés : à l'arrêt, il y est resté à 4,2° de son équilibre,
    # test_port_1205) : 6° atteints après 12 s de marche (l'essai : 15,8 s),
    # gardé à +7° à l'arrêt (l'essai : +6,0° depuis le torse, +6,8° depuis la
    # verticale, confirmés). Le contact par défaut (RAYON_CONTACT_M) retient
    # plus de trois fois plus : la marche n'y fait rien. Le
    # banc relève désormais les accélérations du bassin pour vérifier ce
    # modèle de la marche.
    MARCHE_PAS_HZ = 2.9
    MARCHE_ACCEL_M_S2 = 2.4
    MARCHE_VITESSE_REF_M_S = 0.30
    REPONSE_MARCHE_S = 0.4
    # Les paumes du G1 sur le carton de T1 (contacts_t1), calées sur les essais
    # GPU du 5/12, 10 h 40 et 16 h 16, et du 8/12, 13 h 25 : le frottement en
    # rotation des contacts SUIT LE SERRAGE (rayon effectif RAYON_CONTACT_T1_M :
    # 2·⅔·μ·N·r, N la force vraie d'une main, celle du juge, au port ; 0,006 N·m
    # par newton), et le glissement est freiné en plus
    # (AMORTISSEMENT_BASCULE_T1_NMS, N·m·s/rad). Ainsi, avec la marche
    # ci-dessus, inchangée, ces contacts et la vitesse de chaque essai :
    # 0,31°/s en marchant pour 0,32 mesurés à 16 h 16 (12,2 N vrais par main,
    # centre 0,65 cm devant la ligne des mains), 1,21°/s pour 1,2 à 13 h 25
    # (10,4 N, centre 1,05 cm devant) ; 0,38 pour 0,31 à 10 h 40 (9,6 N).
    # Par défaut, rien ne change (pas d'amortissement).
    RAYON_CONTACT_T1_M = 0.0056
    AMORTISSEMENT_BASCULE_T1_NMS = 0.25
    AMORTISSEMENT_BASCULE_NMS = 0.0
    # Les bras du robot simulé sont à leur consigne d'un pas à l'autre, et
    # cette consigne avance par marches (l'IK ne bouge pas en deçà de 0,1°) :
    # dérivée deux fois, de fausses accélérations (8 rad/s² pour un geste lent
    # de 3°/s). Asservis, les vrais bras la suivent en quelques centièmes de
    # seconde : l'accélération des paumes que sent l'objet tenu est celle d'un
    # bras qui suit sa consigne en REPONSE_BRAS_S (deux retards du premier ordre).
    REPONSE_BRAS_S = 0.05
    TORSE_X_M = 0.10
    RAIDEUR_TORSE_N_M = 500.0
    _BRAS = tuple(f"{c}_{a}" for c in ("left", "right") for a in (
        "shoulder_pitch_joint", "shoulder_roll_joint", "shoulder_yaw_joint", "elbow_joint",
        "wrist_roll_joint"))
    STATION_RADIUS_M = 0.30

    def __init__(self, *, carte: Optional[Carte] = None,
                 start: Tuple[float, float, float] = (0.0, 0.0, 0.0),
                 proximity_guard: bool = True, manipulation: bool = True,
                 objects=(), battery_percent: Optional[float] = None,
                 grasp_succeeds: bool = True, tick_hz: float = 50.0,
                 max_twist: Twist = Twist(0.4, 0.2, 0.8), people=(),
                 speech: bool = False, seed: int = 0, time_scale: float = 1.0,
                 site_map: Optional[SiteMap] = None, battery_drain_per_s: float = 0.0,
                 battery_drain_per_m: float = 0.0, charge_per_s: float = 1.0,
                 horloge: Optional[Callable[[], float]] = None,
                 contact_main_m: Optional[float] = None, poignets_29dof: bool = False,
                 plateaux=()):
        self.poignets_29dof = bool(poignets_29dof)
        # Posture (consigne de la marche, _BaseGlissante.posture) : tangage de
        # la taille (rad) et abaissement du bassin (m, voir hauteur_bassin).
        self.tangage_taille = 0.0
        self.abaissement_bassin = 0.0
        self.plateaux = [tuple(float(v) for v in p) for p in plateaux]
        self._sur_plateau = False
        # Mains idéales : milieu des contacts au début du levage (_porter).
        self._contacts_prise: Optional[np.ndarray] = None
        if contact_main_m is not None:
            self.CONTACT_MAIN_M = float(contact_main_m)
        if horloge is not None:
            self.clock = horloge
        elif time_scale == 1.0:
            self.clock = time.monotonic
        else:
            t0 = time.monotonic()
            self.clock = lambda: t0 + (time.monotonic() - t0) * time_scale
        self._echelle = float(time_scale)
        self.carte = carte or Carte(-5.0, -5.0, 5.0, 5.0)
        with contextlib.redirect_stdout(io.StringIO()):
            self.raw_hal = _HALSimulee(f"g1_simule_{id(self):x}")
            self.raw_hal.batterie = battery_percent
            self.hal = NormalizedRobotHAL(self.raw_hal, build_g1_normalizer())
            self.hal.initialize_all()
        self.watchdog = WatchdogSystem(self.hal)
        self.x, self.y, self.heading = (float(v) for v in start)
        self.fallen = False
        self.people: List[SimulatedPerson] = list(people)
        self.objects: List[SimulatedObject] = list(objects)
        self.held: Optional[SimulatedObject] = None
        self.grasp_succeeds = grasp_succeeds
        self.errors: List[str] = []
        self.ticks = 0
        self._dt = 1.0 / tick_hz
        self._dernier_pas: Optional[float] = None
        # Instant de la mesure lidar : le début du pas en cours, toujours
        # antérieur à l'instant où le gardien l'évalue (un horodatage pris
        # après lui paraîtrait venir du futur et arrêterait le robot).
        self._t_mesure = self._t_prec = self.clock()
        self.adapter = _BaseGlissante(self, self._dt, max_twist)
        self.guard = (GardienProximite(self._scan, self._pose_xyc,
                                       obstacles=self.carte.obstacles, horloge=self.clock)
                      if proximity_guard else None)
        self.site_map = site_map if site_map is not None else SiteMap()
        self.zone_guard = GardienZones(self.site_map, self._pose_xyc)
        self._decharge = (float(battery_drain_per_s), float(battery_drain_per_m))
        self._recharge = float(charge_per_s)
        # Santé matérielle : températures des moteurs (simulées), statut
        # thermique, qui bride la marche.
        self.health = HardwareHealthService(self.hal, clock=self.clock)
        self.locomotion = LocomotionService(self.adapter, self._etat_base, self._envoyer,
                                            clock=self.clock, gardien=self.guard,
                                            zones=self.zone_guard, thermique=self.health)
        self.navigation = NavigationService(self.carte, self._pose2d, self.locomotion,
                                            horloge=self.clock, site_map=self.site_map)
        # Bras : cinématique de l'URDF, contact avec l'objet, efforts mesurés
        # (voir _envoyer) : la prise mesurée du service de manipulation.
        self.modele_bras = ModeleBras()
        self.modele_contact = self.modele_bras.au_contact(self.CONTACT_MAIN_M)
        self._limites_couple = {d.joint_id: d.limits.torque_max
                                for d in self.raw_hal.get_joint_definitions()}
        self.effort_fault: Optional[str] = None
        # Bras qui s'affaissent sous leur poids (moteurs souples), comme
        # constaté sur GPU le 2026-10-29 : le tangage d'épaule mesuré est
        # plus grand que sa consigne de `affaissement_rad` (main plus basse).
        self.affaissement_rad = 0.0
        # Poignets, coude et lacet d'épaule qui CÈDENT au contact (constaté
        # sur GPU le 2026-10-29) : leur raideur multipliée par
        # `souplesse_poignets` (le quart par défaut, réglé pour des mains qui
        # touchent à leur repère ; avec celles du G1, contact_main_m=0.11, 0,75
        # donne ~460 N/m au point de contact, gains raidis, comme mesuré sur
        # GPU le 5 novembre 2026 : 6,6 N pour 1,3 cm de consigne au-delà de
        # la face ; le quart y donnerait 160). Le lacet du poignet n'est pas
        # une articulation du HAL simulé (23 DOF) : il est rendu dans les
        # angles et les couples mesurés, comme l'encodeur et le couple estimé
        # du vrai G1 29 DOF (consigne 0, non commandable). poignets_29dof :
        # le tangage et le lacet du poignet, rendus de même, et COMMANDÉS
        # comme les siens (_envoyer, _consignes_poignets) : chaque bras a les
        # 7 articulations du G1 29 DOF, que commande le banc Isaac T1, de quoi
        # tenir la pose entière d'une main (position et orientation : le
        # retour en corps rigide de la prise).
        self.poignets_cedent = False
        self.souplesse_poignets = 0.25
        # Pannes d'articulation des bras (vrais desserrages : test_desserrage_port),
        # vérité du monde simulé, jamais lue par l'OS : le moteur qui tient
        # l'articulation à `decalage_articulations[j]` rad de sa consigne (il a
        # glissé), et celui qui ne garde que `raideur_articulations[j]` de sa
        # raideur (il faiblit).
        self.decalage_articulations: Dict[str, float] = {}
        self.raideur_articulations: Dict[str, float] = {}
        self.raideur_active = False
        self.changements_raideur: List[bool] = []
        self._poignets = {f"{c}_wrist_{a}_joint": 0.0 for c in ("left", "right")
                          for a in (("pitch", "yaw") if self.poignets_29dof else ("yaw",))}
        self._couples_poignets = dict(self._poignets)
        self._consignes_poignets = dict(self._poignets)
        # Force de contact de chaque main sur l'objet (N), vérité du monde
        # simulé (jamais lue par l'OS) ; couples estimés : bruit (par exemple
        # BruitCouples du banc Isaac) appliqué aux couples des bras, ou None.
        self.forces_contact = {"left": 0.0, "right": 0.0}
        self.bruit_couples = None
        self.couples_vrais: Dict[str, float] = {}
        self._consignes_roulis: Dict[str, float] = {}
        self._suivre_consignes_roulis()
        self.object_tilt_deg: Optional[float] = None
        self._decalage_prise: Optional[float] = None
        # Objet tenu (vérité du monde simulé) : centre moins milieu des points
        # de contact au moment de la prise (repère du robot), sa rotation
        # autour de la ligne des mains (degrés) et s'il est vu par la caméra
        # de tête (`objet_visible`, None : jamais).
        self._centre_tenu: Optional[np.ndarray] = None
        self.rotation_objet_deg = 0.0
        # Rotation des paumes autour de la ligne des mains depuis la prise
        # (degrés, sens de la caméra : positif, le dessus de l'objet vers
        # l'avant) et son accélération (rad/s²) ; vitesse du glissement de
        # l'objet entre elles (rad/s, même sens) ; la base vue par l'objet
        # (consigne, vitesse suivie, phase du pas) et son lacet suivi.
        self._ori_mains0: Optional[Tuple[np.ndarray, np.ndarray]] = None
        self._rotation_mains_deg, self._accel_rotation_mains = 0.0, 0.0
        self._rotations_mains: List[float] = []
        self._paumes_suivies: Optional[List[float]] = None   # REPONSE_BRAS_S
        self._vitesse_bascule = 0.0
        self._twist = (0.0, 0.0, 0.0)
        self._vx_suivie, self._phase_pas = 0.0, 0.0
        self._cap_prec: Optional[float] = None
        self._vitesse_lacet_objet = 0.0
        self.objet_visible: Optional[bool] = True
        self.force_torse = 0.0
        self.forearm_table_contacts = 0
        # Objet tenu qui glisse vers le bas entre les mains (m, m/s) quand leur
        # frottement ne porte plus son poids (_porter), et enfoncement de la
        # main COMMANDÉE dans la face qu'elle touche (m, par main) : vérité du
        # monde simulé, jamais lue par l'OS (campagne de cartons).
        self.glissement_m, self._glissement_v = 0.0, 0.0
        self.enfoncement_commande = {"left": 0.0, "right": 0.0}
        # Objets échappés aux mains sans que l'OS les lâche (glissés, trop
        # tournés, mains qui ne serrent plus pendant un geste de port) :
        # (instant, cause, geste de l'OS), vérité du monde simulé.
        self.chutes: List[Tuple[float, str, str]] = []
        mesures = MesuresBras(self.modele_bras, self._angles_bras, self._efforts_bras,
                              lambda: self.hauteur_bassin,
                              couple_max={**{j: self._limites_couple[j] for j in self._BRAS},
                                          **{j: 5.0 for j in self._poignets}},
                              inclinaison=self._inclinaison, raideur=self._regler_raideur,
                              rotation=self._rotation_vue,
                              contact_main_m=self.CONTACT_MAIN_M,
                              arret_urgence=lambda: self.hal.estop_active,
                              commandables=self._BRAS + (tuple(self._poignets)
                                                         if self.poignets_29dof else ()))
        self.manipulation = (ManipulationService(self.adapter.pose_bras, self._mains,
                                                 self._vers_robot, self._prise_tient,
                                                 gardien=self.guard, horloge=self.clock,
                                                 mesures=mesures,
                                                 posture=(self.locomotion.posture
                                                          if self.poignets_29dof else None))
                             if manipulation else None)
        self.perception = SimulatedPerception(self)
        # Personnes : les VRAIS services de détection-suivi et de suivi, sur
        # un détecteur simulé (pas d'image, pas de modèle).
        self.people_service = PeopleService(SimulatedPersonDetector(self, seed),
                                            source_pose=self._pose_xyc, horloge=self.clock)
        self.follow_service = FollowService(self.people_service, self.locomotion, self.guard,
                                            source_pose=self._pose_xyc, horloge=self.clock,
                                            navigation=self.navigation)
        self._phrases: List[Tuple[float, str]] = []
        self._verrou_phrases = threading.Lock()
        self.speech = (SpeechService(_MicroSimule(self), _TranscriptionSimulee(self))
                       if speech else None)
        # Synthèse vocale factice : `voice.spoken` garde ce que le robot a dit.
        from axis_os.services.speech.synthesis import FakeSpeechSynthesizer
        self.voice = FakeSpeechSynthesizer()
        # Notifications vers l'opérateur : `notification_sink.delivered`
        # garde celles que l'opérateur a reçues.
        self.notification_sink = FakeNotificationSink()
        self.notifications = NotificationCenter(self.notification_sink, horloge=self.clock)
        # Sons de l'OS (`sounds.played`) et réseau (`network.state`), factices.
        self.sounds = FakeSoundPlayer()
        self.network = FakeNetworkProbe("online")
        self._arret = threading.Event()
        self._fil: Optional[threading.Thread] = None

    # ---- monde -----------------------------------------------------------

    def add_person(self, x: float, y: float, **kw) -> SimulatedPerson:
        """Une personne debout en (x, y), que voient le gardien de proximité
        et la caméra (voir SimulatedPerson pour `kw` et pour la faire
        marcher)."""
        p = SimulatedPerson(x, y, **kw)
        self.people.append(p)
        return p

    def hear(self, text: str, after_s: float = 0.0) -> None:
        """Le micro entendra `text` dans `after_s` secondes du robot (exige
        speech=True)."""
        with self._verrou_phrases:
            self._phrases.append((self.clock() + max(0.0, after_s), str(text)))
            self._phrases.sort()

    def _phrase_due(self) -> bool:
        with self._verrou_phrases:
            return bool(self._phrases) and self._phrases[0][0] <= self.clock()

    def _prendre_phrase(self) -> str:
        with self._verrou_phrases:
            if self._phrases and self._phrases[0][0] <= self.clock():
                return self._phrases.pop(0)[1]
            return ""

    def clear_people(self) -> None:
        self.people.clear()

    def set_battery(self, percent: Optional[float]) -> None:
        """Charge de la batterie (None : inconnue)."""
        self.raw_hal.batterie = percent

    def fall(self) -> None:
        """Simule une chute : la locomotion la détecte au pas suivant."""
        self.fallen = True

    @property
    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.heading

    # ---- cycle de vie ----------------------------------------------------

    def start(self, fil: bool = True) -> "SimulatedRobot":
        """Démarre les services et la boucle qui les cadence ; fil=False :
        sans la boucle, le test fait lui-même les pas (pas(), voir horloge)."""
        self.locomotion.start()
        self.navigation.start()
        if self.manipulation is not None:
            self.manipulation.start()
        self.perception.start()
        self.people_service.start()
        self.follow_service.start()
        if self.speech is not None:
            self.speech.start()
        self._arret.clear()
        self._t_prec = self.clock()
        if fil:
            self._fil = threading.Thread(target=self._boucle, daemon=True, name="robot-simule")
            self._fil.start()
        return self

    def stop(self) -> None:
        self._arret.set()
        if self._fil is not None:
            self._fil.join(timeout=2.0)
            self._fil = None

    def __enter__(self) -> "SimulatedRobot":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    def make_runtime(self, **kw):
        """Un PlayStoreRuntime en profil SIMULATION, branché sur ce robot et
        ses services. Les permissions DANGEROUS y sont accordées sans humain
        (accepter_tout_SIMULATION) : c'est un banc d'essai, jamais un robot
        réel. Les mots-clés passés remplacent les réglages par défaut."""
        from axis_os.store.runtime.play_store import PlayStoreRuntime, accepter_tout_SIMULATION
        from axis_os.store.runtime.profil import Profil
        reglages = dict(locomotion_service=self.locomotion, perception_service=self.perception,
                        navigation_service=self.navigation,
                        manipulation_service=self.manipulation,
                        speech_synthesizer=self.voice, speech_service=self.speech,
                        people_service=self.people_service,
                        follow_service=self.follow_service,
                        site_map=self.site_map, notifications=self.notifications,
                        hardware_health=self.health, sound_player=self.sounds,
                        network_probe=self.network,
                        clock=self.clock, profil=Profil.SIMULATION,
                        confirmer_permissions=accepter_tout_SIMULATION)
        reglages.update(kw)
        with contextlib.redirect_stdout(io.StringIO()):
            return PlayStoreRuntime(self.hal, self.watchdog, **reglages)

    def _boucle(self) -> None:
        """La boucle du robot : les personnes bougent ; détection des
        personnes (à 10 Hz), suivi, navigation, locomotion, manipulation,
        puis l'objet porté suit les mains. Une exception d'un service est
        notée dans `errors`, sans arrêter la boucle."""
        while not self._arret.is_set():
            t0 = time.monotonic()
            self.pas()
            self._arret.wait(max(0.0, self._dt / self._echelle - (time.monotonic() - t0)))

    def pas(self) -> None:
        """Un pas de la boucle du robot, à l'instant de son horloge."""
        self._t_mesure = self.clock()
        for p in list(self.people):
            p._avancer(self._t_mesure - self._t_prec)
        self._t_prec = self._t_mesure
        self._batterie(self._t_mesure)
        services = [self.health, self.follow_service, self.navigation, self.locomotion,
                    self.manipulation]
        if self.ticks % self.PEOPLE_EVERY == 0:
            services.insert(0, self.people_service)
        for service in services:
            if service is None:
                continue
            try:
                service.tick()
            except Exception as exc:        # noqa: BLE001 — noté pour le test
                if len(self.errors) < 100:
                    self.errors.append(f"{service.service_id} : {exc!r}"[:300])
        if self.manipulation is not None:
            self._contact()
        self._porter()
        self.ticks += 1

    # ---- base, capteurs et mains simulés ----------------------------------

    def set_motor_temperature(self, joint: str, celsius: float) -> None:
        """Température que mesure le capteur simulé du moteur `joint`."""
        self.raw_hal.get_actuator(joint)._temperature = float(celsius)

    @property
    def battery_percent(self) -> Optional[float]:
        return self.raw_hal.batterie

    @battery_percent.setter
    def battery_percent(self, v: Optional[float]) -> None:
        self.raw_hal.batterie = v

    @property
    def charging(self) -> bool:
        return self.raw_hal.en_charge

    def _batterie(self, t: float) -> None:
        """Décharge (temps, distance) ou recharge à la station."""
        hal = self.raw_hal
        prec = getattr(self, "_t_batterie", None)
        pos = (self.x, self.y)
        self._t_batterie, pos_prec = t, getattr(self, "_pos_batterie", pos)
        self._pos_batterie = pos
        if hal.batterie is None or prec is None:
            return
        dt = max(0.0, t - prec)
        station = self.site_map.current.station()
        hal.en_charge = (station is not None and not self.hal.estop_active and
                         math.hypot(station.x - self.x, station.y - self.y) <= self.STATION_RADIUS_M)
        if hal.en_charge:
            hal.batterie = min(100.0, hal.batterie + self._recharge * dt)
        else:
            d = math.hypot(pos[0] - pos_prec[0], pos[1] - pos_prec[1])
            hal.batterie = max(0.0, hal.batterie - self._decharge[0] * dt - self._decharge[1] * d)

    def _avancer(self, twist: Twist) -> None:
        """Intègre la vitesse de la base depuis le pas précédent. Sous
        arrêt d'urgence, la base ne bouge plus (moteurs coupés)."""
        maintenant = self.clock()
        dt = 0.0 if self._dernier_pas is None else min(0.1, maintenant - self._dernier_pas)
        self._dernier_pas = maintenant
        if self.hal.estop_active or self.fallen:
            self._twist = (0.0, 0.0, 0.0)
            return
        self._twist = (float(twist.vx), float(twist.vy), float(twist.wz))
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.x += (twist.vx * c - twist.vy * s) * dt
        self.y += (twist.vx * s + twist.vy * c) * dt
        self.heading += twist.wz * dt

    @property
    def hauteur_bassin(self) -> float:
        """Hauteur du bassin (m) : debout (PELVIS_HEIGHT_M, qu'un test peut
        changer), moins l'abaissement de la consigne de posture."""
        return self.PELVIS_HEIGHT_M - self.abaissement_bassin

    def _etat_base(self) -> BaseState:
        return BaseState(quat_wxyz=(1.0, 0.0, 0.0, 0.0), ang_vel_body=(0.0, 0.0, 0.0),
                         joint_pos=self._angles_bras(), joint_vel={})

    def _envoyer(self, cibles: Dict[str, float]) -> Dict[str, HALStatus]:
        """Cibles des bras (convention brute du G1, celle des postures de la
        manipulation) -> articulations, à travers leurs garde-fous ; puis le
        contact : une main ne traverse pas l'objet qu'elle touche, et le
        roulis d'épaule mesure alors l'effort du serrage."""
        # Tangage et lacet du poignet (hors du HAL 23 DOF) : consignes gardées
        # ici, dans les bornes de l'URDF, pour le contact.
        poignets = {j: v for j, v in cibles.items() if j in self._poignets
                    and self.poignets_29dof}
        for j, v in poignets.items():
            lo, hi = self.modele_bras.gauche.bornes.get(j) or self.modele_bras.droite.bornes[j]
            self._consignes_poignets[j] = min(hi, max(lo, float(v)))
        statuts = self.raw_hal.send_joint_commands(
            {j: ActuatorCommand(mode=ControlMode.POSITION, position=v) for j, v in cibles.items()
             if j not in poignets})
        statuts.update({j: HALStatus.OK for j in poignets})
        self._contact()
        return statuts

    def _suivre_consignes_roulis(self) -> None:
        """Retient la dernière consigne acceptée de chaque roulis d'épaule,
        d'où qu'elle vienne (manipulation, move_to_pose, posture de repos) :
        c'est elle que le contact compare à la position réelle."""
        for j in self._BRAS:
            act = self.raw_hal.get_actuator(j)
            # Consigne de départ : la position initiale (jamais la position
            # cédée au contact, qui s'y accumulerait pas après pas).
            self._consignes_roulis[j] = float(act._position)
            envoi = act.send_command

            def enveloppe(command, defer_publish=False, _envoi=envoi, _j=j):
                st = _envoi(command, defer_publish)
                if st is HALStatus.OK and command.position is not None:
                    self._consignes_roulis[_j] = float(command.position)
                return st
            act.send_command = enveloppe

    def _angles_bras(self) -> Dict[str, float]:
        etat = self.raw_hal.get_full_state()
        angles = {j: etat[j].position for j in self._BRAS if j in etat}
        angles.update(self._poignets)
        if self.poignets_29dof:
            # La taille du G1 29 DOF : penchée par la consigne de posture.
            angles["waist_pitch_joint"] = self.tangage_taille
        return angles

    def _regler_raideur(self, active: bool) -> None:
        """Gains des poignets et du coude (MesuresBras.raideur)."""
        self.raideur_active = bool(active)
        self.changements_raideur.append(bool(active))

    def _efforts_bras(self) -> Dict[str, Tuple[float, float]]:
        """{articulation: (couple mesuré, âge de la mesure)} ; effort_fault
        simule un capteur en panne : « absent », « nan » ou « stale »."""
        etat = self.raw_hal.get_full_state()
        maintenant = time.time_ns()
        sortie = {j: (etat[j].torque, (maintenant - etat[j].timestamp_ns) / 1e9)
                  for j in self._BRAS if j in etat}
        sortie.update({j: (v, 0.0) for j, v in self._couples_poignets.items()})
        if self.effort_fault == "absent":
            sortie.pop("left_shoulder_roll_joint", None)
        elif self.effort_fault == "nan":
            sortie["left_shoulder_roll_joint"] = (float("nan"), 0.0)
        elif self.effort_fault == "stale":
            sortie["right_shoulder_roll_joint"] = (sortie["right_shoulder_roll_joint"][0], 5.0)
        return sortie

    def _objet_entre_les_mains(self, q: Dict[str, float]):
        """L'objet dont une main toucherait une face, à ces angles."""
        g, d = (self._vers_monde_bassin(p) for p in self.modele_contact.mains(q))
        milieu = (g + d) / 2.0
        for o in self.objects:
            w, prof, h = o.size
            c = self._vers_robot(o.position)
            m = self._vers_robot(milieu)
            if abs(m[0] - c[0]) < prof / 2.0 + 0.02 and abs(milieu[2] - o.position[2]) \
                    < h / 2.0 + 0.02 and abs(m[1] - c[1]) < w / 2.0:
                return o
        return None

    def _vers_monde_bassin(self, p) -> np.ndarray:
        """Point du repère du bassin -> repère monde."""
        return self._vers_monde(float(p[0]), float(p[1]), float(p[2]) + self.hauteur_bassin)

    def _kp(self, j: str) -> float:
        """Raideur (N·m/rad) de l'articulation `j` en ce moment."""
        nom = j.split("_", 1)[1]
        kp = self.KP_BRAS.get(nom, 40.0)
        if nom in self.RAIDIS:
            if self.poignets_cedent:
                kp *= self.souplesse_poignets
            if self.raideur_active:
                kp = min(2.0 * kp, max(kp, 100.0))
        return kp * self.raideur_articulations.get(j, 1.0)

    def _contact(self) -> None:
        """Chaque articulation des bras va à sa consigne (le tangage plus bas
        de `affaissement_rad`) ; une main qui entrerait dans l'objet s'arrête
        sur sa face, les articulations cèdent selon leur raideur, la force
        de contact monte (raideur de l'objet en série), et chaque couple est
        le poids du bras plus Jᵀ de cette force."""
        q = {}
        for j in self._BRAS:
            q[j] = self._consignes_roulis.get(j, self.raw_hal.get_actuator(j)._position)
        q.update(self._consignes_poignets)
        for j in ("left_shoulder_pitch_joint", "right_shoulder_pitch_joint"):
            q[j] += self.affaissement_rad
        for j, d in self.decalage_articulations.items():
            q[j] += d
        cmd = dict(q)
        o = self._objet_entre_les_mains(cmd)
        couples = {}
        externes = self._efforts_objet_tenu(cmd)
        self._equilibre = {}                  # côté : (force, souplesse le long de n, n)
        for cote, signe in (("left", 1.0), ("right", -1.0)):
            chaine = self.modele_contact.gauche if cote == "left" else self.modele_contact.droite
            joints = [j for j in list(self._BRAS) + list(self._poignets) if j.startswith(cote)]
            lam = 0.0
            self.enfoncement_commande[cote] = 0.0
            if o is not None:
                c = self._vers_robot(o.position)
                # le long de la normale des faces latérales de l'objet (lacet
                # replié comme ManipulationService : size[0] est entre les mains)
                a = (o.lacet - self.heading + math.pi / 4) % (math.pi / 2) - math.pi / 4
                n = np.array([-math.sin(a), math.cos(a), 0.0]) * signe     # vers cette main
                limite = o.size[0] / 2.0 + self.DEMI_MAIN_M
                # La face est un rectangle (profondeur × hauteur), pas un plan
                # infini : une main à côté du coin d'un carton tourné ne le touche pas.
                p0 = chaine.main(q)
                if abs(float((p0[:2] - c[:2]) @ np.array([math.cos(a), math.sin(a)]))) \
                        > o.size[1] / 2.0 + self.BORD_FACE_M \
                        or abs(float(self._vers_monde_bassin(p0)[2]) - o.position[2]) \
                        > o.size[2] / 2.0 + self.BORD_FACE_M:
                    o_cote = None
                else:
                    o_cote = o
            else:
                o_cote = None
            if o_cote is not None:
                souplesse = np.array([1.0 / self._kp(j) for j in joints])
                for k_ in range(4):
                    main = chaine.main(q)
                    s_ = float((main[:2] - c[:2]) @ n[:2])
                    if k_ == 0:                    # q est encore la consigne
                        self.enfoncement_commande[cote] = max(0.0, limite - s_)
                    reste = s_ - (limite - lam / o.raideur_n_m)
                    if lam <= 0.0 and reste >= 0.0:
                        break
                    g = n @ chaine.jacobienne(q, joints)
                    cede = float(g @ (souplesse * g)) + 1.0 / o.raideur_n_m
                    lam = max(0.0, lam - reste / cede)
                    for j, dq in zip(joints, souplesse * g * lam):
                        q[j] = cmd[j] + float(dq)
            self.forces_contact[cote] = lam
            if o_cote is not None and o_cote is self.held and lam > 0.0:
                self._equilibre[cote] = (lam, cede, n * signe)
            w = externes.get(cote)
            if w is not None:
                # Ce que l'objet tenu (poids, basculement) et le torse
                # imposent à la main : les articulations cèdent d'autant.
                tau = chaine.jacobienne(q, joints, rotation=True).T @ w
                for j, t_ in zip(joints, tau):
                    q[j] += float(t_) / self._kp(j)
            grav = chaine.couples_gravite(q, joints)
            for j, gj in zip(joints, grav):
                couples[j] = float(gj) + self._kp(j) * (cmd[j] - q[j])
            couples[f"{cote}_shoulder_roll_joint"] += signe * self.COUPLE_REPOS_NM
        self.couples_vrais = dict(couples)        # avant le bruit d'estimation (vérité)
        if self.bruit_couples is not None:
            noms = sorted(couples)
            couples = dict(zip(noms, self.bruit_couples([couples[j] for j in noms])))
        for j in self._BRAS:
            act = self.raw_hal.get_actuator(j)
            act._position, act._torque = q[j], couples[j]
        for j in self._poignets:
            self._poignets[j], self._couples_poignets[j] = q[j], couples[j]

    def _bras_levier(self) -> float:
        """Bras de levier horizontal (m) du centre de l'objet tenu autour de
        la ligne des mains, tourné de rotation_objet_deg : e cos θ - z sin θ,
        e devant la ligne (+), z au-dessus d'elle (+). Le poids fait tourner
        l'objet dans le sens qui l'annule : sous la ligne (z < 0), il revient
        (pendule) ; au-dessus, il s'en éloigne. θ : ce dont il a glissé entre
        les paumes, moins ce dont elles ont tourné (sens de la caméra)."""
        th = math.radians(self.rotation_objet_deg - self._rotation_mains_deg)
        e, z = float(self._centre_tenu[0]), float(self._centre_tenu[2])
        return e * math.cos(th) - z * math.sin(th)

    def _efforts_objet_tenu(self, q: Dict[str, float]) -> Dict[str, np.ndarray]:
        """Effort (force et moment, 6 valeurs, repère du bassin) que l'objet
        tenu exerce sur chaque main : la moitié de son poids, le couple de
        basculement de son centre décalé de la ligne des mains, plafonné à ce
        que le frottement en rotation des mains retient (au-delà, il tourne,
        puis tombe : voir _porter), et la poussée du torse s'il y est appuyé
        (torse et carton : RAIDEUR_TORSE_N_M, sur l'enfoncement commandé)."""
        if self.held is None or self._centre_tenu is None:
            self.force_torse = 0.0
            return {}
        g, d = self.modele_contact.mains(q)
        milieu = (g + d) / 2.0
        a = (g - d) / max(1e-9, float(np.linalg.norm(g - d)))
        poids = self._masse(self.held) * 9.81
        retenu = 2.0 * (2.0 / 3.0) * self._frottement(self.held) \
            * min(self.forces_contact.values()) * self.RAYON_CONTACT_M
        couple = max(-retenu, min(retenu, poids * self._bras_levier()))
        prof = self.held.size[1]
        avant = float(milieu[0] + self._centre_tenu[0]) - prof / 2.0
        p = max(0.0, self.TORSE_X_M - avant)
        self.force_torse = self.RAIDEUR_TORSE_N_M * p
        sortie = {}
        # Qui glisse ne pèse sur les mains que de ce que leur frottement retient.
        porte = 0.0 if self._sur_plateau else (
            min(poids, self._portance(self.held)) if self._glissement_v > 0.0 else poids)
        for cote in ("left", "right"):
            f = np.array([self.force_torse / 2.0, 0.0, -porte / 2.0])
            m = a * (couple / 2.0)
            sortie[cote] = np.concatenate([f, m])
        return sortie

    def _masse(self, o: SimulatedObject) -> float:
        return self.MASSE_OBJET_KG if o.masse_kg is None else float(o.masse_kg)

    def _frottement(self, o: SimulatedObject) -> float:
        return self.FROTTEMENT if o.frottement is None else float(o.frottement)

    def _portance(self, o: SimulatedObject) -> float:
        """Poids (N) que le frottement des deux mains porte : 2 μ min(N),
        la plus faible des deux forces normales (vérité du monde simulé)."""
        return 2.0 * self._frottement(o) * min(self.forces_contact.values())

    def _rotation_vue(self) -> Optional[float]:
        """Rotation de l'objet tenu autour de la ligne des mains (degrés),
        vue par la caméra de tête ; None sans objet, ou s'il n'est pas vu.
        Dans le sens de la caméra du banc (perception.boite.rotation_dessus :
        direct autour de gauche − droite, positif le dessus vers l'avant) :
        ce dont les paumes ont tourné, plus ce dont il a glissé entre elles
        (rotation_objet_deg, compté dans l'autre sens)."""
        if self.held is None or not self.objet_visible:
            return None
        return float(self._rotation_mains_deg - self.rotation_objet_deg)

    def _inclinaison(self) -> Optional[float]:
        """Inclinaison de l'objet tenu (degrés) : 5° par cm de décalage des
        mains par rapport à son milieu, en profondeur, au moment de la prise
        (le carton tenu du bout des mains bascule) ; object_tilt_deg la
        remplace si un test la fixe."""
        if self.held is None:
            return None
        if self.object_tilt_deg is not None:
            return float(self.object_tilt_deg)
        return 500.0 * abs(self._decalage_prise or 0.0)

    def _pose_xyc(self):
        return self.x, self.y, self.heading

    def _pose2d(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.heading, horodatage=self.clock())

    def _scan(self):
        """Balayage lidar : quelques points de sol (ignorés par le gardien),
        et chaque personne, en colonne de 0.2 à 1.7 m."""
        pts = [(self.x + 3.0 * math.cos(a), self.y + 3.0 * math.sin(a), 0.0)
               for a in np.linspace(0.0, 2 * math.pi, 8, endpoint=False)]
        for p in list(self.people):
            pts += [(p.x, p.y, z) for z in (0.2, 0.9, 1.7)]
        return np.asarray(pts, dtype=float), self._t_mesure

    def _vers_robot(self, p) -> np.ndarray:
        """Point du repère monde -> repère du robot (x devant, y à gauche)."""
        p = np.asarray(p, dtype=float)
        dx, dy = p[0] - self.x, p[1] - self.y
        c, s = math.cos(self.heading), math.sin(self.heading)
        return np.array([c * dx + s * dy, -s * dx + c * dy, p[2]])

    def _vers_monde(self, xr: float, yr: float, z: float) -> np.ndarray:
        c, s = math.cos(self.heading), math.sin(self.heading)
        return np.array([self.x + c * xr - s * yr, self.y + s * xr + c * yr, z])

    def _mains(self):
        """Position des mains dans le repère monde : cinématique de l'URDF,
        sur les angles mesurés des bras (33 cm entre elles, 0,29 m devant le
        bassin et 0,90 m de haut en posture de port)."""
        g, d = self.modele_bras.mains(self._angles_bras())
        return self._vers_monde_bassin(g), self._vers_monde_bassin(d)

    def _prise_tient(self) -> bool:
        """Vérification de prise : l'objet visé est-il serré entre les mains
        (les deux roulis en contact, serrés d'au moins 2 N·m), à mi-hauteur
        et à mi-profondeur (4 cm près), et la prise doit-elle réussir ? Si
        oui, il est porté. Une main du bout des doigts ne le tient pas."""
        objet = self.manipulation.objet if self.manipulation is not None else None
        if objet is None or not self.grasp_succeeds:
            return False
        if self.held is not None:
            return True
        proche = min(self.objects, default=None,
                     key=lambda o: math.dist(o.position, objet.centre))
        if proche is None or math.dist(proche.position, objet.centre) > 0.15:
            return False
        # Le frottement des deux mains porte l'objet (vérité du monde simulé).
        serre = self._portance(proche) >= self._masse(proche) * 9.81
        g, d = self._contacts()
        m = self._vers_robot((g + d) / 2.0)
        c = self._vers_robot(proche.position)
        # En profondeur : mains idéales, 4 cm du milieu au plus ; mains du G1,
        # n'importe où sur le carton, jusqu'à son arête : serré, il est levé,
        # puis il bascule autour de la ligne des mains s'il en est loin
        # (_porter ; constaté sur GPU le 5 novembre 2026, contact 11 cm
        # derrière le centre d'un carton de 20 cm, à son arête arrière).
        prof_max = 0.04 if not self.CONTACT_MAIN_M else proche.size[1] / 2.0 + 0.01
        if not serre or abs(m[0] - c[0]) > prof_max or abs((g[2] + d[2]) / 2.0 - proche.position[2]) \
                > proche.size[2] / 2.0 + 0.02:
            return False
        self._decalage_prise = float(m[0] - c[0])
        zc = (g[2] + d[2]) / 2.0 if self._contacts_prise is None else float(self._contacts_prise[2])
        self._centre_tenu = np.array([c[0] - m[0], c[1] - m[1], proche.position[2] - zc])
        self._lacet_tenu = proche.lacet - self.heading  # son lacet par rapport au robot
        self._pose_prise = tuple(proche.position)      # où il reposait sur la table
        self.rotation_objet_deg = 0.0
        self.glissement_m, self._glissement_v = 0.0, 0.0
        self.held = proche
        # Rien ne glisse ; les paumes, comptées dès le port (_mesurer_paumes).
        self._oublier_paumes()
        self._cap_prec, self._vitesse_lacet_objet = self.heading, self._twist[2]
        self._vx_suivie = self._twist[0]
        return True

    def _contacts(self):
        """Points de contact des mains (CONTACT_MAIN_M le long de chaque
        main), repère monde."""
        g, d = self.modele_contact.mains(self._angles_bras())
        return self._vers_monde_bassin(g), self._vers_monde_bassin(d)

    # Gestes où l'OS porte l'objet (levage de vérification compris) : il y
    # glisse si le frottement ne le porte plus, et le perdre, c'est une chute.
    _ETATS_PORT = (Etat.LEVAGE, Etat.RAMENER, Etat.TENU, Etat.MONTEE, Etat.DESCENTE, Etat.POSE)

    def _porte(self) -> bool:
        """L'OS porte-t-il l'objet ? Les gestes du port, et la repose tant que
        l'objet redescend à sa place (REPOSE, « redescendre ») : il y glisse,
        s'y met entre les mains, et le perdre en chemin est une chute."""
        m = self.manipulation
        return m.etat in self._ETATS_PORT or (
            m.etat is Etat.REPOSE and getattr(m, "_sous", "") == "redescendre")

    # Lâché par l'OS plus haut que cela au-dessus de sa place : il tombe (m).
    HAUTEUR_CHUTE_M = 0.03

    def _plateau_sous(self, o: SimulatedObject, enfonce_m: float = 0.03) -> Optional[float]:
        """Hauteur du plus haut plateau sous le centre de l'objet, pas plus
        haut que son fond à `enfonce_m` près (ce qu'il traverse, il est
        dessus), ou None."""
        x, y, z = o.position
        sous = [p[4] for p in self.plateaux if p[0] <= x <= p[1] and p[2] <= y <= p[3]
                and p[4] <= z - o.size[2] / 2.0 + enfonce_m + 1e-9]
        return max(sous) if sous else None

    def _au_dessus_de_sa_place(self) -> Optional[float]:
        """De combien l'objet tenu est au-dessus de sa place sur la table, là
        où il a été pris (m), s'il y est à l'aplomb ; None sinon."""
        x0, y0, z0 = getattr(self, "_pose_prise", (None, None, None))
        o = self.held
        if x0 is None or math.hypot(o.position[0] - x0, o.position[1] - y0) >= o.size[1] / 2.0:
            return None
        return o.position[2] - z0

    def _lacher(self, cause: Optional[str] = None) -> None:
        """L'objet n'est plus tenu, là où il est ; au-dessus de sa place, il
        y retombe, à plat, sinon au sol. `cause` : l'OS ne l'a pas lâché, c'est
        une chute ; lâché de plus de HAUTEUR_CHUTE_M au-dessus de sa place,
        c'en est une aussi (vérité du monde simulé, `chutes`)."""
        o, haut = self.held, self._au_dessus_de_sa_place()
        dessous = self._plateau_sous(o)
        if dessous is not None:
            haut = o.position[2] - o.size[2] / 2.0 - dessous
        if cause is None and haut is not None and haut > self.HAUTEUR_CHUTE_M:
            cause = f"lâché à {100 * haut:.0f} cm au-dessus de sa place"
        if cause is not None:
            self.chutes.append((self.clock(), cause, self.manipulation.etat.name))
        if dessous is not None:
            o.position = (o.position[0], o.position[1], dessous + o.size[2] / 2.0)
        else:
            o.position = self._pose_prise if haut is not None \
                else (o.position[0], o.position[1], o.size[2] / 2.0)
        self._sur_plateau = False
        self.held, self._centre_tenu, self.rotation_objet_deg = None, None, 0.0
        self.glissement_m, self._glissement_v = 0.0, 0.0
        self._oublier_paumes()

    def _oublier_paumes(self) -> None:
        """Plus rien en main : plus de rotation des paumes, ni de glissement."""
        self._ori_mains0 = None
        self._rotation_mains_deg, self._accel_rotation_mains = 0.0, 0.0
        self._rotations_mains, self._vitesse_bascule = [], 0.0
        self._paumes_suivies = None

    def _mesurer_paumes(self) -> None:
        """Rotation des paumes autour de la ligne des mains depuis le début du
        port (_rotation_mains_deg : leur rotation moyenne, angles des bras, le
        long de gauche − droite), et son accélération (_accel_rotation_mains).
        Comptée dès le port seulement : au levage et au retour, les paumes du
        robot simulé tournent de quelques degrés (la cinématique du levage ne
        tient pas leur orientation), ce que ce modèle ne fait pas suivre au
        carton, comme avant."""
        q = self._angles_bras()
        if self._ori_mains0 is None:
            if self.manipulation is not None and self.manipulation.etat is Etat.TENU:
                self._ori_mains0 = (self.modele_contact.gauche.pose(q)[1],
                                    self.modele_contact.droite.pose(q)[1])
            return
        (pg, rg), (pd, rd) = self.modele_contact.gauche.pose(q), self.modele_contact.droite.pose(q)
        rv = (_rotation_vecteur(rg @ self._ori_mains0[0].T)
              + _rotation_vecteur(rd @ self._ori_mains0[1].T)) / 2.0
        ligne = pg - pd
        th = float(rv @ (ligne / max(1e-9, float(np.linalg.norm(ligne)))))
        if self._paumes_suivies is None:
            self._paumes_suivies = [th, th]
        suivi, k = self._paumes_suivies, min(1.0, self._dt / self.REPONSE_BRAS_S)
        suivi[0] += (th - suivi[0]) * k
        suivi[1] += (suivi[0] - suivi[1]) * k
        h = self._rotations_mains
        h.append(suivi[1])
        del h[:-3]
        self._rotation_mains_deg = math.degrees(th)
        self._accel_rotation_mains = (h[-1] - 2.0 * h[-2] + h[-3]) / self._dt ** 2 \
            if len(h) == 3 else 0.0

    def _accel_mains_avant(self) -> float:
        """Accélération vers l'avant (m/s², repère du robot) que la marche
        impose aux mains : la poussée de chaque pas, à la vitesse que la base a
        prise (elle suit sa consigne en REPONSE_MARCHE_S), et, la base qui
        tourne, l'accélération centripète de l'objet tenu devant elle. Pas
        l'accélération de la base elle-même au départ et à l'arrêt : la
        politique de marche y redresse ou penche le buste, ce qui la compense
        (essai du 5/12 : à l'arrêt de 122,9 s, le carton a avancé de +4,9° à
        +5,8°, et non reculé, puis il est resté là)."""
        dt = self._dt
        vx, vy, wz = self._twist
        self._vx_suivie += (vx - self._vx_suivie) * min(1.0, dt / self.REPONSE_MARCHE_S)
        a = 0.0
        # La marche s'établit avec la vitesse que la base a prise (pas d'à-coup au
        # premier pas : l'essai du 5/12, de -3,8° à -3,3° en 1 s au départ).
        intensite = min(1.0, max(abs(self._vx_suivie), abs(vy), 0.25 * abs(wz))
                        / self.MARCHE_VITESSE_REF_M_S)
        if intensite > 0.0:
            self._phase_pas += 2.0 * math.pi * self.MARCHE_PAS_HZ * dt
            moyenne = 5.0 / 32.0                     # de max(0, cos)⁶ sur un pas
            p = max(0.0, math.cos(self._phase_pas)) ** 6
            a += self.MARCHE_ACCEL_M_S2 * intensite * (p - moyenne) / (1.0 - moyenne)
        return a - wz * wz * float(self._vers_robot(self.held.position)[0])

    def contacts_t1(self, haut_m: float, devant_m: float) -> None:
        """L'objet tenu par les paumes du G1 comme à T1 (voir RAYON_CONTACT_T1_M) :
        la ligne des mains `haut_m` au-dessus de son centre, lui `devant_m` devant
        elle (la vérité des essais : contact_rel), le frottement en rotation de
        leurs contacts proportionnel au serrage, le glissement amorti."""
        c = self._centre_tenu
        self._centre_tenu = np.array([devant_m, float(c[1]), -haut_m])
        self.RAYON_CONTACT_M = self.RAYON_CONTACT_T1_M
        self.AMORTISSEMENT_BASCULE_NMS = self.AMORTISSEMENT_BASCULE_T1_NMS

    def _basculer_a_la_marche(self, retenu: float, a: float) -> None:
        """Le pendule autour de la ligne des mains (voir MARCHE_PAS_HZ) :
        poids, accélération `a` des mains vers l'avant (_accel_mains_avant)
        et paumes qui tournent contre `retenu` (N·m) ; collé tant qu'il
        suffit, il glisse au-delà (rotation_objet_deg, sens du monde simulé)."""
        o = self.held
        m = self._masse(o)
        e, z = float(self._centre_tenu[0]), float(self._centre_tenu[2])
        inertie = m * (o.size[1] ** 2 + o.size[2] ** 2) / 12.0 + m * (e * e + z * z)
        phi = math.radians(self._rotation_mains_deg - self.rotation_objet_deg)
        x = e * math.cos(phi) + z * math.sin(phi)        # centre, repère du robot
        zz = -e * math.sin(phi) + z * math.cos(phi)
        couple = 9.81 * m * x - m * a * zz - inertie * self._accel_rotation_mains
        w, dt = self._vitesse_bascule, self._dt
        c = self.AMORTISSEMENT_BASCULE_NMS                # glissement freiné en plus (implicite)
        if w == 0.0:
            if abs(couple) <= retenu:
                return                                    # collé : il suit les paumes
            w = (couple - math.copysign(retenu, couple)) / (inertie + c * dt) * dt
        else:
            w2 = (inertie * w + (couple - math.copysign(retenu, w)) * dt) / (inertie + c * dt)
            w = 0.0 if w2 * w <= 0.0 else w2              # arrêté : le frottement le retient
        self._vitesse_bascule = w
        self.rotation_objet_deg -= math.degrees(w * dt)

    def _suivre_lacet(self) -> float:
        """Lacet de l'objet tenu par rapport au robot (rad) : il suit la base
        qui tourne tant que le frottement tangentiel des deux contacts (ce que
        le poids leur en laisse), à une largeur l'un de l'autre, retient son
        accélération de lacet (Iz α) ; au-delà, il prend du retard."""
        dt = self._dt
        w_base = 0.0 if self._cap_prec is None else \
            math.remainder(self.heading - self._cap_prec, 2.0 * math.pi) / dt
        self._cap_prec = self.heading
        o = self.held
        if not self.CONTACT_MAIN_M:
            self._vitesse_lacet_objet = w_base               # mains idéales : collé
            return self._lacet_tenu
        m, larg = self._masse(o), float(o.size[0])
        iz = m * (o.size[0] ** 2 + o.size[1] ** 2) / 12.0
        mu_n = self._frottement(o) * min(self.forces_contact.values())
        retenu = 2.0 * math.sqrt(max(0.0, mu_n ** 2 - (m * 9.81 / 2.0) ** 2)) * larg / 2.0
        a_max = retenu / max(iz, 1e-9) * dt
        self._vitesse_lacet_objet += max(-a_max, min(a_max, w_base - self._vitesse_lacet_objet))
        self._lacet_tenu += (self._vitesse_lacet_objet - w_base) * dt
        return self._lacet_tenu

    def _appuyer(self) -> None:
        """Objet tenu descendu jusqu'à un plateau : il y repose, et le
        plateau porte son poids ; les mains, plus bas que leur prise (bras qui
        cèdent sous la charge au début du levage, consigne un peu sous le
        plateau à la dépose), ne glissent pas pour autant le long de ses faces."""
        # Déjà posé dessus, il ne le traverse pas tant que son centre est
        # au-dessus : les mains, plus bas, glissent le long de ses faces (repose
        # d'un carton qui avait glissé entre elles : 3,8 cm, campagne n° 51).
        dessous = self._plateau_sous(self.held, self.held.size[2] / 2.0 if self._sur_plateau
                                     else 0.03)
        x, y, z = self.held.position
        bas = None if dessous is None else dessous + self.held.size[2] / 2.0
        self._sur_plateau = bas is not None and z <= bas + 1e-9
        if self._sur_plateau:
            self._glissement_v = 0.0
            self.held.position = (x, y, bas)

    def _porter(self) -> None:
        """L'objet porté suit le milieu des mains ; une fois les bras
        rouverts (plus d'objet en main), il reste où il a été posé."""
        if self.held is None and self.manipulation is not None \
                and self.manipulation.etat is Etat.LEVAGE:
            if self.CONTACT_MAIN_M:
                # Serré assez pour le porter, il monte avec les mains dès qu'elles
                # montent (pas seulement quand l'OS vérifie la prise, en haut du
                # levage : il y était resté sur la table, les mains glissant de
                # 4 cm le long de ses faces) ; sinon il reste, et elles glissent.
                self._prise_tient()
            elif self._contacts_prise is None:
                # Mains idéales : il est accroché quand l'OS vérifie la prise,
                # comme avant (ses bras ne portent pas son poids au levage
                # d'essai), mais là où elles l'ont serré.
                g, d = self._contacts()
                self._contacts_prise = (g + d) / 2.0
        elif self.manipulation is not None and self.manipulation.etat is not Etat.LEVAGE:
            self._contacts_prise = None
        if self.held is None or self.manipulation is None:
            self._sur_plateau = False
            self._oublier_paumes()
            return
        if self.CONTACT_MAIN_M:
            self._mesurer_paumes()
        g, d = self._contacts()
        milieu = (g + d) / 2.0
        eq = getattr(self, "_equilibre", {})
        if self._centre_tenu is not None and len(eq) == 2 \
                and self._porte() and self.manipulation.etat is not Etat.LEVAGE:
            # Porté entre deux mains souples, il se met là où leurs forces
            # normales s'équilibrent : de δ le long de la normale de la face
            # gauche, (λD - λG) / (1/CG + 1/CD), C la souplesse de chaque main
            # (bras et carton en série). Au milieu des mains mesurées, il ne
            # s'équilibrait que si les deux bras cédaient pareil : carton
            # tourné de 10°, au retour, 18 N d'un côté et 3 de l'autre. Pendant
            # le levage d'essai (4 cm, 2 s), il reste où il a été pris
            # (approximation : il commence à peine à quitter la table).
            (lg, cg, n), (ld, cd, _) = eq["left"], eq["right"]
            self._centre_tenu = self._centre_tenu + (ld - lg) / (1.0 / cg + 1.0 / cd) * n
        if self._centre_tenu is not None:
            # Il garde sa place par rapport aux points de contact ; en lacet, il
            # suit le robot qui vire tant que le frottement des deux contacts le
            # retient (_suivre_lacet ; avant #48, il ne le suivait pas du tout et
            # tournait entre les paumes jusqu'à leur échapper ; depuis #48, il
            # y était collé, quoi qu'il arrive).
            c, s_ = math.cos(self.heading), math.sin(self.heading)
            dx, dy, dz = (float(v) for v in self._centre_tenu)
            milieu = milieu + np.array([c * dx - s_ * dy, s_ * dx + c * dy, dz])
            self.held.lacet = self.heading + self._suivre_lacet()
        if self.manipulation.objet is None and self.manipulation.etat in (Etat.LIBRE, Etat.LACHER):
            self.held.position = (float(milieu[0]), float(milieu[1]),
                                  float(milieu[2]))
            haut = self._au_dessus_de_sa_place()
            if haut is not None and haut > self.HAUTEUR_CHUTE_M:
                self._lacher()                     # rouvert en l'air : il retombe
                return
            self.held, self._centre_tenu = None, None
            self._oublier_paumes()
            return
        if self.CONTACT_MAIN_M and min(self.forces_contact.values()) < 0.5 \
                and self.manipulation.etat not in (Etat.SERRAGE, Etat.FERMETURE):
            # Mains du G1 qui ne serrent plus : il est lâché, là où il est ;
            # au-dessus de sa place, il y retombe, à plat.
            self._lacher("mains qui ne serrent plus" if self._porte() else None)
            return
        self.held.position = (float(milieu[0]), float(milieu[1]), float(milieu[2]))
        # Glissement (mains du G1) : le frottement des mains ne porte plus le
        # poids, 2 μ min(N) < m g ; l'objet descend entre elles, accéléré de
        # g (1 - portance / poids), s'arrête dès qu'elles le portent de nouveau,
        # et leur échappe une fois descendu de la moitié de sa hauteur (les
        # mains sont à mi-hauteur) : il tombe.
        if self.CONTACT_MAIN_M and self._porte() and not self._sur_plateau:
            poids, portance = self._masse(self.held) * 9.81, self._portance(self.held)
            if portance < poids:
                self._glissement_v += 9.81 * (1.0 - portance / poids) * self._dt
                self.glissement_m += self._glissement_v * self._dt
            else:
                self._glissement_v = 0.0
        x, y, z = self.held.position
        self.held.position = (x, y, z - self.glissement_m)
        self._appuyer()                          # posé sur un plateau, s'il y en a un dessous
        if self.glissement_m >= self.held.size[2] / 2.0 - 0.01 and not self._sur_plateau:
            self._lacher("glissé entre les mains")
            return
        # Basculement (mains du G1 ; les mains idéales gardent l'objet à
        # plat, comme avant) : au-delà de ce que le frottement des mains
        # retient, l'objet tourne autour de la ligne des mains ; trop penché,
        # il glisse et tombe.
        if self.CONTACT_MAIN_M and self._centre_tenu is not None \
                and self.held.position[2] > self.hauteur_bassin - 0.3:
            poids = self._masse(self.held) * 9.81
            retenu = 2.0 * (2.0 / 3.0) * self._frottement(self.held) \
                * min(self.forces_contact.values()) * self.RAYON_CONTACT_M
            # Le poids tourne l'objet dans le sens qui annule son bras de
            # levier (_bras_levier), tant qu'il dépasse ce que les mains
            # retiennent : un pendule (centre sous la ligne) revient à son
            # équilibre ; centre au-dessus, il bascule.
            bras = self._bras_levier()
            a = self._accel_mains_avant()
            if self.force_torse <= 0.0 and poids * abs(bras) > retenu:
                self.rotation_objet_deg -= math.copysign(self.VITESSE_ROTATION_DEG_S * self._dt,
                                                         bras)
                self._vitesse_bascule = 0.0
            elif self.force_torse <= 0.0 and not self._sur_plateau:
                # Le poids seul ne le fait pas tourner : la marche, peut-être.
                self._basculer_a_la_marche(retenu, a)
            # Encore au-dessus de sa place, peu levé : son arête touche la table,
            # qui l'arrête (à 4 cm de levage, vers 24°) et le remet à plat
            # quand on le repose.
            x0, y0, z0 = getattr(self, "_pose_prise", (None, None, None))
            if x0 is not None and math.hypot(self.held.position[0] - x0,
                                             self.held.position[1] - y0) < self.held.size[1] / 2.0:
                leve = max(0.0, self.held.position[2] - z0)
                arete = math.degrees(math.asin(min(1.0, leve / (self.held.size[1] / 2.0))))
                self.rotation_objet_deg = max(-arete, min(arete, self.rotation_objet_deg))
            if abs(self.rotation_objet_deg) >= self.ROTATION_CHUTE_DEG:
                self.chutes.append((self.clock(), "trop tourné entre les mains",
                                    self.manipulation.etat.name))
                x, y, _ = self.held.position
                self.held.position = (x, y, self.held.size[2] / 2.0)
                self.held, self._centre_tenu = None, None
                self._oublier_paumes()

"""
Suite W7 — banc statique de la prise Dex3-1 (étape 3a ; lancer_posture.sh
--mains dex3 --prise ; docs/validation_dex3.md, §7).

Le G1 avec mains Dex3-1, debout et immobile (GR00T WBC), serre le carton de
l'essai de 4 m (0,5 kg, celui de T1) entre ses paumes, le lève de 5 cm, et un
couple croissant est appliqué au carton autour de la ligne des mains, dans un
sens puis dans l'autre, jusqu'au glissement. Le plus petit des deux est le
couple que la prise retient au-delà de celui de son poids, qui agit tout au long.

Condition de l'essai de 4 m : au moins deux poussées de pas (2 × 0,13 N·m,
docs/validation_port_carton.md §27.2) au serrage que l'OS commande au port ;
si les deux prises passent, la plus grande marge ; aucune : rapport chiffré
avant la prise B (banc_dex3_prise.choisir).

Quatre prises, mesurées de la même façon (dex3.PRISES) :
  A   paume à plat sur le flanc, pouce derrière l'arête côté robot ; sur ce
      carton, la ligne des mains passe à 7,7 cm du centre de gravité, que
      l'OS n'admet pas (tolerances_cg) : le banc la commande lui-même ;
  A'  paume à plat sur le haut du flanc, pouce au-dessus de l'arête du haut ;
  C   trépied : les bouts du pouce, de l'index et du majeur sur le flanc, la
      paume à 5,1 cm de lui, les doigts préchargés (§8 : la paume Dex3-1 est
      bombée, elle touche presque en un point ; A et A' ne serraient que par
      elle, doigts en retrait de 4 à 5 mm, pouce à 1 cm du carton) ;
  D   A, plus les bouts de l'index et du majeur appuyés sur le flanc devant
      la paume (~3,5 N chacun) : un contact étalé sur ~11 cm (§9.5 ; W8 : un
      contact étalé retient, un point non).
Aucun rayon de torsion sur les mains (retirés le 16 décembre 2026 : W8 du
9/12, 19 h 19, §9, le même couple retenu avec et sans rayon ; un point ne
retient rien, rayon ou pas) ; le relevé dit la force de chaque partie dans
toutes les directions, les points de contact des paumes, et le couple des
doigts vrai (comparé aux limites de l'URDF) et estimé.
Trois serrages (banc_dex3_prise.niveaux_serrage) : le plancher que l'OS vise
d'après le poids (lu), celui qu'il commande au port (10,7 N lus au plus, moins
si les plafonds des bras l'arrêtent à 1,5 N·m), et 12 N vrais pour comparer.
« Lu » : comme l'OS le lit, la hausse des couples des bras depuis la fermeture
(prise.force_au_contact, couples estimés comme ceux du G1 : BruitCouples) ;
« vrai » : le rapport de contact de la simulation (juge, pour le banc seul).

  0. debout, bras écartés (pose de garde), doigts de 0 à la pose de la prise
  1. outil de couple contrôlé : le carton posé bascule sur son arête à
     m g p / 2 (0,49 N·m) à 20 % près, sinon aucune mesure n'est dite
  2. pour chaque prise, pour chaque serrage : le carton posé devant le robot
     (banc_prise.poser_devant), les mains à 8 puis 3 cm de ses flancs, la
     référence des couples prise, le serrage atteint et tenu 1 s, le carton
     levé de 5 cm et tenu 2 s (il doit s'y arrêter dans les mains, à 3° au
     plus : banc_dex3_prise.jugement_levage, §9.3 ; avant, 1° de rotation au
     levage suffisait à dire 0, ce qui comptait le balancement d'un pendule
     qui s'arrête), l'essai de couple (banc_dex3_prise.EssaiCouple) depuis
     là, puis le carton reposé et les mains rouvertes

Essai du 13 décembre 2026 (§10) : le carton levé, l'essai de couple se fait
toujours (le vrai chiffre, même penché, à côté du verdict des 3°, qui seul
décide du compté) ; penché de 3 à 6° mais arrêté, le même serrage est repris
dans une passe « redressé » (les mains tournées comme l'OS au port, l'angle
atteint seul compté, puis l'essai) ; sans rien à redresser cette fois, elle ne
compte pas plus que le premier essai. Le frottement de chaque partie de la
main, aux ancres du rapport complet de PhysX (la seule place où il le met) :
qui porte le poids, levé.
Débat du 15/12 (§10.4) : le seuil quasi statique de chaque essai de couple,
à côté du chiffre au glissement de 1° (le plus petit du début de la rotation,
couple montant, et de son arrêt, couple redescendant) ; un niveau qui suit la
séquence de l'OS (levé au serrage de prise, puis serré au port) ; des
variantes de D mesurées au banc seulement (banc_dex3_prise.VARIANTES : D+, D+
répétée le carton 3 mm plus loin, D refermée de 4° en lacet, D dans la
séquence de l'OS), avec leur bilan à part (critères A, B, D), jamais retenues
pour l'essai de 4 m.

Les mains sont placées par la cinématique de l'OS (URDF Dex3-1, doigts
compris : cinematique.ModeleBras), corrigée par les angles mesurés ; leur
orientation, pour la rotation relative du carton, en vient aussi (angles
mesurés, pose du bassin). Tout passe par le HAL, donc par le JointSafetyGuard :
bras par GR00T WBC (pose_bras), doigts dans le même envoi (banc W6).
Frottement des mains : banc_dex3_prise.FROTTEMENT_MAINS (0,8, celui que l'OS
suppose), combiné au plus petit avec le carton ; AXIS_W7_FROTTEMENT_MAINS pour
un autre (1,2 : celui des paumes caoutchouc des bancs).

Résultats dans /isaac-sim/videos : dex3_prise.csv (banc_dex3_prise.COLONNES,
une ligne par pas de commande), dex3_prise.mp4, et le journal : le tableau des
couples retenus, la prise choisie ou le rapport, « BANC STATIQUE DEX3 :
MESURÉ » ou « NON MESURÉ » et ses raisons.

  docker exec isim-isaac-sim-1 /isaac-sim/python.sh \\
      /isaac-sim/axis_os/test_isaac_w7_dex3_prise.py
"""
import csv
import math
from dataclasses import replace
import os
import sys
from pathlib import Path

sys.path.insert(0, "/isaac-sim")

from axis_os.hal.drivers.isaac_sim.bridge import (  # noqa: E402
    IsaacSimBridge, start_simulation_app,
)
import banc_dex3_prise as B  # noqa: E402
import banc_torsion as T  # noqa: E402
from banc_dex3 import HorsLimites, rampe  # noqa: E402
from banc_prise import (  # noqa: E402
    ancres_entete, demarrer_services, eclairer, gains_prise, poser_devant, releve_physx,
)

POLICIES = Path("/isaac-sim/policies")
SORTIE = Path("/isaac-sim/videos")
KP_BRAS = [90, 100, 40, 60, 40, 40, 40]
KD_BRAS = [2.0, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0]
GRAINE_COUPLES = 3               # les couples estimés du robot des bancs (T1, W5)
PAS_DOIGTS_RAD = 0.03            # banc W6 : sous les 0,035 rad du garde-fou
PAS_BRAS_RAD = 0.02              # 1 rad/s au plus vers une pose
ECART_LOIN_M, ECART_PRES_M = 0.08, 0.03    # face de la paume au flanc, avant le serrage
SERRAGE_GAIN = 0.004             # m/s par N d'écart à la force visée
SERRAGE_VITESSE = 0.01           # m/s au plus
SERRAGE_TOL_N = 0.5
RESERVE_OS_NM, RESERVE_COMPARAISON_NM = 1.5, 0.3   # sous les plafonds de couple des bras
CORRECTION_MAX_M = 0.03          # correction de la cible par les angles mesurés, au plus
APPROCHE_MAX_S, SERRAGE_MAX_S, ESSAI_MAX_S = 8.0, 12.0, 45.0
OUTIL_RAMPE_NM_S = 0.20
FAIL = 0


def check(label, cond):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}")
    if not cond:
        FAIL += 1


class CapteursDex3:
    """VÉRITÉ DE LA SIMULATION (le banc seul s'en sert) : la force de contact
    de chaque main Dex3-1 sur le carton, normale à ses flancs, par partie —
    la paume (un seul corps rigide avec le poignet, s'ils sont fusionnés), le
    pouce, les doigts (index et majeur) — d'après le rapport de contact PhysX
    du dernier pas de physique (comme banc_prise.CapteursContactIsaac).
    preparer() AVANT world.reset() ; `raisons` dit ce qui n'a pas marché."""

    PARTIES = {"paume": ("hand_palm_link", "wrist_yaw_link"),
               "pouce": ("hand_thumb_0_link", "hand_thumb_1_link", "hand_thumb_2_link"),
               "doigts": ("hand_index_0_link", "hand_index_1_link", "hand_middle_0_link",
                          "hand_middle_1_link")}

    def __init__(self, dt):
        self.dt = dt
        self.corps = {}                # chemin du corps rigide -> (cote, partie)
        self.methode = None
        self.raisons = []
        self._carton = ""
        self._physx = None
        # Du dernier relevé : la force de contact par partie, quelle que soit sa
        # direction (N ; lire() ne rend que sa composante normale aux flancs : un
        # pouce sur la face avant ou le dessus y vaut 0) — la normale seulement :
        # PhysX ne met que la part normale dans l'impulsion d'un point (relecture
        # du 15/12) ; le frottement par partie, aux ancres du rapport complet
        # (banc_prise.releve_physx ; None : inconnu) ; les points de contact
        # (nombre, étendue en m).
        self.totaux = {}
        self.points = {}
        self.frottements = {}
        self._etat_releve = {}

    def preparer(self, stage, racine, carton):
        from pxr import PhysxSchema, UsdPhysics
        self._carton = carton
        for cote in ("left", "right"):
            for partie, liens in self.PARTIES.items():
                for lien in liens:
                    for prim in stage.Traverse():
                        if prim.GetName() != f"{cote}_{lien}" or racine not in str(prim.GetPath()):
                            continue
                        p = prim
                        while p and p.IsValid() and not p.HasAPI(UsdPhysics.RigidBodyAPI):
                            p = p.GetParent()        # lien fusionné : son corps rigide
                        if p and p.IsValid() and str(p.GetPath()) not in self.corps:
                            self.corps[str(p.GetPath())] = (cote, partie)
                        break
        manque = [(c, k) for c in ("left", "right") for k in self.PARTIES
                  if (c, k) not in self.corps.values()]
        if manque:
            self.raisons.append(f"corps rigides introuvables sous {racine} : {manque}")
        try:
            from omni.physx import get_physx_simulation_interface
            for chemin in self.corps:
                api = PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(chemin))
                api.CreateThresholdAttr().Set(0.0)
            self._physx = get_physx_simulation_interface()
            if hasattr(self._physx, "get_contact_report"):
                self.methode = "rapport de contact PhysX"
            else:
                self.raisons.append("rapport de contact PhysX sans relevé à la demande")
        except Exception as exc:                 # noqa: BLE001
            self.raisons.append(f"rapport de contact PhysX : {type(exc).__name__}: {exc}")

    def lire(self, axe):
        """{(cote, partie) : force (N) normale aux flancs, `axe` unitaire
        (monde)} ; vide sans moyen de mesure."""
        if self.methode is None:
            return {}
        from pxr import PhysicsSchemaTools
        try:
            entetes, donnees, ancres = releve_physx(self._physx, self._etat_releve)
        except Exception as exc:                 # noqa: BLE001
            self.raisons.append(f"relevé du rapport de contact : {exc}")
            self.methode = None
            return {}
        forces, totaux, points, frott = {}, {}, {}, {}
        for h in entetes:
            a = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            main = self.corps.get(a) if b.startswith(self._carton) else (
                self.corps.get(b) if a.startswith(self._carton) else None)
            if main is None:
                continue
            somme, pts = [0.0, 0.0, 0.0], []
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                imp = donnees[i].impulse
                for k in range(3):
                    somme[k] += float(imp[k])
                pts.append([float(donnees[i].position[k]) for k in range(3)])
            f = abs(sum(somme[k] * float(axe[k]) for k in range(3))) / self.dt
            forces[main] = forces.get(main, 0.0) + f
            totaux[main] = totaux.get(main, 0.0) + math.sqrt(sum(v * v for v in somme)) / self.dt
            n, e = points.get(main, (0, 0.0))
            etendue = max((math.dist(u, v) for u in pts for v in pts), default=0.0)
            points[main] = (n + len(pts), max(e, etendue))
            try:                                 # à part : ne coupe pas les forces
                pa = ancres_entete(h, ancres, 1.0 if self.corps.get(a) == main else -1.0)
            except Exception:                    # noqa: BLE001
                pa = None
            if pa is None or (main in frott and frott[main] is None):
                frott[main] = None
            else:
                v = frott.get(main) or [0.0, 0.0, 0.0]
                frott[main] = [v[k] + sum(i_[k] for _, i_ in pa) for k in range(3)]
        self.totaux, self.points = totaux, points
        self.frottements = {m: (None if v is None else math.sqrt(sum(x * x for x in v)) / self.dt)
                            for m, v in frott.items()}
        return forces


class OutilCouple:
    """Le couple appliqué au carton (vecteur, N·m, repère monde, autour de son
    centre de masse) : PhysxForceAPI sur son corps rigide (posé avant
    world.reset()), sinon la vue RigidPrim d'Isaac Sim, appliquée avant
    chaque pas de physique. Contrôlé par le basculement du carton posé avant
    toute mesure (banc_dex3_prise.controle_outil)."""

    def __init__(self, chemin):
        self.chemin = chemin
        self.methode = None
        self.raisons = []
        self.couple = (0.0, 0.0, 0.0)
        self._attr = None
        self._vue = None

    def preparer(self, stage):
        try:
            from pxr import Gf, PhysxSchema
            api = PhysxSchema.PhysxForceAPI.Apply(stage.GetPrimAtPath(self.chemin))
            api.CreateForceEnabledAttr().Set(True)
            api.CreateWorldFrameEnabledAttr().Set(True)
            api.CreateModeAttr().Set("force")
            api.CreateForceAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
            self._attr = api.CreateTorqueAttr()
            self._attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
            self.methode = "PhysxForceAPI"
        except Exception as exc:                 # noqa: BLE001 — l'autre moyen ensuite
            self.raisons.append(f"PhysxForceAPI : {type(exc).__name__}: {exc}")

    def initialiser(self):
        """APRÈS world.reset() : l'autre moyen, si le premier manque."""
        if self.methode is not None:
            return
        try:
            from isaacsim.core.prims import RigidPrim
            self._vue = RigidPrim(self.chemin, name="outil_couple")
            if hasattr(self._vue, "initialize"):
                self._vue.initialize()           # créée après world.reset()
            self.methode = "RigidPrim.apply_forces_and_torques_at_pos"
        except Exception as exc:                 # noqa: BLE001
            self.raisons.append(f"RigidPrim : {type(exc).__name__}: {exc}")

    def appliquer(self, couple):
        self.couple = tuple(float(v) for v in couple)
        if self.methode == "PhysxForceAPI":
            from pxr import Gf
            self._attr.Set(Gf.Vec3f(*self.couple))

    def avant_pas(self):
        """Avant chaque pas de physique : la vue RigidPrim ne garde pas le couple."""
        if self._vue is not None and any(self.couple):
            import numpy as np
            self._vue.apply_forces_and_torques_at_pos(
                forces=np.zeros((1, 3)), torques=np.array([self.couple]), is_global=True)


def main():
    simulation_app = start_simulation_app(headless=True)
    import numpy as np
    import omni.usd
    from pxr import PhysxSchema, UsdPhysics, UsdShade
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import DynamicCuboid
    from isaacsim.core.utils.types import ArticulationAction

    from axis_os.apps.tri_colis import scene_demo as sd
    from axis_os.hal.core.types import ActuatorCommand, ControlMode, HALStatus
    from axis_os.hal.drivers.isaac_sim.bruit_couples import BruitCouples
    from axis_os.hal.drivers.isaac_sim.video import SceneRecorder
    from axis_os.hal.drivers.unitree_g1 import dex3
    from axis_os.hal.drivers.unitree_g1.gr00t_wbc_policy import (
        GR00TWBCAdapter, GR00TWBCConfig, GR00TWBCPolicy,
    )
    from axis_os.hal.drivers.unitree_g1.locomotion_policy import (
        body_angular_velocity, quat_wxyz_to_matrix,
    )
    from axis_os.hal.drivers.unitree_g1.robot import build_g1_joint_definitions
    from axis_os.services.locomotion.service import BaseState, LocomotionService, LocomotionState
    from axis_os.services.manipulation import effecteur
    from axis_os.services.manipulation.cinematique import ModeleBras, URDF_G1_29DOF_DEX3
    from axis_os.services.manipulation.prise import ReglagesPrise, force_au_contact
    from axis_os.services.manipulation.service import ManipulationService

    r_os = ReglagesPrise()
    # Vide (lancer_posture.sh sans --frottement-mains) : celui par défaut.
    frottement = float(os.environ.get("AXIS_W7_FROTTEMENT_MAINS") or B.FROTTEMENT_MAINS)
    cfg = GR00TWBCConfig()
    pol = GR00TWBCPolicy(POLICIES / "gr00t_wbc_balance.onnx",
                         POLICIES / "gr00t_wbc_walk.onnx", cfg)
    pol.load()

    bridge = IsaacSimBridge(variante="29dof_dex3")
    bridge.setup(fix_base=False, require_meshes=True, physics_dt=cfg.physics_dt)
    robot, world = bridge._robot, bridge._world
    idx = bridge._joint_index
    names = sorted(idx, key=lambda j: idx[j])
    bridge.bruit_couples = BruitCouples(len(names), graine=GRAINE_COUPLES)
    doigts = dex3.articulations()
    limites = {d.joint_id: d.limits for d in build_g1_joint_definitions("29dof_dex3")}
    if len(names) != 43 or any(j not in idx for j in doigts):
        raise RuntimeError(f"G1 avec mains Dex3-1 attendu (43 articulations) : {len(names)}")
    limites_doigts = {j: (limites[j].pos_min, limites[j].pos_max) for j in doigts}
    stage = omni.usd.get_context().get_stage()

    # ---- scène, posée avant world.reset() ------------------------------------
    materiau = PhysicsMaterial(prim_path="/World/Materiaux/carton",
                               static_friction=1.0, dynamic_friction=0.8, restitution=0.0)
    carton = world.scene.add(DynamicCuboid(
        prim_path="/World/carton", name="carton", position=np.array([10.0, 0.0, B.HAUTEUR / 2]),
        size=1.0, scale=np.array([B.PROFONDEUR, B.LARGEUR, B.HAUTEUR]), mass=B.MASSE_KG,
        color=np.array([0.72, 0.52, 0.30]), physics_material=materiau))
    plateau = world.scene.add(DynamicCuboid(
        prim_path="/World/plateau", name="plateau", position=np.array([10.0, 3.0, sd.PLATEAU / 2]),
        size=1.0, scale=np.array([0.40, 0.60, sd.PLATEAU]), mass=50.0,
        color=np.array([0.55, 0.55, 0.58])))
    UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath("/World/plateau")).CreateKinematicEnabledAttr(True)
    # Mains Dex3-1 : frottement `frottement`, combiné au plus petit avec celui
    # du carton (μ effectif : min des deux).
    PhysicsMaterial(prim_path="/World/Materiaux/dex3", static_friction=frottement,
                    dynamic_friction=frottement, restitution=0.0)
    prim_mat = stage.GetPrimAtPath("/World/Materiaux/dex3")
    PhysxSchema.PhysxMaterialAPI.Apply(prim_mat).CreateFrictionCombineModeAttr().Set("min")
    mat = UsdShade.Material(prim_mat)
    lies = 0
    for prim in stage.Traverse():
        nom = prim.GetName()
        if "/World/g1" in str(prim.GetPath()) and (nom.startswith(("left_hand_", "right_hand_"))
                                                   or "wrist_yaw_link" in nom):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants,
                                                         "physics")
            lies += 1
    print(f"  mains Dex3-1 : frottement {frottement:g} (au plus petit avec le carton), "
          f"{lies} prim(s) lié(s)", flush=True)
    capteurs = CapteursDex3(cfg.physics_dt)
    capteurs.preparer(stage, "/World/g1", "/World/carton")
    outil = OutilCouple("/World/carton")
    outil.preparer(stage)
    for ligne in eclairer(stage):
        print(f"  {ligne}", flush=True)
    world.reset()
    outil.initialiser()
    for ligne in capteurs.raisons + outil.raisons:
        print(f"  {ligne}", flush=True)
    print(f"  forces vraies : {capteurs.methode or 'AUCUN MOYEN'} ; outil de couple : "
          f"{outil.methode or 'AUCUN MOYEN'}", flush=True)
    print(f"  {T.reglages_scene(stage)}", flush=True)
    print(f"  {T.formes_collision(stage, '/World/g1', 'hand_palm_link')}", flush=True)

    g = pol.gains()
    for i, j in enumerate(cfg.body_joints[cfg.num_actions:]):
        g[j] = (KP_BRAS[i % 7], KD_BRAS[i % 7])
    for j in doigts:
        g[j] = (dex3.KP, dex3.KD)
    g = gains_prise(g)          # poignets, coude, lacet d'épaule raidis, comme une prise de T1
    robot.get_articulation_controller().set_gains(
        kps=np.array([g[j][0] for j in names]), kds=np.array([g[j][1] for j in names]))
    q0 = {j: 0.0 for j in names}
    q0.update(dict(zip(cfg.controlled_joints, cfg.default_angles)))
    q0v = np.array([q0[j] for j in names])
    robot.set_joint_positions(q0v)
    robot.set_joint_velocities(np.zeros_like(q0v))
    robot.apply_action(ArticulationAction(joint_positions=q0v))
    pos0, quat0 = robot.get_world_pose()
    lacet0 = 2.0 * math.atan2(float(quat0[3]), float(quat0[0]))

    hal = bridge.build_hal()
    hal.initialize_all()
    sim_t = [0.0]
    consigne_doigts = {j: 0.0 for j in doigts}
    refus = {"doigts": 0, "corps": 0}

    def read_state() -> BaseState:
        _p, quat = robot.get_world_pose()
        omega = body_angular_velocity(quat, robot.get_angular_velocity())
        jp, jv = robot.get_joint_positions(), robot.get_joint_velocities()
        return BaseState(tuple(float(v) for v in quat), tuple(float(v) for v in omega),
                         {j: float(jp[idx[j]]) for j in names},
                         {j: float(jv[idx[j]]) for j in names})

    def send_targets(targets):
        outil.avant_pas()
        cibles = {**targets, **consigne_doigts}
        statuts = hal.send_joint_commands(
            {j: ActuatorCommand(mode=ControlMode.POSITION, position=v) for j, v in cibles.items()})
        for j, s in statuts.items():
            if s != HALStatus.OK:
                refus["doigts" if j in consigne_doigts else "corps"] += 1
        return statuts

    adapt = GR00TWBCAdapter(pol)
    loco = LocomotionService(adapt, read_state, send_targets, command_timeout_s=0.5,
                             clock=lambda: sim_t[0])
    demarrer_services([("locomotion", loco)], journal=lambda m_: print(f"  {m_}", flush=True))
    hors = HorsLimites(limites)

    rec = SceneRecorder(world, str(SORTIE / "dex3_prise.mp4"), position=(1.2, -1.4, 1.3),
                        cible=(0.0, 0.0, 0.9), largeur=1280, hauteur=720,
                        titre="AXIS-OS — prise Dex3-1, banc statique")
    rec.suivre(lambda: robot.get_world_pose()[0], decalage=(0.9, -1.0, 0.5),
               hauteur_visee=0.95, decalage_cadre=(0.20, 0.0))
    video_ok = rec.start()
    etat = {"k": 0, "chute": None, "prise": "", "niveau": "", "phase": "debout", "couple": 0.0,
            "rot": 0.0, "rot_carton": 0.0, "mains": 0.0, "vrai": (0.0, 0.0), "lu": (0.0, 0.0),
            "parts": {}, "totaux": {}, "points": {}, "frottements": {}, "ecart": (0.0, 0.0),
            "reserve": 0.0, "lacet": 0.0, "ouverture": (0.0, 0.0)}
    releve = []

    def couples_estimes():
        e = bridge.couples()
        return None if e is None else {j: float(e[idx[j]]) for j in names}

    def couples_vrais():
        """Ceux que la physique applique, sans les erreurs d'estimation : ceux
        à comparer aux limites de l'URDF (essai du 9/12 : des « hors limites »
        des doigts n'étaient que le bruit de BruitCouples, §8)."""
        e = bridge.couples_vrais()
        return None if e is None else {j: float(e[idx[j]]) for j in names}

    def plus_grand(tau):
        return max((abs(tau[j]) for j in doigts), default=0.0) if tau else 0.0

    def pas():
        loco.tick()
        if loco.state is LocomotionState.FALLEN and etat["chute"] is None and etat["k"] > 0:
            etat["chute"] = f"à {sim_t[0]:.2f} s ({etat['prise']} {etat['niveau']} {etat['phase']})"
        capture = video_ok and etat["k"] % 2 == 0
        if capture:
            rec.cadrer()
        for i in range(cfg.decimation - 1):
            outil.avant_pas()
            world.step(render=(capture and i == 0))
        sim_t[0] += cfg.control_dt
        etat["k"] += 1
        st = read_state()
        tau, tau_v = couples_estimes(), couples_vrais()
        etat["doigts_max"] = max(etat.get("doigts_max", 0.0), plus_grand(tau_v))
        for ligne in hors.relever(sim_t[0], etat["phase"], st.joint_pos, st.joint_vel, tau_v):
            print(f"  {ligne}", flush=True)
        pc, _ = carton.get_world_pose()
        parts, totaux, points = etat["parts"], etat["totaux"], etat["points"]
        releve.append({
            "t_s": f"{sim_t[0]:.2f}", "prise": etat["prise"], "niveau": etat["niveau"],
            "phase": etat["phase"], "couple_nm": f"{etat['couple']:.3f}",
            "rotation_rel_deg": f"{math.degrees(etat['rot']):.3f}",
            "rotation_carton_deg": f"{math.degrees(etat['rot_carton']):.3f}",
            "mains_tournees_deg": f"{math.degrees(etat['mains']):.3f}",
            "lacet_commande_deg": f"{math.degrees(etat['lacet']):.2f}",
            "ouverture_main_g_deg": f"{math.degrees(etat['ouverture'][0]):.2f}",
            "ouverture_main_d_deg": f"{math.degrees(etat['ouverture'][1]):.2f}",
            "force_vraie_g_n": f"{etat['vrai'][0]:.2f}", "force_vraie_d_n": f"{etat['vrai'][1]:.2f}",
            "force_lue_g_n": f"{etat['lu'][0]:.2f}", "force_lue_d_n": f"{etat['lu'][1]:.2f}",
            **{f"{k}_{c}_n": f"{parts.get((cote, k), 0.0):.2f}"
               for k in ("paume", "doigts", "pouce") for c, cote in (("g", "left"), ("d", "right"))},
            "enfoncement_g_m": f"{-etat['ecart'][0]:.4f}", "enfoncement_d_m": f"{-etat['ecart'][1]:.4f}",
            "reserve_plafonds_nm": f"{etat['reserve']:.2f}", "carton_z_m": f"{float(pc[2]):.4f}",
            "refus_garde_fou": refus["doigts"] + refus["corps"],
            **{f"{k}_{c}_tot_n": f"{totaux.get((cote, k), 0.0):.2f}"
               for k in ("paume", "doigts", "pouce") for c, cote in (("g", "left"), ("d", "right"))},
            **{f"points_paume_{c}": points.get((cote, "paume"), (0, 0.0))[0]
               for c, cote in (("g", "left"), ("d", "right"))},
            **{f"etendue_paume_{c}_m": f"{points.get((cote, 'paume'), (0, 0.0))[1]:.4f}"
               for c, cote in (("g", "left"), ("d", "right"))},
            "couple_doigts_max_nm": f"{plus_grand(tau_v):.3f}",
            "couple_doigts_estime_max_nm": f"{plus_grand(tau):.3f}",
            **{f"frottement_{k}_{c}_n": ("" if etat["frottements"].get((cote, k)) is None else
                                         f"{etat['frottements'][(cote, k)]:.2f}")
               for k in ("paume", "doigts", "pouce") for c, cote in (("g", "left"), ("d", "right"))}})
        if capture:
            rec.image([f"Prise {etat['prise']} — {etat['niveau']} — {etat['phase']}",
                       f"Serrage vrai {etat['vrai'][0]:.1f} / {etat['vrai'][1]:.1f} N, lu "
                       f"{etat['lu'][0]:.1f} / {etat['lu'][1]:.1f} N",
                       f"Couple {etat['couple']:+.2f} N·m, rotation relative "
                       f"{math.degrees(etat['rot']):+.2f}°"], sim_t[0])

    def pendant(duree):
        t0 = sim_t[0]
        while sim_t[0] - t0 < duree and etat["chute"] is None:
            pas()

    # ---- géométrie : modèle de l'OS (URDF Dex3-1), carton, bassin -------------
    BRAS = ManipulationService._BRAS_COTE
    chaine_bras = [j for j in names if j.startswith(("waist_", "left_shoulder", "right_shoulder",
                                                     "left_elbow", "right_elbow", "left_wrist",
                                                     "right_wrist"))]

    def bassin():
        p_, q_ = robot.get_world_pose()
        return np.asarray(p_, dtype=float), quat_wxyz_to_matrix(q_)

    def carton_bassin():
        """Centre et axes du carton dans le repère du bassin."""
        pb, rb = bassin()
        pc, qc = carton.get_world_pose()
        return rb.T @ (np.asarray(pc, dtype=float) - pb), rb.T @ quat_wxyz_to_matrix(qc)

    def angles():
        st = read_state()
        return {j: st.joint_pos[j] for j in chaine_bras}

    def vers_garde():
        """Un pas des bras vers la pose de garde ; vrai une fois atteinte."""
        but = {j: B.GARDE.get(j, 0.0) for j in adapt.pose_bras}
        return vers_pose(but)

    def vers_pose(but):
        """Un pas des bras vers `but`, chaque articulation d'au plus
        PAS_BRAS_RAD ; vrai s'ils y sont une fois ce pas fait."""
        reste = 0.0
        for j, v in but.items():
            e = v - adapt.pose_bras[j]
            adapt.pose_bras[j] += max(-PAS_BRAS_RAD, min(PAS_BRAS_RAD, e))
            reste = max(reste, abs(e))
        return reste <= PAS_BRAS_RAD

    def poser(decalage=0.0):
        """Le carton sur son plateau devant le robot (poser_devant), immobile,
        `decalage` plus loin (m)."""
        poser_devant(robot, carton, plateau, B.X_CARTON + decalage, sd.PLATEAU, B.HAUTEUR)
        outil.appliquer(np.zeros(3))
        pendant(1.0)

    def gravite():
        """La pesanteur dans le repère du bassin."""
        return bassin()[1].T @ np.array([0.0, 0.0, -9.81])

    def reserve_plafonds(tau):
        """Ce qui reste (N·m) à l'articulation des bras la plus près de son
        plafond de couple (URDF, celui du JointSafetyGuard)."""
        return min(limites[j].torque_max - abs(tau[j]) for c in BRAS for j in BRAS[c] if j in tau)

    def mesurer_niveau(nom_prise, prise, chaines, niveau, grandeur, valeur, redresser=False,
                       variante=None, valeur_levage=None):
        """Un serrage d'une prise : le carton posé, les mains en place, la
        référence des couples, le serrage, le levage (redressé ensuite comme
        l'OS au port si `redresser` et s'il y a lieu), l'essai de couple, le
        carton reposé et les mains rouvertes. Rend {retenu : le compté,
        mesure : le mesuré, a_redresser : l'angle de B.angle_redressement,
        texte}. `variante` (B.Variante) : dès le serrage, les mains refermées
        en lacet et les doigts serrés comme elle le dit. `valeur_levage` :
        serré et levé à ce serrage, puis serré à `valeur`, levé (la séquence
        de l'OS : B.niveaux_sequence_os)."""
        etat.update(phase="pose du carton", couple=0.0, rot=0.0, rot_carton=0.0, mains=0.0,
                    lacet=0.0, doigts_max=0.0)
        pose_base = dex3.pose_prise(prise, limites_doigts)
        serres = (None if variante is None or variante.doigts_serres is None else
                  dex3.pose_prise(replace(prise, doigts=variante.doigts_serres), limites_doigts))
        poser(0.0 if variante is None else variante.decalage_m)
        c_b, axes_b = carton_bassin()
        normale = {"left": -axes_b[:, 1], "right": axes_b[:, 1]}   # vers le carton
        correction = {"left": np.zeros(3), "right": np.zeros(3)}
        q_vise = {"left": {}, "right": {}}

        arrives = {"oui": False}
        ik_ok = {"oui": True}           # au dernier viser, les deux bras ont trouvé leur pose

        def viser(ecart, haut=0.0, tangentiel=False):
            """Les bras vers la prise, la face des paumes à `ecart` des flancs,
            le carton levé de `haut`, les mains tournées de etat["mains"]
            autour de leur ligne (le redressement) ; la cible corrigée de l'écart entre elle
            et la main d'après les angles mesurés (seulement le long du flanc
            une fois en contact), et seulement bras arrivés à leur consigne :
            pendant le trajet, l'écart n'est pas une erreur, et l'intégrer
            ferait dépasser la cible vers le carton. Rend cet écart (m), le
            plus grand."""
            cibles = B.tourner_cibles(B.cibles_contact(prise, c_b + haut * axes_b[:, 2], axes_b,
                                                       ecart_m=ecart, lacet_rad=etat["lacet"]),
                                      axes_b[:, 1], etat["mains"])
            a = angles()
            pire = 0.0
            ik_ok["oui"] = True
            for cote, chaine in chaines.items():
                point, n, avant = cibles[cote]
                e = point - chaine.main(a)
                if tangentiel:
                    e = e - float(e @ axes_b[:, 1]) * axes_b[:, 1]
                if arrives["oui"]:
                    correction[cote] = np.clip(correction[cote] + 0.05 * e, -CORRECTION_MAX_M,
                                               CORRECTION_MAX_M)
                sol, _ = B.ik_main(chaine, cote, point + correction[cote], n, avant,
                                   {**a, **q_vise[cote]})
                if sol is not None:
                    q_vise[cote] = sol
                else:
                    ik_ok["oui"] = False
                pire = max(pire, float(np.linalg.norm(e)))
            arrives["oui"] = vers_pose({j: v for c in q_vise for j, v in q_vise[c].items()
                                        if j in adapt.pose_bras})
            return pire

        # Mains à 8 puis 3 cm des flancs, à la hauteur et à la profondeur de la prise.
        for phase, ecart in (("approche", ECART_LOIN_M), ("pré-saisie", ECART_PRES_M)):
            etat["phase"] = phase
            t0, err = sim_t[0], math.inf
            while sim_t[0] - t0 < APPROCHE_MAX_S and etat["chute"] is None:
                err = viser(ecart)
                pas()
                if err < 0.005 and sim_t[0] - t0 > 1.5:
                    break
        if err > 0.02:
            return {"retenu": None, "texte": f"mains pas en place : à {100 * err:.1f} cm de "
                                             f"leur cible en {APPROCHE_MAX_S:g} s"}
        # Référence des couples, mains immobiles et libres (l'OS lit le serrage
        # comme la hausse des couples depuis la fermeture).
        etat["phase"] = "référence des couples"
        pendant(1.0)
        tau0, a0, g_0 = couples_estimes(), angles(), gravite()
        if tau0 is None:
            return {"retenu": None, "texte": "couples des bras illisibles"}
        g0 = {}
        for cote, chaine in chaines.items():
            js = [j for j in BRAS[cote] if j in tau0]
            g0.update(zip(js, chaine.couples_gravite(a0, js, g_0)))
        hist = {"left": [], "right": []}

        def lire():
            """(serrage lu par main, serrage vrai par main, réserve aux plafonds)."""
            tau, a, gv = couples_estimes(), angles(), gravite()
            lu = []
            for cote, chaine in chaines.items():
                js = [j for j in BRAS[cote] if j in tau and j in tau0]
                f = force_au_contact(chaine, a, tau, js, gv, {}, {}, r_os.amorti_force_m, tau0, g0)
                hist[cote] = (hist[cote] + [float(f @ normale[cote])])[-r_os.filtre_force:]
                lu.append(float(np.mean(hist[cote])))
            parts = capteurs.lire(bassin()[1] @ axes_b[:, 1])
            vrai = [sum(parts.get((c, k), 0.0) for k in CapteursDex3.PARTIES)
                    for c in ("left", "right")]
            # L'ouverture de chaque main (angles mesurés) : le lacet de ses doigts
            # par rapport au flanc, positif les bouts s'en écartant (§10.2 :
            # serrer plus ouvrait la main, de 2,3 à 5°).
            ouv = []
            for cote, chaine in chaines.items():
                d_b = chaine.pose(a)[1][:, 0]
                s_ = 1.0 if cote == "left" else -1.0
                ouv.append(math.atan2(s_ * float(d_b @ axes_b[:, 1]), float(d_b @ axes_b[:, 0])))
            etat.update(lu=tuple(lu), vrai=tuple(vrai), parts=parts, totaux=dict(capteurs.totaux),
                        points=dict(capteurs.points), frottements=dict(capteurs.frottements),
                        reserve=reserve_plafonds(tau), ouverture=tuple(ouv))
            return lu, vrai, etat["reserve"]

        ecart = ECART_PRES_M
        limite_plafonds = {"vu": False}
        reserve_min = RESERVE_OS_NM if grandeur == "lu" else RESERVE_COMPARAISON_NM

        cible = {"n": valeur if valeur_levage is None else valeur_levage}

        def serrer(haut):
            """Un pas du serrage vers cible["n"] (lu ou vrai : `valeur`, ou
            `valeur_levage` jusqu'en haut du levage), dans la réserve des
            plafonds ; rend l'écart à la force visée (N)."""
            nonlocal ecart
            lu, vrai, reserve = lire()
            f = float(np.mean(lu if grandeur == "lu" else vrai))
            v = max(-SERRAGE_VITESSE, min(SERRAGE_VITESSE, SERRAGE_GAIN * (cible["n"] - f)))
            if reserve < reserve_min and v > 0.0:
                v, limite_plafonds["vu"] = 0.0, True
            ecart -= v * cfg.control_dt
            etat["ecart"] = (ecart, ecart)
            viser(ecart, haut, tangentiel=True)
            return cible["n"] - f

        etat["phase"] = "serrage"
        if variante is not None:
            etat["lacet"] = variante.lacet_rad   # après la référence des couples, mains libres
        t0, tenu = sim_t[0], None
        while sim_t[0] - t0 < SERRAGE_MAX_S and etat["chute"] is None:
            if serres is not None:
                rampe(consigne_doigts, serres, PAS_DOIGTS_RAD)
            reste = serrer(0.0)
            pas()
            if abs(reste) < SERRAGE_TOL_N or (limite_plafonds["vu"] and reste > 0.0):
                tenu = tenu if tenu is not None else sim_t[0]
                if sim_t[0] - tenu >= 1.0:
                    break
            else:
                tenu = None
        lu_s, vrai_s = etat["lu"], etat["vrai"]
        parts_s, totaux_s, points_s = dict(etat["parts"]), dict(etat["totaux"]), dict(etat["points"])
        atteint = (f"{np.mean(lu_s):.1f} N lus, {np.mean(vrai_s):.1f} N vrais par main"
                   + (" (arrêté par les plafonds des bras)" if limite_plafonds["vu"] else ""))
        # Qui touche, au serrage : chaque partie, normale aux flancs / dans
        # toutes les directions ; les points de contact de chaque paume.
        contacts_txt = " ; ".join(
            f"{'G' if c == 'left' else 'D'} " + ", ".join(
                f"{k} {parts_s.get((c, k), 0.0):.1f}/{totaux_s.get((c, k), 0.0):.1f}"
                for k in ("paume", "doigts", "pouce"))
            + f" N (paume : {points_s.get((c, 'paume'), (0, 0.0))[0]} points sur "
              f"{100 * points_s.get((c, 'paume'), (0, 0.0))[1]:.1f} cm)"
            for c in ("left", "right"))
        etat["phase"] = "levage"
        z0 = float(carton.get_world_pose()[0][2])
        _, rb = bassin()
        axe = rb @ axes_b[:, 1]

        def rotation_relative(rc_ref, rm_ref):
            """Rotation (rad) du carton par rapport aux mains autour de `axe`,
            depuis les orientations de référence (mains : angles mesurés)."""
            _, rb_ = bassin()
            a_ = angles()
            rot_c_ = B.angle_autour(rc_ref, quat_wxyz_to_matrix(carton.get_world_pose()[1]), axe)
            rot_m_ = float(np.mean([B.angle_autour(rm_ref[c], rb_ @ ch.pose(a_)[1], axe)
                                    for c, ch in chaines.items()]))
            return rot_c_ - rot_m_, rot_c_

        a = angles()
        rc_s = quat_wxyz_to_matrix(carton.get_world_pose()[1])
        rm_s = {c: rb @ ch.pose(a)[1] for c, ch in chaines.items()}
        t0 = sim_t[0]
        while sim_t[0] - t0 < 3.0 and etat["chute"] is None:
            serrer(min(B.LEVAGE_M, B.LEVAGE_M * (sim_t[0] - t0) / 2.0))
            rot, rot_c = rotation_relative(rc_s, rm_s)   # au relevé, pendant le levage aussi
            etat.update(rot=rot, rot_carton=rot_c)
            pas()
        serre_port = ""
        if valeur_levage is not None:
            # La séquence de l'OS : levé au serrage de prise, puis serré au port,
            # levé, tenu 1 s à la cible ; la rotation depuis le début du levage.
            etat["phase"] = "serrage au port"
            cible["n"] = valeur
            limite_plafonds["vu"] = False     # jugé à nouveau pour ce serrage-ci
            t0, tenu_p = sim_t[0], None
            while sim_t[0] - t0 < SERRAGE_MAX_S and etat["chute"] is None:
                reste = serrer(B.LEVAGE_M)
                rot, rot_c = rotation_relative(rc_s, rm_s)
                etat.update(rot=rot, rot_carton=rot_c)
                pas()
                if abs(reste) < SERRAGE_TOL_N or (limite_plafonds["vu"] and reste > 0.0):
                    tenu_p = tenu_p if tenu_p is not None else sim_t[0]
                    if sim_t[0] - tenu_p >= 1.0:
                        break
                else:
                    tenu_p = None
            serre_port = (f" ; levé à {np.mean(lu_s):.1f} N lus, puis serré au port, levé : "
                          f"{np.mean(etat['lu']):.1f} N lus, {np.mean(etat['vrai']):.1f} vrais")
        # Tenue (§9.3) : levé, serrage gardé, B.TENUE_S de plus ; tenu en
        # pendule, il se balance au levage puis s'arrête ; qui glisse continue.
        etat["phase"] = "tenue"
        releve_tenue = []
        t0 = sim_t[0]
        while sim_t[0] - t0 < B.TENUE_S and etat["chute"] is None:
            serrer(B.LEVAGE_M)
            rot, rot_c = rotation_relative(rc_s, rm_s)
            etat.update(rot=rot, rot_carton=rot_c)
            releve_tenue.append((sim_t[0], rot))
            pas()
        leve = float(carton.get_world_pose()[0][2]) - z0
        tourne, _ = rotation_relative(rc_s, rm_s)
        tient, texte_tenue = B.jugement_levage(leve, tourne, B.vitesse_fin(releve_tenue))
        a_redresser = B.angle_redressement(leve, tourne, B.vitesse_fin(releve_tenue), r_os)
        if redresser and a_redresser is None:
            texte_tenue += " ; pas à redresser cette fois"
        elif redresser:
            # Redressé juste après le levage, comme l'OS au port (service.
            # _redresser_port) : les deux mains tournent ensemble autour de leur
            # ligne, départ et arrêt en douceur, à vitesse_redressement_deg_s au
            # plus ; attente_redressement_s, puis B.TENUE_S ; la même règle des
            # 3°, sur la rotation que voit l'OS (dans les mains, redressement
            # déduit : celle des mains voulue ne compte pas).
            etat["phase"] = "redressement"
            duree = max(1.0, math.degrees(abs(a_redresser)) / r_os.vitesse_redressement_deg_s)
            fait, bloque = 0.0, False
            t0 = sim_t[0]
            while sim_t[0] - t0 < duree + r_os.attente_redressement_s and etat["chute"] is None:
                f = min(1.0, (sim_t[0] - t0) / duree)
                if not bloque:
                    etat["mains"] = a_redresser * 0.5 * (1.0 - math.cos(math.pi * f))
                serrer(B.LEVAGE_M)
                if not bloque and not ik_ok["oui"]:
                    # Un bras n'y arrive pas : le geste s'arrête là, à l'angle
                    # atteint (seul compté, comme rd["fait"] de l'OS).
                    bloque, etat["mains"] = True, fait
                elif not bloque:
                    fait = etat["mains"]
                rot, rot_c = rotation_relative(rc_s, rm_s)
                etat.update(rot=rot, rot_carton=rot_c)
                pas()
            etat["phase"] = "tenue redressée"
            releve_redresse = []
            t0 = sim_t[0]
            while sim_t[0] - t0 < B.TENUE_S and etat["chute"] is None:
                serrer(B.LEVAGE_M)
                rot, rot_c = rotation_relative(rc_s, rm_s)
                etat.update(rot=rot, rot_carton=rot_c)
                releve_redresse.append((sim_t[0], rot))
                pas()
            leve = float(carton.get_world_pose()[0][2]) - z0
            vu = rotation_relative(rc_s, rm_s)[0] + etat["mains"]
            tient, texte_redresse = B.jugement_levage(leve, vu, B.vitesse_fin(releve_redresse))
            texte_tenue += (f" ; redressé comme l'OS, mains tournées de "
                            f"{math.degrees(etat['mains']):+.2f}°"
                            + (f" sur {math.degrees(a_redresser):+.2f}° "
                               "(un bras n'allait pas plus loin)" if bloque else "")
                            + f", puis : {texte_redresse}")
        frott = etat["frottements"]
        porte_txt = " ; ".join(
            f"{'G' if c == 'left' else 'D'} " + ", ".join(
                f"{k} " + ("?" if frott.get((c, k)) is None else f"{frott[(c, k)]:.1f}")
                for k in ("paume", "doigts", "pouce"))
            for c in ("left", "right"))
        texte_base = (f"serrage {atteint}{serre_port} ; levé de {100 * leve:.1f} cm, tourné de "
                      f"{math.degrees(tourne):+.2f}° dans les mains ; contacts au serrage, normal/total : "
                      f"{contacts_txt} ; frottement levé (N, aux ancres ; ? inconnu) : {porte_txt}")
        # Mains en place et serrage atteint : un carton qui ne suit pas le
        # levage, qui tourne encore sous son seul poids, ou qui s'arrête trop
        # tourné est un résultat, pas une panne du banc : 0 compté. Levé,
        # l'essai de couple se fait quand même (essai du 13/12 : 0 compté sans
        # mesure) : le vrai chiffre, même penché, à côté du verdict.
        sortie = {"retenu": None, "mesure": None, "a_redresser": a_redresser,
                  "texte": f"{texte_base} ; {texte_tenue}"}
        if not tient:
            sortie.update(retenu=0.0, texte=f"{texte_base} : {texte_tenue}")
        if leve >= 0.6 * B.LEVAGE_M:
            # Essai de couple, consignes des bras figées (l'OS tient son serrage
            # au port base arrêtée) ; rotation du carton par rapport aux mains.
            etat["phase"] = "couple"
            _, rb = bassin()
            a = angles()
            rc0 = quat_wxyz_to_matrix(carton.get_world_pose()[1])
            rm0 = {c: rb @ ch.pose(a)[1] for c, ch in chaines.items()}
            essai = B.EssaiCouple()
            t0 = sim_t[0]
            while not essai.fini and sim_t[0] - t0 < ESSAI_MAX_S and etat["chute"] is None:
                rot, rot_c = rotation_relative(rc0, rm0)
                etat.update(rot=rot, rot_carton=rot_c)
                etat["couple"] = essai.pas(sim_t[0], etat["rot"])
                outil.appliquer(etat["couple"] * axe)
                lire()
                pas()
            outil.appliquer(np.zeros(3))
            etat["couple"] = 0.0
            ret = B.retenu(essai.glissements)
            sens = ", ".join(f"{'+' if s > 0 else '−'} : " + (
                f"{essai.glissements[s]:.3f} N·m" if essai.glissements[s] is not None else
                f"tenu jusqu'à {B.COUPLE_MAX_NM:g} N·m") for s in (1, -1) if s in essai.glissements)
            # Souple ou glissant : la rotation au couple du critère, et ce qu'il
            # en reste le couple revenu à 0 (le glissement reste jugé à 1°).
            repere = ", ".join(
                f"{'+' if s > 0 else '−'} : {math.degrees(essai.au_repere[s]):+.2f}° (reste "
                f"{math.degrees(essai.residus.get(s, float('nan'))):+.2f}°)"
                for s in (1, -1) if s in essai.au_repere)
            sortie["mesure"] = ret
            sortie["seuil"] = B.retenu_statique(essai.seuils)
            if tient:
                sortie["retenu"] = ret
            sortie["texte"] += (
                f" ; glissement {sens}" + (
                    f" ; retenu au-delà du poids {ret:.3f} N·m ({ret / B.POUSSEE_PAS_NM:.1f} poussées)"
                    if ret is not None else " ; essai inachevé")
                + (f" ; à {essai.couple_repere:.2f} N·m, rotation {repere}" if repere else "")
                + (f" ; seuil quasi statique (la rotation s'arrête, couple redescendant) : "
                   + ", ".join(f"{'+' if s > 0 else '−'} {essai.seuils[s]:.3f}" for s in (1, -1)
                               if s in essai.seuils)
                   + (f" N·m → {sortie['seuil']:.3f} N·m ({sortie['seuil'] / B.POUSSEE_PAS_NM:.1f} "
                      f"poussées)" if sortie["seuil"] is not None else " N·m")
                   if essai.seuils else "")
                + ("" if tient else f" — mesuré tel quel, non compté (règle des {B.POSE_MAX_DEG:g}°)"))
        # Carton reposé, mains rouvertes.
        etat["phase"] = "repose"
        t0 = sim_t[0]
        while sim_t[0] - t0 < 2.5 and etat["chute"] is None:
            viser(ecart, max(0.0, B.LEVAGE_M * (1.0 - (sim_t[0] - t0) / 2.0)), tangentiel=True)
            pas()
        etat["phase"] = "ouverture"
        etat["lacet"] = 0.0
        t0 = sim_t[0]
        while sim_t[0] - t0 < 2.0 and etat["chute"] is None:
            ecart = min(ECART_LOIN_M, ecart + 0.05 * cfg.control_dt)
            if serres is not None:
                rampe(consigne_doigts, pose_base, PAS_DOIGTS_RAD)
            viser(ecart, tangentiel=True)
            pas()
        sortie["doigts_max"] = etat["doigts_max"]
        return sortie

    # ---- 0. debout, bras en garde -------------------------------------------
    print(f"  robot avant la boucle : {bridge.remettre_debout(q0v, pos0, lacet0)}", flush=True)
    mesures = {}
    mesures_variantes = {}      # à part : jamais retenues par B.choisir (§10.4)
    seuils_mesures = {}         # seuil quasi statique compté, prises de dex3.PRISES (critère B)
    raisons_non_mesure = []
    detail = []
    try:
        etat["phase"] = "debout"
        t0 = sim_t[0]
        while sim_t[0] - t0 < 4.0 and etat["chute"] is None:
            vers_garde()
            pas()
        # Vérification des mains, celle de l'OS (étape 2).
        eff, texte_mains = effecteur.verifier("dex3", names, lambda: dex3.essai_reponse(
            consigne_doigts.update, lambda: {j: read_state().joint_pos[j] for j in doigts},
            pendant, limites_doigts, depart=lambda: dict(consigne_doigts)))
        print(f"  [{sim_t[0]:6.1f}s] mains du robot : {texte_mains}", flush=True)
        if eff is None:
            raisons_non_mesure.append(f"mains : {texte_mains}")

        # ---- 1. l'outil de couple, contrôlé ------------------------------------
        etat.update(prise="outil", niveau="", phase="basculement du carton posé")
        poser()
        _, axes_c = carton_bassin()
        pb, rb = bassin()
        axe = rb @ axes_c[:, 1]               # largeur du carton, monde : l'axe des essais
        _, qc0 = carton.get_world_pose()
        r0 = quat_wxyz_to_matrix(qc0)
        couple, bascule = 0.0, None
        while couple < B.COUPLE_MAX_NM and etat["chute"] is None:
            couple += OUTIL_RAMPE_NM_S * cfg.control_dt
            etat["couple"] = couple
            outil.appliquer(couple * axe)
            pas()
            _, qc = carton.get_world_pose()
            etat["rot_carton"] = B.angle_autour(r0, quat_wxyz_to_matrix(qc), axe)
            if abs(math.degrees(etat["rot_carton"])) > B.OUTIL_BASCULE_DEG:
                bascule = couple
                break
        outil.appliquer(np.zeros(3))
        etat["couple"] = 0.0
        outil_ok, texte_outil = B.controle_outil(bascule)
        print(f"  [{sim_t[0]:6.1f}s] {texte_outil}", flush=True)
        if not outil_ok:
            raisons_non_mesure.append(texte_outil)

        # ---- 2. les prises ------------------------------------------------------
        def mesurer_prise(nom_prise, prise, niveaux, variante=None):
            """Une prise (de dex3.PRISES, ou une variante du banc : B.VARIANTES)
            à ses niveaux de serrage, chacun mesuré par mesurer_niveau."""
            pose_doigts = dex3.pose_prise(prise, limites_doigts)
            modele = ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link",
                                doigts=pose_doigts).au_contact(*prise.contact_m)
            chaines = {"left": modele.gauche, "right": modele.droite}
            etat.update(prise=nom_prise, niveau="", phase="garde, doigts à la pose")
            t0 = sim_t[0]
            while sim_t[0] - t0 < 15.0 and etat["chute"] is None:
                fini_bras = vers_garde()
                if rampe(consigne_doigts, pose_doigts, PAS_DOIGTS_RAD) and fini_bras:
                    break
                pas()
            table = mesures if variante is None else mesures_variantes
            table[nom_prise] = {}
            res = {}
            for niveau, grandeur, valeur, valeur_levage in niveaux:
                # Penché au-delà de 3° mais arrêté, sous l'alerte : le même serrage
                # repris, redressé juste après le levage comme l'OS au port, puis
                # mesuré ; c'est ce chiffre-là qui compte.
                for redresser in (False, True):
                    if etat["chute"] is not None or (redresser and res.get("a_redresser") is None):
                        break
                    etat["niveau"] = f"{niveau} redressé" if redresser else niveau
                    premier = None if not redresser else res
                    res = mesurer_niveau(nom_prise, prise, chaines, niveau, grandeur, valeur,
                                         redresser, variante, valeur_levage)
                    if (premier is not None and res.get("a_redresser") is None
                            and premier.get("mesure") is not None and res.get("retenu") is not None):
                        # Pas penché cette fois : un second essai ne compte pas
                        # plus que le premier, mesuré tel quel.
                        res["retenu"] = min(res["retenu"], premier["mesure"])
                        res["texte"] += (f" ; compté au plus le premier essai, mesuré tel quel "
                                         f"({premier['mesure']:.3f} N·m)")
                    table[nom_prise][niveau] = res.get("retenu")
                    if variante is None:
                        # Critère B : le seuil de l'essai compté, au plus celui
                        # du premier s'il n'a pas fallu redresser (comme A).
                        s_ = res.get("seuil")
                        if premier is not None and res.get("a_redresser") is None \
                                and s_ is not None and premier.get("seuil") is not None:
                            s_ = min(s_, premier["seuil"])
                        seuils_mesures.setdefault(nom_prise, {})[niveau] = s_
                    detail.append((nom_prise, etat["niveau"], res))
                    print(f"  [{sim_t[0]:6.1f}s] prise {nom_prise}, serrage {etat['niveau']} : "
                          f"{res['texte']}", flush=True)
                    # Mains rouvertes, en garde, avant le carton suivant.
                    etat["mains"] = 0.0
                    t0 = sim_t[0]
                    while sim_t[0] - t0 < 6.0 and etat["chute"] is None and not vers_garde():
                        pas()

        for nom_prise, prise in dex3.PRISES.items():
            if raisons_non_mesure or etat["chute"] is not None:
                break
            mesurer_prise(nom_prise, prise, [(*n, None) for n in B.niveaux_serrage(r_os)])
        # Les variantes du banc (débat du 15/12, docs/validation_dex3.md §10) :
        # la prise de base refermée en lacet, ou les doigts préchargés.
        disponibles = {n[0]: (*n, None) for n in B.niveaux_serrage(r_os)}
        disponibles.update({n[0]: n for n in B.niveaux_sequence_os(r_os)})
        for nom_var, var in B.VARIANTES.items():
            if raisons_non_mesure or etat["chute"] is not None:
                break
            print(f"  [{sim_t[0]:6.1f}s] variante {nom_var} : {var.texte}", flush=True)
            mesurer_prise(nom_var, dex3.PRISES[var.base], [disponibles[n] for n in var.niveaux], var)
    finally:
        outil.appliquer(np.zeros(3))
        if video_ok:
            rec.terminer()
        SORTIE.mkdir(parents=True, exist_ok=True)
        with open(SORTIE / "dex3_prise.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=B.COLONNES)
            w.writeheader()
            w.writerows(releve)

    print(f"\n{'=' * 66}\n  RÉSULTATS PRISE DEX3 (frottement des mains {frottement:g})\n{'=' * 66}")
    for nom_prise, niveau, res in detail:
        print(f"  {nom_prise:3s} {niveau:11s} {res['texte']}")
    for nom_prise, niveau, res in detail:
        if res.get("mesure") is not None:
            print(f"  {nom_prise:3s} {niveau:20s} mesuré {res['mesure']:.3f} N·m, compté "
                  f"{res['retenu']:.3f} N·m"
                  + (f", seuil quasi statique {res['seuil']:.3f} N·m" if res.get("seuil") is not None
                     else ""))
    for ligne in hors.bilan():
        print(f"  {ligne}")
    choix, lignes = B.choisir(mesures) if not raisons_non_mesure else (None, [])
    # Critère B, bloquant (décision du 16 décembre 2026) : le seuil quasi statique aussi.
    choix, lignes = B.critere_b(choix, lignes, mesures, seuils_mesures)
    for ligne in lignes:
        print(f"  {ligne}")
    # Les variantes du banc, à part : la décision est la règle du §10.4 (A à E).
    for ligne in B.bilan_variantes([d for d in detail if d[0] in mesures_variantes]):
        print(f"  {ligne}")
    check("Mains Dex3-1 vérifiées au démarrage", not any(r.startswith("mains") for r in
                                                       raisons_non_mesure))
    check("Outil de couple contrôlé (basculement du carton posé)", not any(
        r.startswith("outil") for r in raisons_non_mesure))
    check("Le robot ne tombe pas", etat["chute"] is None)
    check(f"{', '.join(dex3.PRISES)} mesurées au serrage du port", all(
        mesures.get(p, {}).get("port") is not None for p in dex3.PRISES))
    check(f"Aucune consigne refusée par le garde-fou (doigts : {refus['doigts']}, corps : "
          f"{refus['corps']})", refus["doigts"] + refus["corps"] == 0)
    if etat["chute"] is not None:
        raisons_non_mesure.append(f"chute {etat['chute']}")
    print(f"\n  BANC STATIQUE DEX3 : {'MESURÉ' if FAIL == 0 else 'NON MESURÉ'}")
    for r_ in raisons_non_mesure:
        print(f"    - {r_}")
    print(f"  PRISE POUR L'ESSAI DE 4 M : "
          f"{choix if choix else 'AUCUNE (aucune prise ne passe A et B : critère B bloquant)'}")
    print(f"  relevé : {SORTIE / 'dex3_prise.csv'}")
    print(f"\n{'=' * 66}")
    print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
    print("=" * 66)
    simulation_app.close()
    sys.exit(0 if FAIL == 0 else 1)


if __name__ == "__main__":
    main()

"""
Suite T1 — la démonstration : tri de colis autonome dans un entrepôt, avec
des personnes qui circulent. G1 29 DOF, GR00T WBC, Isaac Sim 6.1.

Ce script branche, sans les modifier, les services répétés sur CPU par
test/test_tri_pile_logicielle.py, sur la même disposition
(axis_os/apps/tri_colis/scene_demo.py) :

  TriColis (logique métier) + Superviseur (langage naturel)
    -> FacadeServices
       -> NavigationService -> LocomotionService (+ GardienProximite <- lidar)
       -> ManipulationService (bras, dépose sur plateau)
       -> PerceptionCouleur -> PerceptionService (OWL-ViT + profondeur)

Ce que la simulation remplace :
  - la physique du robot et des cartons : réelle (PhysX) ;
  - le lidar : rayons PhysX, modelés sur le Mid-360 inversé du G1 ;
  - les personnes : silhouettes cinématiques (0.4 × 0.4 × 1.7 m) qui
    circulent et s'écartent du robot — personnages animés à venir ;
  - la pose du robot : lue dans la simulation (odométrie/SLAM à venir) ;
  - la vérification de prise : position simulée du carton (sur le vrai
    robot : l'effort aux épaules) ;
  - un opérateur qui réapprovisionne la table de prise et débarrasse les
    postes de dépose.

Usage (dans le conteneur) :
  /isaac-sim/python.sh /isaac-sim/axis_os/test_isaac_t1_tri_usine.py \\
      [--duree 1800] [--acceleration 10] [--sans-video] [--graine 3]

  --duree        secondes SIMULÉES (défaut 240 : premier essai court)
  --acceleration la vidéo montre 1 image pour N×2 pas de 20 ms
                 (10 : 30 min -> 3 min de vidéo)
  --port-direct  suivi en direct dans un navigateur (défaut 8080) :
                   ssh -L 8080:localhost:8080 <machine>, puis
                   http://localhost:8080 — image, journal, bouton d'arrêt
  --hote-direct  nom d'hôte accepté en plus de localhost par la page de suivi
                 (relais web de tunnel SSH) ; répétable
"""
import argparse
import math
import os
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, "/isaac-sim")

from axis_os.hal.drivers.isaac_sim.bridge import (
    IsaacSimBridge, start_simulation_app,
)

POLICIES = Path("/isaac-sim/policies")
VIDEOS = Path("/isaac-sim/videos")
# Montage de la caméra de tête sur le bassin (m, repère du bassin) et point
# visé : le banc la place là, l'OS connaît ce montage (voir main).
CAM_MONTAGE = (0.2, 0.0, 0.4)
CAM_VISEE = (1.5, 0.0, 0.05)
FAIL = 0

# Réglages des bras validés par W3/W4 (poignets raidis).
KP_BRAS = [90, 100, 40, 60, 40, 40, 40]
KD_BRAS = [2.0, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0]


def check(label, cond):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}")
    if not cond:
        FAIL += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duree", type=float, default=240.0)
    # Collecte de démonstrations pour le VLA (axis_os/vla/collecte.py) :
    # prises répétées, cartons placés au hasard, sans personnes.
    ap.add_argument("--collecte-vla", default=None, metavar="DOSSIER")
    ap.add_argument("--episodes", type=int, default=200)
    # Évaluation du VLA contre les réflexes (axis_os/vla/evaluation.py) : les
    # mêmes cartons, essayés par chaque mode. ENDPOINT : serveur GR00T
    # (tcp://127.0.0.1:5555) ; --episodes = nombre de cartons.
    ap.add_argument("--evaluer-vla", default=None, metavar="ENDPOINT")
    ap.add_argument("--modes", default="reflexes,vla")
    ap.add_argument("--vla-pas", type=int, default=8,
                    help="pas du chunk GR00T exécutés avant chaque nouvelle décision (≤ 16)")
    ap.add_argument("--graine-eval", type=int, default=1000,
                    help="cartons de l'évaluation (≠ graine de la collecte : positions jamais vues)")
    ap.add_argument("--acceleration", type=int, default=10)
    ap.add_argument("--sans-video", action="store_true")
    # Vue du robot (t1_vue_robot.mp4) sans les calques de l'OS ni de la
    # vérité simulation : pour la vidéo de démonstration.
    ap.add_argument("--vue-sans-calques", action="store_true")
    # Masse des cartons de la scène (kg) : 1 kg par défaut, le carton T1, à la
    # limite des mains en marchant (essai GPU du 19 novembre 2026, 22 h 04) ;
    # plus légers (par exemple 0,5) pour la vidéo de démonstration.
    ap.add_argument("--masse-carton", type=float, default=1.0, metavar="KG",
                    help="masse des cartons de la scène (défaut 1.0 kg, le carton T1)")
    ap.add_argument("--graine", type=int, default=3)
    # Calibration de charge (docs/PREMIERE_MISE_EN_ROUTE.md) : une fois par
    # robot, gardée au profil du robot (celui du banc : sa graine) ; faite au
    # démarrage s'il n'en a pas (ou --calibration-charge), avec une masse de
    # référence (le carton T1) posée sur un plateau devant lui.
    ap.add_argument("--profil-robot", default=None, metavar="FICHIER",
                    help="profil du robot (défaut : ~/.axis_os/robots/isaac_g1_graine<N>.json)")
    ap.add_argument("--sans-calibration-charge", action="store_true",
                    help="ne pas faire la calibration de charge au démarrage (pesée non "
                         "corrigée, comme avant #38)")
    ap.add_argument("--calibration-charge", action="store_true",
                    help="refaire la calibration de charge même si le profil en a une")
    # 0,5 kg (essai GPU du 3 décembre 2026, 14 h 08) : la calibration la pèse au
    # serrage de prise, sans serrer plus (8 N visés, frottement 0,8 : la marge 2
    # jusqu'à 0,65 kg ; la masse de 1 kg, serrée à 7 N, n'y était tenue qu'à
    # 1,15), la masse des cartons que ces mains portent (0,88 kg au plus en
    # posture de port), des bras qui cèdent moitié moins (test_masse_reference).
    ap.add_argument("--masse-reference", type=float, default=0.5, metavar="KG",
                    help="masse de référence de la calibration de charge (défaut 0.5 kg)")
    # Campagne de cartons variés (après le premier tri réussi) : N cartons tirés
    # comme dans test/test_campagne_cartons.py (axis_os/testing/cartons.py,
    # même graine, mêmes cartons), pris un à un comme la collecte VLA (sans
    # personnes), la graine au journal ; bilan par plage et raisons de refus.
    ap.add_argument("--cartons-varies", type=int, default=0, metavar="N",
                    help="campagne de N cartons variés (0 : tri de colis habituel)")
    ap.add_argument("--graine-cartons", type=int, default=20261118,
                    help="graine des cartons variés (celle du test du robot simulé par défaut)")
    # Perception du carton : détecteur (OWLv2 à 0,10, verdict du banc de
    # perception ; OWL-ViT à 0,06 en repli s'il ne se charge pas, voir
    # detecteur_carton), masque SAM 2.1, images enregistrées pour la
    # comparaison hors ligne (banc_perception.py).
    ap.add_argument("--detecteur", choices=("owlvit", "owlv2"), default="owlv2",
                    help="détecteur préféré ; l'autre en repli s'il ne se charge pas")
    ap.add_argument("--seuil-detecteur", type=float, default=None,
                    help="seuil du détecteur préféré (défaut : 0,10 OWLv2, 0,06 OWL-ViT)")
    ap.add_argument("--sans-sam2", action="store_true",
                    help="points du cadre du détecteur, sans masque SAM 2.1")
    ap.add_argument("--images-perception", default=None, metavar="DOSSIER",
                    help="enregistre les images perçues (couleur, profondeur, caméra, vérité) "
                         "pour comparer_detecteurs.py")
    ap.add_argument("--port-direct", type=int, default=8080,
                    help="page de suivi en direct (0 : désactivée)")
    # La page refuse tout en-tête Host autre que localhost (protection contre
    # les sites tiers, voir direct.py) : un relais de tunnel qui présente un
    # autre nom s'ajoute ici, explicitement.
    ap.add_argument("--hote-direct", action="append", default=[],
                    help="nom d'hôte supplémentaire accepté par la page de suivi")
    args = ap.parse_args()
    if not 0.05 <= args.masse_carton <= 5.0:
        ap.error(f"--masse-carton {args.masse_carton:g} : entre 0.05 et 5 kg")
    print(f"  cartons de la scène : {args.masse_carton:g} kg", flush=True)
    DUREE = args.duree
    rng = random.Random(args.graine)
    CAMPAGNE = args.cartons_varies > 0
    tires = []
    if CAMPAGNE:
        from axis_os.testing.cartons import tirer_cartons
        tires = tirer_cartons(args.cartons_varies, args.graine_cartons)

    simulation_app = start_simulation_app(headless=True)
    import numpy as np
    import omni.usd
    from pxr import Usd, UsdGeom, UsdPhysics
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid

    from axis_os.apps.tri_colis import scene_demo as sd
    from axis_os.apps.tri_colis.couleur import PerceptionCouleur
    from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices
    from axis_os.apps.tri_colis.logique import ArretMemeCause, ConfigTri, TriColis
    from axis_os.apps.tri_colis.superviseur import InterpreteurRegles, Superviseur
    from axis_os.hal.core.frames import (
        FRAME_BASE, FRAME_CAMERA, FRAME_CAMERA_OPTICAL, FRAME_WORLD, FrameTree, Transform,
        camera_optical_to_link,
    )
    from axis_os.hal.core.types import ActuatorCommand, ControlMode, Quaternion, Vector3
    from axis_os.hal.drivers.isaac_sim.direct import SuiviDirect
    from axis_os.hal.drivers.isaac_sim.sim_camera import IsaacSimCamera
    from axis_os.hal.drivers.isaac_sim.sim_lidar import IsaacSimLidar
    from axis_os.hal.drivers.isaac_sim.video import SceneRecorder
    from axis_os.hal.drivers.unitree_g1.gr00t_wbc_policy import (
        GR00TWBCAdapter, GR00TWBCConfig, GR00TWBCPolicy,
    )
    from axis_os.hal.drivers.unitree_g1.locomotion_policy import (
        body_angular_velocity, quat_wxyz_to_matrix,
    )
    from axis_os.services.locomotion.proximite import GardienProximite
    from axis_os.services.locomotion.service import (
        BaseState, LocomotionService, LocomotionState,
    )
    from axis_os.hal.drivers.isaac_sim.bruit_couples import BruitCouples
    from axis_os.services.manipulation.cinematique import ChaineBras, ModeleBras
    from axis_os.services.manipulation.estimation import HauteurBassin, inclinaison_mains
    from dataclasses import replace
    from axis_os.services.manipulation.prise import CalibrationMains, MesuresBras, ReglagesPrise
    from axis_os.services.manipulation.service import (
        Etat, ManipulationService, Postures, posture_bras,
    )
    from axis_os.services.navigation.service import NavigationService, Pose2D
    from axis_os.services.perception.boite import points_du_masque, rotation_dessus
    from axis_os.services.perception.owlvit_detector import detecteur_carton
    from axis_os.services.perception.sam2_segmenteur import Sam2Segmenteur
    from axis_os.services.perception.service import PerceptionService
    # Banc seulement (copiés à côté de ce script par copier_code.sh) : le juge
    # et la vue du robot lisent la vérité de la simulation, l'OS jamais.
    from banc_perception import EnregistreurImages
    from banc_prise import (
        CapteursContactIsaac, JugeContacts, chevauchements, demarrer_services, gains_prise,
        mains_du_banc, objets_inconnus, preparer_scene, profil_robot_banc,
    )
    from axis_os.services.profil_robot import ProfilRobotErreur, enregistrer, lire_profil
    from banc_vue_robot import VueRobot, coins

    cfg = GR00TWBCConfig()
    pol = GR00TWBCPolicy(POLICIES / "gr00t_wbc_balance.onnx",
                         POLICIES / "gr00t_wbc_walk.onnx", cfg)
    pol.load()
    P = Postures()

    bridge = IsaacSimBridge(variante="29dof")
    bridge.setup(fix_base=False, require_meshes=True, physics_dt=cfg.physics_dt)
    robot, world = bridge._robot, bridge._world
    idx = bridge._joint_index
    names = sorted(idx, key=lambda j: idx[j])
    # Couples ESTIMÉS (bruit_couples.py), comme ceux du vrai G1 : l'effort
    # mesuré par la physique (bridge.source_couples, au journal) et les
    # erreurs d'estimation. C'est ce que lisent le garde-fou (IsaacSimBridge)
    # et la prise (efforts_bras).
    bridge.bruit_couples = BruitCouples(len(names), graine=args.graine)
    stage = omni.usd.get_context().get_stage()

    # ================================================================
    # Scène : tout ce qui touche la physique, posé avant world.reset()
    # ================================================================
    GRIS, GRIS_F = np.array([0.45, 0.45, 0.50]), np.array([0.35, 0.35, 0.40])

    def table(nom, r, recul_pied=0.25):
        """Plateau fin + pied en retrait : les cuisses du robot passent
        dessous (leçon de W3 : la table poussait la cuisse)."""
        world.scene.add(FixedCuboid(
            prim_path=f"/World/{nom}_plateau", name=f"{nom}_plateau",
            position=np.array([(r.xmin + r.xmax) / 2, (r.ymin + r.ymax) / 2,
                               sd.PLATEAU - 0.02]),
            size=1.0, scale=np.array([r.xmax - r.xmin, r.ymax - r.ymin, 0.04]),
            color=GRIS))
        y0 = r.ymin + recul_pied
        world.scene.add(FixedCuboid(
            prim_path=f"/World/{nom}_pied", name=f"{nom}_pied",
            position=np.array([(r.xmin + r.xmax) / 2, (y0 + r.ymax) / 2,
                               (sd.PLATEAU - 0.04) / 2]),
            size=1.0, scale=np.array([(r.xmax - r.xmin) * 0.8, r.ymax - y0,
                                      sd.PLATEAU - 0.04]),
            color=GRIS_F))

    table("prise", sd.TABLE_PRISE)
    for n, r in sd.TABLES_DEPOSE.items():
        table(f"poste_{n}", r)
    for i, e in enumerate(sd.ETAGERES):
        world.scene.add(FixedCuboid(
            prim_path=f"/World/etagere_{i}", name=f"etagere_{i}",
            position=np.array([(e.xmin + e.xmax) / 2, (e.ymin + e.ymax) / 2, 0.9]),
            size=1.0, scale=np.array([e.xmax - e.xmin, e.ymax - e.ymin, 1.8]),
            color=np.array([0.30, 0.32, 0.38])))

    # Cartons : un STOCK créé d'avance (on n'ajoute rien après reset), rangé
    # hors du site, hors de portée du lidar. L'opérateur simulé les pose sur
    # la table de prise et débarrasse les postes.
    mat_carton = PhysicsMaterial(prim_path="/World/Materiaux/carton",
                                 static_friction=1.0, dynamic_friction=0.8)
    STOCK = {"rouge": 4, "bleu": 4, "vert": 2}
    cartons = []                               # dicts : prim, couleur, lieu
    # Campagne : chaque carton tiré, sa taille, sa masse et son frottement ;
    # PhysX combine les frottements des deux corps en contact (moyenne par
    # défaut) : en « min », le plus petit, celui du carton ou celui des mains
    # (banc_prise.FROTTEMENT_CAOUTCHOUC, 0,8, au plus petit aussi : jamais plus
    # que la règle de l'OS ; jusqu'au 16/12/2026, mains à 1,2 : μ tiré jusqu'à 1,2).
    for k, ct in enumerate(tires):
        couleur = ("rouge", "bleu")[k % 2]
        chemin_mat = f"/World/Materiaux/carton_{k}"
        mat = PhysicsMaterial(prim_path=chemin_mat, static_friction=ct.frottement,
                              dynamic_friction=0.8 * ct.frottement)
        try:
            from pxr import PhysxSchema
            PhysxSchema.PhysxMaterialAPI.Apply(stage.GetPrimAtPath(chemin_mat)) \
                .CreateFrictionCombineModeAttr().Set("min")
        except Exception as exc:        # noqa: BLE001 — dit au journal, pas d'arrêt
            print(f"  [campagne] frottement combiné en moyenne (mode min indisponible : {exc!r})")
        parc = np.array([30.0 + 0.5 * k, 32.0, ct.hauteur / 2])
        c = world.scene.add(DynamicCuboid(
            prim_path=f"/World/carton_{k}", name=f"carton_{k}", position=parc, size=1.0,
            scale=np.array([ct.largeur, ct.profondeur, ct.hauteur]), mass=ct.masse_kg,
            color=np.array(sd.COULEURS_RGB[couleur]), physics_material=mat))
        cartons.append({"obj": c, "couleur": couleur, "lieu": "stock", "t": 0.0, "parc": parc,
                        "tire": ct})
    for couleur, n in ({} if CAMPAGNE else STOCK).items():
        for i in range(n):
            k = len(cartons)
            c = world.scene.add(DynamicCuboid(
                prim_path=f"/World/carton_{couleur}_{i}", name=f"carton_{couleur}_{i}",
                position=np.array([30.0 + 0.5 * k, 30.0, sd.HAUTEUR_CARTON / 2]),
                size=1.0, scale=np.array([sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON,
                                          sd.HAUTEUR_CARTON]),
                mass=args.masse_carton, color=np.array(sd.COULEURS_RGB[couleur]),
                physics_material=mat_carton))
            cartons.append({"obj": c, "couleur": couleur, "lieu": "stock", "t": 0.0,
                            "parc": np.array([30.0 + 0.5 * k, 30.0, sd.HAUTEUR_CARTON / 2])})

    # Calibration de charge : la masse de référence (un carton T1 vert de
    # --masse-reference kg, lesté en son milieu), créée loin du site ; posée
    # par l'opérateur sur un emplacement libre de la table de prise (dans la
    # carte du site) au démarrage s'il faut la faire (pas_charge). Essai GPU
    # du 20 novembre 2026, 20 h 27 : sur un plateau ajouté devant le robot,
    # inconnu de la carte, le gardien l'a vue comme un obstacle inexpliqué.
    reference = world.scene.add(DynamicCuboid(
        prim_path="/World/masse_reference", name="masse_reference",
        position=np.array([36.0, 30.0, sd.HAUTEUR_CARTON / 2]), size=1.0,
        scale=np.array([sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON, sd.HAUTEUR_CARTON]),
        mass=args.masse_reference, color=np.array(sd.COULEURS_RGB["vert"]),
        physics_material=mat_carton))

    # Personnes : silhouettes cinématiques (déplacées, pas poussées).
    EVAL = args.evaluer_vla is not None
    # Collecte et évaluation VLA (même scène, même geste) : on ne fait que des
    # prises répétées. Dans la suite, COLLECTE couvre les deux.
    COLLECTE = args.collecte_vla is not None or EVAL or CAMPAGNE
    # Collecte VLA : pas de personnes (le geste de prise seul est enregistré ;
    # la sécurité reste active, elle n'a simplement personne à protéger).
    # Évaluation : pas de personnes non plus — le modèle a appris sans.
    figurants = [] if COLLECTE else sd.figurants()
    silhouettes = []
    for i, f in enumerate(figurants):
        path = f"/World/personne_{i}"
        s = world.scene.add(DynamicCuboid(
            prim_path=path, name=f"personne_{i}",
            position=np.array([f.p[0], f.p[1], 0.85]), size=1.0,
            scale=np.array([0.4, 0.4, 1.7]), mass=70.0,
            color=np.array([0.95, 0.55, 0.10])))
        UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(path)).CreateKinematicEnabledAttr(True)
        silhouettes.append(s)

    # Caméra de tête, grand angle (±30°) : les trois emplacements de la
    # table de prise doivent tenir dans l'image depuis le poste de prise.
    # Images horodatées à l'instant simulé de leur rendu (et non à l'heure
    # murale de leur lecture) : la perception refuse une image périmée, et
    # la prise exige des images prises après l'arrêt du robot.
    t_rendu_ns = [0]
    cam = IsaacSimCamera("tete_rgb", prim_path="/World/tete_rgb", width=640, height=480,
                         position=(0.2, 0.0, 1.2), focal_length_mm=18.0,
                         horloge_ns=lambda: t_rendu_ns[0])
    dep = IsaacSimCamera("tete_prof", prim_path="/World/tete_prof", width=640, height=480,
                         position=(0.2, 0.0, 1.2), depth=True, focal_length_mm=18.0,
                         horloge_ns=lambda: t_rendu_ns[0])
    # Vue de DIAGNOSTIC (banc seulement, jamais lue par l'OS) : au moment de
    # la prise, mains et carton proche sortent du cadre de la caméra de tête
    # (elle vise 1,5 m devant, 15° vers le bas : son bord bas passe ~40° sous
    # l'horizontale, les mains sont à ~65°). Caméra plongeante, au-dessus et
    # en arrière des mains, qui suit le bassin.
    cam_diag = IsaacSimCamera("vue_diag", prim_path="/World/vue_diag", width=640, height=480,
                              position=(0.0, 0.0, 2.0), focal_length_mm=12.0)
    # Juge (vérité simulation) : rapport de contact PhysX posé sur les mains
    # AVANT world.reset() (la physique le lit à son départ).
    capteurs = CapteursContactIsaac(cfg.physics_dt)

    # Préparation commune des bancs (banc_prise.preparer_scene), tous les
    # corps rigides posés : mains en caoutchouc (W3), éclairage d'entrepôt
    # (dôme et quatre lumières en diagonale, le sens réel de chaque lumière
    # au journal), capteurs du juge, puis world.reset().
    # La masse de référence aussi : prise comme un carton à la calibration de
    # charge, ses contacts sont jugés (essai GPU du 3 décembre 2026 : « FAUX
    # CONTACT » des deux mains, faute de capteur sur elle).
    preparer_scene(world, stage, avant_reset=lambda: capteurs.preparer(
        stage, str(getattr(robot, "prim_path", "/World/g1")),
        [c_["obj"].prim_path for c_ in cartons] + [reference.prim_path]),
        journal=lambda m_: print(f"  {m_}", flush=True))

    g = pol.gains()
    for i, j in enumerate(cfg.body_joints[cfg.num_actions:]):
        g[j] = (KP_BRAS[i % 7], KD_BRAS[i % 7])
    # ================================================================

    robot.get_articulation_controller().set_gains(
        kps=np.array([g[j][0] for j in names]), kds=np.array([g[j][1] for j in names]))
    # Gains de prise (banc_prise.gains_prise) : poignets et coudes raidis de
    # la fermeture au dépôt, à la demande du ManipulationService
    # (MesuresBras.raideur), comme le permet la commande bas niveau du G1.
    g_prise = gains_prise(g)

    def regler_raideur(active):
        gg = g_prise if active else g
        robot.get_articulation_controller().set_gains(
            kps=np.array([gg[j][0] for j in names]), kds=np.array([gg[j][1] for j in names]))
    pos0, _ = robot.get_world_pose()
    yaw0 = sd.DEPART.cap
    bras_depart = {"left_shoulder_pitch_joint": P.tangage_port,
                   "right_shoulder_pitch_joint": P.tangage_port,
                   "left_shoulder_roll_joint": P.roulis_ouvert,
                   "right_shoulder_roll_joint": -P.roulis_ouvert,
                   "left_elbow_joint": P.coude, "right_elbow_joint": P.coude}
    q0 = {j: 0.0 for j in names}
    q0.update(dict(zip(cfg.controlled_joints, cfg.default_angles)))
    q0.update(bras_depart)
    q0v = np.array([q0[j] for j in names])

    def mettre_debout():
        """Robot debout, immobile, à sa pose de départ (code commun des bancs :
        IsaacSimBridge.remettre_debout) ; rend dans quel état il a été trouvé."""
        return bridge.remettre_debout(q0v, np.array([sd.DEPART.x, sd.DEPART.y, float(pos0[2])]),
                                      yaw0)

    mettre_debout()

    for c in (cam, dep, cam_diag):
        c.initialize()
    cam.wait_until_ready(world)
    dep.wait_until_ready(world)
    cam_diag.wait_until_ready(world)
    capteurs.initialiser()

    sim_t = [0.0]
    horloge = lambda: sim_t[0]

    # ---- capteurs et pose ------------------------------------------------
    def lacet(q):
        w, x, y, z = (float(v) for v in q)
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def pose2d() -> Pose2D:
        p, q = robot.get_world_pose()
        return Pose2D(float(p[0]), float(p[1]), lacet(q), horodatage=sim_t[0])

    def pose_tete():
        p, q = robot.get_world_pose()
        R = quat_wxyz_to_matrix(q)
        # 0.62 m au-dessus du bassin, soit ~1.42 m : au-dessus de la tête du
        # G1 (1.32 m). Premier essai GPU à 0.45 m : le capteur était dans le
        # volume de collision de la tête, chaque rayon s'y arrêtait — balayage
        # vide, robot arrêté pour de bon.
        return np.asarray(p, dtype=float) + R @ np.array([0.0, 0.0, 0.62]), R

    lidar = IsaacSimLidar("mid360", pose_tete, horloge)
    lidar.initialize()

    def vers_robot(p_monde):
        pos, quat = robot.get_world_pose()
        R = quat_wxyz_to_matrix(quat)
        return R.T @ (np.asarray(p_monde, dtype=float) - np.asarray(pos, dtype=float))

    prims_mains = {}

    def main_monde(nom):
        for cand in (nom, nom.replace("rubber_hand", "wrist_yaw_link")):
            if cand not in prims_mains:
                for prim in stage.Traverse():
                    if prim.GetName() == cand and "/World/g1" in str(prim.GetPath()):
                        prims_mains[cand] = prim
                        break
            prim = prims_mains.get(cand)
            if prim is not None:
                m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                t_ = m.ExtractTranslation()
                return np.array([t_[0], t_[1], t_[2]], dtype=float)
        return None

    def mains_reelles():
        """Mains de la simulation (prims USD) : banc seulement (calibration,
        juge, diagnostics)."""
        return main_monde("left_rubber_hand"), main_monde("right_rubber_hand")

    def mains():
        """Mains vues par l'OS : cinématique sur les angles mesurés, posée
        dans le monde par la pose du bassin (voir « vérité » dans
        docs/demo_tri_usine.md : la position du bassin vient encore de la
        simulation ; elle s'annule dans le repère du bassin)."""
        p_, q_ = robot.get_world_pose()
        r_ = quat_wxyz_to_matrix(q_)
        g_, d_ = mesures_bras.modele.mains({j: read_state().joint_pos[j] for j in chaine_bras})
        p_ = np.asarray(p_, dtype=float)
        return p_ + r_ @ g_, p_ + r_ @ d_

    def carton_aux_mains(rayon=0.25):
        g_, d_ = mains_reelles()
        m = (g_ + d_) / 2
        best, dmin = None, rayon
        for c in cartons:
            pc = np.asarray(c["obj"].get_world_pose()[0], dtype=float)
            d = float(np.linalg.norm(pc - m))
            if d < dmin:
                best, dmin = c, d
        return best

    diag_prise = [-1e9]

    def verifier_prise():
        # Signal réel (le vrai G1 n'a rien d'autre) : l'objet est encore entre
        # les mains, d'après la cinématique sur les angles mesurés ; le
        # service y ajoute la hausse de couple des roulis. Le carton réel
        # (levé ou non) n'est lu que pour le diagnostic ci-dessous.
        ok_ = manip.objet_entre_les_mains()
        if not ok_ and sim_t[0] - diag_prise[0] > 5.0:
            diag_prise[0] = sim_t[0]          # une fois par tentative, pas à chaque pas
            # Diagnostic d'une prise ratée : où étaient les mains, le carton,
            # et dans quel sens le carton était tourné (poussé en avançant ?).
            g_, d_ = mains_reelles()
            pr_ = pose2d()
            print(f"  [prise ratée {sim_t[0]:5.1f} s] robot ({pr_.x:.2f}, {pr_.y:.2f}, "
                  f"cap {math.degrees(pr_.cap):.0f}°), main G {np.round(g_, 3)}, "
                  f"main D {np.round(d_, 3)}, écart des mains {np.linalg.norm(g_ - d_):.3f} m",
                  flush=True)
            for c_ in cartons:
                if c_["lieu"] != "prise":
                    continue
                pc_, q_ = c_["obj"].get_world_pose()
                lacet = math.degrees(2 * math.atan2(float(q_[3]), float(q_[0])))
                print(f"      carton {c_['couleur']} en ({pc_[0]:.3f}, {pc_[1]:.3f}, "
                      f"{pc_[2]:.3f}), tourné de {lacet:.0f}°"
                      f"{'  <- entre les mains' if c_ is c else ''}", flush=True)
        return ok_

    # ---- pile AXIS-OS -----------------------------------------------------
    hal = bridge.build_hal()
    hal.initialize_all()

    def read_state() -> BaseState:
        _p, quat = robot.get_world_pose()
        omega = body_angular_velocity(quat, robot.get_angular_velocity())
        jp, jv = robot.get_joint_positions(), robot.get_joint_velocities()
        # pas_physique : la locomotion ne décide rien (chute comprise) sur
        # un état que la physique n'a pas encore mis à jour.
        return BaseState(tuple(float(v) for v in quat), tuple(float(v) for v in omega),
                         {j: float(jp[idx[j]]) for j in names},
                         {j: float(jv[idx[j]]) for j in names},
                         pas_physique=getattr(world, "current_time_step_index", None))

    def send_targets(targets):
        # Chaque cible traverse la HAL, donc le JointSafetyGuard.
        return hal.send_joint_commands(
            {j: ActuatorCommand(mode=ControlMode.POSITION, position=v)
             for j, v in targets.items()})

    from axis_os.hal.drivers.unitree_g1.robot import build_g1_joint_definitions as _defs
    adapt = GR00TWBCAdapter(pol, pose_bras=bras_depart,
                            limites={d.joint_id: (d.limits.pos_min, d.limits.pos_max)
                                     for d in _defs("29dof")})
    gardien = GardienProximite(lidar.source_gardien(),
                               lambda: (pose2d().x, pose2d().y, pose2d().cap),
                               obstacles=sd.OBSTACLES, horloge=horloge)
    loco = LocomotionService(adapt, read_state, send_targets, command_timeout_s=0.5,
                             clock=horloge, gardien=gardien)
    nav = NavigationService(sd.carte(), pose2d, loco, horloge=horloge)
    # Prise mesurée : angles et couples des bras (mesurés par la physique
    # au dernier pas, d'où leur âge), hauteur du bassin, couple max du
    # garde-fou, inclinaison du carton tenu. Si le couple ne peut pas être
    # lu, la manipulation refuse de serrer (jamais « tout va bien »).
    t_physique = [0.0]                   # temps simulé du dernier pas de physique
    # Angles mesurés de toute la chaîne des bras, taille comprise : la
    # portée se calcule sur le bras tel qu'il est (lacet d'épaule, poignets).
    chaine_bras = [j for j in names if j.startswith(("waist_", "left_shoulder", "right_shoulder",
                                                     "left_elbow", "right_elbow", "left_wrist",
                                                     "right_wrist"))]
    # Couples et plafonds : TOUTES les articulations des bras (épaule 3,
    # coude, poignet 3) ; la force à la main s'estime sur elles.
    bras_tous = [j for j in chaine_bras if not j.startswith("waist_")]

    def efforts_bras():
        # Couple ESTIMÉ (effort mesuré + erreurs d'estimation du G1), le même
        # que lit le JointSafetyGuard (IsaacSimBridge.read_feedback).
        e = bridge.couples()
        if e is None:
            return None
        age = sim_t[0] - t_physique[0]
        return {j: (float(e[idx[j]]), age) for j in bras_tous}

    def inclinaison_carton():
        """VÉRITÉ SIMULATION (évaluation, juge) : inclinaison (degrés) du
        carton entre les mains, l'angle entre sa verticale et celle du
        monde. None sans carton. L'OS lit inclinaison_os()."""
        c = carton_aux_mains()
        if c is None:
            return None
        w_, x_, y_, z_ = (float(v) for v in c["obj"].get_world_pose()[1])
        return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x_ * x_ + y_ * y_)))))

    hauteur_bassin = HauteurBassin()

    def angles_mesures():
        return {j: read_state().joint_pos[j] for j in names}

    def rotation_imu():
        # Orientation de la centrale inertielle (celle du bassin, en simulation).
        return quat_wxyz_to_matrix(robot.get_world_pose()[1])

    def inclinaison_os():
        """Inclinaison de l'objet tenu, vue par l'OS : la droite qui joint
        les mains (cinématique), dans le repère de la centrale inertielle."""
        g_, d_ = mesures_bras.modele.mains({j: read_state().joint_pos[j] for j in chaine_bras})
        return inclinaison_mains(g_, d_, rotation_imu())

    def garde_avant_bras():
        """Distance (m) du dessous des avant-bras (rayon 3,5 cm) au plateau
        qu'ils survolent ; None s'ils n'en survolent aucun. Mesure du banc,
        indépendante du modèle de la manipulation."""
        garde = None
        for c in ("left", "right"):
            pts = [main_monde(f"{c}_elbow_link"), main_monde(f"{c}_wrist_roll_link"),
                   main_monde(f"{c}_rubber_hand")]
            if any(p_ is None for p_ in pts):
                continue
            for a_, b_ in zip(pts, pts[1:]):
                for f_ in np.linspace(0.0, 1.0, 6):
                    q_ = a_ + f_ * (b_ - a_)
                    if any(r_.contient(float(q_[0]), float(q_[1]))
                           for r_ in (sd.TABLE_PRISE, *sd.TABLES_DEPOSE.values())):
                        g_ = float(q_[2]) - 0.035 - sd.PLATEAU
                        garde = g_ if garde is None else min(garde, g_)
        return garde

    vue_verticale = [None]          # rotation_tete : la vue depuis la verticale, au même pas
    mesures_bras = MesuresBras(
        ModeleBras(), lambda: {j: read_state().joint_pos[j] for j in chaine_bras}, efforts_bras,
        # Hauteur du bassin : cinématique des jambes et centrale inertielle.
        lambda: hauteur_bassin(angles_mesures(), rotation_imu()),
        couple_max={d.joint_id: d.limits.torque_max for d in _defs("29dof")
                    if d.joint_id in bras_tous},
        inclinaison=inclinaison_os,
        raideur=regler_raideur,
        arret_urgence=lambda: hal.estop_active,
        # Fermeture et serrage en cartésien sur tout le bras : lacet d'épaule
        # et poignets commandés aussi (les cibles de bras de l'adaptateur).
        commandables=tuple(adapt.pose_bras),
        # Repère complet du bassin (il penche un peu en équilibre) : celui
        # de la cinématique, pour les cibles comme pour les mains mesurées.
        vers_bassin=vers_robot,
        # Le dessus du carton tenu compté depuis la verticale : rotation_tete
        # l'écrit en même temps que la rotation qui suit (le service les lit au
        # même pas, celle-ci d'abord).
        rotation_verticale=lambda: vue_verticale[0],
        # Rotation du carton tenu, vue par la caméra de profondeur de la tête
        # quand il est dans l'image (rotation_tete, plus bas).
        rotation=lambda: rotation_tete())
    # Le ManipulationService écrit dans le dictionnaire de bras de
    # l'adaptateur : il en est le seul écrivain.
    # Mains à plat sur les faces (ReglagesPrise.mains_a_plat ; essai W8 du
    # 9/12, docs/validation_dex3.md §9.6) : activé ici, pas encore par défaut.
    manip = ManipulationService(adapt.pose_bras, mains, vers_robot, verifier_prise,
                                reglages=replace(ReglagesPrise(), mains_a_plat=True),
                                gardien=gardien, horloge=horloge, mesures=mesures_bras,
                                journal=lambda m: journaliser(f"[{sim_t[0]:7.1f}s] {m} ; "
                                                              f"{cartons_reels()}"))
    # Le port, un carton tenu entre les mains : la base au plus à
    # ReglagesPrise.vitesse_port_max_m_s (0,15 m/s, essai GPU du 8 décembre
    # 2026, 13 h 25) ; les autres déplacements gardent leur vitesse.
    loco.plafond_marche = manip.vitesse_max_marche

    # Du bassin au torse (articulations de la taille) : l'axe du torse, la
    # référence de la rotation vue (rotation_tete).
    chaine_torse = ChaineBras.depuis_urdf("left", fin="torso_link")
    # L'image de profondeur et la pose qui l'a produite (essai GPU du 16 décembre
    # 2026, 17 h 53) : la caméra n'est rendue qu'à certains pas (tous les
    # 2 × accélération pas, ou pour la perception) ; l'image du dernier rendu,
    # exprimée avec la pose du bassin et les angles du moment, lisait le carton
    # tourné de 2 à 4° de trop quand le bassin tanguait (marche qui repart ou
    # s'arrête) : 61 alertes de rotation au port, toutes fausses (vérité sous 6°
    # depuis l'axe du torse), et une « confirmation » fausse à l'arrêt de
    # sécurité. Chaque rendu garde la pose qui place la caméra (vue_rendu).
    vue_rendu = {"p": None, "R": None, "q": None}

    def rotation_tete():
        """Rotation (degrés) du carton tenu autour de la ligne des mains, vue
        par la caméra de profondeur de la tête : signal du vrai G1, sans
        vérité de la simulation. Le carton est placé par l'OS (points de
        contact des mains, cinématique sur les angles mesurés, et sa taille) ;
        les points de son dessus donnent la pente (rotation_dessus), même
        quand il n'est qu'en partie dans l'image (essai GPU du 20 novembre
        2026, 21 h 37 : au port, le dessus coupé par le bord bas de l'image,
        rotation_vue vide pendant que le carton tournait de 50°) : assez de
        points, sur un plan net (résidu), sinon None. L'OS ne s'en sert que
        pour arrêter et reposer (rotation_vue_max_deg), jamais pour
        autoriser.

        Par rapport à l'axe vertical du TORSE (MesuresBras.rotation), le
        repère où les mains sont tenues : d'après la centrale inertielle et les
        articulations de la taille. Un carton qui ne glisse pas entre les
        paumes s'y lit au même angle, que le bassin tangue à la marche ou que
        le torse se redresse ; l'OS retire l'angle lu à la prise
        (rotation_vue_ref). Essai GPU du 3 décembre 2026, 14 h 08 : le carton
        posé à plat se lisait déjà à +2,55° (bassin penché de 2,6° debout), et
        l'OS jugeait cet angle comme une rotation entre les paumes."""
        vue_verticale[0] = None
        if manip.etat not in (Etat.LEVAGE, Etat.RAMENER, Etat.TENU) or manip.objet is None:
            return None
        try:
            if vue_rendu["p"] is None:
                return None
            modele_c = mesures_bras.modele.au_contact(manip.r.contact_main_m)
            # Les angles et la pose du bassin au rendu de l'image, pas ceux du moment.
            q_, p_, r_bassin = vue_rendu["q"], vue_rendu["p"], vue_rendu["R"]
            g_, d_ = modele_c.mains(q_)
            o_ = manip.objet
            cap_ = math.atan2(float(r_bassin[1, 0]), float(r_bassin[0, 0]))
            r_w = np.array([[math.cos(cap_), -math.sin(cap_), 0.0],
                            [math.sin(cap_), math.cos(cap_), 0.0], [0.0, 0.0, 1.0]])
            g_, d_ = [r_w.T @ (r_bassin @ m_) for m_ in (g_, d_)]
            # Le torse dans le repère du bassin redressé (son cap seul) : la
            # rotation se compte depuis son axe, dans son repère (plus bas).
            r_t = r_w.T @ (r_bassin @ chaine_torse.pose(q_)[1])
            # Le centre du carton, là où l'OS l'a estimé au serrage : sous la
            # ligne des mains de ligne_cg (prise en pendule), pas sur elle.
            # Essais GPU du 26 novembre et du 3 décembre 2026 : centré sur la
            # ligne, 5,8 à 6,1 cm trop haut, le cadre manquait le dessus dès le
            # ramené (vue vide à 68 lectures sur 126 au ramené, à toutes au port).
            lig_ = manip.ligne_cg or (0.0, 0.0)
            u_ = np.cross([0.0, 0.0, 1.0], g_ - d_)
            u_ = u_ / max(1e-9, float(np.linalg.norm(u_)))
            u_ = u_ if u_[0] >= 0.0 else -u_               # vers l'avant, loin du robot
            c_b = (g_ + d_) / 2.0 - lig_[0] * u_ - np.array([0.0, 0.0, lig_[1]])
            # Les quatre coins du dessus ; le cadre, ramené dans l'image.
            coins_ = np.array([c_b + np.array([sx * o_.profondeur, sy * o_.largeur,
                                               o_.hauteur]) / 2.0
                               for sx in (-1, 1) for sy in (-1, 1)])
            proj_ = perception.projeter(np.asarray(p_, dtype=float) + coins_ @ r_w.T)
            prof_ = dep.capture_depth()
            pose_ = pose_optique_os()
            k_ = dep.get_intrinsics()
            if proj_ is None or prof_ is None or pose_ is None or k_ is None:
                return None
            uv_, z_, (w_, h_) = proj_
            if np.any(z_ < 0.1):
                # Au port, le carton près de la tête : ses coins proches sous le
                # plan de la caméra, leur projection n'a plus de sens (essais GPU :
                # la vue vide au port). Le cadre : toute l'image ; la sélection en
                # 3D (dedans_) y garde le dessus du carton.
                uv_ = np.array([[0.0, 0.0], [float(w_), float(h_)]])
            (u0, v0) = np.clip(uv_.min(axis=0), 0.0, [w_, h_])
            (u1, v1) = np.clip(uv_.max(axis=0), 0.0, [w_, h_])
            if u1 - u0 < 8 or v1 - v0 < 8:          # dessus hors de l'image
                return None
            pts_ = points_du_masque(np.asarray(prof_), k_, pose_[0], pose_[1],
                                    bbox=(u0, v0, u1 - u0, v1 - v0))
            pts_b = (pts_ - np.asarray(p_, dtype=float)) @ r_w
            dedans_ = np.all(np.abs(pts_b - c_b) <= np.array(
                [o_.profondeur, o_.largeur, o_.hauteur]) / 2.0 + 0.03, axis=1) \
                & (pts_b[:, 2] > c_b[2])
            # Depuis la verticale (MesuresBras.rotation_verticale) : ces points,
            # dans le repère redressé (le cap seul, la gravité en z).
            vue_verticale[0] = rotation_dessus(pts_b[dedans_], g_ - d_)
            pts_b, g_, d_ = pts_b @ r_t, r_t.T @ g_, r_t.T @ d_      # repère du torse
            return rotation_dessus(pts_b[dedans_], g_ - d_)
        except Exception:                           # noqa: BLE001 — vue en panne : sans elle
            return None

    def cartons_reels():
        """Position réelle (repère du bassin) des cartons sur la table de
        prise : à comparer à « objet visé » dans un message de prise ratée."""
        parts = []
        for c_ in cartons:
            if c_["lieu"] not in ("prise", "porte"):
                continue
            pc_, q_ = c_["obj"].get_world_pose()
            r_ = vers_robot(np.asarray(pc_, dtype=float))
            # Position dans le repère du bassin, lacet dans le MONDE : le dire
            # (essai GPU du 5 décembre 2026, 10 h 40 : « tourné de -21° », lu comme
            # un lacet entre les paumes ; le robot avait tourné, le carton avec
            # lui). Le carton tenu : aussi son lacet par rapport au bassin.
            lw_ = math.degrees(2 * math.atan2(float(q_[3]), float(q_[0])))
            rel_ = ""
            if c_["lieu"] == "porte":
                qr_ = robot.get_world_pose()[1]
                lr_ = math.degrees(2 * math.atan2(float(qr_[3]), float(qr_[0])))
                rel_ = f", {math.remainder(lw_ - lr_, 360.0):.0f}° du bassin"
            parts.append(f"{c_['couleur']} réel ({r_[0]:.3f}, {r_[1]:.3f}, {r_[2]:.3f}) "
                         f"tourné de {lw_:.0f}° (monde{rel_})")
        return "cartons : " + (", ".join(parts) if parts else "aucun sur la table")

    # Calibration des mains, au début de la boucle (la politique d'équilibre
    # tourne) : le banc amène les bras dans quelques postures et compare la
    # main calculée par la cinématique (angles mesurés) au lien de la main
    # dans Isaac (main_monde). Au-delà de 1,5 cm, la prise mesurée est
    # refusée. Constaté sur GPU (2026-10-28) : mains contre la face avant du
    # carton, ~10 cm du milieu des faces.
    calib = CalibrationMains(mesures_bras.modele, ReglagesPrise().ecart_modele_max_m)
    postures_calib = [("port", posture_bras(P.roulis_ouvert, P.tangage_port, P.coude)),
                      ("ouverte", posture_bras(P.roulis_presaisie, P.tangage_port, P.coude)),
                      ("basse", posture_bras(0.25, -0.15, 0.50)),
                      ("haute", posture_bras(0.25, -0.70, 0.20)),
                      ("port", posture_bras(P.roulis_ouvert, P.tangage_port, P.coude))]
    etat_calib = {"i": 0, "arrive": None, "fini": False}

    def pas_calibration():
        """Un pas de la calibration ; vrai une fois finie."""
        nom, cible = postures_calib[etat_calib["i"]]
        reste = 0.0
        for j, v in cible.items():           # 0,02 rad par pas au plus (1 rad/s)
            e = v - adapt.pose_bras[j]
            adapt.pose_bras[j] += max(-0.02, min(0.02, e))
            reste = max(reste, abs(e))
        if reste > 1e-6:
            return False
        if etat_calib["arrive"] is None:
            etat_calib["arrive"] = sim_t[0]
        if sim_t[0] - etat_calib["arrive"] < 0.6:  # le bras se pose
            return False
        if sim_t[0] - etat_calib["arrive"] < 1.0:
            # Bras posés et immobiles : couples estimés contre pesanteur du
            # modèle, pour les biais des couples (0,4 s de relevés).
            manip.echantillon_calibration_couples(nom)
            return False
        st_ = read_state()
        g_, d_ = mains()
        calib.ajouter(nom, {j: st_.joint_pos[j] for j in chaine_bras},
                      (vers_robot(g_), vers_robot(d_)))
        etat_calib["i"] += 1
        etat_calib["arrive"] = None
        if etat_calib["i"] < len(postures_calib):
            return False
        ok_, texte_ = calib.bilan()
        for ligne_ in texte_.splitlines():
            journaliser(ligne_)
        # Biais des couples (une ligne par articulation, et le résidu) : la
        # force à la main se calcule désormais sur les couples corrigés.
        for ligne_ in manip.terminer_calibration_couples().splitlines():
            journaliser(ligne_)
        if not ok_:
            manip.calibration_refus = (
                f"cinématique des bras non calibrée : main réelle à "
                f"{100 * calib.ecart_max:.1f} cm du modèle (limite "
                f"{100 * calib.ecart_max_m:.1f}), voir « calibration des mains » au début du "
                f"journal")
        manip.resynchroniser()               # bras revenus en posture de port
        # Hauteur du bassin, robot posé et en équilibre depuis la remise
        # debout (et non juste après elle, comme avant : le robot était
        # encore à sa hauteur d'apparition, 1,3 cm au-dessus du sol, d'où
        # l'écart de l'essai GPU de novembre 2026).
        h_est_ = hauteur_bassin(angles_mesures(), rotation_imu())
        h_vrai_ = float(robot.get_world_pose()[0][2])
        journaliser(f"hauteur du bassin, robot posé : estimée {h_est_:.3f} m (jambes et centrale "
                    f"inertielle), vraie {h_vrai_:.3f} m, écart {100 * (h_est_ - h_vrai_):+.1f} cm")
        return True

    # Calibration de charge, après celle des bras (docs/PREMIERE_MISE_EN_ROUTE.md),
    # par défaut : le profil du robot relu ; sans calibration de charge (ou
    # --calibration-charge), l'opérateur pose la masse de référence sur un
    # emplacement libre de la table de prise (une table que le site connaît :
    # le gardien de proximité l'explique, une personne reste détectée) ; le
    # robot la cherche, l'accoste et la prend comme un carton, par la façade
    # (facade.calibrer_charge : la prise de T1, la même exemption du gardien),
    # la pèse, la repose ; l'opérateur la retire, puis remplit la table et le
    # tri commence. --sans-calibration-charge : sautée (essais).
    chemin_profil, robot_id = profil_robot_banc(args.graine)
    chemin_profil = args.profil_robot or chemin_profil
    etat_charge = {"pose": None, "accoste": None, "lance": None, "fin": None}
    X_REFERENCE = sd.EMPLACEMENTS_X[len(sd.EMPLACEMENTS_X) // 2]

    def retirer_reference():
        reference.set_world_pose(position=np.array([36.0, 30.0, sd.HAUTEUR_CARTON / 2]))
        reference.set_linear_velocity(np.zeros(3))
        reference.set_angular_velocity(np.zeros(3))

    def charge_non_faite(raison_):
        journaliser(f"calibration de charge non faite : {raison_}")
        manip.reinitialiser()
        etat_charge["fin"] = sim_t[0]

    def pas_charge():
        """Un pas de la calibration de charge ; vrai une fois finie (ou inutile)."""
        if etat_charge["pose"] is None:
            try:
                cal_ = lire_profil(chemin_profil, robot_id).get("calibration_charge")
            except ProfilRobotErreur as e_:
                journaliser(f"profil du robot illisible ({e_}) : calibration de charge refaite")
                cal_ = None
            manip.appliquer_calibration_charge(cal_)
            if cal_ is not None and not args.calibration_charge:
                return True
            if args.sans_calibration_charge:
                journaliser("calibration de charge sautée (--sans-calibration-charge)")
                return True
            # Jamais posée sur un carton : la physique l'éjecterait au sol, dans
            # la zone de marche (essai GPU du 25 novembre 2026, 16 h 43 : table
            # remplie avant elle, masse éjectée en (3.23, 0.41), robot arrêté
            # 90 s par le gardien, calibration non faite).
            occupe_ = chevauchements(
                (X_REFERENCE, sd.Y_CARTON),
                [(c_["couleur"], tuple(float(v_) for v_ in c_["obj"].get_world_pose()[0][:2]))
                 for c_ in cartons],
                (sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON))
            if occupe_:
                journaliser(f"calibration de charge non faite : emplacement x = {X_REFERENCE:.2f} "
                            f"de la table de prise occupé (carton {', '.join(occupe_)}) ; masse "
                            f"de référence pas posée")
                return True
            reference.set_world_pose(position=np.array(
                [X_REFERENCE, sd.Y_CARTON, sd.PLATEAU + sd.HAUTEUR_CARTON / 2 + 0.003]))
            reference.set_linear_velocity(np.zeros(3))
            reference.set_angular_velocity(np.zeros(3))
            journaliser(f"OPÉRATEUR : masse de référence de {args.masse_reference:g} kg posée sur "
                        f"la table de prise (emplacement x = {X_REFERENCE:.2f})")
            inconnus_ = objets_inconnus([("masse de référence", (X_REFERENCE, sd.Y_CARTON))],
                                        sd.OBSTACLES)
            if inconnus_:                            # jamais : la table de prise est au site
                journaliser(f"calibration de charge non faite : {inconnus_} hors des tables du site")
                retirer_reference()
                return True
            etat_charge["pose"] = sim_t[0]
            return False
        p_ref = np.asarray(reference.get_world_pose()[0], dtype=float)
        if p_ref[2] < 0.3:
            journaliser(f"[{sim_t[0]:7.1f}s] OPÉRATEUR : masse de référence tombée au sol en "
                        f"({p_ref[0]:.2f}, {p_ref[1]:.2f}) : retirée")
            if etat_charge["fin"] is None:
                charge_non_faite("masse de référence tombée au sol")
            retirer_reference()
            return True
        if facade.bloque_par_securite():
            alerte_ = alerte_charge.pas(sim_t[0], *facade.cause_arret())
            if alerte_:
                journaliser(f"[{sim_t[0]:7.1f}s] ALERTE (calibration de charge) {alerte_}")
        if etat_charge["accoste"] is None:
            if sim_t[0] - etat_charge["pose"] < 0.5:    # la masse se pose sur la table
                return False
            verts_ = facade.chercher("vert")
            vus_ = [c_ for c_ in verts_ if abs(c_.position[0] - X_REFERENCE) < 0.15]
            if not vus_:
                if sim_t[0] - etat_charge["pose"] > 20.0:
                    # Jamais un échec muet (essai GPU du 26 novembre 2026) : ce
                    # qu'a vu la dernière image, et pourquoi rien n'a été retenu.
                    ailleurs_ = "".join(
                        f"vert vu en ({c_.position[0]:.2f}, {c_.position[1]:.2f}), pas à "
                        f"x = {X_REFERENCE:.2f} à 15 cm près ; " for c_ in verts_)
                    charge_non_faite(f"masse de référence pas vue sur la table de prise en 20 s ; "
                                     f"dernière image : {ailleurs_}"
                                     f"{facade.detections_vues('vert')}")
                    etat_charge["accoste"] = etat_charge["lance"] = sim_t[0]
                return False
            etat_charge["colis"] = vus_[0]
            ok_, raison_ = facade.accoster(vus_[0])
            etat_charge["accoste"] = sim_t[0]
            if not ok_:
                charge_non_faite(f"accostage refusé : {raison_}")
                etat_charge["lance"] = sim_t[0]
            return False
        if etat_charge["lance"] is None:
            nav_ = facade.navigation()
            if nav_ == "ECHEC" or sim_t[0] - etat_charge["accoste"] > 90.0:
                charge_non_faite(f"accostage en échec ({nav_})")
                etat_charge["lance"] = sim_t[0]
                return False
            if nav_ != "ARRIVE":
                return False
            ok_, raison_ = facade.calibrer_charge(
                etat_charge["colis"], args.masse_reference,
                enregistrer=lambda f_: enregistrer(chemin_profil, robot_id,
                                                   "calibration_charge", f_))
            etat_charge["lance"] = sim_t[0]
            if not ok_:
                charge_non_faite(raison_)
            return False
        if etat_charge["fin"] is None:
            # Mains pas alignées sur la masse : reposée sans être pesée, la façade
            # la reprend face à elle (manip.cap_a_recaler) ; pas finie avant.
            if manip.etat is Etat.ECHEC:
                charge_non_faite(manip.raison)
            elif manip.etat is Etat.LIBRE and manip.cap_a_recaler is None \
                    and sim_t[0] - etat_charge["lance"] > 1.0:
                etat_charge["fin"] = sim_t[0]
            elif sim_t[0] - etat_charge["lance"] > 180.0:
                charge_non_faite(f"non finie en 180 s ({manip.etat.name})")
            return False
        if manip.etat is not Etat.LIBRE and sim_t[0] - etat_charge["fin"] < 10.0:
            return False                             # bras revenus en posture de port
        retirer_reference()
        journaliser(f"OPÉRATEUR : masse de référence retirée ; calibration de charge : "
                    f"{manip.calibration_charge or 'aucune'} (profil {chemin_profil})")
        return True

    tree = FrameTree()
    # Caméra de tête : l'OS connaît son MONTAGE sur le bassin (ici, là où le
    # banc la pose), comme l'URDF du vrai G1 ; la pose du bassin vient de
    # sa localisation et de sa centrale inertielle. Jamais la pose de la
    # caméra lue dans la scène USD.
    tangage_cam = math.atan2(-(CAM_VISEE[2] - CAM_MONTAGE[2]), CAM_VISEE[0] - CAM_MONTAGE[0])
    tree.set(Transform(FRAME_BASE, FRAME_CAMERA, translation=Vector3(*map(float, CAM_MONTAGE)),
                       rotation=Quaternion(w=math.cos(tangage_cam / 2), x=0.0,
                                           y=math.sin(tangage_cam / 2), z=0.0)))
    tree.set(camera_optical_to_link())
    detecteur, nom_det, seuil_det = detecteur_carton(args.detecteur, args.seuil_detecteur,
                                                    journal=lambda m: print(m, flush=True))
    segmenteur = None
    if not args.sans_sam2:
        segmenteur = Sam2Segmenteur()
        if not segmenteur.load():
            print(f"  [sam2] {segmenteur.erreur} : points du cadre du détecteur", flush=True)
            segmenteur = None
    print(f"  perception : {nom_det} (seuil {seuil_det:.2f}), "
          f"{'masque SAM 2.1' if segmenteur else 'sans masque'}", flush=True)
    perception = PerceptionService(cam, tree, detecteur, depth_camera=dep,
                                   segmenteur=segmenteur)

    def pose_optique_os():
        """Pose optique de la caméra de tête que l'OS tire du montage et de
        la pose du bassin (rotation, position ; repère monde), ou None."""
        tf_, _ = tree.lookup(FRAME_WORLD, FRAME_CAMERA_OPTICAL)
        return None if tf_ is None else PerceptionService._pose_camera(tf_)

    def ecart_montage(tf_scene):
        """(cm, degrés) entre la pose optique de l'OS et celle de la scène."""
        pose_ = pose_optique_os()
        if pose_ is None:
            return math.nan, math.nan
        r_sc, t_sc = PerceptionService._pose_camera(tf_scene)
        cos_ = (float(np.trace(pose_[0].T @ r_sc)) - 1.0) / 2.0
        return (100 * float(np.linalg.norm(pose_[1] - t_sc)),
                math.degrees(math.acos(max(-1.0, min(1.0, cos_)))))
    audit_montage = []

    def cartons_prise():
        """VÉRITÉ SIMULATION (enregistrement des images seulement) : cartons
        de la table de prise, (couleur, centre, lacet, demi-tailles)."""
        for c_ in cartons:
            if c_["lieu"] == "prise":
                pc_, q_ = c_["obj"].get_world_pose()
                yield (c_["couleur"], np.asarray(pc_, dtype=float), lacet(q_),
                       (sd.LARGEUR_CARTON / 2, sd.PROFONDEUR_CARTON / 2, sd.HAUTEUR_CARTON / 2))
    enregistreur = (EnregistreurImages(args.images_perception, cam, dep, pose_optique_os,
                                       cartons_prise) if args.images_perception else None)
    # Images de la caméra de tête à la pose d'attente (observation) et à la
    # pose de prise (contrôle avant de fermer), gardées à chaque essai (essai
    # GPU du 4 décembre 2026 : le contrôle n'a revu aucun carton, et aucune
    # image de profondeur n'était gardée pour le rejouer) : au plus une par
    # seconde simulée et 12 par essai, avec ce que l'OS en fait ;
    # videos/t1_images_prise, emportées par recuperer_t1.sh.
    images_prise = EnregistreurImages(str(VIDEOS / "t1_images_prise"), cam, dep, pose_optique_os,
                                      cartons_prise, periode_s=1.0, max_images=12, vider=True)
    percep_couleur = PerceptionCouleur(perception, cam, sd.COULEURS,
                                       requetes=("a box", "a cardboard box"),
                                       dims=(sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON,
                                             sd.HAUTEUR_CARTON))
    journal = []
    rec = None
    suivi = None
    if args.port_direct:
        suivi = SuiviDirect(str(VIDEOS / "direct"), port=args.port_direct,
                            hotes_autorises=args.hote_direct)
        if not suivi.demarrer():
            suivi = None

    def journaliser(msg):
        journal.append(msg)
        print("  " + msg, flush=True)
        if "navigation vers" in msg and "échec" in msg:
            # Diagnostic (essai 30 min : 4 fois « navigation vers prise en
            # échec » sans arrêt de sécurité) : où est le robot, où va-t-il,
            # et ce que fait le suiveur.
            pr_ = pose2d()
            but_ = getattr(nav, "_but", None)
            but_ = nav.carte.postes.get(but_, but_) if isinstance(but_, str) else but_
            sv_ = nav.suiveur
            print(f"      robot ({pr_.x:.3f}, {pr_.y:.3f}, cap {math.degrees(pr_.cap):.1f}°), "
                  f"but {but_}, chemin {None if nav.chemin is None else nav.chemin[-3:]}, "
                  f"alignement {getattr(sv_, '_alignement', '?')}, "
                  f"stagnation {getattr(sv_, '_pas_sans_progres', '?')}, "
                  f"consigne {loco._twist}, nav {nav.stats}", flush=True)
        if suivi is not None:
            suivi.journal(msg)
        if rec is not None and any(k in msg for k in ("LIVRÉ", "ALERTE", "superviseur",
                                                       "SIGNALÉ", "repéré")):
            couleur = (200, 50, 45) if "ALERTE" in msg or "SIGNALÉ" in msg else (40, 140, 70)
            texte = msg.split("] ", 1)[-1][:70]
            rec.evenement(texte, sim_t[0], duree_s=3.0, couleur=couleur)

    def points_lidar():
        """Points du MID-360 (repère monde) : la façade garde ceux du carton."""
        s_ = lidar.scan()
        return None if s_ is None else s_.points

    facade = FacadeServices(nav, loco, manip, percep_couleur, pose2d, horloge, sd.CAP_PRISE,
                            journal=journaliser,
                            cfg=ConfigFacade(requete="{couleur}", confiance_min=seuil_det,
                                             z_min=0.70, z_max=1.20),
                            postes_depose=sd.postes_depose(), points_lidar=points_lidar)
    tri = TriColis(facade, ConfigTri(regles=dict(sd.REGLES_INITIALES), duree_mission_s=DUREE))
    # Calibration de charge, avant la mission : la même alerte « même cause ».
    alerte_charge = ArretMemeCause(tri.cfg)
    # D'où viennent les couples que lit l'OS (garde-fou, prise) : effort
    # mesuré par la physique, ou, faute de mieux, efforts imposés (nuls).
    journaliser(f"[{sim_t[0]:7.1f}s] {bridge.source_couples}")
    sup = Superviseur(tri, list(sd.POSTES), sd.COULEURS, InterpreteurRegles())
    demarrer_services([("locomotion", loco), ("navigation", nav), ("manipulation", manip),
                       ("perception", perception)], journal=journaliser)
    # Les mains du robot, déclarées à son profil et vérifiées par l'OS au démarrage
    # (paumes caoutchouc : aucune articulation de doigt) ; sinon, prise refusée.
    journaliser(f"[{sim_t[0]:7.1f}s] mains du robot : "
                + mains_du_banc(manip, chemin_profil, robot_id, "paumes_caoutchouc", names,
                                journal=journaliser))

    # ---- l'opérateur simulé -------------------------------------------------
    def poser_carton(c, xyz, lacet_deg=0.0):
        a = math.radians(lacet_deg) / 2.0
        c["obj"].set_world_pose(position=np.array(xyz, dtype=float),
                                orientation=np.array([math.cos(a), 0.0, 0.0, math.sin(a)]))
        c["obj"].set_linear_velocity(np.zeros(3))
        c["obj"].set_angular_velocity(np.zeros(3))

    def sur(r, p, marge=0.0):
        return r.xmin - marge <= p[0] <= r.xmax + marge and r.ymin - marge <= p[1] <= r.ymax + marge

    def operateur(t, stats):
        # 1. État de chaque carton, d'après sa position.
        for c in cartons:
            if c["lieu"] == "stock":
                continue
            p = np.asarray(c["obj"].get_world_pose()[0], dtype=float)
            lieu = None
            if p[2] > sd.PLATEAU - 0.05:
                if sur(sd.TABLE_PRISE, p):
                    lieu = "prise"
                for n, r in sd.TABLES_DEPOSE.items():
                    if sur(r, p):
                        lieu = n
                if lieu is None:
                    lieu = "porte"              # dans les mains, en l'air
            elif p[2] < 0.3:
                lieu = "sol"
            if lieu != c["lieu"]:
                if lieu == "sol" and c["lieu"] != "sol":
                    stats["chutes_carton"] += 1
                    journaliser(f"[{t:7.1f}s] OPÉRATEUR : carton {c['couleur']} tombé au sol")
                if lieu in sd.TABLES_DEPOSE:
                    stats["sur_plateau"].append((c["couleur"], lieu))
                c["lieu"], c["t"] = lieu, t
            # 2. Débarrasser : postes de dépose après 20 s, sol après 30 s,
            #    verts (sans règle) sur la table de prise après 90 s.
            attente = {"sol": 30.0, "prise": 90.0 if c["couleur"] == "vert" else None}
            limite = 20.0 if c["lieu"] in sd.TABLES_DEPOSE else attente.get(c["lieu"])
            if limite is not None and t - c["t"] > limite:
                poser_carton(c, c["parc"])
                c["lieu"], c["t"] = "stock", t
        # 2b. Carton bousculé sur la table de prise. Constaté sur GPU (T1,
        #     30 min) : un carton poussé à 5 cm au-delà du bord ; le gardien le
        #     voit comme un obstacle inconnu à 52 cm et arrête le robot —
        #     à raison, il ne peut pas savoir que ce n'est pas une main —,
        #     qui reste bloqué et le signale. Dans un vrai atelier, l'opérateur
        #     alerté vient remettre le carton en place : on fait de même
        #     après 20 s, et on le journalise (le déplacement aussi, pour
        #     comprendre quel geste l'a causé). Un seul carton de l'essai, le
        #     premier dérangé, attend 40 s : l'alerte « même cause » de l'app
        #     (20 s) doit paraître au journal (essai du 5 novembre 2026 :
        #     arrêts de 15 à 19 s, elle ne pouvait pas partir).
        pr_op = pose2d()
        for c in cartons:
            if c["lieu"] != "prise" or c is carton_aux_mains():
                continue
            pc, q = c["obj"].get_world_pose()
            pc = np.asarray(pc, dtype=float)
            lacet = abs(math.degrees(2 * math.atan2(float(q[3]), float(q[0]))))
            lacet = min(lacet, abs(180.0 - lacet))
            place = c.get("place")
            if place is None:
                c["place"] = place = pc.copy()
            depl = float(np.linalg.norm(pc[:2] - place[:2]))
            if depl > 0.03 and not c.get("deplace_signale"):
                c["deplace_signale"] = True
                journaliser(f"[{t:7.1f}s] OPÉRATEUR : carton {c['couleur']} DÉPLACÉ de "
                            f"{100 * depl:.0f} cm (tourné de {lacet:.0f}°) — robot en "
                            f"({pr_op.x:.2f}, {pr_op.y:.2f}), tâche {tri.etat}, "
                            f"manipulation {manip.etat.name}")
            depasse = pc[1] - sd.PROFONDEUR_CARTON / 2 < sd.TABLE_PRISE.ymin - 0.01
            if (depasse or lacet > 15.0 or depl > 0.08):
                if "t_derange" not in c:
                    c["t_derange"] = t
                    stats.setdefault("carton_lent", c)
                lent = c is stats.get("carton_lent")
                if t - c["t_derange"] > (40.0 if lent else 20.0):
                    x_ = min(sd.EMPLACEMENTS_X, key=lambda v: abs(v - pc[0]))
                    poser_carton(c, (x_, sd.Y_CARTON, sd.PLATEAU + sd.HAUTEUR_CARTON / 2 + 0.003))
                    c["place"] = np.array([x_, sd.Y_CARTON, pc[2]])
                    c.pop("t_derange", None)
                    c["deplace_signale"] = False
                    stats["remises_en_place"] = stats.get("remises_en_place", 0) + 1
                    if lent:
                        stats["carton_lent"] = None          # une seule fois
                    journaliser(f"[{t:7.1f}s] OPÉRATEUR : carton {c['couleur']} remis en "
                                f"place (il dépassait ou était de travers)"
                                + (" — après 40 s (une fois par essai : l'app doit avoir "
                                   "alerté à 20 s)" if lent else ""))
            else:
                c.pop("t_derange", None)
        # 3. Réapprovisionner : table remplie au départ, puis un emplacement
        #    toutes les ~20 s. Jamais celui devant lequel le robot travaille.
        if t >= stats["prochain_reappro"]:
            premier = stats["prochain_reappro"] == 0.0
            stats["prochain_reappro"] = t + 20.0
            occupes = [x for x in sd.EMPLACEMENTS_X for c in cartons
                       if c["lieu"] == "prise"
                       and abs(float(c["obj"].get_world_pose()[0][0]) - x) < 0.13]
            pr = pose2d()
            accoste = pr.y > sd.TABLE_PRISE.ymin - 0.7
            libres = [x for x in sd.EMPLACEMENTS_X if x not in occupes
                      and not (accoste and abs(x - pr.x) < 0.35)]
            for _ in range(len(libres) if premier else 1):
                dispo = [c for c in cartons if c["lieu"] == "stock"]
                if not (libres and dispo):
                    break
                poids = [3 if c["couleur"] != "vert" else 1 for c in dispo]
                c = rng.choices(dispo, weights=poids)[0]
                x = rng.choice(libres)
                libres.remove(x)
                poser_carton(c, (x, sd.Y_CARTON, sd.PLATEAU + sd.HAUTEUR_CARTON / 2 + 0.003))
                c["lieu"], c["t"] = "prise", t
                c["place"], c["deplace_signale"] = None, False
                c.pop("t_derange", None)

    # ---- vidéo ------------------------------------------------------------
    video_ok = False
    if not args.sans_video:
        rec = SceneRecorder(world, str(VIDEOS / "t1_tri_usine.mp4"),
                            position=(5.0, -2.5, 4.0), cible=(4.5, 3.0, 0.8),
                            largeur=1920, hauteur=1080,
                            titre="AXIS-OS — tri de colis autonome, avec des humains")
        rec.suivre(lambda: robot.get_world_pose()[0], decalage=(2.6, -2.6, 2.2),
                   hauteur_visee=0.9, decalage_cadre=(-0.3, 0.3))
        video_ok = rec.start()
        rec.direct = suivi
    if suivi is not None and not video_ok:
        print("  [direct] sans vidéo, la page ne montre que le journal")
    pas_video = 2 * max(1, args.acceleration)

    # ---- collecte VLA -------------------------------------------------------
    collecteur, enreg, vla = None, None, None
    if COLLECTE:
        from PIL import Image as _Img
        from axis_os.vla.collecte import CollecteurPrises
        from axis_os.vla.enregistreur import EnregistreurEpisodes
        bras_j = list(cfg.body_joints[cfg.num_actions:])
        enreg = EnregistreurEpisodes(args.collecte_vla or str(
            VIDEOS / ("campagne_cartons" if CAMPAGNE else "_eval_vide")), fps=10,
                                     noms_etat=bras_j,
                                     noms_action=bras_j + ["base_vx", "base_vy", "base_wz"])

        def placer_vla(rng_):
            dispo = [c for c in cartons if c["lieu"] == "stock" and c["couleur"] != "vert"]
            c = rng_.choice(dispo)
            x = rng_.uniform(3.55, 4.45)
            y = sd.Y_CARTON + rng_.uniform(0.0, 0.05)
            lacet = rng_.uniform(-12.0, 12.0)
            poser_carton(c, (x, y, sd.PLATEAU + sd.HAUTEUR_CARTON / 2 + 0.003), lacet)
            c["lieu"], c["t"] = "prise", sim_t[0]
            return c["couleur"], {"x": round(x, 3), "y": round(y, 3), "lacet": round(lacet, 1)}

        def retirer_vla():
            for c in cartons:
                if c["lieu"] != "stock":
                    poser_carton(c, c["parc"])
                    c["lieu"] = "stock"

        def etat_action_vla():
            st = read_state()
            tw = loco._twist
            return ([st.joint_pos[j] for j in bras_j],
                    [adapt.pose_bras[j] for j in bras_j] + [tw.vx, tw.vy, tw.wz])

        def image_vla():
            f_ = cam.capture()
            if f_ is None:
                return None
            im = _Img.frombytes("RGB", (f_.width, f_.height), f_.data).reduce(2)
            return np.asarray(im)

        # Campagne de cartons variés : posés dans l'ordre du tirage, chacun à sa
        # place sur la table de prise (retrait depuis son bord, décalage le long,
        # lacet). L'app ne perçoit pas encore la taille d'un carton (réglage
        # unique, celui du carton T1) : le banc lui donne la vraie, comme la
        # campagne du robot simulé léger donne une perception exacte.
        campagne_res, en_cours, suivant = [], {}, [0]

        def placer_campagne(rng_):
            from dataclasses import asdict, replace as remplacer
            from axis_os.testing.cartons import place_sur_table
            c = cartons[suivant[0]]
            suivant[0] += 1
            ct = c["tire"]
            # Un carton seul sur la table : la pré-saisie avec le jeu d'avant (5 cm).
            facade.cfg = remplacer(facade.cfg, largeur=ct.largeur, profondeur=ct.profondeur,
                                   hauteur=ct.hauteur, presaisie_ajustee=True,
                                   jeu_presaisie_m=None)
            # Repère du test : bord de table en x = 0, table vers +x, y à gauche.
            # Ici, le robot aborde la table de prise vers +y : sa gauche est -x.
            dx, dy, _ = place_sur_table(ct)
            x = (sd.TABLE_PRISE.xmin + sd.TABLE_PRISE.xmax) / 2.0 - dy
            y = sd.TABLE_PRISE.ymin + dx
            poser_carton(c, (x, y, sd.PLATEAU + ct.hauteur / 2 + 0.003), ct.lacet_deg)
            c["lieu"], c["t"] = "prise", sim_t[0]
            en_cours[ct.numero] = {"carton": asdict(ct), "issue": "", "raison": "", "tombe": False}
            journaliser(f"[{sim_t[0]:7.1f}s] CAMPAGNE : carton n° {ct.numero} "
                        f"({suivant[0]}/{len(tires)}, graine {args.graine_cartons}) : {asdict(ct)}")
            return c["couleur"], {"numero": ct.numero}

        def retirer_campagne():
            for c in cartons:
                if c["lieu"] != "stock" and float(c["obj"].get_world_pose()[0][2]) < 0.3:
                    for r_ in en_cours.values():
                        r_["tombe"] = True
            for r_ in en_cours.values():
                if not r_["issue"]:            # jamais repéré : aucun épisode ouvert
                    r_["issue"], r_["raison"] = "refusée", "carton non repéré par la perception"
            campagne_res.extend(en_cours.values())
            en_cours.clear()
            retirer_vla()
            if suivant[0] >= len(tires):       # stock tiré épuisé : la campagne s'arrête
                collecteur.n_episodes = min(collecteur.n_episodes, collecteur.stats["episodes"])

        if CAMPAGNE:
            journaliser(f"CAMPAGNE de {args.cartons_varies} cartons variés, graine "
                        f"{args.graine_cartons} (axis_os/testing/cartons.py)")
            collecteur = CollecteurPrises(facade, enreg, placer_campagne, retirer_campagne,
                                          horloge, etat_action_vla, image_vla,
                                          n_episodes=args.cartons_varies, graine=args.graine,
                                          journal=journaliser)
            fin_episode = collecteur._fin_episode

            def noter_fin(succes, raison=""):
                for r_ in en_cours.values():
                    r_["issue"] = "déposée" if succes else "refusée"
                    r_["raison"] = raison or ("" if succes else "prise non confirmée")
                fin_episode(succes, raison)
            collecteur._fin_episode = noter_fin
        elif not EVAL:
            collecteur = CollecteurPrises(facade, enreg, placer_vla, retirer_vla, horloge,
                                          etat_action_vla, image_vla, n_episodes=args.episodes,
                                          graine=args.graine, journal=journaliser)
        else:
            from axis_os.services.policy.vla_service import VLAService
            from axis_os.store.sdk.ai.gr00t_connector import GR00TConnector
            from axis_os.vla.evaluation import EvaluateurPrises, tirer_placements
            modes = [m.strip() for m in args.modes.split(",") if m.strip()]
            if any(m in ("vla", "vla_prise") for m in modes):
                # Image : la même qu'à la collecte (tête 640x480 réduite de
                # moitié) — le connecteur refuse toute autre taille.
                # Jeton d'API : optionnel, lu dans l'environnement (passé par
                # lancer_t1.sh quand evaluer_vla.sh en a reçu un) — jamais
                # écrit dans un fichier ni dans le journal.
                con = GR00TConnector(args.evaluer_vla, arm_joints=bras_j, image_shape=(240, 320),
                                     request_timeout_ms=10000,
                                     api_token=os.environ.get("GR00T_API_TOKEN") or None)
                if not con.connect():
                    print(f"\n  ERREUR : serveur GR00T injoignable sur {args.evaluer_vla} — "
                          "lancer d'abord deploy/machine_gpu/evaluer_vla.sh (il le démarre).")
                    simulation_app.close()
                    sys.exit(2)
                # Bras : au plus 0.04 x 0.75 = 0.03 rad par pas de 20 ms (1.5 rad/s,
                # le serrage des réflexes va à 1.44 rad/s),
                # puis butées de l'adaptateur, puis JointSafetyGuard. Base :
                # LocomotionService (vitesses bornées) et gardien de proximité.
                vla = VLAService(
                    con, adapt.pose_bras, loco,
                    lire_etat_bras=lambda: {j: read_state().joint_pos[j] for j in bras_j},
                    lire_image=image_vla, delta_max_par_joint={j: 0.04 for j in bras_j},
                    # Chunk exécuté : args.vla_pas pas à 10 Hz, puis nouvelle
                    # décision (1 seul pas : bras figés en pré-saisie, constaté).
                    horloge=horloge, intervalle_s=0.1 * args.vla_pas,
                    max_age_s=0.1 * args.vla_pas + 0.1, pas_executes=args.vla_pas,
                    facteur_securite=0.75,
                    arret_securite=lambda: gardien.arrete,
                    autre_ecrivain=lambda: manip.etat in manip._EN_MOUVEMENT,
                    journal=journaliser)
                vla.start()

            def placer_eval(couleur, meta):
                c = next(c for c in cartons if c["lieu"] == "stock" and c["couleur"] == couleur)
                poser_carton(c, (meta["x"], sd.Y_CARTON + meta["dy"],
                                 sd.PLATEAU + sd.HAUTEUR_CARTON / 2 + 0.003), meta["lacet"])
                c["lieu"], c["t"] = "prise", sim_t[0]

            def carton_souleve():
                c = carton_aux_mains()
                return c is not None and float(c["obj"].get_world_pose()[0][2]) > \
                    sd.PLATEAU + sd.HAUTEUR_CARTON / 2 + 0.015

            def carton_au_sol():
                return any(c["lieu"] != "stock" and float(c["obj"].get_world_pose()[0][2]) < 0.3
                           for c in cartons)

            collecteur = EvaluateurPrises(
                tirer_placements(args.episodes, args.graine_eval), modes, placer_eval,
                retirer_vla, horloge, facade, vla, adapt.pose_bras, carton_souleve,
                carton_au_sol, arret_securite=lambda: gardien.arrete, halt=loco.halt,
                compteurs=lambda: {"refus": loco.stats["refused"],
                                   "arrets": gardien.stats["arrets"],
                                   **(juge.compteurs if juge is not None else {})},
                journal=journaliser,
                mesures_prise=lambda: {"inclinaison_deg": inclinaison_carton(),
                                       "garde_avant_bras_m": garde_avant_bras()})
        DUREE = 1e9                          # la collecte s'arrête d'elle-même

    # ---- boucle à 50 Hz -----------------------------------------------------
    stats = {"chutes_carton": 0, "sur_plateau": [], "prochain_reappro": 0.0}
    # Table de prise remplie dans la boucle, une fois la calibration de charge
    # finie (la masse de référence occupe un de ses emplacements). Remplie
    # ici, avant elle, la masse était posée sur un carton et éjectée au sol
    # (essai GPU du 25 novembre 2026, 16 h 43).
    viol_humain, d_min_humain = 0, float("inf")
    # Rapprochement cumulé vers chaque personne tant qu'elle est à moins de
    # 0.75 m. Un robot debout oscille de quelques millimètres en gardant
    # l'équilibre : ce n'est pas « aller vers » quelqu'un. Est en défaut un
    # rapprochement de plus de 1 cm pendant un même épisode de proximité.
    rapproche = {}                      # index personne -> cumul (m)
    pas_vers_humain, rapproche_max, lignes_rappr = 0, 0.0, 0
    ordre_donne = False
    chute = None
    k = 0
    etat_prec, diag_image, arret_signale = None, False, False
    t_mur = time.monotonic()
    print(f"\n  T1 — {DUREE:.0f} s simulées, vidéo "
          f"{'non' if not video_ok else f'accélérée ×{args.acceleration}'}\n")
    pilote = collecteur if COLLECTE else tri
    # Constaté sur GPU (RTX PRO 5000, 2026-10-28) : en évaluation, chute
    # déclarée à t = 0, avant la première image. Avant cette boucle, les
    # attentes de rendu (caméras de tête, caméra de la vidéo : jusqu'à 120
    # images chacune, selon le temps que met la première image non noire)
    # font avancer la physique SANS la politique d'équilibre, qui ne tourne
    # que dans la boucle ; plus elles durent, plus le robot penche. On le
    # remet donc debout ici, en dernier, après tout ce qui fait avancer la
    # physique, et on dit dans quel état on l'a trouvé.
    print(f"  robot avant la boucle : {mettre_debout()}", flush=True)
    # Juge (vérité simulation, banc_prise) : contacts PhysX des mains avec
    # les cartons, pour noter le contact estimé par l'OS ; l'OS n'en lit rien.
    juge = JugeContacts(capteurs.lire) if capteurs.methode else None
    # Relevé de chaque pas de la prise, de la fermeture au port (ajouté au
    # .zip par recuperer_t1.sh), par main : force estimée (le long de la
    # normale et vecteur), force réelle du juge, faces commandée et mesurée,
    # couples et angles des 7 articulations du bras ; la tâche de l'app ; ce
    # que l'OS estime de la prise (ligne des mains par rapport au centre de
    # gravité, poids et poussée vers le robot, rotation vue) ; et la VÉRITÉ
    # de la simulation : orientation du carton dans le repère du bassin
    # (roulis, tangage autour de la ligne des mains, lacet), son centre par
    # rapport au milieu des mains réelles, et le point de contact réel de la
    # main par rapport au centre du carton (repère du bassin). Pour rejouer
    # un essai (test_rejeu_prise_t1606.py) : constaté le 5 novembre 2026,
    # 16 h 06, le relevé s'arrêtait à la fin du serrage, la chute (au port)
    # n'y était pas. Au port (TENU), un relevé tous les 5 pas.
    import csv
    ARTIC_CSV = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll",
                 "wrist_pitch", "wrist_yaw")
    fichier_prise = open(VIDEOS / "t1_prise.csv", "w", newline="")
    csv_prise = csv.writer(fichier_prise)
    csv_prise.writerow(["t_s", "phase", "sous_phase", "main", "tache", "force_normale_n",
                        "force_x_n", "force_y_n", "force_z_n", "serrage_filtre_n",
                        "force_juge_n", "face_commandee_m", "face_mesuree_m"]
                       + [f"couple_{a}_nm" for a in ARTIC_CSV]
                       + [f"angle_{a}_rad" for a in ARTIC_CSV]
                       + ["ligne_cg_prof_m", "ligne_cg_haut_m", "poids_os_n", "poussee_os_n",
                          "rotation_vue_deg", "carton_roulis_deg", "carton_tangage_deg",
                          "carton_lacet_deg", "carton_rel_x_m", "carton_rel_y_m", "carton_rel_z_m",
                          "contact_rel_x_m", "contact_rel_y_m", "contact_rel_z_m",
                          # Ce que l'OS voit du port (essai GPU du 19 novembre 2026,
                          # 17 h 16 : la taille n'était pas relevée, on ne pouvait dire
                          # si le carton avait tourné entre les paumes ou avec le torse).
                          "port_roulis_deg", "port_tangage_deg", "port_lacet_deg",
                          "derive_port_m", "derive_port_deg", "marge_frottement",
                          # Le poids de la marge, pesé une fois bras immobiles
                          # (poids_os_n : la charge lue à chaque instant).
                          "poids_pese_n", "resserrages_port", "taille_lacet_rad",
                          "taille_roulis_rad", "taille_tangage_rad",
                          # Essai GPU du 3 décembre 2026, 14 h 08 : les angles
                          # carton_roulis/tangage sont ceux des axes du carton
                          # (voir orientation_carton) ; ceux-ci, ceux des axes du
                          # robot (penche_carton), et le bassin par rapport à la
                          # verticale, la référence de la rotation vue par l'OS.
                          "carton_tangage_ligne_deg", "carton_roulis_avant_deg",
                          "bassin_tangage_deg", "bassin_roulis_deg", "rotation_vue_ref_deg",
                          # Essai GPU du 4 décembre 2026, 19 h 59 : la rotation vue
                          # depuis la verticale (MesuresBras.rotation_verticale).
                          "rotation_vue_verticale_deg",
                          # Essai GPU du 5 décembre 2026, 10 h 40 : ce que la marche
                          # impose au carton (le bassin vers l'avant : vitesse, et
                          # accélérations au plus bas et au plus haut depuis la
                          # ligne d'avant ; sa vitesse de lacet), pour vérifier le
                          # modèle du robot simulé (robot_simule, MARCHE_PAS_HZ).
                          "bassin_vx_m_s", "bassin_ax_min_m_s2", "bassin_ax_max_m_s2",
                          "bassin_vlacet_deg_s",
                          # Essai GPU du 13 décembre 2026, 21 h 34 : le contact réel de
                          # chaque main au port (W8 ne reproduisait pas celui du T1) :
                          # points (ceux qui portent une impulsion), étendue, force
                          # normale, frottement (aux ancres : PhysX ne le met que là),
                          # ancres et leur plus grand écart dans un patch (la torsion y
                          # tient μ·N·écart/2), hauteurs des points depuis le centre du
                          # carton, formes de la main qui touchent.
                          "contact_points", "contact_actifs", "contact_etendue_m",
                          "contact_etendue_actifs_m", "contact_fn_n", "contact_ft_n",
                          "contact_ancres", "contact_ecart_ancres_m", "contact_z_min_m",
                          "contact_z_max_m", "contact_formes"])
    pas_releve = [0]
    suivi_port = {"actif": False}
    # La base à chaque pas (relever_prise) : (instant, position, cap) d'avant, sa
    # vitesse vers l'avant d'avant, et les accélérations au plus bas et au plus
    # haut depuis la dernière ligne du relevé.
    base_ = {"prec": None, "vx": None, "ax": [], "vlacet": None}

    def suivre_base(t):
        p_, q_ = robot.get_world_pose()
        cap_ = 2.0 * math.atan2(float(q_[3]), float(q_[0]))
        prec_ = base_["prec"]
        base_["prec"] = (t, np.asarray(p_, dtype=float)[:2].copy(), cap_)
        if prec_ is None or t - prec_[0] <= 1e-6:
            return
        dt_ = t - prec_[0]
        d_ = (base_["prec"][1] - prec_[1]) / dt_
        vx_ = float(d_[0] * math.cos(cap_) + d_[1] * math.sin(cap_))
        if base_["vx"] is not None:
            base_["ax"].append((vx_ - base_["vx"]) / dt_)
        base_["vx"] = vx_
        base_["vlacet"] = math.degrees(math.remainder(cap_ - prec_[2], 2.0 * math.pi) / dt_)

    def orientation_carton(c_):
        """VÉRITÉ SIMULATION : (roulis, tangage, lacet) du carton `c_` dans le
        repère du bassin (degrés, ZYX), et son centre dans ce repère. Angles
        d'Euler dans les axes du CARTON : un carton T1 tenu par ses faces a sa
        largeur (son axe x) le long de la ligne des mains, son lacet à ±90° du
        bassin ; son roulis y est la rotation autour de la ligne des mains (de
        signe opposé à celle de penche_carton), son tangage celle autour de
        l'axe avant (essai GPU du 3 décembre 2026, 14 h 08 : lus à l'envers)."""
        pc_, qc_ = c_["obj"].get_world_pose()
        r_ = quat_wxyz_to_matrix(robot.get_world_pose()[1]).T @ quat_wxyz_to_matrix(qc_)
        roulis_ = math.degrees(math.atan2(r_[2, 1], r_[2, 2]))
        tangage_ = math.degrees(math.asin(max(-1.0, min(1.0, -r_[2, 0]))))
        lacet_ = math.degrees(math.atan2(r_[1, 0], r_[0, 0]))
        return (roulis_, tangage_, lacet_), vers_robot(pc_)

    def penche_carton(c_):
        """VÉRITÉ SIMULATION : (roulis autour de l'axe avant du bassin,
        tangage autour de son axe y, la ligne des mains ; degrés), le dessus
        du carton `c_` par rapport à l'axe vertical du bassin, quels que
        soient les axes du carton (le juge, le port), et son lacet ; et son
        centre (repère du bassin). Tangage positif : le dessus penché vers
        l'avant (le sens de rotation_dessus, la vue de l'OS)."""
        pc_, qc_ = c_["obj"].get_world_pose()
        r_ = quat_wxyz_to_matrix(robot.get_world_pose()[1]).T @ quat_wxyz_to_matrix(qc_)
        n_ = r_[:, 2]                                  # normale du dessus, repère du bassin
        roulis_ = math.degrees(math.atan2(-float(n_[1]), float(n_[2])))
        tangage_ = math.degrees(math.atan2(float(n_[0]), float(n_[2])))
        lacet_ = math.degrees(math.atan2(r_[1, 0], r_[0, 0]))
        return (roulis_, tangage_, lacet_), vers_robot(pc_)

    def bassin_vertical():
        """VÉRITÉ SIMULATION : (tangage, roulis) du bassin par rapport à la
        verticale (degrés, mêmes sens que penche_carton) : un carton posé à
        plat se lit, dans le repère du bassin, à l'opposé."""
        z_ = quat_wxyz_to_matrix(robot.get_world_pose()[1]).T @ np.array([0.0, 0.0, 1.0])
        return (-math.degrees(math.atan2(float(z_[0]), float(z_[2]))),
                math.degrees(math.atan2(float(z_[1]), float(z_[2]))))

    def relever_prise(t):
        suivre_base(t)
        rel_ = manip.releve_fermeture()
        if rel_ is None:
            base_["ax"] = []
            return
        pas_releve[0] += 1
        if rel_["phase"] == "TENU" and pas_releve[0] % 5:
            return
        c_ = carton_aux_mains(0.35)
        ori_, centre_ = orientation_carton(c_) if c_ is not None else ((None,) * 3, None)
        mr_ = mains_reelles()
        rel_c = (None,) * 3
        if centre_ is not None and all(m_ is not None for m_ in mr_):
            rel_c = tuple(centre_ - vers_robot((mr_[0] + mr_[1]) / 2.0))
        lig_ = rel_["ligne_cg"] or (None, None)
        ch_ = rel_["charge"] or (None, None)
        rp_ = rel_.get("rotation_port") or (None, None, None)
        dp_ = rel_.get("derive_port") or (None, None)
        ta_ = rel_.get("taille") or {}
        port_ = (*rp_, *dp_, rel_.get("marge_frottement"), rel_.get("poids_pese"),
                 rel_.get("resserrages"),
                 *(ta_.get(f"waist_{a}_joint") for a in ("yaw", "roll", "pitch")))
        # Axes du robot (penche_carton), le bassin par rapport à la verticale,
        # la référence de la rotation vue (OS).
        pe_ = penche_carton(c_)[0][:2] if c_ is not None else (None, None)
        axes_ = (pe_[1], pe_[0], *bassin_vertical(), rel_.get("rotation_vue_ref"),
                 rel_.get("rotation_vue_verticale"))
        ax_ = base_["ax"]
        base_ligne = (base_["vx"], min(ax_) if ax_ else None, max(ax_) if ax_ else None,
                      base_["vlacet"])
        base_["ax"] = []

        def f3(v):
            return "" if v is None else f"{v:.3f}"
        for cote_ in ("left", "right"):
            m_ = rel_[cote_]
            f_ = m_["force"] or (None, None, None)
            juge_ = capteurs.lire(cote_) if capteurs.methode else None
            pt_ = capteurs.point(cote_) if capteurs.methode else None
            rel_p = (None,) * 3 if pt_ is None or centre_ is None else \
                tuple(vers_robot(np.asarray(pt_, dtype=float)) - centre_)
            g_ = capteurs.geometrie(cote_) if capteurs.methode else None
            zs_ = [] if g_ is None or centre_ is None else \
                [float(vers_robot(np.asarray(q_, dtype=float))[2] - centre_[2]) for q_ in g_["pts"]]
            contact_ = ([""] * 11 if g_ is None else
                        [str(g_["points"]), str(g_["actifs"])]
                        + [f3(g_[k]) for k in ("etendue_m", "etendue_actifs_m", "fn_n", "ft_n")]
                        + ["" if g_["ancres"] is None else str(g_["ancres"]),
                           f3(g_["ecart_ancres_m"]), f3(min(zs_) if zs_ else None),
                           f3(max(zs_) if zs_ else None), g_["formes"]])
            csv_prise.writerow(
                [f"{t:.3f}", rel_["phase"], rel_["sous_phase"] or "", cote_, tri.etat]
                + [f3(v) for v in (m_["normale"], *f_, m_["serrage"], juge_,
                                   m_["face_commandee"], m_["face_mesuree"])]
                + [f3(m_["couples"].get(f"{cote_}_{a}_joint")) for a in ARTIC_CSV]
                + [f3(m_["angles"].get(f"{cote_}_{a}_joint")) for a in ARTIC_CSV]
                + [f3(v) for v in (*lig_, *ch_, rel_["rotation_vue"], *ori_, *rel_c, *rel_p, *port_,
                                   *axes_, *base_ligne)]
                + contact_)
    def texte_contact():
        """VÉRITÉ SIMULATION : le contact réel des deux mains au dernier pas
        (CapteursContactIsaac.geometrie), pour le journal ; None sans rapport
        PhysX (le capteur de contact d'Isaac, l'autre moyen du juge, ne donne
        pas les points)."""
        if not (capteurs.methode or "").startswith("rapport") or capteurs.lire("left") is None:
            return None
        morceaux = []
        for cote_, nom_ in (("left", "G"), ("right", "D")):
            g_ = capteurs.geometrie(cote_)
            morceaux.append(f"{nom_} sans contact" if g_ is None else (
                f"{nom_} {g_['points']} points ({g_['actifs']} portent) sur "
                f"{100 * g_['etendue_m']:.1f} cm ({100 * g_['etendue_actifs_m']:.1f}), normale "
                f"{g_['fn_n']:.1f} N, "
                + ("frottement et ancres inconnus (rapport simple)" if g_["ancres"] is None else
                   f"frottement {g_['ft_n']:.1f} N, {g_['ancres']} ancres, "
                   f"{100 * g_['ecart_ancres_m']:.1f} cm au plus entre deux d'un patch")
                + f", formes {g_['formes'] or '?'}"))
        return " ; ".join(morceaux)
    contact_suivi = {"etat": None, "t": -math.inf}
    print(f"  juge des contacts (vérité simulation) : "
          + (f"actif ({capteurs.methode}) sur {capteurs.corps}" if juge else "indisponible")
          + (f" — {' ; '.join(capteurs.raisons)}" if capteurs.raisons else ""), flush=True)

    def lacet_carton():
        """VÉRITÉ SIMULATION : lacet (degrés) du carton le plus proche des
        mains réelles, None s'il n'y en a pas."""
        c_ = carton_aux_mains(0.35)
        if c_ is None:
            return None
        w_, x_, y_, z_ = (float(v) for v in c_["obj"].get_world_pose()[1])
        return math.degrees(math.atan2(2 * (w_ * z_ + x_ * y_), 1 - 2 * (y_ * y_ + z_ * z_)))
    # Robot à sa hauteur d'apparition, pas encore posé (aucun pas de
    # physique depuis la remise debout) : la comparaison utile est faite
    # robot posé, à la fin de la calibration, puis à chaque prise.
    print(f"  hauteur du bassin à l'apparition (robot pas encore posé) : estimée "
          f"{hauteur_bassin(angles_mesures(), rotation_imu()):.3f} m, prim à "
          f"{float(robot.get_world_pose()[0][2]):.3f} m", flush=True)
    # Vue du robot : caméra de tête (celle de la perception), 640×480 à 15
    # images par seconde de vidéo, sur le même temps simulé que la vidéo
    # principale ; en incrustation dans celle-ci et sur la page de suivi.
    vue = VueRobot(str(VIDEOS / "t1_vue_robot.mp4"), ips=15) if video_ok else None
    vue_diag = VueRobot(str(VIDEOS / "t1_vue_diagnostic.mp4"), ips=15) if video_ok else None
    pas_vue = max(1, round(pas_video * rec.fps / 15)) if video_ok else 0
    derniere_vue = derniere_diag = None

    def couches_vue():
        """Calques de la vue du robot, repère monde : l'état de l'OS (lecture
        seule) puis la vérité simulation."""
        diag_ = percep_couleur.diagnostic or {}
        v_ = manip.etat_visible()
        p_, q_ = robot.get_world_pose()
        r_, p_ = quat_wxyz_to_matrix(q_), np.asarray(p_, dtype=float)

        def monde(pb):
            return p_ + r_ @ np.asarray(pb, dtype=float)
        couleur_ = {tuple(d_["bbox"]): d_["couleur"] for d_ in diag_.get("detections", [])
                    if d_.get("bbox")}
        ca = {"detections": [(d_["bbox"], d_["couleur"], d_["confiance"])
                             for d_ in diag_.get("detections", []) if d_.get("bbox")],
              "masques": [(m_, couleur_.get(b_)) for b_, m_ in perception.derniers_masques.items()
                          if m_ is not None],
              "faces": list(perception.dernieres_faces.values()),
              "phase": v_["phase"],
              "contacts": {c_: bool(v_["contacts"].get(c_)) for c_ in ("left", "right")},
              "cibles": {n_: tuple(monde(x_) for x_ in pr_)
                         for n_, pr_ in v_["cibles"].items() if pr_ is not None},
              "mains": None if v_["mains"] is None else tuple(monde(x_) for x_ in v_["mains"])}
        if v_["mains"] is not None:
            # Force estimée à chaque main (repère du bassin -> monde).
            ca["forces"] = [(monde(m_), r_ @ f_) for m_, f_ in
                            zip(v_["mains"], (v_["forces"]["left"], v_["forces"]["right"]))
                            if f_ is not None]
        if v_["plan"] is not None and v_["objet"] is not None:
            pl_, ob_ = v_["plan"], v_["objet"]
            ca["centre"] = monde(pl_["centre"])
            ca["boite"] = np.array([monde(x_) for x_ in coins(
                pl_["centre"], pl_["largeur"], ob_.profondeur, ob_.hauteur, pl_["lacet"])])
            rec_ = v_.get("recalage")
            if rec_ is not None:             # boîte recalée au toucher (repère du bassin)
                ca["boite_recalee"] = np.array([monde(x_) for x_ in coins(
                    rec_["apres"], pl_["largeur"], ob_.profondeur, ob_.hauteur, pl_["lacet"])])
        # Boîte ajustée par la perception (repère monde), la plus proche du
        # centre visé : pleine, avec les points retenus et le plan de la table.
        boites_ = list(facade.derniere_boite.values())
        if boites_:
            ref_ = np.asarray(ca.get("centre", p_), dtype=float)
            b_ = min(boites_, key=lambda x_: float(np.linalg.norm(np.asarray(x_.centre)[:2]
                                                                  - ref_[:2])))
            ca["boite"] = coins(b_.centre, sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON,
                                sd.HAUTEUR_CARTON, b_.lacet)
            ca["residu"] = b_.residu_m
            if b_.points is not None and len(b_.points):
                ca["faces"] = [b_.points]
            if b_.hauteur_table is not None:
                a_ = np.array([math.cos(b_.lacet), math.sin(b_.lacet), 0.0])
                n_ = np.array([-a_[1], a_[0], 0.0])
                z_ = np.array([b_.centre[0], b_.centre[1], b_.hauteur_table])
                ca["table"] = np.array([z_ + sa_ * 0.25 * a_ + sn_ * 0.30 * n_ for sa_, sn_ in
                                        ((-1, -1), (1, -1), (1, 1), (-1, 1))])
        reel_ = carton_aux_mains(0.35)
        verite_ = {"contacts": {c_: (juge.reel.get(c_) or {}).get("force")
                                for c_ in ("left", "right")} if juge else {}}
        if reel_ is not None:
            pc_, qc_ = reel_["obj"].get_world_pose()
            rc_ = quat_wxyz_to_matrix(qc_)
            demi_ = np.array([sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON, sd.HAUTEUR_CARTON]) / 2
            verite_["boite"] = np.array([np.asarray(pc_, dtype=float) + rc_ @ (demi_ * np.array(
                [sx_, sy_, sz_])) for sz_ in (-1, 1) for sx_ in (-1, 1) for sy_ in (-1, 1)])
        ca["verite"] = verite_
        return ca

    loco.start()                         # politique repartie de zéro, sur un robot debout
    while not pilote.termine and sim_t[0] < DUREE + 300.0:
        if suivi is not None and suivi.arret_demande:
            print("  Arrêt demandé depuis la page de suivi — bilan et vidéo écrits.")
            break
        t = sim_t[0]
        pr = pose2d()
        # Personnes
        for f, s in zip(figurants, silhouettes):
            f.pas(cfg.control_dt, pr.x, pr.y)
            s.set_world_pose(position=np.array([f.p[0], f.p[1], 0.85]))
        # L'opérateur ne remplit la table qu'une fois la calibration de charge
        # finie (la masse de référence occupe un de ses emplacements).
        if k % 10 == 0 and not COLLECTE and etat_charge.get("fini"):
            operateur(t, stats)
        # Pile AXIS-OS
        nav.tick()
        facade.tick()
        loco.tick()
        manip.tick()
        if not etat_calib["fini"]:
            etat_calib["fini"] = pas_calibration()
        elif not etat_charge.get("fini"):
            etat_charge["fini"] = pas_charge()
        else:
            pilote.pas()
        if loco.state is LocomotionState.FALLEN:
            chute = (t, tri.etat)
            break
        # Diagnostic de perception : une recherche vient de ne rien donner.
        # On dit ce qu'OWL-ViT a vu, et on garde ce que voyait la tête.
        if etat_prec == "CHERCHER" and tri.colis is not None \
                and tri.etat not in ("CHERCHER", "ATTENDRE"):
            # Diagnostic : position perçue du colis visé contre sa position
            # réelle. Un écart latéral de quelques cm suffit à ce qu'une main
            # pousse le carton en approchant (constaté sur RTX 5090).
            pp = tri.colis.position
            reel = min((c_ for c_ in cartons if c_["lieu"] == "prise"),
                       key=lambda c_: math.hypot(
                           float(c_["obj"].get_world_pose()[0][0]) - pp[0],
                           float(c_["obj"].get_world_pose()[0][1]) - pp[1]),
                       default=None)
            if reel is not None:
                pr_ = np.asarray(reel["obj"].get_world_pose()[0], dtype=float)
                # Vitesse de lacet de la base à cet instant (vérité) : essai
                # GPU de novembre 2026, les écarts de +2,1 et -3,3 cm venaient
                # de recherches faites tête encore en rotation, à l'arrivée au
                # poste de prise.
                w_ = math.degrees(float(np.asarray(robot.get_angular_velocity())[2]))
                msg_ = (f"[{t:7.1f}s] PERCEPTION : colis {tri.colis.couleur} perçu en "
                        f"({pp[0]:.3f}, {pp[1]:.3f}, {pp[2]:.3f}), réel {reel['couleur']} en "
                        f"({pr_[0]:.3f}, {pr_[1]:.3f}, {pr_[2]:.3f}) — écart x "
                        f"{100 * (pp[0] - pr_[0]):+.1f} cm, y {100 * (pp[1] - pr_[1]):+.1f} cm, "
                        f"base en lacet à {w_:+.0f}°/s")
                journaliser(msg_)
        if etat_prec == "CHERCHER" and tri.etat not in ("CHERCHER", "ATTENDRE") \
                and suivi is not None:
            # Recherche réussie : on garde aussi ce que voyait la tête, pour
            # comparer avec une recherche vide (/tete_ok.jpg).
            f_ = cam.capture()
            if f_ is not None:
                from PIL import Image as _I, ImageDraw as _D
                im_ = _I.frombytes("RGB", (f_.width, f_.height), f_.data)
                dr_ = _D.Draw(im_)
                for d_ in percep_couleur.diagnostic.get("detections", [])[:8]:
                    x_, y_, w_, h_ = d_["bbox"]
                    dr_.rectangle([x_, y_, x_ + w_, y_ + h_], outline=(0, 255, 0), width=2)
                    dr_.text((x_ + 3, max(0, y_ - 12)), str(d_["couleur"]), fill=(0, 255, 0))
                dr_.text((5, 5), f"t = {t:.1f} s (recherche réussie)", fill=(255, 255, 255))
                im_.save(str(VIDEOS / "direct" / "tete_ok.jpg"))
        if etat_prec == "CHERCHER" and tri.etat == "ATTENDRE":
            dg = percep_couleur.diagnostic
            print(f"  [perception {t:5.1f} s] rien de triable — détections par "
                  f"requête {dg.get('par_requete')}, image={dg.get('image')}", flush=True)
            for r_ in dg.get("raisons", []):
                print(f"      raison : {r_}", flush=True)
            for d_ in dg.get("detections", [])[:8]:
                print(f"      vu : couleur={d_['couleur']} conf={d_['confiance']} "
                      f"pos={d_['position']} bbox={d_['bbox']}", flush=True)
                if d_.get("mesure"):
                    print(f"           {d_['mesure']}", flush=True)
            if suivi is not None:
                # Vue de la tête à chaque recherche vide (écrasée), avec les
                # boîtes d'OWL-ViT et la couleur retenue : on voit pourquoi.
                f_ = cam.capture()
                if f_ is not None:
                    from PIL import Image as _I, ImageDraw as _D
                    im_ = _I.frombytes("RGB", (f_.width, f_.height), f_.data)
                    dr_ = _D.Draw(im_)
                    for d_ in dg.get("detections", [])[:8]:
                        x_, y_, w_, h_ = d_["bbox"]
                        dr_.rectangle([x_, y_, x_ + w_, y_ + h_], outline=(255, 255, 0), width=2)
                        dr_.text((x_ + 3, max(0, y_ - 12)), str(d_["couleur"]), fill=(255, 255, 0))
                    dr_.text((5, 5), f"t = {t:.1f} s", fill=(255, 255, 255))
                    im_.save(str(VIDEOS / "direct" / "tete.jpg"))
                    if not diag_image:
                        diag_image = True
                        print("      vue de la tête (mise à jour à chaque recherche vide) : "
                              "/tete.jpg sur la page de suivi", flush=True)
        etat_prec = tri.etat
        # Diagnostic de sécurité : à chaque arrêt, dire où est l'obstacle et ce
        # que c'est — une personne, ou autre chose (le robot lui-même mal
        # filtré par le lidar, une table mal déclarée…). Premier essai GPU :
        # arrêt près de la table de prise, cause non identifiable sans ça.
        v_ = loco.dernier_verdict
        if v_ is not None and v_.facteur <= 0.0 and not arret_signale:
            arret_signale = True
            pt = v_.point
            pr_ = pose2d()
            quoi = "aucun point (capteur muet ?)"
            if pt is not None:
                proches = sorted((math.hypot(f.p[0] - pt[0], f.p[1] - pt[1]), i)
                                 for i, f in enumerate(figurants))
                # Collecte VLA : aucune personne dans la scène.
                d_pers, i_pers = proches[0] if proches else (math.inf, -1)
                quoi = (f"PERSONNE n°{i_pers} (à {d_pers:.2f} m du point)" if d_pers < 0.35
                        else f"PAS une personne (la plus proche à {d_pers:.2f} m du point)")
                sur_robot = math.hypot(pt[0] - pr_.x, pt[1] - pr_.y)
                quoi += f", point à {sur_robot:.2f} m du centre du robot"
                # Ce qui est là (vérité simulation, banc seulement). Essai
                # GPU de novembre 2026 : arrêts à 0,5 m devant (4.35, 1.95),
                # 5 cm devant le bord de la table de prise, en face du
                # troisième emplacement. Un carton tiré hors de la table n'est
                # pas un objet fixe : il doit rester « inexpliqué ».
                pres_ = [(math.hypot(float(c_["obj"].get_world_pose()[0][0]) - pt[0],
                                     float(c_["obj"].get_world_pose()[0][1]) - pt[1]), c_)
                         for c_ in cartons if c_["lieu"] != "stock"]
                if pres_:
                    d_c, c_ = min(pres_, key=lambda e_: e_[0])
                    pc_ = np.asarray(c_["obj"].get_world_pose()[0], dtype=float)
                    avant_ = float(pc_[1]) - sd.PROFONDEUR_CARTON / 2
                    quoi += (f" ; carton le plus proche : {c_['couleur']} à {d_c:.2f} m du point, "
                             f"centre ({pc_[0]:.2f}, {pc_[1]:.2f}), face avant à y = {avant_:.3f}"
                             + (f", DÉPASSE de {100 * (sd.TABLE_PRISE.ymin - avant_):.0f} cm le "
                                f"bord de la table de prise (y = {sd.TABLE_PRISE.ymin:.2f})"
                                if sd.TABLE_PRISE.contient(float(pc_[0]), sd.TABLE_PRISE.ymin + 0.01)
                                and avant_ < sd.TABLE_PRISE.ymin else ""))
                mr_ = [m_ for m_ in mains_reelles() if m_ is not None]
                if mr_:
                    quoi += (f" ; main la plus proche à "
                             f"{min(math.hypot(m_[0] - pt[0], m_[1] - pt[1]) for m_ in mr_):.2f} m")
            msg = (f"[{t:7.1f}s] SÉCURITÉ arrêt : {v_.raison} — obstacle en "
                   f"{None if pt is None else (round(pt[0], 2), round(pt[1], 2))}, "
                   f"robot en ({pr_.x:.2f}, {pr_.y:.2f}) — {quoi}")
            print("  " + msg, flush=True)
            if suivi is not None:
                suivi.journal(msg)
        elif v_ is not None and v_.facteur > 0.0:
            arret_signale = False
        # Pendant un arrêt qui dure : toutes les 10 s simulées, l'état complet.
        # Premier essai GPU : arrêt de plus de 60 s alors que la personne
        # devait partir après 45 s — on veut voir où elle est vraiment, pour
        # la simulation (f.p) ET pour la physique (ce que voit le lidar).
        if v_ is not None and v_.facteur <= 0.0 and k % 500 == 0:
            pr_ = pose2d()
            print(f"  [sécurité {t:6.1f} s] toujours arrêté : {v_.raison} — point "
                  f"{None if v_.point is None else tuple(round(c, 2) for c in v_.point)}, "
                  f"robot ({pr_.x:.2f}, {pr_.y:.2f})", flush=True)
            print(f"      lidar : {lidar.stats}", flush=True)
            for i_, (f_, s_) in enumerate(zip(figurants, silhouettes)):
                ph = s_.get_world_pose()[0]
                print(f"      personne n°{i_} : prévue ({f_.p[0]:.2f}, {f_.p[1]:.2f}), "
                      f"physique ({float(ph[0]):.2f}, {float(ph[1]):.2f}), "
                      f"à {math.hypot(f_.p[0] - pr_.x, f_.p[1] - pr_.y):.2f} m du robot, "
                      f"pause {max(0.0, f_.attente):.0f} s", flush=True)
        if not ordre_donne and t > DUREE / 2 and not COLLECTE:
            sup.ordonner("les colis bleus vont maintenant au poste C")
            ordre_donne = True
        # Rendu : pour la perception (au prochain pas, la logique cherche)
        # et pour la vidéo.
        percevoir = tri.etat == "CHERCHER" or facade.veut_percevoir or (
            COLLECTE and collecteur.veut_rendu(t + cfg.control_dt))
        filmer = video_ok and k % pas_video == 0
        filmer_vue = video_ok and k % pas_vue == 0
        # Le carton tenu, regardé par l'OS (rotation_tete) : la caméra rendue au
        # même rythme que la vidéo, même sans elle (--sans-video : sinon pas une
        # image du levage au dépôt).
        suivre_vue = manip.etat in (Etat.LEVAGE, Etat.RAMENER, Etat.TENU) and k % pas_video == 0
        rendre = percevoir or filmer or filmer_vue or suivre_vue
        if rendre:
            if percevoir and enregistreur is not None:
                # Avant de déplacer la caméra : l'image du dernier rendu et la
                # pose qui l'a produite, celles que la perception vient de lire.
                enregistreur.prendre(sim_t[0])
            if percevoir and facade._phase in ("OBSERVATION", "CONTROLE"):
                vise_ = facade._observe or facade._colis_vise
                images_prise.prendre(sim_t[0], etiquette=f"{facade._phase} " + (
                    "" if vise_ is None else
                    f"{vise_.couleur} vu en ({vise_.position[0]:.3f}, {vise_.position[1]:.3f}, "
                    f"{vise_.position[2]:.3f}), lacet {math.degrees(vise_.lacet):+.1f}°"))
            p_, q_ = robot.get_world_pose()
            R = quat_wxyz_to_matrix(q_)
            p_w = np.asarray(p_, dtype=float)
            for c in (cam, dep):
                c._position = tuple(float(v) for v in (p_w + R @ CAM_MONTAGE))
                c.look_at(tuple(float(v) for v in (p_w + R @ CAM_VISEE)))
            tree.set(Transform(FRAME_WORLD, FRAME_BASE,
                               translation=Vector3(*(float(v) for v in p_w)),
                               rotation=Quaternion(w=float(q_[0]), x=float(q_[1]),
                                                   y=float(q_[2]), z=float(q_[3]))))
            # La pose qui place la caméra pour ce rendu : celle de son image (vue_rendu).
            vue_rendu.update(p=p_w.copy(), R=R.copy(),
                             q={j: read_state().joint_pos[j] for j in chaine_bras})
            # Pose optique de la scène : pour DESSINER les vues (banc), et
            # comparée une fois à celle que l'OS tire du montage.
            tf = cam.optical_transform(parent=FRAME_WORLD, child="optique_scene")
            if tf is not None and not audit_montage:
                audit_montage.append(ecart_montage(tf))
                print(f"  montage de la caméra de tête : pose de l'OS à {audit_montage[0][0]:.1f} cm "
                      f"et {audit_montage[0][1]:.1f}° de celle de la scène", flush=True)
            if filmer:
                rec.cadrer()
            if filmer_vue:
                f_ = cam.capture()
                k_ = cam.get_intrinsics()
                if f_ is not None and k_ is not None and tf is not None:
                    rgb_ = np.frombuffer(f_.data, dtype=np.uint8).reshape(f_.height, f_.width, 3)
                    # Image du dernier rendu (un pas de commande plus tôt).
                    derniere_vue = vue.image(rgb_, k_, tf, {} if args.vue_sans_calques
                                             else couches_vue())
                    if suivi is not None:
                        suivi.image_vue("robot", derniere_vue)
                # Vue de diagnostic : au-dessus et en arrière des mains, vers
                # elles ; mêmes calques (vérité simulation comprise).
                cam_diag._position = tuple(float(v) for v in (p_w + R @ np.array([0.0, 0.0, 0.85])))
                cam_diag.look_at(tuple(float(v) for v in (p_w + R @ np.array([0.34, 0.0, 0.12]))))
                fd_ = cam_diag.capture()
                kd_ = cam_diag.get_intrinsics()
                tfd_ = cam_diag.optical_transform(parent=FRAME_WORLD, child="vue_diag_optique")
                if fd_ is not None and kd_ is not None and tfd_ is not None:
                    rgbd_ = np.frombuffer(fd_.data, dtype=np.uint8).reshape(fd_.height,
                                                                             fd_.width, 3)
                    # Masques et cadres des détections sont en pixels de la
                    # caméra de tête : pas ici (essai GPU de novembre 2026 :
                    # un cadre « rouge 0.34 » était dessiné autour de la tête
                    # du robot). Seules les boîtes 3D sont dessinées.
                    derniere_diag = vue_diag.image(rgbd_, kd_, tfd_, {} if args.vue_sans_calques
                                                   else {k_: v_ for k_, v_ in couches_vue().items()
                                                         if k_ not in ("masques", "detections")})
                    if suivi is not None:
                        suivi.image_vue("diagnostic", derniere_diag)
        # send_targets (dans loco.tick) a déjà fait un pas de physique : on
        # complète la décimation. En faire un de trop décalerait le temps
        # simulé de 25 % et ferait tourner GR00T hors de sa fréquence.
        for i in range(cfg.decimation - 1):
            world.step(render=(rendre and i == 0))
        sim_t[0] += cfg.control_dt
        if rendre:
            t_rendu_ns[0] = int(sim_t[0] * 1e9)     # instant du rendu de ce pas
        t_physique[0] = sim_t[0]
        k += 1
        # Juge : une prise va de l'entrée en PLACEMENT à sa fin ; contacts
        # réels relevés pendant la FERMETURE ; lacet réel du carton à chaque
        # phase (tourne-t-il pendant la prise ?).
        relever_prise(sim_t[0])
        # Le contact réel des mains (essai du 13/12) : à l'entrée en serrage, levage,
        # ramené et port, puis toutes les 5 s au port.
        e_c = manip.etat
        if e_c in (Etat.SERRAGE, Etat.LEVAGE, Etat.RAMENER, Etat.TENU) and (
                e_c is not contact_suivi["etat"]
                or (e_c is Etat.TENU and sim_t[0] - contact_suivi["t"] >= 5.0)):
            tc_ = texte_contact()
            if tc_:
                journaliser(f"[{sim_t[0]:7.1f}s] juge (vérité simulation), contact "
                            f"({e_c.name.lower()}) : {tc_}")
            contact_suivi["t"] = sim_t[0]
        contact_suivi["etat"] = e_c
        if juge is not None:
            e_ = manip.etat
            if e_ is Etat.PLACEMENT and not juge.en_cours:
                juge.debut("masse de référence" if etat_charge["lance"] is not None
                           and etat_charge["fin"] is None else "")
                journaliser(f"[{sim_t[0]:7.1f}s] bassin à la prise : estimé "
                            f"{hauteur_bassin(angles_mesures(), rotation_imu()):.3f} m, vrai "
                            f"{float(robot.get_world_pose()[0][2]):.3f} m")
            if juge.en_cours:
                juge.pas(sim_t[0], fermeture=e_ is Etat.FERMETURE, estimes=manip.contacts_estimes)
                c_or = carton_aux_mains(0.35)
                if c_or is not None:
                    # Axes du robot : le tangage autour de la ligne des mains,
                    # quels que soient les axes du carton (essai GPU du 3 décembre
                    # 2026, 14 h 08 : les angles du carton, lus à l'envers).
                    (ro_, ta_, _), _ = penche_carton(c_or)
                    juge.noter_orientation(e_.name.lower(), ro_, ta_)
                if e_ is Etat.PLACEMENT:
                    juge.noter_lacet("placement", lacet_carton())
                if any(manip.contacts_estimes.values()):
                    juge.noter_lacet("contact", lacet_carton())
                if e_ is Etat.SERRAGE:
                    juge.noter_lacet("serrage", lacet_carton())
                if e_ in (Etat.TENU, Etat.ECHEC, Etat.LACHER, Etat.LIBRE):
                    juge.noter_lacet(e_.name.lower(), lacet_carton())
                    for ligne_ in juge.fin(manip.contacts_estimes):
                        journaliser(f"[{sim_t[0]:7.1f}s] {ligne_}")
                    if e_ is Etat.TENU:
                        suivi_port.update(debut=sim_t[0], tangage=0.0, roulis=0.0, actif=True)
            # Pendant le port (TENU) : le carton tourne-t-il autour de la
            # ligne des mains ? Dit à la fin du port, ou à sa chute.
            if suivi_port.get("actif"):
                c_or = carton_aux_mains(0.35)
                if c_or is not None:
                    (ro_, ta_, _), _ = penche_carton(c_or)
                    if abs(ta_) > abs(suivi_port["tangage"]):
                        suivi_port["tangage"] = ta_
                    if abs(ro_) > abs(suivi_port["roulis"]):
                        suivi_port["roulis"] = ro_
                if c_or is None or manip.etat is not Etat.TENU:
                    suivi_port["actif"] = False
                    journaliser(f"[{sim_t[0]:7.1f}s] juge (vérité simulation), port : "
                                f"{'carton plus entre les mains' if c_or is None else 'fin du port'}"
                                f" après {sim_t[0] - suivi_port['debut']:.1f} s, tangage réel au "
                                f"plus {suivi_port['tangage']:+.1f}°, roulis {suivi_port['roulis']:+.1f}° "
                                f"; OS : {manip.etat.name}, {manip.raison or 'aucune alerte'}")
        # Invariant : le robot ne se rapproche jamais d'une personne proche.
        pa = pose2d()
        for f in figurants:
            d = math.hypot(f.p[0] - pa.x, f.p[1] - pa.y) - 0.28   # surface de la silhouette
            d_min_humain = min(d_min_humain, d)
            d_av = math.hypot(f.p[0] - pr.x, f.p[1] - pr.y) - 0.28
            i_f = figurants.index(f)
            if d >= 0.75:
                rapproche.pop(i_f, None)
                continue
            if d < d_av - 1e-3:
                pas_vers_humain += 1
                cumul = rapproche.get(i_f, 0.0) + (d_av - d)
                rapproche[i_f] = cumul
                rapproche_max = max(rapproche_max, cumul)
                if cumul > 0.01:
                    viol_humain += 1
                if lignes_rappr < 12:
                    lignes_rappr += 1
                    t_ = getattr(loco, "_twist", None)
                    tw_ = None if t_ is None else \
                        f"vx {t_.vx:+.2f} vy {t_.vy:+.2f} wz {t_.wz:+.2f}"
                    print(f"  [rapprochement {sim_t[0]:6.1f} s] PERSONNE n°{i_f} à {d:.2f} m, "
                          f"robot rapproché de {100 * (d_av - d):.1f} cm (cumul "
                          f"{100 * cumul:.1f} cm), tâche {tri.etat}, "
                          f"sécurité x{getattr(loco.dernier_verdict, 'facteur', float('nan')):.2f}"
                          f"{'' if tw_ is None else f', consigne {tw_}'}", flush=True)
        if filmer and EVAL:
            # Évaluation : le vrai état (mode, carton, phase, bras), pas
            # celui de la logique de tri, qui ne tourne pas.
            v = loco.dernier_verdict
            i_, m_ = collecteur.essais[min(collecteur.k, len(collecteur.essais) - 1)]
            inc_ = manip.inclinaison
            rec.image([
                f"Temps : {int(t // 60):02d}:{int(t % 60):02d}",
                f"Évaluation : {m_} — carton {i_ + 1}/{len(collecteur.placements)}",
                f"Phase : {collecteur.etat}"
                f"{' / ' + collecteur.sous_etat if collecteur.etat == 'ESSAI' else ''}",
                f"Bras : {manip.etat.name}"
                f"{'' if inc_ is None else f' — carton penché de {inc_:.0f}°'}",
                "Réussis : " + ", ".join(
                    f"{md} {sum(r['succes'] for r in collecteur.resultats if r['mode'] == md)}"
                    f"/{sum(1 for r in collecteur.resultats if r['mode'] == md)}"
                    for md in dict.fromkeys(md_ for _, md_ in collecteur.essais)),
                f"Sécurité : {v.raison[:38] if v else '—'}",
                f"Garde-fou : {loco.stats['refused']} refus",
            ], t, incrustation=[derniere_vue, derniere_diag])
        elif filmer:
            b = tri.bilan
            v = loco.dernier_verdict
            rec.image([
                f"Temps : {int(t // 60):02d}:{int(t % 60):02d}",
                f"Colis triés : {b.colis_tries}  "
                + " ".join(f"{c} {n}" for c, n in sorted(b.par_couleur.items())),
                f"Taux de réussite : {100 * b.taux_reussite():.0f} %",
                f"Arrêts de sécurité : {gardien.stats['arrets']} "
                f"({b.temps_arret_securite_s:.0f} s)",
                f"Sécurité : {v.raison[:38] if v else '—'}",
                f"Tâche : {tri.etat}",
                "Règles : " + ", ".join(f"{c}→{p}" for c, p in sorted(tri.cfg.regles.items())),
                f"Garde-fou : {loco.stats['refused']} refus",
            ], t, incrustation=[derniere_vue, derniere_diag])
        if suivi is not None and k % 25 == 0:
            b_ = tri.bilan
            suivi.resume(f"{int(t // 60):02d}:{int(t % 60):02d} simulé · "
                         f"{b_.colis_tries} triés · tâche {tri.etat} · "
                         f"{time.monotonic() - t_mur:.0f} s réelles")
        if k % 2500 == 0:
            if EVAL:
                print(f"  … t={t:6.0f} s simulées, {time.monotonic() - t_mur:6.0f} s réelles, "
                      f"essai {collecteur.k + 1}/{len(collecteur.essais)} ({collecteur.mode}), "
                      f"état {collecteur.etat}", flush=True)
            elif COLLECTE:
                print(f"  … t={t:6.0f} s simulées, {time.monotonic() - t_mur:6.0f} s réelles, "
                      f"collecte {collecteur.stats}, état {collecteur.etat}", flush=True)
            else:
                print(f"  … t={t:6.0f} s simulées, {time.monotonic() - t_mur:6.0f} s réelles, "
                      f"{tri.bilan.colis_tries} triés, état {tri.etat}")

    fichier_prise.close()
    if video_ok:
        rec.terminer()
        vue.terminer()
        vue_diag.terminer()
    if suivi is not None:
        suivi.resume("test terminé — bilan dans le terminal")

    # ---- bilan ----------------------------------------------------------------
    if EVAL:
        from axis_os.vla.evaluation import ecrire, texte_bilan
        sortie = VIDEOS / "eval_vla.json"
        b_ = ecrire(collecteur.resultats, str(sortie), vla_total=collecteur.vla_total())
        print(f"\n{'=' * 66}\n  ÉVALUATION VLA CONTRE RÉFLEXES (mêmes cartons)\n{'=' * 66}")
        print(texte_bilan(b_))
        print(f"  cartons : {args.episodes} (graine {args.graine_eval}), essais faits : "
              f"{len(collecteur.resultats)}\n  garde-fou : {loco.stats['refused']} refus au total"
              f"\n  gardien : {gardien.stats}"
              f"{'' if vla is None else chr(10) + '  VLA (total) : ' + str(collecteur.vla_total())}"
              f"\n  manipulation : {manip.stats}"
              f"\n  détail : {sortie}\n  temps réel : {time.monotonic() - t_mur:.0f} s")
        if chute:
            print(f"  CHUTE à t = {chute[0]:.1f} s (pendant l'essai {collecteur.mode})")
        simulation_app.close()
        sys.exit(0)
    if CAMPAGNE:
        import json
        from axis_os.testing.cartons import rapport
        if enreg.actif:
            enreg.fin(False, sim_t[0], raison="campagne interrompue")
        campagne_res.extend(en_cours.values())
        sortie = VIDEOS / "t1_campagne_cartons.json"
        sortie.write_text(json.dumps(campagne_res, ensure_ascii=False, indent=1))
        print(f"\n{'=' * 66}\n  CAMPAGNE DE CARTONS VARIÉS (graine {args.graine_cartons})\n{'=' * 66}")
        print(rapport(campagne_res, args.graine_cartons))
        print(f"  tombés au sol : {sum(r_['tombe'] for r_ in campagne_res)}"
              f"\n  garde-fou : {loco.stats['refused']} refus\n  gardien : {gardien.stats}"
              f"\n  manipulation : {manip.stats}\n  détail : {sortie}"
              f"\n  temps réel : {time.monotonic() - t_mur:.0f} s")
        if chute:
            print(f"  CHUTE à t = {chute[0]:.1f} s")
        simulation_app.close()
        sys.exit(0)
    if COLLECTE:
        if enreg.actif:
            enreg.fin(False, sim_t[0], raison="collecte interrompue")
        print(f"\n{'=' * 66}\n  COLLECTE VLA\n{'=' * 66}")
        print(f"  épisodes : {collecteur.stats}\n  images : {enreg.stats['images']}"
              f"\n  dossier : {args.collecte_vla}\n  garde-fou : {loco.stats['refused']} refus"
              f"\n  gardien : {gardien.stats}\n  temps réel : {time.monotonic() - t_mur:.0f} s")
        if chute:
            print(f"  CHUTE à t = {chute[0]:.1f} s")
        simulation_app.close()
        sys.exit(0)
    b = tri.bilan
    print(f"\n{'=' * 66}\n  RÉSULTATS T1\n{'=' * 66}")
    print("  " + sup.rapport())
    print(f"  gardien : {gardien.stats}\n  navigation : {nav.stats}\n  façade : {facade.stats}"
          f"\n  manipulation : {manip.stats}\n  lidar : {lidar.stats}"
          f"\n  juge (vérité simulation) : {juge.compteurs if juge else 'indisponible'}"
          f"\n  couleur : {percep_couleur.stats}\n  cartons remis en place par l'opérateur : {stats.get('remises_en_place', 0)}"
          f"\n  écrêtages dans les butées (avant le garde-fou) : {adapt.stats}"
          f"\n  personne la plus proche : {d_min_humain:.2f} m"
          f"\n  temps réel : {time.monotonic() - t_mur:.0f} s")
    if chute:
        print(f"  CHUTE à t = {chute[0]:.1f} s, état {chute[1]}")
    check("Le robot ne tombe pas", chute is None)
    check(f"Colis triés : {b.colis_tries} (au moins un par 3 min)",
          b.colis_tries >= max(1, int(DUREE / 180)))
    bons = [c for c, lieu in stats["sur_plateau"]
            if lieu in ("A", "B", "C")]
    check(f"Cartons arrivés sur un plateau de dépose : {len(bons)}", len(bons) >= b.colis_tries)
    check(f"Aucun carton tombé au sol ({stats['chutes_carton']})", stats["chutes_carton"] == 0)
    check(f"Le robot ne s'est jamais rapproché de plus de 1 cm d'une personne à moins "
          f"de 0.75 m ({viol_humain} pas en défaut ; {pas_vers_humain} pas d'oscillation, "
          f"rapprochement cumulé max {100 * rapproche_max:.1f} cm)", viol_humain == 0)
    check("Aucune consigne refusée par le garde-fou", loco.stats["refused"] == 0)
    if not (tri.etat == "FIN" and manip.etat is Etat.LIBRE):
        # Pourquoi la fin n'est pas propre. La mission ne s'achève que depuis
        # CHERCHER, ATTENDRE ou PAUSE, une fois sa durée passée ; pendant un
        # arrêt de sécurité, elle est gelée (TriColis.pas). La boucle, elle,
        # s'arrête au plus tard DUREE + 300 s.
        v_fin = loco.dernier_verdict
        print(f"  fin non propre : tâche {tri.etat} (terminée : {tri.termine}), bras "
              f"{manip.etat.name}, boucle arrêtée à {sim_t[0]:.0f} s (limite "
              f"{DUREE + 300:.0f} s)"
              + (f", robot ARRÊTÉ par la sécurité : {v_fin.raison}"
                 if v_fin is not None and v_fin.facteur <= 0.0 else ""), flush=True)
    check("Fin propre, bras vides", tri.etat == "FIN" and manip.etat is Etat.LIBRE)
    print(f"\n{'=' * 66}")
    print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
    print("=" * 66)
    simulation_app.close()
    sys.exit(0 if FAIL == 0 else 1)


if __name__ == "__main__":
    main()

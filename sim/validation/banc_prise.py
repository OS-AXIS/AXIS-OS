"""
Banc Isaac Sim T1, côté prise : gains de prise des poignets et le juge des
contacts. Rien ici n'est lu par l'OS (axis_os/) ; un test le vérifie.

Gains de prise : pendant FERMETURE et jusqu'au dépôt, le ManipulationService
demande des poignets (et un coude) plus raides (MesuresBras.raideur). La
commande bas niveau du vrai G1 le permet (kp et kd dans chaque LowCmd) ; le
banc le fait par les gains PD d'Isaac.

Juge : contacts PhysX de chaque main avec les cartons, VÉRITÉ DE LA
SIMULATION, pour noter le contact estimé par l'OS (manip.contacts_estimes) :
à chaque prise, par main, l'instant et le signal de l'estimation, l'instant
et la force du contact réel, et le lacet réel du carton à chaque phase
(placement, contact, serrage, fin : tourne-t-il ?) ; le bilan compte vrais
contacts, contacts manqués et faux contacts.

Constat GPU (Isaac Sim 6.1, PR 16) : « juge des contacts : indisponible »,
sans la raison. Causes possibles, toutes traitées ici et dites au journal :
l'extension des capteurs n'est pas chargée en mode sans écran (import
impossible), les capteurs étaient créés après world.reset() (le rapport de
contact PhysX doit être posé avant le départ de la physique), la main
(rubber_hand) fusionnée dans le poignet par l'import de l'URDF.
"""
from __future__ import annotations

import math
import os
from typing import Callable, Dict, List, Optional, Tuple

# Plus grand gain kp du pilote du vrai G1 (_DEFAULT_KP de g1_dds_actuator :
# les genoux) : les gains de prise ne le dépassent pas. Le couple reste borné
# par la limite d'effort de chaque moteur (5 N·m pour le tangage et le lacet
# des poignets).
KP_MAX_PILOTE = 100.0
# Articulations raidies pendant la prise, par côté : les poignets, qui
# cédaient sur GPU (2026-10-29), le coude, et le lacet d'épaule (la plus
# souple du bras à la main, aux gains du banc : 40 N·m/rad pour un bras de
# levier de ~0,22 m ; le serrage passe par lui autant que par le roulis).
RAIDIS = ("wrist_roll_joint", "wrist_pitch_joint", "wrist_yaw_joint", "elbow_joint",
          "shoulder_yaw_joint")


# Frottement des mains caoutchouc dans les bancs : jamais plus favorable que
# la règle de l'OS (ReglagesPrise.frottement_serrage, μ 0,8), en statique comme
# en dynamique, combiné au plus petit (PhysX : « min » l'emporte sur la moyenne
# du carton) ; comme les mains de W7 et W8. Jusqu'au 16 décembre 2026, 1,2 et
# 1,0 en moyenne avec le carton (1,0 / 0,8) : 1,1 et 0,9 (docs/
# validation_port_carton.md §32).
FROTTEMENT_CAOUTCHOUC = 0.8


def mains_caoutchouc(stage, racine: str = "/World/g1") -> int:
    """Lie aux mains du robot le matériau des mains caoutchouc du G1
    (FROTTEMENT_CAOUTCHOUC, statique et dynamique, combiné au plus petit).
    AVANT world.reset() : ignoré après. Rend le nombre de prims liés (bancs T1
    et de posture)."""
    from isaacsim.core.api.materials import PhysicsMaterial
    from pxr import PhysxSchema, UsdShade
    PhysicsMaterial(prim_path="/World/Materiaux/caoutchouc",
                    static_friction=FROTTEMENT_CAOUTCHOUC,
                    dynamic_friction=FROTTEMENT_CAOUTCHOUC)
    prim_mat = stage.GetPrimAtPath("/World/Materiaux/caoutchouc")
    PhysxSchema.PhysxMaterialAPI.Apply(prim_mat).CreateFrictionCombineModeAttr().Set("min")
    mat = UsdShade.Material(prim_mat)
    n = 0
    for prim in stage.Traverse():
        nom = prim.GetName()
        if racine in str(prim.GetPath()) and ("rubber_hand" in nom or "wrist_yaw_link" in nom):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                mat, UsdShade.Tokens.weakerThanDescendants, "physics")
            n += 1
    return n


def torsion_caoutchouc(stage, racine: str = "/World/g1",
                       resultat_w8: str = "/isaac-sim/videos/torsion_w8.json") -> str:
    """Le rayon de torsion des mains caoutchouc (banc_torsion.RAYONS_CAOUTCHOUC :
    0,5 mm) sur leurs formes de collision, ramené au facteur de PhysX que W8
    a mesuré s'il a tourné (docs/validation_dex3.md §8). W8 du 9/12 (§9) : sans
    effet mesurable dans Isaac Sim 6.1 — un contact à un seul point ne retient
    rien, rayon ou pas ; un contact étalé retient par ses points d'ancrage.
    Gardé, aucun résultat n'en dépend. AVANT world.reset(). Rend ce qu'il en
    dit au journal."""
    import banc_torsion as T
    facteur, regle, texte_w8 = T.lire_resultat(resultat_w8)
    _, texte = T.regler_torsion(stage, racine, T.rayons_physx(T.RAYONS_CAOUTCHOUC, facteur))
    if regle == "min":
        texte_w8 += (" ; PhysX prend le plus petit des deux rayons : il faudrait le poser aussi "
                     "sur les cartons (non fait ici)")
    return f"mains caoutchouc, {texte} ; {texte_w8}"


def profil_robot_banc(graine: int) -> Tuple[str, str]:
    """Profil du robot simulé des bancs (axis_os/services/profil_robot.py) :
    (chemin, identifiant). Ce qui distingue un robot du banc d'un autre, ce
    sont les erreurs de ses couples estimés, tirées de la graine
    (bruit_couples.BruitCouples) : une graine, un robot, un profil, gardé
    hors du dépôt d'un lancement à l'autre (sa calibration de charge se fait
    une fois, comme sur le vrai robot)."""
    robot_id = f"isaac_g1_graine{graine}"
    return (os.path.join(os.path.expanduser("~"), ".axis_os", "robots", f"{robot_id}.json"),
            robot_id)


def poser_devant(robot, carton, plateau, distance_m: float, plateau_m: float,
                 hauteur_m: float):
    """Le carton sur son plateau (cinématique), devant le robot, là où T1
    prend un carton (bord du plateau contre sa face avant) ; rend ce que la
    perception en dirait : (centre, lacet), repère monde. Carton et plateau
    créés avant le départ de la physique, loin, à l'échelle (profondeur,
    largeur, hauteur) dans le repère du robot."""
    import numpy as np
    pr, qr = robot.get_world_pose()
    lacet_r = 2.0 * math.atan2(float(qr[3]), float(qr[0]))
    avant = np.array([math.cos(lacet_r), math.sin(lacet_r), 0.0])
    q_lacet = np.array([math.cos(lacet_r / 2), 0.0, 0.0, math.sin(lacet_r / 2)])
    sol = np.array([float(pr[0]), float(pr[1]), 0.0])
    centre = sol + distance_m * avant + np.array([0.0, 0.0, plateau_m + hauteur_m / 2])
    plateau.set_world_pose(position=sol + (distance_m + 0.10) * avant
                           + np.array([0.0, 0.0, plateau_m / 2]), orientation=q_lacet)
    carton.set_world_pose(position=centre, orientation=q_lacet)
    carton.set_linear_velocity(np.zeros(3))
    carton.set_angular_velocity(np.zeros(3))
    return tuple(float(v) for v in centre), lacet_r


def preparer_scene(world, stage, avant_reset: Optional[Callable[[], None]] = None,
                   journal: Callable[[str], None] = print) -> None:
    """Préparation commune des bancs (T1 et posture), une fois TOUS les
    corps rigides posés (world.scene.add), dans l'ordre qui tient sur GPU :
    mains caoutchouc et éclairage, puis ce qui doit précéder le départ de la
    physique (`avant_reset` : capteurs de contact du juge), puis
    world.reset(). Trois défauts de banc en trois soirs venaient de cet
    ordre, recopié à la main dans chaque banc (essai GPU du 20 novembre
    2026 : mains posées avant les corps rigides, « Simulation view object is
    invalidated »)."""
    n = mains_caoutchouc(stage)
    journal(f"mains caoutchouc : {n} prim(s) lié(s), frottement {FROTTEMENT_CAOUTCHOUC:g} "
            f"statique et dynamique, combiné au plus petit")
    journal(torsion_caoutchouc(stage))
    for ligne in eclairer(stage):
        journal(ligne)
    if avant_reset is not None:
        avant_reset()
    world.reset()


def tables_t1(world) -> List[str]:
    """Les tables et étagères de la scène T1 (scene_demo), posées comme le banc
    T1 les pose (plateau fin, pied en retrait : les cuisses du robot passent
    dessous), pour un banc qui marche dans la scène T1 sans en être (W6, mains
    Dex3-1). Avant world.reset(). Rend ce qu'il en dit au journal."""
    # shortcut: copie des tables de test_isaac_t1_tri_usine.py ; les réunir quand
    # T1 prendra les mains Dex3-1 (étape 3, docs/validation_dex3.md).
    import numpy as np
    from isaacsim.core.api.objects import FixedCuboid
    from axis_os.apps.tri_colis import scene_demo as sd
    gris, gris_f = np.array([0.45, 0.45, 0.50]), np.array([0.35, 0.35, 0.40])

    def table(nom, r, recul_pied=0.25):
        world.scene.add(FixedCuboid(
            prim_path=f"/World/{nom}_plateau", name=f"{nom}_plateau",
            position=np.array([(r.xmin + r.xmax) / 2, (r.ymin + r.ymax) / 2, sd.PLATEAU - 0.02]),
            size=1.0, scale=np.array([r.xmax - r.xmin, r.ymax - r.ymin, 0.04]), color=gris))
        y0 = r.ymin + recul_pied
        world.scene.add(FixedCuboid(
            prim_path=f"/World/{nom}_pied", name=f"{nom}_pied",
            position=np.array([(r.xmin + r.xmax) / 2, (y0 + r.ymax) / 2, (sd.PLATEAU - 0.04) / 2]),
            size=1.0, scale=np.array([(r.xmax - r.xmin) * 0.8, r.ymax - y0, sd.PLATEAU - 0.04]),
            color=gris_f))

    table("prise", sd.TABLE_PRISE)
    for n, r in sd.TABLES_DEPOSE.items():
        table(f"poste_{n}", r)
    for i, e in enumerate(sd.ETAGERES):
        world.scene.add(FixedCuboid(
            prim_path=f"/World/etagere_{i}", name=f"etagere_{i}",
            position=np.array([(e.xmin + e.xmax) / 2, (e.ymin + e.ymax) / 2, 0.9]),
            size=1.0, scale=np.array([e.xmax - e.xmin, e.ymax - e.ymin, 1.8]),
            color=np.array([0.30, 0.32, 0.38])))
    return [f"scène T1 : {1 + len(sd.TABLES_DEPOSE)} tables, {len(sd.ETAGERES)} étagères"]


def mains_du_banc(manip, chemin: str, robot_id: str, mains: str, articulations,
                  essai_doigts=None, journal: Callable[[str], None] = print) -> str:
    """Les mains du robot du banc : déclarées à son profil, celles que le banc
    a posées (`mains` : paumes_caoutchouc ou dex3 ; un même robot du banc,
    une graine, change de mains d'un banc à l'autre, et le journal le dit),
    puis vérifiées par l'OS au démarrage, contre les `articulations` du robot
    et la réponse des doigts (ManipulationService.appliquer_mains). Rend ce
    que l'OS en dit."""
    from datetime import datetime, timezone
    from axis_os.services.profil_robot import (
        ProfilRobotErreur, enregistrer, lire_profil, mains_declarees,
    )
    try:
        avant = mains_declarees(lire_profil(chemin, robot_id))
        if avant != mains:
            enregistrer(chemin, robot_id, "mains", {
                "type": mains, "date": datetime.now(timezone.utc).isoformat(timespec="seconds")})
            journal(f"profil du robot du banc : mains déclarées « {mains} » (celles du banc"
                    + (f", à la place de « {avant} »)" if avant else ")"))
        declare = mains
    except ProfilRobotErreur as e:
        journal(f"profil du robot illisible ({e}) : mains non déclarées")
        declare = None
    return manip.appliquer_mains(declare, articulations, essai_doigts)


def demarrer_services(services, journal: Callable[[str], None] = print) -> None:
    """Démarre les services de l'OS du banc (locomotion, manipulation,
    perception…), dans l'ordre donné, et le dit au journal : un banc qui
    oubliait d'en démarrer un ne le disait nulle part (essai GPU du
    20 novembre 2026)."""
    for nom, service in services:
        service.start()
        journal(f"service démarré : {nom}")


def objets_inconnus(objets, obstacles) -> List[str]:
    """Les objets posés devant le robot (nom, (x, y) repère monde) que la
    carte du site n'explique pas (sur aucun de ses `obstacles`, rectangles
    de la carte) : vide si tous reposent sur une table connue. Le gardien
    de proximité arrêterait le robot devant un objet inconnu (essai GPU du
    20 novembre 2026, 20 h 27 : plateau de la calibration de charge)."""
    return [nom for nom, (x, y) in objets
            if not any(o.xmin <= x <= o.xmax and o.ymin <= y <= o.ymax for o in obstacles)]


def chevauchements(position, objets, taille) -> List[str]:
    """Les objets déjà posés (nom, (x, y) repère monde) dont l'empreinte
    chevaucherait celle d'un objet posé en `position` (même `taille` :
    largeur, profondeur, alignées sur les axes). Deux corps posés l'un dans
    l'autre, la physique en éjecte un (essai GPU du 25 novembre 2026,
    16 h 43 : la masse de référence posée sur l'emplacement d'un carton,
    éjectée au sol dans la zone de marche, vue par le gardien comme un
    obstacle inconnu ; robot arrêté 90 s)."""
    x, y = position
    largeur, profondeur = taille
    return [nom for nom, (xo, yo) in objets
            if abs(xo - x) < largeur and abs(yo - y) < profondeur]


def plateau_site(pose_robot, distance_m: float, plateau_m: float, profondeur_m: float = 0.40,
                 largeur_m: float = 0.60, chargement_m: float = 0.25):
    """Le plateau que poser_devant pose devant le robot, déclaré comme les
    tables du site : son rectangle (repère monde, aligné sur les axes, qui
    le contient) et sa hauteur de chargement. `pose_robot` : (x, y, lacet)."""
    from axis_os.services.navigation.service import Rectangle
    x, y, lacet = pose_robot
    cx, cy = x + (distance_m + 0.10) * math.cos(lacet), y + (distance_m + 0.10) * math.sin(lacet)
    c, s_ = abs(math.cos(lacet)), abs(math.sin(lacet))
    dx = (profondeur_m * c + largeur_m * s_) / 2.0
    dy = (profondeur_m * s_ + largeur_m * c) / 2.0
    return Rectangle(cx - dx, cy - dy, cx + dx, cy + dy, zmax=plateau_m + chargement_m)


def eclairer(stage) -> List[str]:
    """L'éclairage des bancs (scène T1, puis banc de posture) : une lumière
    ambiante (dôme) et quatre lumières en diagonale, une par coin, plongée de
    50°, comme les rampes d'un entrepôt. Rend le sens réel de chaque lumière,
    pour le journal.

    Historique GPU (scène T1) : la seule lumière venait de derrière la table,
    la face des cartons tournée vers le robot était noire sur la caméra de
    tête (RGB 0,0,0), avec une lumière de face à 60° puis presque verticale
    (15°), puis deux en diagonale du côté du robot (±40°) — les faces
    latérales s'allumaient, les faces avant restaient noires ; le dôme seul
    ne suffit pas. Avec une lumière par coin, toute face verticale en reçoit
    au moins deux, quel que soit le sens de rotation retenu par USD ; l'ombre
    du robot n'en masque qu'une à la fois. Banc de posture (essai du
    19 novembre 2026, 21 h 51) : avec le seul dôme du pont, la caméra
    spectateur ne rendait rien après 120 images (T1 : dès la 2e)."""
    from pxr import Gf, UsdGeom, UsdLux
    dome = UsdLux.DomeLight.Define(stage, "/World/eclairage_ambiant")
    dome.CreateIntensityAttr(400.0)   # 900 délavait les couleurs
    sens = []
    for nom_l, lacet in (("eclairage_1", 45.0), ("eclairage_2", -45.0),
                         ("eclairage_3", 135.0), ("eclairage_4", -135.0)):
        lum = UsdLux.DistantLight.Define(stage, f"/World/{nom_l}")
        lum.CreateIntensityAttr(700.0)
        lum.CreateAngleAttr(1.0)
        xf_l = UsdGeom.Xformable(lum)
        xf_l.AddRotateZOp().Set(lacet)
        xf_l.AddRotateXOp().Set(50.0)
        d_l = xf_l.ComputeLocalToWorldTransform(0.0).TransformDir(Gf.Vec3d(0.0, 0.0, -1.0))
        sens.append(f"éclairage : {nom_l} vers ({d_l[0]:+.2f}, {d_l[1]:+.2f}, {d_l[2]:+.2f})")
    return sens


def gains_prise(normaux: Dict[str, Tuple[float, float]], facteur: float = 2.0
                ) -> Dict[str, Tuple[float, float]]:
    """Gains (kp, kd) de prise : kp × `facteur`, borné à KP_MAX_PILOTE, kd
    × √(kp de prise / kp) (même amortissement relatif). Les autres articulations
    gardent leurs gains."""
    sortie = dict(normaux)
    for j, (kp, kd) in normaux.items():
        if j.endswith(RAIDIS) and j.startswith(("left_", "right_")):
            kp2 = min(kp * facteur, max(kp, KP_MAX_PILOTE))
            sortie[j] = (kp2, kd * math.sqrt(kp2 / kp) if kp > 0 else kd)
    return sortie


class JugeContacts:
    """Contacts réels des mains (capteurs du banc) contre contacts estimés
    par l'OS, prise par prise.

    lire(cote) -> force (N) du contact entre la main et un carton, 0 sans
    contact, None si le capteur ne répond pas.
    Une prise va de l'entrée en PLACEMENT à sa fin (tenue, échec, lâchée) ;
    les contacts réels sont relevés pendant la FERMETURE, là où l'OS les
    estime. Par main :
      vrai contact   : estimé, et réel au plus tard `tolerance_s` après ;
      faux contact   : estimé sans contact réel à ce moment-là ;
      contact manqué : réel, jamais estimé pendant la fermeture.
    Les contacts estimés sont gardés dès qu'ils paraissent (pas(estimes=…)) :
    l'app réinitialise la prise dans le pas même de son échec, et ses
    estimations avec. Constaté sur GPU (essai T1 du 5 novembre 2026) : 10
    « contacts manqués » sur 10 mains, toutes estimées en fait (recalage au
    toucher et serrage à chaque essai), effacées avant que le juge les lise.
    """

    def __init__(self, lire: Callable[[str], Optional[float]], seuil_n: float = 2.0,
                 tolerance_s: float = 0.1):
        self._lire = lire
        self.seuil_n = seuil_n
        self.tolerance_s = tolerance_s
        self.compteurs = {"contacts_vrais": 0, "contacts_manques": 0, "faux_contacts": 0}
        self.disponible = True
        self.reel: Dict[str, Optional[Dict[str, float]]] = {"left": None, "right": None}
        self.estimes: Dict[str, Optional[Dict]] = {"left": None, "right": None}
        self.lacets: Dict[str, float] = {}
        # Orientation réelle du carton dans le repère du bassin, par phase :
        # (roulis, tangage) les plus grands en valeur absolue (degrés). Le
        # tangage, c'est la rotation autour de la ligne des mains (essai GPU
        # du 5 novembre 2026, 16 h 06 : levé, le carton y a pivoté, puis est
        # tombé ; le lacet seul ne le montrait pas).
        self.orientations: Dict[str, Tuple[float, float]] = {}
        self.en_cours = False
        self.objet = ""             # ce qui est pris, s'il n'est pas un carton du test

    def debut(self, objet: str = "") -> None:
        """Une prise commence ; `objet` la nomme au journal si ce n'est pas un
        carton du test (la masse de référence de la calibration de charge :
        essai GPU du 3 décembre 2026, jugée FAUX CONTACT faute de capteur)."""
        self.objet = objet
        self.reel = {"left": None, "right": None}
        self.estimes = {"left": None, "right": None}
        self.lacets = {}
        self.orientations = {}
        self.en_cours = True

    def noter_lacet(self, phase: str, lacet_deg: Optional[float]) -> None:
        """Lacet réel du carton (degrés) à l'entrée d'une phase, une fois."""
        if self.en_cours and lacet_deg is not None and phase not in self.lacets:
            self.lacets[phase] = float(lacet_deg)

    def noter_orientation(self, phase: str, roulis_deg: Optional[float],
                          tangage_deg: Optional[float]) -> None:
        """Orientation réelle du carton pendant une phase : garde les plus
        grands roulis et tangage (valeur absolue, signe conservé)."""
        if not self.en_cours or roulis_deg is None or tangage_deg is None:
            return
        r0, t0 = self.orientations.get(phase, (0.0, 0.0))
        self.orientations[phase] = (roulis_deg if abs(roulis_deg) > abs(r0) else r0,
                                    tangage_deg if abs(tangage_deg) > abs(t0) else t0)

    def pas(self, t: float, fermeture: bool = True,
            estimes: Optional[Dict[str, Optional[Dict]]] = None) -> None:
        """Un pas : `estimes`, les contacts estimés par l'OS à cet instant
        (gardés dès qu'ils paraissent) ; contacts réels relevés pendant la
        fermeture."""
        if not self.en_cours:
            return
        for cote, e in (estimes or {}).items():
            if e is not None and self.estimes.get(cote) is None:
                self.estimes[cote] = dict(e)
        if not fermeture:
            return
        for cote in ("left", "right"):
            f = self._lire(cote)
            if f is None:
                self.disponible = False
                continue
            if self.reel[cote] is None and f >= self.seuil_n:
                self.reel[cote] = {"t": t, "force": float(f)}

    def fin(self, estimes: Dict[str, Optional[Dict]]) -> List[str]:
        """Clôt la prise ; une ligne de journal par main, puis les lacets."""
        self.en_cours = False
        lignes = []
        for cote, nom in (("left", "G"), ("right", "D")):
            e, r = self.estimes.get(cote) or estimes.get(cote), self.reel.get(cote)
            if e is not None and r is not None and r["t"] <= e["t"] + self.tolerance_s:
                verdict = "vrai contact"
                self.compteurs["contacts_vrais"] += 1
            elif e is not None:
                verdict = "FAUX CONTACT"
                self.compteurs["faux_contacts"] += 1
            elif r is not None:
                verdict = "CONTACT MANQUÉ"
                self.compteurs["contacts_manques"] += 1
            else:
                verdict = "aucun contact"
            lignes.append(
                f"juge (vérité simulation), {self.objet + ', ' if self.objet else ''}"
                f"main {nom} : contact estimé par l'OS "
                + (f"à {e['t']:.2f} s ({e['signal']})" if e else "non")
                + ", contact réel "
                + (f"à {r['t']:.2f} s ({r['force']:.1f} N)" if r else
                   "non" if self.disponible else "inconnu (capteur indisponible)")
                + f" — {verdict}")
        if self.lacets:
            lignes.append("juge (vérité simulation), lacet réel du carton : " + ", ".join(
                f"{p} {v:+.1f}°" for p, v in self.lacets.items()))
        if self.orientations:
            lignes.append("juge (vérité simulation), carton au plus penché (tangage autour de la "
                          "ligne des mains / roulis, repère du bassin) : " + ", ".join(
                              f"{p} {t:+.1f}° / {r:+.1f}°"
                              for p, (r, t) in self.orientations.items()))
        return lignes


def releve_physx(physx, etat: Dict[str, object]) -> Tuple[object, object, Optional[object]]:
    """Le rapport de contact PhysX du dernier pas : (en-têtes, points, ancres).
    PhysX ne met dans l'impulsion d'un point que sa part normale (normale × λ) ;
    le frottement, il l'applique aux ancres de chaque patch, que seul le rapport
    complet donne (get_full_contact_report). Complet s'il existe et marche ;
    sinon le simple, ancres None, et le repli dit une fois (`etat`, gardé par
    l'appelant, s'en souvient)."""
    if etat.get("complet", True):
        complet = getattr(physx, "get_full_contact_report", None)
        if complet is None:
            etat["complet"] = False
            print("  rapport de contact PhysX sans ancres (get_full_contact_report absent) : "
                  "frottement aux mains non mesuré", flush=True)
        else:
            try:
                r = complet()
                return r[0], r[1], r[2]
            except Exception as exc:             # noqa: BLE001 — le simple, pour toujours
                etat["complet"] = False
                print(f"  rapport complet de PhysX en échec ({type(exc).__name__}: {exc}) : rapport "
                      f"simple, frottement aux mains non mesuré", flush=True)
    r = physx.get_contact_report()
    return r[0], r[1], None


def ancres_entete(h, ancres, signe: float) -> Optional[List[Tuple[List[float], List[float]]]]:
    """Les ancres du frottement d'un en-tête du rapport complet : [(position,
    impulsion × `signe`)] ; None si le rapport ou l'en-tête ne les donne pas
    (inconnues, pas zéro). `signe` : +1 si la main est le premier acteur (celui
    sur lequel PhysX donne l'impulsion), -1 sinon."""
    debut = getattr(h, "friction_anchors_offset", None)
    nombre = getattr(h, "num_friction_anchors_data", None)
    if ancres is None or debut is None or nombre is None:
        return None
    return [([float(ancres[i].position[k]) for k in range(3)],
             [signe * float(ancres[i].impulse[k]) for k in range(3)])
            for i in range(debut, debut + nombre)]


def geometrie_contact(releve: Dict[str, object], dt: float) -> Dict[str, object]:
    """Le contact d'une main, d'un relevé PhysX : `pts` (positions des points,
    monde), `actifs` (ceux qui portent une impulsion), `fn` (somme des
    impulsions normales), `formes` (noms des formes de la main qui touchent),
    `patches` (par en-tête, ses ancres [(position, impulsion sur la main)], ou
    None : inconnues). Rend le nombre de points et d'actifs, l'étendue (m, la
    plus grande distance entre deux points ; idem des actifs), la force normale
    et le frottement (N : la somme des impulsions des ancres, la seule place
    où PhysX met le frottement), les ancres (nombre, et le plus grand écart
    entre deux ancres d'un même patch : la torsion d'un patch à deux ancres y
    tient μ·N·écart/2, frottement « patch » de PhysX 5), les formes et les
    points eux-mêmes (`pts`). Ancres et frottement None s'ils sont inconnus."""
    import numpy as np

    def etendue(pts):
        return max((math.dist(u, v) for u in pts for v in pts), default=0.0)
    patches = releve.get("patches") or []
    connues = bool(patches) and all(p is not None for p in patches)
    imp = np.zeros(3)
    if connues:
        for p in patches:
            for _, i_ in p:
                imp = imp + np.asarray(i_, dtype=float)
    return {"points": len(releve["pts"]), "actifs": len(releve["actifs"]),
            "etendue_m": etendue(releve["pts"]), "etendue_actifs_m": etendue(releve["actifs"]),
            "fn_n": abs(float(releve["fn"])) / dt,
            "ft_n": float(np.linalg.norm(imp)) / dt if connues else None,
            "ancres": sum(len(p) for p in patches) if connues else None,
            "ecart_ancres_m": max((etendue([q for q, _ in p]) for p in patches), default=0.0)
            if connues else None,
            "formes": ",".join(sorted(releve["formes"])), "pts": list(releve["pts"])}


class CapteursContactIsaac:
    """Force de contact de chaque main avec les cartons, dans Isaac Sim.

    preparer() AVANT world.reset() : trouve les corps des mains sous le
    prim du robot, pose le rapport de contact PhysX (PhysxContactReportAPI,
    seuil 0) et s'abonne aux contacts ; à défaut, le capteur de contact
    d'Isaac (extension activée d'abord). lire(cote) rend la force (N) du
    dernier pas de physique, None si aucun moyen n'a marché ; `raisons` dit
    pourquoi, pour le journal."""

    def __init__(self, dt: float):
        self.dt = dt
        self.corps: Dict[str, str] = {}
        self.methode: Optional[str] = None
        self.raisons: List[str] = []
        self._cartons: List[str] = []
        self._force = {"left": 0.0, "right": 0.0}
        # Point de contact réel de chaque main (repère monde) : barycentre des
        # points du rapport PhysX, pondérés par leur impulsion ; None sans
        # contact. Où la main touche-t-elle le carton (ReglagesPrise.contact_main_m) ?
        self._point: Dict[str, Optional[Tuple[float, float, float]]] = {"left": None,
                                                                        "right": None}
        # Le contact réel de chaque main (essai du 13/12 : W8 ne reproduit pas
        # le contact du T1, il faut le mesurer au port) : geometrie(cote).
        self._geom: Dict[str, Optional[Dict[str, object]]] = {"left": None, "right": None}
        self._etat_releve: Dict[str, object] = {}   # releve_physx : complet tant qu'il marche
        self._capteurs: Dict[str, object] = {}
        self._abonnement = None
        self._physx = None

    def preparer(self, stage, racine: str, cartons: List[str]) -> None:
        from pxr import UsdPhysics
        self._cartons = list(cartons)
        for cote in ("left", "right"):
            vus = []
            for nom in (f"{cote}_rubber_hand", f"{cote}_wrist_yaw_link"):
                for prim in stage.Traverse():
                    if prim.GetName() != nom or not str(prim.GetPath()).startswith(racine):
                        continue
                    vus.append(str(prim.GetPath()))
                    p = prim
                    while p and p.IsValid() and not p.HasAPI(UsdPhysics.RigidBodyAPI):
                        p = p.GetParent()          # main fusionnée : son corps rigide
                    if p and p.IsValid() and str(p.GetPath()).startswith(racine):
                        self.corps[cote] = str(p.GetPath())
                        break
                if cote in self.corps:
                    break
            if cote not in self.corps:
                self.raisons.append(f"corps rigide de la main {cote} introuvable sous {racine} "
                                    f"(prims vus : {vus or 'aucun'})")
        if len(self.corps) < 2:
            return
        try:
            from omni.physx import get_physx_simulation_interface
            from pxr import PhysxSchema
            for chemin in self.corps.values():
                api = PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(chemin))
                api.CreateThresholdAttr().Set(0.0)
            self._physx = get_physx_simulation_interface()
            if not hasattr(self._physx, "get_contact_report"):
                # Sans relevé à la demande : abonnement (un pas sans contact
                # peut alors ne rien envoyer ; la force reste celle d'avant).
                self._abonnement = self._physx.subscribe_contact_report_events(
                    self._sur_contacts)
            self.methode = "rapport de contact PhysX"
            return
        except Exception as exc:                 # noqa: BLE001 — on essaie l'autre moyen
            self.raisons.append(f"rapport de contact PhysX : {type(exc).__name__}: {exc}")
        try:
            try:
                from isaacsim.core.utils.extensions import enable_extension
                enable_extension("isaacsim.sensors.physics")
            except Exception as exc:             # noqa: BLE001
                self.raisons.append(f"extension isaacsim.sensors.physics : {exc}")
            from isaacsim.sensors.physics import ContactSensor
            for cote, chemin in self.corps.items():
                self._capteurs[cote] = ContactSensor(
                    prim_path=f"{chemin}/juge_contact", name=f"juge_{cote}",
                    min_threshold=0.0, max_threshold=1e7, radius=-1)
            self.methode = "capteur de contact Isaac"
        except Exception as exc:                 # noqa: BLE001
            self.raisons.append(f"capteur de contact Isaac : {type(exc).__name__}: {exc}")

    def initialiser(self) -> None:
        """APRÈS world.reset()."""
        for cote, c in list(self._capteurs.items()):
            try:
                c.initialize()
                c.add_raw_contact_data_to_frame()
            except Exception as exc:             # noqa: BLE001
                self.raisons.append(f"capteur {cote} : {type(exc).__name__}: {exc}")
                self.methode = None

    def _sur_contacts(self, entetes, donnees, ancres=None) -> None:
        from pxr import PhysicsSchemaTools
        force = {"left": 0.0, "right": 0.0}
        somme = {"left": [0.0, 0.0, 0.0, 0.0], "right": [0.0, 0.0, 0.0, 0.0]}
        releve = {c: {"pts": [], "actifs": [], "fn": 0.0, "formes": set(), "patches": []}
                  for c in ("left", "right")}
        for h in entetes:
            a = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            for cote, corps in self.corps.items():
                if (a.startswith(corps) and any(b.startswith(c) for c in self._cartons)) or \
                        (b.startswith(corps) and any(a.startswith(c) for c in self._cartons)):
                    r_ = releve[cote]
                    try:
                        forme = h.collider0 if a.startswith(corps) else h.collider1
                        r_["formes"].add(str(PhysicsSchemaTools.intToSdfPath(forme)).rsplit("/", 1)[-1])
                    except Exception:            # noqa: BLE001 — en-tête sans formes
                        pass
                    for i in range(h.contact_data_offset,
                                   h.contact_data_offset + h.num_contact_data):
                        imp = donnees[i].impulse
                        f_ = math.sqrt(imp[0] ** 2 + imp[1] ** 2 + imp[2] ** 2) / self.dt
                        force[cote] += f_
                        pos = getattr(donnees[i], "position", None)
                        if pos is not None and f_ > 0.0:
                            for k in range(3):
                                somme[cote][k] += f_ * float(pos[k])
                            somme[cote][3] += f_
                        if pos is not None:
                            p_ = [float(pos[k]) for k in range(3)]
                            r_["pts"].append(p_)
                            if f_ > 0.0:
                                r_["actifs"].append(p_)
                        nrm = getattr(donnees[i], "normal", None)
                        if nrm is not None:
                            r_["fn"] += abs(sum(float(imp[k]) * float(nrm[k]) for k in range(3)))
                    # Le frottement est aux ancres (releve_physx) ; à part : une
                    # ancre illisible ne coupe pas le juge, seulement elle.
                    try:
                        r_["patches"].append(ancres_entete(h, ancres,
                                                           1.0 if a.startswith(corps) else -1.0))
                    except Exception as exc:     # noqa: BLE001
                        r_["patches"].append(None)
                        if not any(x.startswith("ancres illisibles") for x in self.raisons):
                            self.raisons.append(f"ancres illisibles : {type(exc).__name__}: {exc}")
                            print(f"  ancres du frottement illisibles ({exc}) : frottement aux "
                                  f"mains non mesuré", flush=True)
        self._force = force
        self._point = {c: (tuple(v / s_[3] for v in s_[:3]) if s_[3] > 0.0 else None)
                       for c, s_ in somme.items()}
        self._geom = {c: geometrie_contact(r_, self.dt) if r_["pts"] else None
                      for c, r_ in releve.items()}

    def geometrie(self, cote: str) -> Optional[Dict[str, object]]:
        """Le contact réel de la main `cote` au dernier relevé (geometrie_contact),
        None sans contact ou sans rapport PhysX."""
        return self._geom.get(cote) if self.methode and self.methode.startswith("rapport") \
            else None

    def _releve(self):
        """Le rapport du dernier pas (releve_physx : complet s'il marche)."""
        return releve_physx(self._physx, self._etat_releve)

    def point(self, cote: str) -> Optional[Tuple[float, float, float]]:
        """Point de contact réel de la main `cote` au dernier relevé (repère
        monde), None sans contact ou sans rapport PhysX."""
        return self._point.get(cote) if self.methode and self.methode.startswith("rapport") \
            else None

    def lire(self, cote: str) -> Optional[float]:
        """Force du dernier pas de physique ; la main gauche (lue la première
        par JugeContacts.pas) relève le rapport, la droite le réutilise."""
        if self.methode is None:
            return None
        if self.methode.startswith("rapport"):
            if cote == "left" and self._abonnement is None:
                try:
                    self._sur_contacts(*self._releve())
                except Exception as exc:         # noqa: BLE001
                    self.raisons.append(f"relevé du rapport de contact : {exc}")
                    self.methode = None
                    return None
            return self._force.get(cote, 0.0)
        try:
            trame = self._capteurs[cote].get_current_frame()
        except Exception:                        # noqa: BLE001
            return None
        brut = trame.get("contacts")
        if brut is None:
            return float(trame.get("force", 0.0)) if trame.get("in_contact") else 0.0
        f = 0.0
        for k in brut:
            corps = f"{k.get('body0', '')} {k.get('body1', '')}"
            if any(c in corps for c in self._cartons):
                imp = k.get("impulse", (0.0, 0.0, 0.0))
                f += math.sqrt(sum(float(v) ** 2 for v in imp)) / self.dt
        return f

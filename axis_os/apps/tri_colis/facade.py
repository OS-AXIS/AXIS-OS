"""
Façade Robot de l'app de tri, branchée sur les services d'AXIS-OS.

La logique de tri (logique.py) ne parle qu'à cette façade, qui implémente
son interface `Robot` ; la façade, elle, traduit chaque demande en appels
aux services de l'OS :

    chercher   -> PerceptionService.find(..., FRAME_WORLD)
    aller      -> NavigationService.aller_vers(poste)
    accoster   -> NavigationService jusqu'à une pré-pose, puis accostage fin
                  par consignes de vitesse au LocomotionService
    prendre    -> ManipulationService.prendre / poser / reinitialiser
    sécurité   -> LocomotionService.dernier_verdict (GardienProximite)

FRAME_WORLD est le repère « monde », fixe, celui de la carte. Une pré-pose
est une position d'attente dégagée, face à la table, d'où part l'accostage
fin.

Rien ici ne contourne la sécurité : toute consigne de vitesse passe par le
LocomotionService, donc par le gardien de proximité (il ralentit ou arrête
le robot d'après le lidar, un télémètre laser qui balaie les alentours),
puis par le garde-fou des articulations. La façade n'écrit jamais
directement une articulation.

Pourquoi un accostage fin : le planificateur de trajectoire gonfle chaque
obstacle du rayon du robot plus une marge ; il ne peut donc pas amener le
robot à 29 cm d'un carton posé au bord d'une table. Comme un chariot qui
vient s'amarrer à un poste, la navigation amène le robot à une pré-pose
dégagée, face à la table, puis un contrôleur d'accostage parcourt les
derniers centimètres vers une cible calculée à partir de la position du
carton, sans jamais la dépasser.

Configuration de site requise : la table de prise doit figurer dans les
obstacles du gardien avec sa hauteur de chargement (Rectangle.zmax =
hauteur du plateau + hauteur d'un carton). Les cartons posés dessus sont
alors « expliqués » par la table, et le gardien ne s'en inquiète pas ; sans
cela, les cartons voisins de celui qu'on vise arrêteraient le robot à
chaque prise. Un humain penché au-dessus de la table, plus haut que zmax,
reste détecté.

Les pièges dits « constatés sur GPU » (sur carte graphique) ou « sur RTX
5090 » (un modèle de carte graphique) ont été observés lors des essais de
la démonstration en simulation physique (Isaac Sim) ; voir
docs/demo_tri_usine.md.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from axis_os.apps.tri_colis.couleur import masque_couleur
from axis_os.apps.tri_colis.logique import Colis
from axis_os.hal.core.frames import FRAME_WORLD
from axis_os.services.manipulation.service import Etat, Objet
from axis_os.services.navigation.service import EtatNavigation, Pose2D
from axis_os.services.perception.boite import FusionCarton, ajuster_boite


def _angle(a: float) -> float:
    """Ramène un angle, en radians, dans l'intervalle [-π, π[."""
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class ConfigFacade:
    """Réglages de la façade. Distances en mètres, vitesses en m/s (rad/s
    pour les rotations), angles en radians, durées en secondes."""

    # Requête envoyée à la perception ; {couleur} y est remplacé par la
    # couleur cherchée. Avec PerceptionCouleur (couleur.py), qui attend le
    # seul nom de la couleur, on passe requete="{couleur}".
    requete: str = "a {couleur} box"
    confiance_min: float = 0.15    # confiance minimale d'une détection
    # Hauteur admise (z, repère monde) pour la position détectée d'un
    # colis : un colis posé sur la table, jamais un objet au sol.
    z_min: float = 0.50
    z_max: float = 1.30
    fusion_m: float = 0.10         # deux détections plus proches = un colis
    # Dimensions des colis ; la largeur est celle prise entre les mains.
    largeur: float = 0.24
    profondeur: float = 0.20
    hauteur: float = 0.20
    # La caméra de profondeur mesure la position de la face avant du carton,
    # celle tournée vers la caméra (l'estimateur retient le quartile des
    # points les plus proches). Pour obtenir le centre, on ajoute une
    # demi-profondeur dans la direction du regard (le cap de prise).
    position_face_avant: bool = True
    # Pré-saisie à la largeur du carton visé (ManipulationService.presaisir(objet)) :
    # bras ouverts juste assez pour lui, `jeu_presaisie_m` de chaque côté,
    # refusée s'il est trop large. Par défaut désormais (avant : l'ouverture
    # fixe, roulis_presaisie). Essai GPU du 3 décembre 2026, 14 h 08 : l'ouverture
    # fixe ne laisse que 1,6 cm de chaque côté du carton T1 (24 cm) aux points
    # de contact ; arrêté à la pose de prise avec le carton à 2,4 cm de son axe
    # (2,0 au 2e essai ; l'accostage tolère 1,5 cm et 2,3° de cap), le robot l'a
    # poussé de la main gauche pendant l'insertion : 9,6 cm et 7,2°. Le juge
    # voyait déjà le carton tourné au placement de 0,9 à 3,6° aux essais
    # précédents. 3,5 cm : le jeu qui partage la place entre le carton et ses
    # voisins de la scène T1 (40 cm d'axe à axe, 16 cm entre eux, une main de
    # ~9 cm d'épaisseur), 1,1 cm de reste de chaque côté au décalage de 2,4 cm.
    # None : jeu_ouverture_m (5 cm), un carton seul sur sa table.
    presaisie_ajustee: bool = True
    jeu_presaisie_m: Optional[float] = 0.035
    # Boîte orientée (perception/boite.py) ajustée aux points 3D de chaque
    # détection, fusionnés image après image pendant l'approche : centre et
    # lacet. Au-delà de `residu_max_m`, ou dessus vu sur moins de
    # `couverture_min`, le carton est « mal vu » et n'est pas pris (jamais
    # deviné). Un nouveau carton : à plus de `fusion_reset_m` du précédent.
    residu_max_m: float = 0.015
    couverture_min: float = 0.6
    fusion_reset_m: float = 0.15
    # Centre des mains devant la base. En prise mesurée (bras avec
    # mesures d'effort), c'est la distance minimale : le service de
    # manipulation l'allonge s'il le faut pour que les avant-bras passent
    # au-dessus du plateau (constaté sur GPU : ils s'y appuyaient).
    distance_prise: float = 0.29
    recul_pre_pose: float = 0.45   # pré-pose, en arrière de la cible
    # Approche finale « comme un humain ». Pourquoi : constaté sur GPU, le
    # robot avançait les bras en posture de port (celle où il tient un
    # carton devant lui) et heurtait le carton. Désormais, il s'arrête à
    # `recul_insertion` de la cible, les mains encore devant le carton ;
    # il ouvre largement les bras, à l'arrêt ; puis il avance lentement
    # (`v_insertion`) pour les glisser autour du carton.
    #
    # C'est à cette pose d'attente, bras ouverts, que le robot regarde le
    # carton une dernière fois avant de le prendre (voir « observation »
    # plus bas) : il doit l'y voir en entier. Son recul n'est donc plus fixe
    # mais calculé (FacadeServices._recul_attente) : le plus petit, entre
    # `recul_insertion` et `recul_attente_max`, d'où les 8 coins du carton
    # tombent dans l'image de la caméra de tête, à `marge_cadrage` du bord
    # (part de la largeur et de la hauteur de l'image). La géométrie est
    # celle que l'OS connaît : paramètres de la caméra, son montage sur la
    # base (cou ou taille compris s'ils figurent dans l'arbre de repères),
    # hauteur de la base, dimensions et position du carton. Pourquoi :
    # essai GPU de main (novembre 2026), à 0.28 m fixe, le carton proche
    # remplissait le bas de l'image et en sortait (sur le banc T1, caméra à
    # 0.40 m au-dessus du bassin, 15° vers le bas, champ vertical de 47° :
    # l'arête avant du bas du carton passait 52° sous l'horizontale, le bord
    # de l'image à 38.6°) ; la prise n'a jamais été tentée. 5 % de marge
    # (32 pixels sur 640, environ 3°) : la tolérance de cap de l'accostage
    # (`tol_cap`, 2.3°) et un peu de balancement du buste. Sans modèle de
    # caméra (robot simulé léger) : `recul_insertion`. Une pré-pose plus
    # proche que la pose d'attente recule jusqu'à elle.
    recul_insertion: float = 0.28
    recul_attente_max: float = 0.80
    marge_cadrage: float = 0.05
    v_insertion: float = 0.08
    # Blocage : si le robot pousse sans se rapprocher de la cible d'au moins
    # 1 cm en `delai_blocage_s` (2 s), il est bloqué. Constaté sur GPU :
    # carton coincé contre le bord de la table de dépose, robot qui
    # insistait. Il s'arrête donc, et l'app réessaie après un recul.
    delai_blocage_s: float = 2.0
    # Un blocage à moins de `tol_blocage_prise` d'une cible de prise est
    # accepté comme une arrivée (voir _pas_accostage).
    tol_blocage_prise: float = 0.06
    # Stabilisation (champs `duree_stabilisation_s`, `derive_stable_m` et
    # `stabilisation_max_s`, plus bas) : une fois arrivé, le robot
    # s'immobilise avant de bouger les bras (ouvrir, prendre, poser).
    # Pourquoi : constaté sur GPU, il ouvrait ou serrait les bras en
    # piétinant encore (la politique de marche, le réseau de neurones qui
    # commande les jambes, finit ses pas après la consigne d'arrêt) ; il
    # touchait alors le carton et le déplaçait. Immobile signifie : moins de
    # `derive_stable_m` de déplacement pendant `duree_stabilisation_s`.
    # L'attente dure au plus `stabilisation_max_s`.
    #
    # Visée : arrivé à la pré-pose, face au carton, le robot le regarde de
    # nouveau avant l'approche finale. Pourquoi : constaté sur RTX 5090, la
    # position perçue depuis le poste de prise était fausse de 4 à 9 cm sur
    # le côté (l'erreur croît avec l'angle de vue), et une main poussait le
    # carton. Vu de face, le carton est près de l'axe de la caméra : l'erreur
    # est bien plus faible. La correction est bornée par
    # `correction_visee_max_m` : au-delà, ce n'est pas le même carton.
    duree_visee_s: float = 0.6
    # Même arrêt à l'arrivée à un poste par la seule navigation (le poste de
    # prise, d'où part la recherche) : la base s'arrête, et navigation() ne
    # rend ARRIVE qu'au bout de `duree_visee_s`. Pourquoi : essai GPU de main
    # (novembre 2026), deux recherches lancées dès l'arrivée, tête encore en
    # rotation, ont situé le carton à 2.1 et 3.3 cm de côté ; la visée, robot
    # arrêté depuis 0.6 s, les a corrigées au millimètre.
    correction_visee_max_m: float = 0.15
    # Observation après l'arrêt. Constaté sur GPU (essai T1 de main,
    # novembre 2026) : trois fois, le carton avait été déplacé de 3 à 10 cm
    # pendant l'approche, et la prise visait la position estimée AVANT, sur
    # une seule image prise depuis la pré-pose. Désormais, arrivé à la pose
    # d'attente, robot immobile et bras ouverts, le robot regarde de
    # nouveau : il faut au moins `images_observation` images prises APRÈS
    # cet arrêt (horodatées par la caméra), distantes d'au moins
    # `intervalle_observation_s`, dont les boîtes, ajustées chacune sur sa
    # seule image, s'accordent à `tol_observation_m` et
    # `tol_observation_deg` près. Sinon il regarde encore, jusqu'à
    # `observation_max_s` ; au-delà, l'accostage échoue (l'app recule et
    # cherche de nouveau). Si cette estimation déplace la cible de plus de
    # `tol_realignement_m`, le robot se réaligne devant le carton (au plus
    # `realignements_max` fois) et regarde de nouveau.
    images_observation: int = 3
    intervalle_observation_s: float = 0.1
    tol_observation_m: float = 0.01
    tol_observation_deg: float = 3.0
    observation_max_s: float = 4.0
    tol_realignement_m: float = 0.03
    realignements_max: int = 2
    # La pose de prise est comptée le long du cap mesuré du robot (#50 : sans
    # quoi les mains longeaient le carton en biais) s'il est à
    # `tol_cap_prise_deg` près du cap de prise (face à la table ; le lacet du
    # carton, lui, se rattrape en rouvrant les bras pour lui : presaisir) ;
    # au-delà, le robot se réaligne face à la table avant d'insérer (un
    # réalignement, au plus realignements_max), puis c'est un nouvel accostage.
    # Essai GPU du 5 décembre 2026, 10 h 40 : chaque pose comptée sur le cap
    # mesuré à la précédente en gardait l'erreur, et la marche en ajoutait 3° à
    # chaque déplacement (86,8° → 83,4° → 79,6° → 76,7° pour un cap de prise de
    # 90°, le carton à 90,4°) : carton pris de travers de 13,7°.
    tol_cap_prise_deg: float = 4.0
    # Contrôle avant la prise (essai GPU du 3 décembre 2026, 14 h 08 : carton
    # poussé par une main pendant l'insertion, puis mains fermées à l'aveugle
    # sur sa place d'avant) : arrivé à la pose de prise, robot immobile, la
    # façade revoit le carton, son dessus en partie (le bord avant sort de
    # l'image : boîte comptée depuis le bord du fond), sur `images_controle`
    # images prises après l'arrêt. À plus de `tol_controle_m` ou de
    # `tol_controle_deg` du carton observé à la pose d'attente : il a bougé,
    # pas de prise ; le robot recule à la pose d'attente et le revoit en
    # entier (un réalignement de plus, au plus realignements_max). Pas revu en
    # `controle_max_s` : pas de prise non plus (nouvel accostage). Sans caméra
    # de profondeur (robot simulé léger) : pas de contrôle, comme avant.
    # Revu SANS détecteur (essai GPU du 4 décembre 2026 : de si près, le
    # carton n'est plus qu'un dessus coupé par le bas de l'image, et le
    # détecteur ne l'a vu dans aucune des 108 images ; la seule détection, la
    # table C au fond de l'allée, était écartée, à raison) : les pixels de sa
    # couleur dont la profondeur tombe autour de sa place observée, à
    # `marge_controle_m` près de chaque côté (moins que les 16 cm jusqu'au
    # carton voisin, plus que les 9,6 cm du carton poussé de 14 h 08), du
    # dessus de la table à son dessus ; au moins `points_controle_min`.
    controle_avant_prise: bool = True
    images_controle: int = 2
    tol_controle_m: float = 0.02
    tol_controle_deg: float = 4.0
    controle_max_s: float = 3.0
    marge_controle_m: float = 0.12
    points_controle_min: int = 200
    # Saturation minimale des pixels de sa couleur, dans cette zone seulement
    # (couleur.masque_couleur) : 0,15 et non SATURATION_MIN (0,25), réglé pour
    # reconnaître un carton détecté de loin. Essai GPU du 4 décembre 2026,
    # 19 h 59 : de la pose de prise, sous les quatre lampes, le dessus est pâle
    # (saturation 0,18 à 0,21 au 1er centile, 0,22 à 0,25 médiane, luminosité
    # 0,95) ; à 0,25, les cartons rouges n'en gardaient que 18 à 27 %, épars,
    # « dessus vu sur 15 à 20 cm de large, pour 24 : coupé sur le côté », jamais
    # revus ; le vert passait de justesse (322 et 476 points). Dans la zone, rien
    # d'autre : au plus 98 pixels, les bords du même carton ; gris et blanc sous
    # 0,10.
    saturation_controle_min: float = 0.15
    duree_stabilisation_s: float = 0.6
    # Après une prise ratée : temps laissé aux mains pour s'ouvrir en grand
    # avant de reculer (voir reinitialiser_manipulation).
    duree_liberation_s: float = 1.0
    derive_stable_m: float = 0.01
    stabilisation_max_s: float = 3.0
    # Contrôleur d'accostage : tolérances d'arrivée (position, cap), gain
    # proportionnel appliqué à l'écart, vitesses maximales d'avance et de
    # rotation.
    tol_position: float = 0.015
    tol_cap: float = 0.04
    # À l'insertion, les mains ouvertes à 3,5 cm des faces, 0,4 m devant le
    # bassin : 2,3° de cap les déplacent de 1,6 cm. Essai GPU du 5 décembre
    # 2026, 16 h 16 : le cap dérivait pendant l'insertion (-1,1°, -2,9°, -3,2°,
    # la base arrêtée puis relancée par le gardien de proximité), la masse
    # poussée deux fois (2,7 cm, puis 1,0 cm et 4,4°). Le cap y est tenu à
    # `tol_cap_insertion` près (la marche, 0,06 rad/s au moins et 0,4 s de
    # retard, le dépasse de 1,4° au plus : elle retombe dans la tolérance).
    tol_cap_insertion: float = 0.0175
    gain: float = 1.2
    v_max: float = 0.12
    w_max: float = 0.30
    # Vitesse minimale d'une consigne non nulle : plus lente, elle tomberait
    # dans la « bande morte » de la marche, où le robot ne bouge pas.
    v_min: float = 0.06
    # Durée maximale d'un accostage ; le temps d'arrêt dû à la sécurité n'y
    # est pas compté (voir tick).
    delai_accostage_s: float = 25.0
    # Attente de sécurité. Le gardien de proximité ralentit le robot en
    # multipliant sa consigne par un facteur. Une consigne déjà proche de
    # `v_min`, multipliée par 0,8, tombe sous la vitesse minimale de marche :
    # le robot ne bouge plus. Avant, l'accostage se déclarait « BLOQUÉ » au
    # bout de `delai_blocage_s` et échouait (constaté dans la pile logicielle,
    # test_tri_pile_logicielle.py : 13 reculs bloqués sur 12 graines,
    # 2 graines en échec). Désormais, c'est une attente de sécurité : robot à
    # l'arrêt, en équilibre, délai d'accostage suspendu comme sous un arrêt,
    # et jamais de consigne remontée pour « passer » quand même. L'attente
    # est bornée par `attente_securite_max_s` : au-delà, l'accostage échoue
    # avec sa raison et l'app le signale. 30 s : deux fois la pause du
    # collègue qui vient près du poste de prise (scene_demo.figurants,
    # 15 s), marche d'approche et de départ comprises ; une personne qui
    # traverse la zone de ralentissement (2 m) en sort en quelques secondes.
    # Au-delà, quelqu'un travaille là : on le signale, on recule et on
    # réessaie plus tard plutôt que d'attendre sans fin.
    # Le seuil n'est pas `v_min` (le plancher de la façade) mais la bande
    # morte de la locomotion, celle où le robot ne bouge vraiment plus,
    # déclarée par son adaptateur (ILocomotionAdapter.bande_morte) ; à
    # défaut, `v_min`. Entre les deux, la consigne ralentie part telle
    # quelle, et le robot avance encore.
    attente_securite_max_s: float = 30.0
    recul_sortie: float = 0.35     # recul en ligne droite avant de repartir
    # Un accostage qui diverge est abandonné : la distance à la cible dépasse
    # la distance de départ plus cette marge. (La première version utilisait
    # un seuil fixe de 0.60 m, dépassé d'emblée par un poste à 0.53 m auquel
    # s'ajoutait la tolérance d'arrivée de la navigation : l'accostage
    # échouait avant même d'avoir bougé.)
    marge_divergence: float = 0.10
    distance_max_accostage: float = 1.00  # au-delà, la cible n'est pas crédible


@dataclass(frozen=True)
class PosteDepose:
    """Un poste de dépose équipé d'un plateau, où le carton est posé (et
    non relâché à hauteur de port).

    avance_m : distance qu'il reste à parcourir en accostage fin, depuis la
               pose du poste dans la carte (dégagée, hors de la marge du
               planificateur) jusqu'à la pose de dépose, où le carton tenu
               se trouve au-dessus du plateau.
    hauteur  : hauteur du plateau (en mètres, dans le repère monde).
    """
    avance_m: float
    hauteur: float


class FacadeServices:
    """L'interface `Robot` de logique.py, réalisée avec les services
    d'AXIS-OS (navigation, locomotion, manipulation, perception).

    La façade est elle-même une petite machine à états, que tick() fait
    avancer à chaque pas de commande ; la logique de tri n'en voit que le
    résumé rendu par navigation() et manipulation().
    """

    def __init__(self, navigation, locomotion, manipulation, perception,
                 source_pose: Callable[[], Pose2D], horloge: Callable[[], float],
                 cap_prise: float, journal: Callable[[str], None] = print,
                 cfg: ConfigFacade = ConfigFacade(),
                 postes_depose: Optional[Dict[str, PosteDepose]] = None,
                 points_lidar: Optional[Callable[[], object]] = None):
        """
        source_pose   : rend la pose courante de la base (x, y, cap) dans
                        la carte.
        horloge       : rend l'instant courant, en secondes.
        cap_prise     : orientation du robot face à la table de prise (celle
                        du poste de prise dans la carte).
        journal       : reçoit les messages destinés à l'opérateur.
        postes_depose : postes équipés d'un plateau. Aux autres, le carton
                        est relâché à hauteur de port (prise mesurée : à la
                        hauteur de sa prise, par le geste vérifié de la
                        repose ; à sa place si le robot y est encore).
        points_lidar  : rend les points du LiDAR (N × 3, repère monde), ou
                        None : ceux du carton s'ajoutent à ceux de la caméra.
        """
        self.nav, self.loco, self.manip = navigation, locomotion, manipulation
        self.percep = perception
        self._pose, self._horloge = source_pose, horloge
        self.cap_prise = cap_prise
        self._journal = journal
        self.cfg = cfg
        self.postes_depose = dict(postes_depose or {})
        self._points_lidar = points_lidar
        # Cartons suivis : couleur, nuages fusionnés, dernière boîte ajustée.
        self._suivis: List[dict] = []
        self.derniere_boite: Dict[str, object] = {}
        # Détections que la dernière recherche a écartées elle-même (sans
        # position, peu confiantes, hors de la table), par cadre : pourquoi.
        self.filtrees: Dict[tuple, str] = {}
        # Phase courante de la façade :
        #   NAV             navigation simple vers un poste ;
        #   ARRET           arrivé au poste : la base s'arrête (duree_visee_s) ;
        #   POSTE           arrivé et immobile ;
        #   NAV_ACCOSTAGE   navigation vers une pré-pose, suivie d'un
        #                   accostage fin (-> VISEE, FRANCHISSEMENT ou
        #                   ACCOSTAGE) ;
        #   VISEE           arrêt à la pré-pose pour revoir le carton de face ;
        #   FRANCHISSEMENT  levée du carton tenu au-dessus du plateau de
        #                   dépose, avant d'avancer ;
        #   ACCOSTAGE       contrôleur d'accostage fin vers la cible ;
        #   STABILISATION   attente que la base soit immobile ;
        #   PRESAISIE       ouverture des bras, robot à l'arrêt ;
        #   OBSERVATION     le carton revu, robot immobile et bras ouverts ;
        #   INSERTION       avance lente, mains autour du carton ;
        #   RECUL           recul en ligne droite (-> NAV...) ;
        #   ECHEC           navigation refusée.
        self._phase: Optional[str] = None
        self._cible: Optional[Pose2D] = None     # cible de l'accostage fin
        # Ce que navigation() rend pendant l'accostage : EN_ROUTE, ARRIVE
        # ou ECHEC.
        self._etat_accostage = "EN_ROUTE"
        self._t_accostage = 0.0
        self._accoste = False                    # collé à une table
        self._dest = None                        # destination de navigation
        self._apres_nav: Optional[Pose2D] = None # accostage à faire ensuite
        self._poste_depose: Optional[str] = None
        # Distance à la cible au début de l'accostage : sert à repérer un
        # accostage qui diverge.
        self._d0 = 0.0
        self._insertion: Optional[Pose2D] = None   # cible finale, après pré-saisie
        # Ce qui suit la stabilisation, et la phase à retrouver ensuite.
        self._apres_stab, self._phase_avant_stab = "ARRIVE", "ACCOSTAGE"
        # Jusqu'à cet instant, les mains lâchent le carton : pas de recul.
        self._liberation_jusqua = 0.0
        self._colis_vise: Optional[Colis] = None   # colis à revoir de face
        self._reouverture = False      # bras rouverts pour le carton revu (PRESAISIE)
        # Arrêt à faire à l'arrivée de la navigation lancée par _lancer_nav
        # (voir ConfigFacade.duree_visee_s) ; son début.
        self._arret_a_faire, self._t_arret = False, 0.0
        # Observation après l'arrêt : en cours (dict), son résultat (le colis
        # revu, seul transmis à la prise), et si la prise l'exige (après un
        # accostage de prise).
        self._obs: Optional[dict] = None
        self._observe: Optional[Colis] = None
        self._ctl: Optional[dict] = None       # contrôle avant la prise en cours
        self._observation_requise = False
        self._realignements = 0
        # Accostage face au colis lui-même (accoster(aligner_sur_colis=True)) ;
        # calibration de charge lancée (calibrer_charge), à reprendre si l'OS
        # demande de recaler le cap (_suivre_calibration).
        self._aligner_sur_colis = False
        self._calibration: Optional[dict] = None
        self.veut_percevoir = False        # la boucle doit rendre la caméra
        self._t_visee = 0.0
        # Début de la stabilisation ; dernière position de référence
        # (instant, x, y) pour juger de l'immobilité.
        self._t_stab0, self._ref_stab = 0.0, (0.0, 0.0, 0.0)
        # Dernier progrès vers la cible, pour repérer un blocage.
        self._progres = None                       # (distance, instant, cible)
        self._t_tick: Optional[float] = None       # instant du tick précédent
        self._penche_signale = False
        # Vitesse maximale de l'accostage en cours (réduite à l'insertion).
        self._vmax = cfg.v_max
        # Attente de sécurité en cours (voir ConfigFacade) : sa durée, le pas
        # de temps du tick courant, et la raison du dernier échec
        # d'accostage (raison_navigation()).
        self._attente_s, self._dt, self._attente_signalee = 0.0, 0.0, False
        self.raison_echec = ""
        self.stats = {"accostages": 0, "accostages_ratees": 0,
                      "detections_filtrees": 0, "reculs": 0}
        # Posture de la marche (LocomotionService.posture : bornes, gardien,
        # équilibre) : celle qu'il faut pour prendre le colis visé (tangage
        # du torse, abaissement du bassin ; ManipulationService.plan_posture),
        # appliquée une fois la base arrêtée à la pose de prise ; le départ
        # mis de côté le temps de se redresser (on ne marche que droit) ; le
        # plateau bas où poser une fois les jambes pliées.
        self._posture_prise: Optional[Tuple[float, float]] = None
        self._redressement: Optional[tuple] = None
        self._depose_basse: Optional[float] = None
        self._t_posture = 0.0

    # ---- temps et sécurité ----------------------------------------------
    def maintenant(self) -> float:
        return self._horloge()

    def bloque_par_securite(self) -> bool:
        """Vrai quand le gardien de proximité a ramené la vitesse à zéro
        (une personne ou un objet trop près)."""
        v = getattr(self.loco, "dernier_verdict", None)
        return v is not None and v.facteur <= 0.0

    def cause_arret(self) -> Tuple[Optional[Tuple[float, float]], str]:
        """Ce qui arrête le robot : le point du gardien et ce que l'OS en
        sait, d'après la carte (bord d'une table chargée) et les cartons
        suivis. Un carton ne dépasse pas d'une table de plus que sa
        profondeur sans tomber : au-delà, on ne parle pas de la table."""
        v = getattr(self.loco, "dernier_verdict", None)
        if v is None:
            return None, ""
        if v.point is None:
            return None, v.raison
        x, y = v.point
        texte = f"{v.raison}, point en ({x:.2f}, {y:.2f})"
        carte = getattr(self.nav, "carte", None)
        tables = [o for o in (carte.obstacles if carte else []) if o.zmax is not None]

        def ecart(o):
            return math.hypot(max(o.xmin - x, 0.0, x - o.xmax), max(o.ymin - y, 0.0, y - o.ymax))

        table = min(tables, key=ecart, default=None)
        if table is not None and 0.0 < ecart(table) <= self.cfg.profondeur:
            poste = min(carte.postes, default=None, key=lambda n: math.hypot(
                max(table.xmin - carte.postes[n].x, 0.0, carte.postes[n].x - table.xmax),
                max(table.ymin - carte.postes[n].y, 0.0, carte.postes[n].y - table.ymax)))
            texte += (f" ; il dépasse de {100 * ecart(table):.0f} cm le bord de la table"
                      + (f" du poste « {poste} »" if poste else ""))
        else:
            table = None
        pres = min(((math.dist((x, y), s["centre"][:2]), s) for s in self._suivis),
                   key=lambda e: e[0], default=None)
        if pres and pres[0] <= math.hypot(self.cfg.largeur, self.cfg.profondeur) / 2 + 0.10:
            c = pres[1]["centre"]
            texte += (f" ; carton {pres[1]['couleur']} à {pres[0]:.2f} m (vu en dernier en "
                      f"({c[0]:.2f}, {c[1]:.2f}))"
                      + (" : sans doute ce carton, à remettre en place sur la table" if table else ""))
        return (x, y), texte

    def journal(self, message: str) -> None:
        self._journal(message)

    # ---- perception -----------------------------------------------------
    def _centre(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        """Centre du carton à partir du point mesuré (voir
        ConfigFacade.position_face_avant)."""
        if not self.cfg.position_face_avant:
            return (x, y, z)
        d = self.cfg.profondeur / 2.0
        return (x + d * math.cos(self.cap_prise), y + d * math.sin(self.cap_prise), z)

    def chercher(self, couleur: str, fusion: bool = True) -> List[Colis]:
        """Colis de cette couleur vus sur la table, du plus sûr au moins
        sûr. Sont écartées les détections sans position, peu confiantes ou
        hors de la hauteur admise ; deux détections trop proches comptent
        pour un seul colis. fusion=False : boîte ajustée sur cette seule
        image (l'observation compare les images entre elles).
        self.instant_image : instant de l'image lue (horodatage de la
        caméra ; à défaut, celui de l'appel)."""
        maintenant = self._horloge()
        r = self.percep.find(self.cfg.requete.format(couleur=couleur),
                             now_ns=int(maintenant * 1e9), frame=FRAME_WORLD)
        t_ns = getattr(getattr(self.percep, "perception", self.percep), "derniere_image_ns", None)
        self.instant_image = maintenant if t_ns is None else t_ns / 1e9
        self.filtrees = {}                         # cadre -> pourquoi la façade l'écarte
        if not r.ok or not r.value:
            return []
        colis: List[Colis] = []
        cfg = self.cfg
        for d in r.value:
            p = d.position_3d
            pourquoi = ("sans position 3D" if p is None else
                        f"confiance {d.confidence:.2f} (au moins {cfg.confiance_min:.2f})"
                        if d.confidence < cfg.confiance_min else
                        f"à {p.z:.2f} m de haut, hors de la table ({cfg.z_min:.2f} à "
                        f"{cfg.z_max:.2f})" if not (cfg.z_min <= p.z <= cfg.z_max) else "")
            if pourquoi:
                self.filtrees[tuple(int(v) for v in d.bbox)] = pourquoi
                self.stats["detections_filtrees"] += 1
                continue
            c = self._centre(p.x, p.y, p.z)
            lacet, mal_vu, vu = 0.0, "", ""
            b = self._boite(couleur, d, c, fusion)
            if b is not None:
                c, lacet, mal_vu, vu = b
            # Les détections arrivent triées par confiance : de deux
            # détections trop proches, on garde la première.
            if any(math.dist(c, k.position) < self.cfg.fusion_m for k in colis):
                continue
            colis.append(Colis(couleur, c, d.confidence, lacet, mal_vu, vu))
        return colis

    def _boite(self, couleur: str, d, c_face, fusion: bool = True):
        """Boîte orientée du carton de la détection `d` : ses points 3D
        (ceux que la perception a gardés, masque compris), fusionnés avec les
        images précédentes du même carton et les points du LiDAR proches,
        puis ajustés (perception/boite.py). Rend (centre, lacet, raison s'il
        est mal vu, résumé), ou None sans points (on garde alors le centre
        d'après la face avant)."""
        service = getattr(self.percep, "perception", self.percep)
        pts = getattr(service, "derniers_points", {}).get(tuple(d.bbox))
        if pts is None or len(pts) < 30:
            return None
        if not fusion:
            # Cette image seule, sans toucher aux cartons suivis.
            suivi = {"couleur": couleur, "fusion": FusionCarton(), "centre": c_face}
            suivi["fusion"].ajouter(self._horloge(), pts)
            return self._ajuster(suivi, c_face)
        suivi = next((s for s in self._suivis if s["couleur"] == couleur and math.dist(
            s["centre"][:2], c_face[:2]) < self.cfg.fusion_reset_m), None)
        if suivi is None:
            suivi = {"couleur": couleur, "fusion": FusionCarton(), "centre": c_face}
            self._suivis = [s for s in self._suivis if s["couleur"] != couleur][-4:] + [suivi]
        suivi["fusion"].ajouter(self._horloge(), pts)
        return self._ajuster(suivi, c_face)

    def _ajuster(self, suivi: dict, c_face):
        """Boîte orientée ajustée aux nuages de `suivi` et aux points proches
        du LiDAR (voir _boite)."""
        nuage = suivi["fusion"].points()
        if self._points_lidar is not None:
            try:
                lid = self._points_lidar()
            except Exception:              # noqa: BLE001 — capteur en panne : sans lui
                lid = None
            if lid is not None and len(lid):
                lid = np.asarray(lid, dtype=float)
                r = math.hypot(self.cfg.largeur, self.cfg.profondeur) / 2 + 0.02
                pres = (np.hypot(lid[:, 0] - suivi["centre"][0], lid[:, 1] - suivi["centre"][1]) < r) \
                    & (lid[:, 2] > suivi["centre"][2] - self.cfg.hauteur / 2 - 0.05) \
                    & (lid[:, 2] < suivi["centre"][2] + self.cfg.hauteur / 2 + 0.03)
                if pres.any():
                    nuage = np.concatenate([nuage, lid[pres]])
        p = self._pose()
        vers = (p.x - c_face[0], p.y - c_face[1], 0.0)
        b = ajuster_boite(nuage, (self.cfg.largeur, self.cfg.profondeur, self.cfg.hauteur),
                          np.asarray(vers, dtype=float))
        if b is None:
            return None
        suivi["centre"] = tuple(float(v) for v in b.centre)
        self.derniere_boite[suivi["couleur"]] = b
        self.stats["boites"] = self.stats.get("boites", 0) + 1
        mal = ""
        if b.residu_m > self.cfg.residu_max_m:
            mal = (f"résidu de l'ajustement {100 * b.residu_m:.1f} cm (au plus "
                   f"{100 * self.cfg.residu_max_m:.1f})")
        elif b.couverture < self.cfg.couverture_min:
            mal = (f"dessus vu à {100 * b.couverture:.0f} % (au moins "
                   f"{100 * self.cfg.couverture_min:.0f})")
        vu = (f"centre ({b.centre[0]:.3f}, {b.centre[1]:.3f}, {b.centre[2]:.3f}), lacet "
              f"{math.degrees(b.lacet):+.1f}°, résidu {100 * b.residu_m:.2f} cm, dessus vu à "
              f"{100 * b.couverture:.0f} %, {suivi['fusion'].images} image(s)")
        return suivi["centre"], b.lacet, mal, vu

    # ---- navigation et accostage -----------------------------------------
    #
    # Toute sortie d'un accostage commence par un recul en ligne droite.
    # Pourquoi : pivoter sur place collé à une table, c'est y cogner un genou
    # ou le carton. Viennent ensuite la navigation, puis, s'il y a lieu, un
    # nouvel accostage fin.

    def _partir(self, dest, accostage: Optional[Pose2D],
                poste_depose: Optional[str] = None) -> Tuple[bool, str]:
        """Départ vers `dest` (un poste ou une pose), suivi de l'accostage
        `accostage` s'il est donné. Commence par un recul si le robot est
        collé à une table."""
        self.raison_echec, self._attente_s, self._attente_signalee = "", 0.0, False
        if getattr(self.loco, "penche", False):
            # Penché ou jambes pliées : on ne marche que droit (la marche le
            # refuse) ; le départ attend le redressement.
            self._redressement = (dest, accostage, poste_depose)
            self._phase, self._t_posture = "REDRESSEMENT", self._horloge()
            ok, raison = self._redresser()
            if not ok:
                self._phase, self._redressement = "ECHEC", None
                self.raison_echec = raison
            return ok, raison
        self._dest, self._apres_nav = dest, accostage
        self._poste_depose = poste_depose
        self._colis_vise, self.veut_percevoir = None, False
        self._obs, self._observe, self._observation_requise = None, None, False
        if self.manip.etat is Etat.PRET:
            self.manip.reinitialiser()      # pré-saisie abandonnée : bras au port
        if self._accoste:
            self._accoste = False
            p = self._pose()
            r0 = self.cfg.recul_sortie
            self._cible = Pose2D(p.x - r0 * math.cos(p.cap),
                                 p.y - r0 * math.sin(p.cap), p.cap)
            self._phase, self._etat_accostage = "RECUL", "EN_ROUTE"
            self._vmax = self.cfg.v_max
            self._t_accostage = self._horloge()
            self._d0 = self.cfg.recul_sortie
            self.stats["reculs"] += 1
            return True, ""
        return self._lancer_nav()

    def _lancer_nav(self) -> Tuple[bool, str]:
        self._phase = "NAV" if self._apres_nav is None else "NAV_ACCOSTAGE"
        self._arret_a_faire = self._phase == "NAV"
        r = self.nav.aller_vers(self._dest)
        if not r.ok:
            self._phase = "ECHEC"
        return r.ok, r.reason or ""

    def aller_au_poste(self, poste: str) -> Tuple[bool, str]:
        """Navigation vers un poste. Un poste de dépose équipé d'un plateau
        est atteint en deux temps : navigation jusqu'à sa pose dans la
        carte, puis accostage fin de `avance_m` jusqu'au-dessus du
        plateau."""
        pd = self.postes_depose.get(poste)
        if pd is None:
            return self._partir(poste, None)
        but = self.nav.carte.postes.get(poste)
        if but is None:
            return False, f"poste inconnu : « {poste} »"
        c, s = math.cos(but.cap), math.sin(but.cap)
        cible = Pose2D(but.x + pd.avance_m * c, but.y + pd.avance_m * s, but.cap)
        self._insertion = None
        return self._partir(poste, cible, poste_depose=poste)

    def accoster(self, colis: Colis, aligner_sur_colis: bool = False) -> Tuple[bool, str]:
        """Approche d'un colis à prendre, en trois poses alignées sur le cap
        de prise : la pré-pose (navigation), la pose d'attente, mains encore
        devant le carton (accostage fin), puis la cible de prise, mains
        autour du carton (insertion, après l'ouverture des bras). Une cible
        à plus de 3 m du robot est refusée : ce colis n'est pas celui de la
        table. `aligner_sur_colis` : l'insertion face au colis revu, pas sur
        le cap mesuré (_cap_insertion).

        Toute estimation antérieure du carton est oubliée : il sera revu à
        la visée, puis après l'arrêt devant lui (voir ConfigFacade,
        observation)."""
        self._aligner_sur_colis = aligner_sur_colis
        c, s = math.cos(self.cap_prise), math.sin(self.cap_prise)
        self._oublier(colis.couleur)
        cible, raison = self._cible_prise(colis.position)
        if cible is None:
            return False, raison
        p = self._pose()
        if math.hypot(cible.x - p.x, cible.y - p.y) > 3.0:
            return False, "colis à plus de 3 m : ce n'est pas celui de la table"
        ri, cadrage = self._recul_attente(colis, cible)
        r0 = max(self.cfg.recul_pre_pose, ri)
        pre = Pose2D(cible.x - r0 * c, cible.y - r0 * s, self.cap_prise)
        attente = Pose2D(cible.x - ri * c, cible.y - ri * s, self.cap_prise)
        ok, raison = self._partir(pre, attente)
        if cadrage:
            self._journal(f"pose d'attente à {ri:.2f} m de la pose de prise : {cadrage}")
        self._insertion = cible
        self._colis_vise = colis
        self._observation_requise, self._realignements, self._reouverture = True, 0, False
        return ok, raison

    def _coins(self, colis: Colis) -> np.ndarray:
        """Les 8 coins (8 × 3, repère monde) du carton `colis` : sa
        profondeur selon son lacet s'il a été ajusté (colis.vu), sinon selon
        le cap de prise."""
        a = colis.lacet if colis.vu else self.cap_prise
        c, s = math.cos(a), math.sin(a)
        p, l, h = self.cfg.profondeur / 2, self.cfg.largeur / 2, self.cfg.hauteur / 2
        x, y, z = colis.position
        return np.array([(x + i * p * c - j * l * s, y + i * p * s + j * l * c, z + k * h)
                         for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])

    def _recul_attente(self, colis: Colis, cible: Pose2D) -> Tuple[float, str]:
        """Recul de la pose d'attente en arrière de `cible`, et ce qu'en voit
        la caméra (texte pour le journal ; "" sans modèle de caméra) : voir
        ConfigFacade.recul_insertion."""
        cfg = self.cfg
        projeter = getattr(getattr(self.percep, "perception", self.percep), "projeter", None)
        if projeter is None:
            return cfg.recul_insertion, ""
        coins = self._coins(colis)
        c, s = math.cos(cible.cap), math.sin(cible.cap)
        meilleur = None                    # (marge, recul) le plus favorable
        for i in range(int(round((cfg.recul_attente_max - cfg.recul_insertion) / 0.01)) + 1):
            r = cfg.recul_insertion + 0.01 * i
            vue = projeter(coins, base=(cible.x - r * c, cible.y - r * s, cible.cap))
            if vue is None:
                return cfg.recul_insertion, ""
            uv, prof, (w, h) = vue
            # Marge du coin le plus près d'un bord, en part de l'image ;
            # négative s'il en sort (ou s'il est derrière la caméra).
            marge = float(np.min(np.minimum.reduce([uv[:, 0] / w, (w - 1 - uv[:, 0]) / w,
                                                     uv[:, 1] / h, (h - 1 - uv[:, 1]) / h])))
            marge = marge if np.all(prof > 0) else -1.0
            if meilleur is None or marge > meilleur[0]:
                meilleur = (marge, r)
            if marge >= cfg.marge_cadrage:
                return r, (f"carton entier dans l'image (8 coins, marge {100 * marge:.0f} %, "
                           f"au moins {100 * cfg.marge_cadrage:.0f})")
        marge, r = meilleur
        return r, (f"carton JAMAIS entier dans l'image entre {cfg.recul_insertion:.2f} et "
                   f"{cfg.recul_attente_max:.2f} m (au mieux, marge {100 * marge:.0f} %, au "
                   f"moins {100 * cfg.marge_cadrage:.0f}) : vu au mieux")

    def _cible_prise(self, centre, cap: Optional[float] = None) -> Tuple[Optional[Pose2D], str]:
        """Pose de prise devant un carton de centre `centre` : sur le cap de
        prise (ou `cap`, celui que le robot a, mesuré), à la distance de
        prise (allongée par le service de manipulation si les avant-bras
        doivent passer au-dessus du plateau) : le milieu des mains sur le
        centre du carton. (None, raison) si aucune ne convient."""
        d = self.cfg.distance_prise
        self._posture_prise = None
        if getattr(self.manip, "mesures", None) is not None:
            objet = Objet(tuple(centre), self.cfg.largeur, self.cfg.profondeur, self.cfg.hauteur)
            d, raison = self.manip.distance_de_prise(objet, d_min=self.cfg.distance_prise)
            if d is None and hasattr(self.manip, "plan_posture"):
                # Debout, hors de portée : les jambes d'abord (trop bas), puis le
                # torse (trop loin) ; bornes, gardien et équilibre de la marche.
                d, t, a, raison = self.manip.plan_posture(objet, d_min=self.cfg.distance_prise)
                if d is not None:
                    self._posture_prise = (t, a)
                    self._journal(f"prise : {raison}")
            if d is None:
                return None, f"prise impossible : {raison}"
        cap = self.cap_prise if cap is None else cap
        c, s = math.cos(cap), math.sin(cap)
        return Pose2D(centre[0] - d * c, centre[1] - d * s, cap), ""

    def _oublier(self, couleur: Optional[str] = None) -> None:
        """Oublie les estimations d'un carton (de tous, sans couleur) :
        nuages fusionnés, dernière boîte, colis visé et observé. À chaque
        nouvel accostage et à chaque nouvel essai : un carton a pu bouger
        entre-temps (constaté sur GPU, voir ConfigFacade, observation)."""
        self._suivis = [s for s in self._suivis if couleur is not None and s["couleur"] != couleur]
        if couleur is None:
            self.derniere_boite.clear()
        else:
            self.derniere_boite.pop(couleur, None)
        self._colis_vise, self._observe, self._obs = None, None, None

    def navigation(self) -> str:
        """État du déplacement en cours, vu par la logique de tri :
        EN_ROUTE, ARRIVE ou ECHEC. Les phases internes (recul, accostage,
        stabilisation…) se résument à EN_ROUTE tant qu'elles durent."""
        ph = self._phase
        if ph == "ECHEC":
            return "ECHEC"
        if ph in ("ACCOSTAGE", "PRESAISIE", "INSERTION", "FRANCHISSEMENT",
                  "STABILISATION", "VISEE", "OBSERVATION", "POSTURE_PRISE", "CONTROLE"):
            return self._etat_accostage
        if ph == "REDRESSEMENT":
            return "EN_ROUTE"
        if ph == "RECUL":
            return "ECHEC" if self._etat_accostage == "ECHEC" else "EN_ROUTE"
        if ph == "POSTE":
            return "ARRIVE"
        if ph == "ARRET":
            return "EN_ROUTE"
        e = self.nav.etat
        if e is EtatNavigation.ECHEC:
            return "ECHEC"
        if e is EtatNavigation.ARRIVE and ph == "NAV" and not self._arret_a_faire:
            return "ARRIVE"
        # Y compris NAV_ACCOSTAGE arrivé : c'est tick() qui enchaîne sur
        # l'accostage fin.
        return "EN_ROUTE"

    def _franche(self, v: float, vmax: float) -> float:
        """Consigne de vitesse « franche » : nulle, ou bornée entre v_min
        (hors de la bande morte de la marche) et `vmax`, signe conservé."""
        if abs(v) < 1e-9:
            return 0.0
        return math.copysign(min(vmax, max(self.cfg.v_min, abs(v))), v)

    def tick(self) -> None:
        """Fait avancer la façade d'un pas. À appeler à chaque pas de
        commande, après navigation.tick() (le tick du service de
        navigation)."""
        # Le temps passé à l'arrêt à cause de la sécurité ne compte pas dans
        # les délais d'accostage : attendre qu'une personne s'éloigne n'est
        # pas un échec. (Constaté sur GPU : un collègue resté près du poste
        # faisait échouer l'accostage par dépassement de délai.)
        maintenant = self._horloge()
        dt = 0.0 if self._t_tick is None else maintenant - self._t_tick
        self._t_tick, self._dt = maintenant, dt
        if self.bloque_par_securite():
            self._t_accostage += dt
            self._t_stab0 += dt
            self._t_posture += dt
            if self._obs is not None:
                self._obs["debut"] += dt
        if self._calibration is not None:
            self._suivre_calibration()
        if self.manip.etat is Etat.RAMENER or getattr(self.manip, "penche", False) \
                or getattr(self.manip, "attente_marge", False):
            # Carton en train de revenir contre le buste, ou penché, ou sa marge
            # de frottement pas encore jugée au départ du port : la base ne
            # bouge pas (le temps ne compte pas dans les délais, et le délai de
            # blocage repart à la reprise, comme après une attente de sécurité :
            # un redressement arrête la base 4 s pendant le recul de la table).
            self.loco.halt()
            self._t_accostage += dt
            self._t_stab0 += dt
            self._progres = None
            if self.manip.a_reposer and not self._penche_signale:
                self._penche_signale = True
                self._journal(f"transport arrêté : {self.manip.raison}")
            return
        self._penche_signale = False
        if self._phase == "NAV" and self._arret_a_faire \
                and self.nav.etat is EtatNavigation.ARRIVE:
            # Arrivé au poste : la base s'arrête avant que l'on regarde (voir
            # ConfigFacade.duree_visee_s) ; images neuves pendant ce temps.
            self._arret_a_faire = False
            self._phase, self._t_arret, self.veut_percevoir = "ARRET", self._horloge(), True
        if self._phase == "ARRET":
            self.loco.halt()
            if self._horloge() - self._t_arret < self.cfg.duree_visee_s:
                return
            self._phase, self.veut_percevoir = "POSTE", False
            self.stats["arrets_poste"] = self.stats.get("arrets_poste", 0) + 1
            return
        if self._phase == "NAV_ACCOSTAGE" and self.nav.etat is EtatNavigation.ARRIVE:
            self._cible = self._apres_nav
            self._vmax = self.cfg.v_max
            self._phase, self._etat_accostage = "ACCOSTAGE", "EN_ROUTE"
            pd = self.postes_depose.get(self._poste_depose)
            if pd is not None and self.manip.etat is Etat.TENU \
                    and not self.manip.degage_au_dessus(pd.hauteur):
                # Devant la table, et avant d'avancer : lever le carton
                # au-dessus du plateau, pour ne pas le cogner contre le bord.
                self.manip.franchir(pd.hauteur)
                self._phase = "FRANCHISSEMENT"
            self._t_accostage = self._horloge()
            p = self._pose()
            self._d0 = math.hypot(self._cible.x - p.x, self._cible.y - p.y)
            self.stats["accostages"] += 1
            if self._colis_vise is not None and self._phase == "ACCOSTAGE":
                self.loco.halt()
                self._phase, self._t_visee = "VISEE", self._horloge()
                self.veut_percevoir = True
        if self._phase == "VISEE" and self._etat_accostage == "EN_ROUTE":
            self.loco.halt()
            if self._horloge() - self._t_visee < self.cfg.duree_visee_s:
                # Le robot reste immobile le temps qu'une image fraîche soit
                # rendue (veut_percevoir).
                return
            self._viser()
            self.veut_percevoir = False
            self._phase, self._t_accostage = "ACCOSTAGE", self._horloge()
            p = self._pose()
            self._d0 = math.hypot(self._cible.x - p.x, self._cible.y - p.y)
            return
        if self._phase == "FRANCHISSEMENT" and self._etat_accostage == "EN_ROUTE":
            if self.manip.etat is Etat.TENU:
                pd = self.postes_depose.get(self._poste_depose)
                if pd is not None and self.manip.peut_franchir(pd.hauteur):
                    self._phase = "ACCOSTAGE"
                    self._t_accostage = self._horloge()
                    p = self._pose()
                    self._d0 = math.hypot(self._cible.x - p.x, self._cible.y - p.y)
                else:
                    self._journal(f"dépose : {self.manip.raison or 'objet trop bas'}")
                    self._etat_accostage = "ECHEC"
                    self.stats["accostages_ratees"] += 1
            return
        if self._phase == "STABILISATION" and self._etat_accostage == "EN_ROUTE":
            self.loco.halt()
            if not self._immobile():
                return
            self.stats["stabilisations"] = self.stats.get("stabilisations", 0) + 1
            if self._apres_stab == "PRESAISIE":
                # Immobile devant le carton : on ouvre les bras en grand
                # (pré-saisie) ; presaisie_ajustee : juste assez pour lui.
                c = self._colis_vise
                if self.cfg.presaisie_ajustee and c is not None:
                    r = self.manip.presaisir(Objet(c.position, self.cfg.largeur, self.cfg.profondeur,
                                                   self.cfg.hauteur, lacet=c.lacet),
                                             jeu=self.cfg.jeu_presaisie_m)
                else:
                    r = self.manip.presaisir()
                if not r.ok:
                    self._etat_accostage = "ECHEC"
                    self.stats["accostages_ratees"] += 1
                    return
                self._phase, self._t_accostage = "PRESAISIE", self._horloge()
                self.stats["presaisies"] = self.stats.get("presaisies", 0) + 1
            elif self._phase_avant_stab == "INSERTION" and self._posture_prise is not None:
                # Arrêté à la pose de prise : se pencher ou plier les jambes,
                # base immobile (la marche refuse de marcher penchée).
                t, a = self._posture_prise
                r = self.loco.posture(t, a)
                if not r.ok:
                    self._journal(f"prise : {r.reason}")
                    self.raison_echec = r.reason or ""
                    self._etat_accostage = "ECHEC"
                    self.stats["accostages_ratees"] += 1
                    return
                self._phase, self._t_posture = "POSTURE_PRISE", self._horloge()
            elif self._phase_avant_stab == "INSERTION":
                self._arrivee_insertion()
            else:
                self._phase = self._phase_avant_stab
                self._accoste = True
                self._etat_accostage = "ARRIVE"
            return
        if self._phase == "POSTURE_PRISE" and self._etat_accostage == "EN_ROUTE":
            self.loco.halt()
            if getattr(self.loco, "posture_atteinte", True):
                # La prise se calcule sur la taille MESURÉE (_planifier), pas
                # sur la consigne : la marche ne la suit qu'en partie.
                t, a = self._posture_prise
                mesure = getattr(self.manip, "tangage_taille", None)
                self._journal(f"prise : posture atteinte (torse demandé {math.degrees(t):.1f}°"
                              + (f", mesuré {math.degrees(mesure):.1f}°" if mesure is not None else "")
                              + f" ; bassin abaissé de {100 * a:.1f} cm)")
                self._arrivee_insertion()
            elif self._horloge() - self._t_posture > self.cfg.delai_accostage_s:
                self.raison_echec = "posture de prise non atteinte"
                self._etat_accostage = "ECHEC"
                self.stats["accostages_ratees"] += 1
            return
        if self._phase == "REDRESSEMENT":
            self.loco.halt()
            if self._horloge() - self._t_posture > self.cfg.delai_accostage_s:
                self.raison_echec = "redressement non atteint : on ne marche que droit"
                self._journal(f"redressement : {self.raison_echec}")
                self._phase, self._redressement = "ECHEC", None
                return
            if getattr(self.manip, "tangage_en_cours", False):
                return
            if not getattr(self.loco, "penche", False):
                # Droit : le départ mis de côté, sans perdre ce que l'appelant
                # a préparé après lui (accoster : colis visé, insertion).
                self._phase = None
                dest, accostage, poste_depose = self._redressement
                garde = (self._insertion, self._colis_vise, self._observation_requise,
                         self._realignements)
                self._redressement = None
                ok, raison = self._partir(dest, accostage, poste_depose)
                (self._insertion, self._colis_vise, self._observation_requise,
                 self._realignements) = garde
                if not ok:
                    self._journal(f"départ après le redressement : {raison}")
                return
            if getattr(self.loco, "posture_atteinte", True):
                ok, raison = self._redresser()
                if not ok:
                    self.raison_echec = raison
                    self._journal(f"redressement : {raison}")
                    self._phase = "ECHEC"
            return
        if self._depose_basse is not None:
            # Jambes pliées pour un plateau bas : on pose une fois le bassin
            # descendu.
            self.loco.halt()
            if getattr(self.loco, "posture_atteinte", True):
                h, self._depose_basse = self._depose_basse, None
                r = self.manip.poser(hauteur_surface=h)
                if not r.ok:
                    self._journal(f"dépose : {r.reason}")
            return
        if self._phase == "PRESAISIE" and self._etat_accostage == "EN_ROUTE":
            if self.manip.etat is Etat.PRET:           # bras grands ouverts
                if self._reouverture:                  # rouverts pour le carton revu
                    self._reouverture = False
                    self._lancer_insertion()
                elif self._observation_requise and self._colis_vise is not None:
                    self._debut_observation()
                else:
                    self._lancer_insertion()
            elif self._horloge() - self._t_accostage > self.cfg.delai_accostage_s:
                self._etat_accostage = "ECHEC"
                self.stats["accostages_ratees"] += 1
            return
        if self._phase == "OBSERVATION" and self._etat_accostage == "EN_ROUTE":
            self.loco.halt()
            self._observer()
            return
        if self._phase == "CONTROLE" and self._etat_accostage == "EN_ROUTE":
            self.loco.halt()
            self._controler()
            return
        if self._phase not in ("ACCOSTAGE", "INSERTION", "RECUL") \
                or self._etat_accostage != "EN_ROUTE":
            return
        if self._phase == "RECUL" and self._horloge() < self._liberation_jusqua:
            self.loco.halt()                  # mains en train de lâcher
            self._t_accostage = self._horloge()
            return
        etat = self._pas_accostage()
        if etat == "ARRIVE" and self._phase == "RECUL":
            # Dégagé : bras au port ; déjà au port après la masse de référence
            # reposée, sa calibration en attente du recalage du cap (gardée).
            if self.manip.etat is Etat.LIBRE and getattr(self.manip, "cap_a_recaler", None) is None:
                self.manip.reinitialiser()
            self._lancer_nav()
        elif etat == "ARRIVE":
            # Arrivé : d'abord s'immobiliser, ensuite seulement bouger les
            # bras (voir ConfigFacade, stabilisation).
            ouvrir = self._phase == "ACCOSTAGE" and self._insertion is not None
            self._stabiliser("PRESAISIE" if ouvrir else "ARRIVE")
        elif etat in ("ECHEC", "BLOQUE"):
            self._etat_accostage = "ECHEC"
            self.stats["accostages_ratees"] += 1
            if etat == "BLOQUE":
                # Collé à quelque chose : la prochaine sortie commence par un
                # recul, au lieu de repartir droit dans l'obstacle.
                self._accoste = True

    def _lancer_insertion(self) -> None:
        """Avance lente, bras ouverts, jusqu'à la pose de prise."""
        self._phase, self._cible = "INSERTION", self._insertion
        self._vmax = self.cfg.v_insertion
        self._t_accostage = self._horloge()
        p = self._pose()
        self._d0 = math.hypot(self._cible.x - p.x, self._cible.y - p.y)

    def _debut_observation(self) -> None:
        """Robot immobile, bras ouverts : on revoit le carton (voir
        ConfigFacade, observation). Seules comptent les images prises après
        cet instant."""
        t, p = self._horloge(), self._pose()
        self._phase = "OBSERVATION"
        self._obs = {"debut": t, "t0": t, "pose": (p.x, p.y), "images": [], "appel": -math.inf,
                     "image_prec": None, "lues": 0, "rejets": []}
        self._observe = None
        self.veut_percevoir = True
        self.loco.halt()

    def _arrivee_insertion(self) -> None:
        """Arrivé à la pose de prise, robot immobile : le carton revu avant la
        prise (ConfigFacade, contrôle avant la prise), ou arrivé, comme avant,
        sans caméra de profondeur ni carton observé."""
        self._accoste = True
        service = getattr(self.percep, "perception", self.percep)
        if self.cfg.controle_avant_prise and self._observation_requise \
                and self._observe is not None and hasattr(service, "nuage_image"):
            self._phase = "CONTROLE"
            self._ctl = {"debut": self._horloge(), "appel": -math.inf, "image_prec": None, "lues": 0,
                         "images": [], "rejets": []}
            self.veut_percevoir = True
            self.loco.halt()
            return
        self._phase, self._etat_accostage = "INSERTION", "ARRIVE"

    def _points_de_pres(self, v: Colis):
        """(points du monde N × 3, leur nombre avant d'en garder au plus 6000,
        instant de l'image en s) des pixels de la couleur du carton `v` dont
        le point 3D tombe autour de sa place (ConfigFacade, marge_controle_m),
        dans l'image de profondeur courante ; (None, 0, None) sans image."""
        cfg = self.cfg
        service = getattr(self.percep, "perception", self.percep)
        im = service.nuage_image(FRAME_WORLD)
        if im is None:
            return None, 0, None
        rgb, pts, _, t_ns = im
        u = np.array([math.cos(v.lacet), math.sin(v.lacet)])     # sa profondeur
        q = pts[..., :2] - np.asarray(v.position[:2], dtype=float)
        dz = pts[..., 2] - v.position[2]
        with np.errstate(invalid="ignore"):
            pres = (np.abs(q @ u) <= cfg.profondeur / 2 + cfg.marge_controle_m) \
                & (np.abs(q @ np.array([-u[1], u[0]])) <= cfg.largeur / 2 + cfg.marge_controle_m) \
                & (dz > 0.01 - cfg.hauteur / 2) & (dz < cfg.hauteur / 2 + 0.03)
        garde = pres & masque_couleur(rgb, v.couleur, cfg.saturation_controle_min)
        n = int(garde.sum())
        return pts[garde][::max(1, n // 6000)], n, (t_ns / 1e9 if t_ns else self._horloge())

    def _revoir_de_pres(self, v: Colis) -> Tuple[Optional[Colis], Optional[float], str]:
        """Le carton `v`, observé à la pose d'attente, revu de la pose de
        prise SANS détecteur (voir ConfigFacade, contrôle avant la prise) :
        les pixels de sa couleur dont le point 3D tombe autour de sa place
        observée, la boîte ajustée à ces points depuis le bord du fond de son
        dessus (le bord avant sort de l'image par le bas). Rend (le carton
        revu, ou None ; instant de l'image en s, ou None sans image ;
        pourquoi il n'est pas revu)."""
        cfg = self.cfg
        nuage, n, t_img = self._points_de_pres(v)
        if t_img is None:
            return None, None, "pas d'image de profondeur"
        if n < cfg.points_controle_min:
            return None, t_img, (f"{n} point(s) {v.couleur} à sa place, à "
                                 f"{100 * cfg.marge_controle_m:.0f} cm près (au moins "
                                 f"{cfg.points_controle_min})")
        p = self._pose()
        vers = np.array([p.x - v.position[0], p.y - v.position[1], 0.0])
        b = ajuster_boite(nuage, (cfg.largeur, cfg.profondeur, cfg.hauteur), vers, bord="fond")
        if b is None:
            return None, t_img, f"{n} point(s) {v.couleur} à sa place, aucune boîte ajustée"
        if b.residu_m > cfg.residu_max_m:
            return None, t_img, (f"résidu de l'ajustement {100 * b.residu_m:.1f} cm (au plus "
                                 f"{100 * cfg.residu_max_m:.1f})")
        if b.vues[1] < cfg.largeur - 2 * cfg.tol_controle_m:
            return None, t_img, (f"dessus vu sur {100 * b.vues[1]:.0f} cm de large, pour "
                                 f"{100 * cfg.largeur:.0f} : coupé sur le côté")
        vu = (f"dessus vu de près sur {100 * b.vues[1]:.0f} × {100 * b.vues[0]:.0f} cm, "
              f"{n} points {v.couleur}")
        return Colis(v.couleur, tuple(float(c) for c in b.centre), v.confiance, b.lacet,
                     "", vu), t_img, ""

    def _controler(self) -> None:
        """Un pas du contrôle avant la prise : une image de plus, neuve et
        prise après l'arrêt ; le carton revu de près (_revoir_de_pres)
        comparé à celui de l'observation."""
        cfg, o, v = self.cfg, self._ctl, self._observe
        t = self._horloge()
        if t - o["debut"] > cfg.controle_max_s:
            self.raison_echec = (
                f"carton {v.couleur} pas revu à la pose de prise en {cfg.controle_max_s:g} s : "
                f"{o['lues']} image(s) neuve(s), {len(o['images'])} retenue(s)"
                + (f", images écartées : {self._regrouper(o['rejets'])}" if o["rejets"] else "")
                + " — pas de prise à l'aveugle")
            self._journal(self.raison_echec + ", nouvel accostage")
            self.stats["controles_rates"] = self.stats.get("controles_rates", 0) + 1
            self._ctl, self.veut_percevoir = None, False
            self._etat_accostage = "ECHEC"
            self.stats["accostages_ratees"] += 1
            return
        if t - o["appel"] < cfg.intervalle_observation_s:
            return
        o["appel"] = t
        n, t_img, pourquoi = self._revoir_de_pres(v)
        if t_img is None or t_img <= o["debut"] or t_img == o["image_prec"]:
            return                         # pas d'image, d'avant l'arrêt, ou déjà lue
        o["image_prec"] = t_img
        o["lues"] += 1
        if n is None:
            o["rejets"].append((o["lues"], pourquoi))
            return
        o["images"].append(n)
        if len(o["images"]) < cfg.images_controle:
            return
        images = o["images"]
        centre = tuple(float(np.mean([c.position[k] for c in images])) for k in range(3))
        l0 = images[0].lacet
        lacet = l0 + float(np.mean([self._demi_tour(c.lacet - l0) for c in images]))
        bouge = math.dist(centre[:2], v.position[:2])
        tourne = abs(math.degrees(self._demi_tour(lacet - v.lacet)))
        self._ctl, self.veut_percevoir = None, False
        self.stats["controles"] = self.stats.get("controles", 0) + 1
        vu = (f"à {100 * bouge:.1f} cm et {tourne:.1f}° de l'observation ({len(images)} images "
              f"après l'arrêt, {images[-1].vu})")
        if bouge <= cfg.tol_controle_m and tourne <= cfg.tol_controle_deg:
            self._journal(f"carton {v.couleur} revu à la pose de prise, avant de fermer : {vu}")
            self._phase, self._etat_accostage = "INSERTION", "ARRIVE"
            return
        self.stats["cartons_pousses"] = self.stats.get("cartons_pousses", 0) + 1
        self._journal(f"carton {v.couleur} POUSSÉ pendant l'insertion : revu à la pose de prise "
                      f"{vu} (au plus {100 * cfg.tol_controle_m:g} cm et "
                      f"{cfg.tol_controle_deg:g}°) — pas de prise à l'aveugle")
        if self._realignements >= cfg.realignements_max:
            self._journal(f"carton {v.couleur} : {self._realignements} réalignement(s) déjà — "
                          f"nouvel accostage")
            self._etat_accostage = "ECHEC"
            self.stats["accostages_ratees"] += 1
            return
        obs = Colis(v.couleur, centre, v.confiance, lacet, "", f"revu à la pose de prise : {vu}")
        # La pose d'attente sur le cap mesuré ici s'il est à tol_cap_prise_deg près
        # du cap de prise ; au-delà, face à la table : jamais un cap qui garderait,
        # et cumulerait, l'erreur de la marche.
        cap_mesure = self._pose().cap
        de_travers = abs(math.degrees(_angle(cap_mesure - self.cap_prise))) > cfg.tol_cap_prise_deg
        cible, raison = self._cible_prise(centre, cap=self._cap_insertion(cap_mesure, de_travers,
                                                                          lacet))
        if cible is None:
            self._journal(f"carton {v.couleur} revu : {raison}")
            self._etat_accostage = "ECHEC"
            self.stats["accostages_ratees"] += 1
            return
        # Recul à la pose d'attente devant le carton revu (bras ouverts,
        # lentement), puis le revoir en entier (observation) avant d'insérer.
        self._realignements += 1
        c, s_ = math.cos(cible.cap), math.sin(cible.cap)
        ri, _ = self._recul_attente(obs, cible)
        self._colis_vise, self._insertion, self._observe = obs, cible, None
        self._cible = Pose2D(cible.x - ri * c, cible.y - ri * s_, cible.cap)
        self._phase, self._vmax = "ACCOSTAGE", cfg.v_insertion
        self._t_accostage = self._horloge()
        p = self._pose()
        self._d0 = math.hypot(self._cible.x - p.x, self._cible.y - p.y)
        self.stats["realignements"] = self.stats.get("realignements", 0) + 1
        self._journal(f"carton {v.couleur} : recul à la pose d'attente, nouvelle observation "
                      f"(réalignement {self._realignements}/{cfg.realignements_max})")

    def _cap_insertion(self, cap_mesure: float, de_travers: bool, lacet: float) -> float:
        """Cap de la pose de prise : face à la table si le robot est de
        travers, sinon celui qu'il a (mesuré). Accostage face au colis
        (accoster(aligner_sur_colis=True), la masse de référence d'une
        calibration reprise) : face au colis revu, ses faces en travers des
        mains, s'il est à tol_cap_prise_deg près du cap de prise ; les deux
        bras alors symétriques (ManipulationService.cap_a_recaler)."""
        if de_travers:
            return self.cap_prise
        if self._aligner_sur_colis:
            face = self.cap_prise + self._demi_tour(lacet - self.cap_prise)
            if abs(math.degrees(face - self.cap_prise)) <= self.cfg.tol_cap_prise_deg:
                return face
        return cap_mesure

    @staticmethod
    def _demi_tour(a: float) -> float:
        """Écart de lacet ramené dans [-π/2, π/2[ : une boîte retournée d'un
        demi-tour est la même boîte."""
        return (a + math.pi / 2) % math.pi - math.pi / 2

    def _dispersion(self, images: List[Colis]) -> Tuple[float, float]:
        """Plus grands écarts, deux à deux, entre les boîtes de ces images :
        centre (m) et lacet (degrés)."""
        de, dl = 0.0, 0.0
        for i, a in enumerate(images):
            for b in images[i + 1:]:
                de = max(de, math.dist(a.position, b.position))
                dl = max(dl, abs(math.degrees(self._demi_tour(a.lacet - b.lacet))))
        return de, dl

    def _observer(self) -> None:
        """Un pas de l'observation : une image de plus, si elle est neuve et
        prise après l'arrêt ; fin quand les dernières s'accordent."""
        cfg, o, v = self.cfg, self._obs, self._colis_vise
        t, p = self._horloge(), self._pose()
        if math.hypot(p.x - o["pose"][0], p.y - o["pose"][1]) > cfg.derive_stable_m:
            # La base a bougé : les images d'avant ne comptent plus.
            o.update(t0=t, pose=(p.x, p.y), images=[])
        if t - o["debut"] > cfg.observation_max_s:
            self._echec_observation()
            return
        if t - o["appel"] < cfg.intervalle_observation_s:
            return
        o["appel"] = t
        vus = self.chercher(v.couleur, fusion=False)
        t_img = self.instant_image
        if t_img <= o["t0"] or t_img == o["image_prec"]:
            return                         # image d'avant l'arrêt, ou déjà lue
        o["image_prec"] = t_img
        o["lues"] += 1
        ref = o["images"][-1] if o["images"] else v
        proches = [c for c in vus if math.dist(c.position[:2], ref.position[:2])
                   < cfg.correction_visee_max_m]
        if not proches:
            o["rejets"].append((o["lues"], self._pourquoi_pas_vu(v.couleur, ref, vus)))
            return
        n = min(proches, key=lambda c: math.dist(c.position[:2], ref.position[:2]))
        if n.mal_vu:
            o["rejets"].append((o["lues"], f"mal vu : {n.mal_vu}"))
            return
        o["images"] = (o["images"] + [n])[-cfg.images_observation:]
        if len(o["images"]) < cfg.images_observation:
            return
        de, dl = self._dispersion(o["images"])
        if de < cfg.tol_observation_m and dl < cfg.tol_observation_deg:
            self._fin_observation(o["images"], de, dl)

    def _detection_attendue(self, dets: List[dict], position) -> dict:
        """Parmi les détections d'une image (PerceptionCouleur.diagnostic),
        celle du carton attendu en `position` : dont le cadre est le plus près
        de sa projection dans l'image ; sans modèle de caméra, la plus sûre."""
        projeter = getattr(getattr(self.percep, "perception", self.percep), "projeter", None)
        vue = projeter(np.asarray([position], dtype=float)) if projeter else None
        if vue is None or not (vue[1][0] > 0):
            return dets[0]
        u, v = vue[0][0]

        def ecart(e):
            x, y, w, h = e["bbox"]
            return math.hypot(max(x - u, 0.0, u - x - w), max(y - v, 0.0, v - y - h))
        return min(dets, key=ecart)

    def _pourquoi_pas_vu(self, couleur: str, ref: Colis, vus: List[Colis]) -> str:
        """Pourquoi cette image d'observation ne donne pas le carton : la
        raison exacte, d'après ce que la recherche a vu et écarté."""
        cfg = self.cfg
        if vus:
            loin = min(math.dist(c.position[:2], ref.position[:2]) for c in vus)
            return (f"carton {couleur} vu à {100 * loin:.0f} cm de l'attendu (au plus "
                    f"{100 * cfg.correction_visee_max_m:.0f})")
        dg = getattr(self.percep, "diagnostic", None)
        if not isinstance(dg, dict):
            return f"aucune détection {couleur} rendue"
        dets = dg.get("detections") or []
        if not dets:
            raisons = dg.get("raisons") or []
            return "aucune détection" + (f" ({'; '.join(raisons)})" if raisons else "")
        return self._decrire_detection(self._detection_attendue(dets, ref.position), couleur)

    def _decrire_detection(self, e: dict, couleur: str) -> str:
        """Une détection de PerceptionCouleur.diagnostic, et pourquoi elle ne
        donne pas un colis `couleur` (ou « gardée »)."""
        pourquoi = (f"écartée : {e['rejet']}" if e.get("rejet") else
                    self.filtrees.get(tuple(e["bbox"])) or
                    (f"couleur lue : {e.get('couleur') or 'pas franche'} ({e.get('mesure', '')})"
                     if e.get("couleur") != couleur else
                     f"gardée, {couleur}, " + (f"vue en {e['position']}" if e.get("position")
                                               else "sans position 3D")))
        cadre = f"{100 * e.get('part_image', 0.0):.0f} % de l'image"
        if 0 < len(e.get("bords") or ()) < 4:
            cadre += f", coupée par le bord {', '.join(e['bords'])}"
        return f"détection {e['confiance']:.2f} ({cadre}) {pourquoi}"

    def detections_vues(self, couleur: str) -> str:
        """Ce qu'a vu la dernière recherche (chercher) : chaque détection de
        l'image, avec la raison pour laquelle elle ne donne pas de colis
        `couleur` ; ou pourquoi il n'y en a aucune. Pour dire au journal
        pourquoi un objet attendu n'est « pas vu », jamais un échec muet."""
        dg = getattr(self.percep, "diagnostic", None)
        if not isinstance(dg, dict):
            return "aucun diagnostic de la perception"
        if not dg.get("image", True):
            return "aucune image de la caméra"
        dets = dg.get("detections") or []
        if not dets:
            raisons = dg.get("raisons") or []
            return "aucune détection" + (f" ({'; '.join(raisons)})" if raisons else "")
        return f"{len(dets)} détection(s) : " + " ; ".join(
            self._decrire_detection(e, couleur) for e in dets)

    @staticmethod
    def _regrouper(rejets: List[Tuple[int, str]]) -> str:
        """« n°1–30 : raison ; n°31 : autre » : les raisons, image par image,
        les images consécutives de même raison regroupées."""
        groupes: List[list] = []
        for i, r in rejets:
            if groupes and groupes[-1][2] == r and groupes[-1][1] == i - 1:
                groupes[-1][1] = i
            else:
                groupes.append([i, i, r])
        return "; ".join(f"n°{a}{f'–{b}' if b != a else ''} : {r}" for a, b, r in groupes)

    def _echec_observation(self) -> None:
        o, v = self._obs, self._colis_vise
        de, dl = self._dispersion(o["images"]) if len(o["images"]) > 1 else (0.0, 0.0)
        self._journal(f"carton {v.couleur} pas revu de façon cohérente après l'arrêt en "
                      f"{self.cfg.observation_max_s:.0f} s : {o['lues']} image(s) neuve(s), "
                      f"{len(o['images'])} retenue(s) (écart max {100 * de:.1f} cm, {dl:.1f}°)"
                      + (f", images écartées : {self._regrouper(o['rejets'])}" if o["rejets"]
                         else "")
                      + " — pas de prise, nouvel accostage")
        self.stats["observations_ratees"] = self.stats.get("observations_ratees", 0) + 1
        self._obs, self.veut_percevoir = None, False
        self._etat_accostage = "ECHEC"
        self.stats["accostages_ratees"] += 1

    def _fin_observation(self, images: List[Colis], de: float, dl: float) -> None:
        """Les images s'accordent : le carton revu devient celui de la prise ;
        la cible suit, et s'il a trop bougé, le robot se réaligne."""
        cfg, v = self.cfg, self._colis_vise
        n = len(images)
        if self._obs["rejets"]:
            self._journal(f"carton {v.couleur} revu après l'arrêt, images écartées en chemin : "
                          f"{self._regrouper(self._obs['rejets'])}")
        centre = tuple(float(np.mean([c.position[k] for c in images])) for k in range(3))
        l0 = images[0].lacet
        lacet = l0 + float(np.mean([self._demi_tour(c.lacet - l0) for c in images]))
        vu = (f"centre ({centre[0]:.3f}, {centre[1]:.3f}, {centre[2]:.3f}), lacet "
              f"{math.degrees(lacet):+.1f}°, {n} images prises après l'arrêt (écart max "
              f"{100 * de:.1f} cm, {dl:.1f}°)")
        obs = Colis(v.couleur, centre, max(c.confiance for c in images), lacet, "", vu)
        bouge = math.dist(centre[:2], v.position[:2])
        tourne = abs(math.degrees(self._demi_tour(lacet - v.lacet)))
        self._obs, self.veut_percevoir = None, False
        self.stats["observations"] = self.stats.get("observations", 0) + 1
        if bouge > cfg.tol_observation_m or tourne > cfg.tol_observation_deg:
            self.stats["cartons_bouges"] = self.stats.get("cartons_bouges", 0) + 1
            self._journal(f"carton {v.couleur} a BOUGÉ de {100 * bouge:.1f} cm et {tourne:.1f}° "
                          f"depuis la dernière estimation ({v.vu or 'détection'}) — prise sur "
                          f"la nouvelle : {vu}")
        # Le milieu des mains sur le centre du carton revu, le long du cap que le
        # robot a vraiment (mesuré, immobile), celui de l'insertion. Essai GPU du
        # 4 décembre 2026, 19 h 59 : cap de 86,2 à 87,5° à la pose d'attente pour
        # un cap de prise de 90° ; la pose de prise comptée sur 90°, les mains
        # finissaient 0,9 à 1,7 cm à droite de son centre, la main gauche contre
        # sa face (test_insertion_1959). Ce cap à tol_cap_prise_deg près du cap de
        # prise seulement : au-delà, réalignement face à la table.
        cap_mesure = self._pose().cap
        de_travers = abs(math.degrees(_angle(cap_mesure - self.cap_prise))) > cfg.tol_cap_prise_deg
        cible, raison = self._cible_prise(centre, cap=self._cap_insertion(cap_mesure, de_travers,
                                                                          lacet))
        if cible is None:
            self._journal(f"carton {v.couleur} revu : {raison}")
            self._etat_accostage = "ECHEC"
            self.stats["accostages_ratees"] += 1
            return
        # Réaligné si le CARTON a bougé (sa cible d'avant, à la même distance, le
        # long du même cap) : le cap mesuré ne change que la ligne d'insertion ;
        # ou si le robot est de travers.
        d = math.hypot(cible.x - centre[0], cible.y - centre[1])
        decalage = math.hypot(cible.x - (v.position[0] - d * math.cos(cible.cap)),
                              cible.y - (v.position[1] - d * math.sin(cible.cap)))
        self._colis_vise, self._insertion = obs, cible
        if decalage > cfg.tol_realignement_m or de_travers:
            if self._realignements >= cfg.realignements_max:
                self._journal(f"carton {v.couleur} : "
                              + (f"robot de travers, cap {math.degrees(cap_mesure):.1f}° pour un "
                                 f"cap de prise de {math.degrees(self.cap_prise):.1f}° (au plus "
                                 f"{cfg.tol_cap_prise_deg:g}°)" if de_travers else
                                 f"cible déplacée de {100 * decalage:.1f} cm")
                              + f" après {self._realignements} réalignement(s) — nouvel accostage")
                self._etat_accostage = "ECHEC"
                self.stats["accostages_ratees"] += 1
                return
            # Se replacer devant le carton revu (bras ouverts, lentement),
            # puis le regarder de nouveau.
            self._realignements += 1
            c, s = math.cos(cible.cap), math.sin(cible.cap)
            ri, _ = self._recul_attente(obs, cible)
            self._cible = Pose2D(cible.x - ri * c, cible.y - ri * s, cible.cap)
            self._phase, self._vmax = "ACCOSTAGE", cfg.v_insertion
            self._t_accostage = self._horloge()
            p = self._pose()
            self._d0 = math.hypot(self._cible.x - p.x, self._cible.y - p.y)
            self.stats["realignements"] = self.stats.get("realignements", 0) + 1
            if de_travers:
                self.stats["realignements_cap"] = self.stats.get("realignements_cap", 0) + 1
            self._journal(f"carton {v.couleur} : "
                          + (f"robot de travers, cap {math.degrees(cap_mesure):.1f}° pour un cap "
                             f"de prise de {math.degrees(self.cap_prise):.1f}° (au plus "
                             f"{cfg.tol_cap_prise_deg:g}°)"
                             if de_travers else f"cible déplacée de {100 * decalage:.1f} cm")
                          + f" — réalignement ({self._realignements}/{cfg.realignements_max})"
                          + (" face à la table" if de_travers else "")
                          + ", puis nouvelle observation")
            return
        if bouge <= cfg.tol_observation_m and tourne <= cfg.tol_observation_deg:
            self._journal(f"carton {v.couleur} revu après l'arrêt : {vu}, à {100 * bouge:.1f} cm "
                          f"et {tourne:.1f}° de la dernière estimation")
        self._observe = obs
        if cfg.presaisie_ajustee and getattr(self.manip, "etat", None) is Etat.PRET \
                and getattr(self.manip, "mesures", None) is not None:
            # Les bras ouverts pour LUI, tel qu'il vient d'être revu, du cap que le
            # robot a (presaisir les rouvre s'il le faut) : avant d'avancer.
            r = self.manip.presaisir(Objet(obs.position, cfg.largeur, cfg.profondeur, cfg.hauteur,
                                           lacet=obs.lacet), jeu=cfg.jeu_presaisie_m)
            if not r.ok:
                self._journal(f"carton {v.couleur} revu : {r.reason}")
                self._etat_accostage = "ECHEC"
                self.stats["accostages_ratees"] += 1
                return
            # Le carton entre les paumes MESURÉES : leur milieu décalé de `e` (vers
            # la gauche), la pose de prise l'est d'autant.
            e = float(getattr(self.manip, "milieu_paumes", 0.0) or 0.0)
            if abs(e) > 1e-3:
                ins = self._insertion
                self._insertion = Pose2D(ins.x + e * math.sin(ins.cap),
                                         ins.y - e * math.cos(ins.cap), ins.cap)
            if self.manip.etat is Etat.PRESAISIE:
                self._journal(f"carton {v.couleur} revu, lacet {math.degrees(obs.lacet):+.1f}° : "
                              f"bras rouverts pour lui avant l'insertion")
                self.stats["reouvertures"] = self.stats.get("reouvertures", 0) + 1
                self._phase, self._t_accostage, self._reouverture = \
                    "PRESAISIE", self._horloge(), True
                return
        self._lancer_insertion()

    def _viser(self) -> None:
        """Corrige la position latérale de la cible d'après une nouvelle
        détection, faite de face depuis la pré-pose (voir ConfigFacade,
        visée). Sans détection assez proche, la cible reste inchangée."""
        v = self._colis_vise
        vus = [c for c in self.chercher(v.couleur)
               if math.dist(c.position[:2], v.position[:2]) < self.cfg.correction_visee_max_m]
        if not vus:
            self.stats["visees_sans_detection"] = self.stats.get("visees_sans_detection", 0) + 1
            self._journal(f"visée : colis {v.couleur} pas revu de face — cible inchangée")
            return
        n = min(vus, key=lambda c: math.dist(c.position[:2], v.position[:2]))
        # On ne corrige que la composante latérale, perpendiculaire au cap de
        # prise : la profondeur, elle, est fixée par le bord de la table.
        lx, ly = -math.sin(self.cap_prise), math.cos(self.cap_prise)
        e = (n.position[0] - v.position[0]) * lx + (n.position[1] - v.position[1]) * ly
        dx, dy = e * lx, e * ly
        for nom in ("_insertion", "_cible"):
            q = getattr(self, nom)
            if q is not None:
                setattr(self, nom, Pose2D(q.x + dx, q.y + dy, q.cap))
        # Le carton, lui, prend la boîte revue (fusionnée), centre et lacet ;
        # sans boîte, la seule correction latérale.
        self._colis_vise = (Colis(v.couleur, n.position, n.confiance, n.lacet, n.mal_vu, n.vu)
                            if n.vu else Colis(v.couleur, (v.position[0] + dx, v.position[1] + dy,
                                                           v.position[2]), v.confiance))
        self.stats["visees"] = self.stats.get("visees", 0) + 1
        self._journal(f"visée : colis {v.couleur} revu de face — correction latérale "
                      f"{100 * e:+.1f} cm")

    def _stabiliser(self, ensuite: str) -> None:
        """Arrête la base et attend qu'elle soit immobile ; `ensuite` dit ce
        qui suivra (PRESAISIE ou ARRIVE)."""
        self.loco.halt()
        self._phase_avant_stab, self._apres_stab = self._phase, ensuite
        self._phase = "STABILISATION"
        t, p = self._horloge(), self._pose()
        self._t_stab0, self._ref_stab = t, (t, p.x, p.y)

    def _immobile(self) -> bool:
        """Vrai quand la base n'a pas bougé de plus de derive_stable_m depuis
        duree_stabilisation_s, ou au bout de stabilisation_max_s. Le temps
        d'arrêt dû à la sécurité ne compte pas dans cette attente : on
        attend que le passage soit libre."""
        cfg, t, p = self.cfg, self._horloge(), self._pose()
        t_ref, x_ref, y_ref = self._ref_stab
        if math.hypot(p.x - x_ref, p.y - y_ref) > cfg.derive_stable_m:
            self._ref_stab = (t, p.x, p.y)       # il bouge encore
            t_ref = t
        return (t - t_ref >= cfg.duree_stabilisation_s
                or t - self._t_stab0 >= cfg.stabilisation_max_s)

    def _pas_accostage(self) -> str:
        """Un pas du contrôleur d'accostage : vers self._cible, en ligne
        quasi droite, par consignes de vitesse au LocomotionService (donc
        sous le contrôle du gardien de proximité). Ne va jamais au-delà de
        la cible.

        Rend EN_ROUTE (y compris pendant une attente de sécurité), ARRIVE,
        BLOQUE (aucun progrès depuis delai_blocage_s) ou ECHEC (divergence,
        cible trop lointaine, délai dépassé, attente de sécurité trop
        longue)."""
        cfg, p, b = self.cfg, self._pose(), self._cible
        dxw, dyw = b.x - p.x, b.y - p.y
        c, s = math.cos(p.cap), math.sin(p.cap)
        ex, ey = c * dxw + s * dyw, -s * dxw + c * dyw     # repère du robot
        ecap = _angle(b.cap - p.cap)
        d = math.hypot(ex, ey)
        t = self._horloge()
        v = getattr(self.loco, "dernier_verdict", None)
        vx = self._franche(cfg.gain * ex, self._vmax) if abs(ex) > cfg.tol_position else 0.0
        vy = self._franche(cfg.gain * ey, self._vmax) if abs(ey) > cfg.tol_position else 0.0
        tol_cap = cfg.tol_cap_insertion if self._phase == "INSERTION" else cfg.tol_cap
        wz = self._franche(cfg.gain * ecap, cfg.w_max) if abs(ecap) > tol_cap else 0.0
        plus_grande = max(abs(vx), abs(vy), abs(wz))
        if v is not None and 0.0 < v.facteur < 1.0 \
                and 0.0 < plus_grande * v.facteur < self._bande_morte():
            # Le gardien ralentit la consigne sous la bande morte de la
            # marche : le robot ne bougerait pas. Attente de sécurité, pas
            # blocage (voir ConfigFacade.attente_securite_max_s).
            return self._attendre(v, d, t)
        self._attente_s, self._attente_signalee = 0.0, False
        if self._progres is None or self._progres[2] is not self._cible \
                or d < self._progres[0] - 0.01 \
                or (v is not None and v.facteur < 0.5):
            # Le robot avance, ou bien la sécurité le retient (personne
            # proche, vitesse réduite de plus de moitié) : ce n'est pas un
            # blocage, le délai repart de zéro.
            self._progres = (d, t, self._cible)
        elif t - self._progres[1] > cfg.delai_blocage_s and d > cfg.tol_position * 2:
            self.loco.halt()
            self._progres = None
            if self._phase in ("ACCOSTAGE", "INSERTION") and self._insertion is not None \
                    and d < cfg.tol_blocage_prise:
                # Presque arrivé devant le carton. Constaté sur RTX 5090 :
                # « BLOQUÉ à 0.05 m », la marche n'avançant plus par si
                # petits pas. Mains grandes ouvertes, il reste 10 cm de jeu
                # de chaque côté : on continue, et c'est la règle « entre
                # les mains » du service de manipulation qui décide si la
                # prise est possible.
                self.stats["arrivees_approchees"] = self.stats.get("arrivees_approchees", 0) + 1
                self._journal(f"accostage : {self._phase} arrêté à {100 * d:.0f} cm de la "
                              f"cible (devant {100 * ex:+.0f}, côté {100 * ey:+.0f} cm) — assez "
                              f"près, on continue")
                return "ARRIVE"
            self.stats["blocages"] = self.stats.get("blocages", 0) + 1
            self._journal(f"accostage BLOQUÉ ({self._phase}) à {d:.2f} m de la cible "
                          f"(devant {100 * ex:+.0f}, côté {100 * ey:+.0f} cm) — arrêt, "
                          f"pas d'insistance")
            return "BLOQUE"
        if d > self._d0 + cfg.marge_divergence or d > cfg.distance_max_accostage \
                or self._horloge() - self._t_accostage > cfg.delai_accostage_s:
            self.loco.halt()
            return "ECHEC"
        if vx == vy == wz == 0.0:
            self.loco.halt()
            return "ARRIVE"
        self.loco.set_velocity(vx, vy, wz)
        return "EN_ROUTE"

    def _bande_morte(self) -> float:
        """Vitesse sous laquelle la locomotion ne bouge plus : celle que
        déclare son adaptateur, sinon v_min (0.06 m/s)."""
        b = getattr(self.loco, "bande_morte", None)
        if isinstance(b, (int, float)) and math.isfinite(b) and b >= 0.0:
            return float(b)
        return self.cfg.v_min

    def _attendre(self, v, d: float, t: float) -> str:
        """Un pas d'attente de sécurité : robot à l'arrêt, en équilibre (la
        consigne n'est jamais remontée pour passer quand même), ni blocage
        ni délai d'accostage qui court ; au-delà de attente_securite_max_s,
        l'accostage échoue avec sa raison (raison_navigation())."""
        cfg = self.cfg
        self.loco.halt()
        self._progres = (d, t, self._cible)       # le délai de blocage repart à la reprise
        self._t_accostage += self._dt             # suspendu, comme sous un arrêt de sécurité
        self._attente_s += self._dt
        loin = (f"{v.distance:.1f}" if v.distance is not None and math.isfinite(v.distance)
                else "?")
        if not self._attente_signalee:
            self._attente_signalee = True
            self.stats["attentes_securite"] = self.stats.get("attentes_securite", 0) + 1
            self._journal(f"accostage ({self._phase}) : attente de sécurité — le gardien ralentit "
                          f"le robot (×{v.facteur:.2f}, personne à {loin} m) sous la bande "
                          f"morte de la marche ({self._bande_morte():.2f} m/s) : robot à l'arrêt")
        if self._attente_s <= cfg.attente_securite_max_s:
            return "EN_ROUTE"
        self.raison_echec = f"attente de sécurité trop longue : personne à {loin} m"
        self.stats["attentes_trop_longues"] = self.stats.get("attentes_trop_longues", 0) + 1
        self._journal(f"accostage ({self._phase}) : {self.raison_echec} ({self._attente_s:.0f} s, "
                      f"au plus {cfg.attente_securite_max_s:.0f}) — abandon")
        self._attente_s, self._attente_signalee = 0.0, False
        return "ECHEC"

    def raison_navigation(self) -> str:
        """Pourquoi le dernier déplacement a échoué, si la façade le sait
        ("" sinon) ; par exemple « attente de sécurité trop longue :
        personne à 1.8 m »."""
        return self.raison_echec

    # ---- manipulation -----------------------------------------------------
    def prendre(self, colis: Colis) -> Tuple[bool, str]:
        """Lance la prise du colis. Si la visée l'a revu de face, c'est sa
        position corrigée qui est transmise au service de manipulation."""
        if self._observation_requise:
            # Après un accostage de prise : seul compte le carton revu après
            # l'arrêt (voir ConfigFacade, observation), jamais une estimation
            # plus ancienne.
            if self._observe is None or self._observe.couleur != colis.couleur:
                self.stats["prises_sans_observation"] = \
                    self.stats.get("prises_sans_observation", 0) + 1
                return False, (f"prise refusée — carton {colis.couleur} pas revu après l'arrêt "
                               f"du robot (il faut {self.cfg.images_observation} images "
                               f"cohérentes)")
            colis = self._observe
        v = self._colis_vise
        if not self._observation_requise and v is not None and v.couleur == colis.couleur \
                and math.dist(v.position[:2], colis.position[:2]) < self.cfg.correction_visee_max_m:
            colis = v                    # position corrigée par la visée
        if colis.vu:
            self._journal(f"carton {colis.couleur} vu : {colis.vu}")
        if colis.mal_vu:
            self.stats["cartons_mal_vus"] = self.stats.get("cartons_mal_vus", 0) + 1
            return False, f"prise refusée — carton mal vu : {colis.mal_vu}"
        r = self.manip.prendre(Objet(colis.position, self.cfg.largeur,
                                     self.cfg.profondeur, self.cfg.hauteur, lacet=colis.lacet))
        return r.ok, r.reason or ""

    def calibrer_charge(self, colis: Colis, masse_kg: float,
                        enregistrer=None) -> Tuple[bool, str]:
        """Lance la calibration de charge (première mise en route) sur une
        masse de référence de `masse_kg`, posée par l'opérateur sur un
        emplacement libre d'une table que le site connaît (la table de prise) :
        accostée comme un carton (accoster), revue après l'arrêt, prise par
        la même prise, avec la même exemption du gardien
        (ManipulationService.calibrer_charge). Une personne qui approche
        arrête le robot, comme pendant toute prise. Mains pas alignées sur
        elle : l'OS la repose sans la peser, et la façade la reprend, face à
        elle (_suivre_calibration)."""
        if self._observation_requise and (self._observe is None
                                          or self._observe.couleur != colis.couleur):
            return False, (f"calibration de charge refusée — masse de référence pas revue après "
                           f"l'arrêt du robot (il faut {self.cfg.images_observation} images "
                           f"cohérentes)")
        if self._observation_requise:
            colis = self._observe
        r = self.manip.calibrer_charge(Objet(colis.position, self.cfg.largeur,
                                             self.cfg.profondeur, self.cfg.hauteur,
                                             lacet=colis.lacet), masse_kg, enregistrer=enregistrer)
        if r.ok:
            self._calibration = {"colis": colis, "masse_kg": masse_kg, "enregistrer": enregistrer,
                                 "accostage": False}
        return r.ok, r.reason or ""

    def _suivre_calibration(self) -> None:
        """La calibration de charge lancée par calibrer_charge, si l'OS la met
        en attente (ManipulationService.cap_a_recaler : mains pas alignées
        sur la masse de référence, reposée sans être pesée) : nouvel
        accostage de la masse, l'insertion face à elle (aligner_sur_colis),
        revue après l'arrêt et de près comme toute prise, puis reprise.
        Accostage ou reprise en échec : calibration abandonnée (gains d'avant
        gardés), mains ouvertes en grand."""
        cal = self._calibration
        cap = getattr(self.manip, "cap_a_recaler", None)
        if cal["accostage"]:
            if cap is None:
                self._calibration = None          # abandonnée ailleurs (reinitialiser)
                return
            nav = self.navigation()
            if nav == "EN_ROUTE":
                return
            cal["accostage"] = False
            ok, raison = (self.calibrer_charge(self._observe, cal["masse_kg"], cal["enregistrer"])
                          if nav == "ARRIVE" else
                          (False, "accostage en échec"
                           + (f" ({self.raison_echec})" if self.raison_echec else "")))
            if not ok:
                self._calibration = None
                self._journal(f"calibration de charge : reprise impossible — {raison}")
                self.reinitialiser_manipulation()
            return
        if cap is None:
            if self.manip.etat in (Etat.LIBRE, Etat.ECHEC):
                self._calibration = None          # finie, ou refusée par l'OS
            return
        if self.manip.etat is not Etat.LIBRE:
            return                                # masse encore en repose, bras au port ensuite
        self._journal(f"calibration de charge : masse de référence reposée sans être pesée, mains "
                      f"pas alignées sur elle (robot à {math.degrees(cap):+.1f}° d'elle) — nouvel "
                      f"accostage, face à elle, puis reprise")
        ok, raison = self.accoster(cal["colis"], aligner_sur_colis=True)
        if not ok:
            self._calibration = None
            self._journal(f"calibration de charge : nouvel accostage refusé — {raison}")
            self.reinitialiser_manipulation()
            return
        cal["accostage"] = True

    def _redresser(self) -> Tuple[bool, str]:
        """Revenir droit : le torse d'abord, l'objet tenu en place
        (changer_tangage), puis les jambes (changer_abaissement : l'objet
        suit le bassin) ; bras vides, la consigne droite de la marche."""
        tenu = self.manip.etat is Etat.TENU and getattr(self.manip, "_rigide", None) is not None
        t = getattr(self.manip, "tangage_taille", None) or 0.0
        if tenu and t > 1e-3:
            r = self.manip.changer_tangage(0.0)
        elif tenu:
            r = self.manip.changer_abaissement(0.0)
        else:
            r = self.loco.posture(0.0, 0.0)
        return r.ok, r.reason or ""

    def poser(self) -> Tuple[bool, str]:
        """Lance la dépose : sur le plateau si le robot est accosté à un
        poste qui en a un, sinon en relâchant le carton à hauteur de port
        (prise mesurée : à la hauteur de sa prise, par le geste vérifié de la
        repose ; à sa place si le robot y est encore).
        Plateau trop bas pour les bras debout : les jambes pliées d'abord
        (ManipulationService.abaissement_pour_deposer, consigne de posture
        de la marche), la dépose une fois le bassin descendu."""
        pd = self.postes_depose.get(self._poste_depose) if self._accoste else None
        if pd is not None and self.manip.etat is Etat.TENU \
                and getattr(self.manip, "mesures", None) is not None \
                and hasattr(self.manip, "abaissement_pour_deposer"):
            a, raison = self.manip.abaissement_pour_deposer(pd.hauteur)
            if a is None:
                return False, raison
            if a > 0.0:
                r = self.manip.changer_abaissement(a)
                if not r.ok:
                    return False, r.reason or ""
                self._journal(f"dépose : plateau à {pd.hauteur:.2f} m, {raison}")
                self._depose_basse = pd.hauteur
                return True, ""
        r = self.manip.poser(hauteur_surface=pd.hauteur if pd else None)
        return r.ok, r.reason or ""

    def reposer_colis(self) -> Tuple[bool, str]:
        """Rotation du carton confirmée à l'arrêt pendant le port
        (ManipulationService, revérifiée base arrêtée) : la navigation annulée,
        la base arrêtée, puis la repose sûre, là où il a été pris, sur sa table
        (poser(sur_sa_table=True) : chemin et ouverture vérifiés avant de
        bouger). Refusée, l'objet tenu, si le robot a quitté sa table : aucune
        table n'est connue sous les mains (jamais de marche sur une rotation
        confirmée)."""
        self.suspendre()
        r = self.manip.poser(sur_sa_table=True)
        return r.ok, r.reason or ""

    def manipulation(self) -> str:
        """État des bras vu par la logique de tri : LIBRE, TENU, ECHEC, ou
        EN_COURS pour tout état intermédiaire."""
        e = self.manip.etat
        if e is Etat.TENU and getattr(self.manip, "a_reposer", False):
            return "ECHEC"              # penché malgré la correction
        if e is Etat.TENU and not getattr(self.manip, "port_pret", True):
            # Marge du port pas encore jugée, ou resserrée avant le premier pas :
            # la prise n'est pas finie (trop lourd ici : reposé, puis ECHEC).
            return "EN_COURS"
        if e in (Etat.LIBRE, Etat.TENU, Etat.ECHEC):
            return e.name
        return "EN_COURS"

    def mains_vides(self) -> bool:
        """Le carton s'est échappé des mains au port (ManipulationService.mains_vides) :
        rien entre elles, on peut les rouvrir sans rien lâcher."""
        return self.manip.etat is Etat.ECHEC and bool(getattr(self.manip, "mains_vides", False))

    def raison_manipulation(self) -> str:
        """Pourquoi la dernière prise ou dépose a échoué ("" sinon)."""
        return getattr(self.manip, "raison", "") or ""

    def suspendre(self, au_contact: bool = False) -> None:
        """Un autre pilote prend la base : la façade cesse toute consigne.

        C'est le cas pendant l'évaluation d'un VLA (modèle
        vision-langage-action, un réseau de neurones qui commande le robot
        directement d'après l'image et une consigne). Pourquoi tout arrêter :
        avec deux pilotes sur la même base, la consigne sauterait de l'un à
        l'autre sans que personne ne l'ait décidé. La navigation est donc
        annulée, l'accostage abandonné, et la base mise à l'arrêt, en
        équilibre.

        au_contact : l'autre pilote a laissé le robot contre une table ; la
        prochaine sortie commencera par un recul, comme après un accostage."""
        self.nav.annuler()
        self._phase, self._etat_accostage, self._arret_a_faire = "NAV", "ARRIVE", False
        self._apres_nav, self._insertion, self._colis_vise = None, None, None
        self._obs, self._observe, self._observation_requise = None, None, False
        self.veut_percevoir = False
        self._accoste = self._accoste or au_contact
        self.loco.halt()

    def reprendre_bras(self) -> None:
        """À appeler quand un autre programme a commandé les bras (le VLA)
        et que ceux-ci sont revenus en posture de port : le service de
        manipulation repart de la posture réelle, sans saut de consigne."""
        self.manip.resynchroniser()

    def reinitialiser_manipulation(self) -> None:
        """Après une prise ratée : les mains s'ouvrent en grand, et le robot
        attend qu'elles aient lâché avant de reculer. Sinon, il emporterait
        le carton avec lui."""
        self.manip.reinitialiser(large=True)
        self._liberation_jusqua = self._horloge() + self.cfg.duree_liberation_s
        self._oublier()                    # nouvel essai : tout carton est à revoir

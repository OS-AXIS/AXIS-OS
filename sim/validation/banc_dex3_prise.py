"""
Banc statique de la prise Dex3-1 (test_isaac_w7_dex3_prise.py) : ce qui se
calcule sans Isaac Sim, vérifié par la CI (test/test_banc_dex3_prise.py) — où
vont les mains (prises A et A', dex3.PRISES), la cinématique inverse qui les y
met, les serrages essayés, l'essai de couple et sa lecture, le contrôle de
l'outil de couple, le choix entre A et A' (docs/validation_dex3.md, §7).

La condition de l'essai de 4 m : la prise retient, au-delà du couple de son
poids, au moins CRITERE fois la poussée d'un pas mesurée à 0,15 m/s
(POUSSEE_PAS_NM, docs/validation_port_carton.md §27.2), dans les deux sens, au
serrage que l'OS commande au port. Si A et A' passent, la plus grande marge.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Tuple

import numpy as np

from axis_os.hal.drivers.unitree_g1.dex3 import DEMI_PAUME_M, PriseDex3
from axis_os.services.manipulation.prise import ReglagesPrise

# Le carton de l'essai de 4 m (§27.2) : celui de T1, 0,5 kg. Son centre devant
# le bassin, à portée des deux prises (étude, §7 : marges aux butées ≥ 0,4 rad).
PROFONDEUR, LARGEUR, HAUTEUR = 0.20, 0.24, 0.20
MASSE_KG = 0.5
X_CARTON = 0.40
# Pose de garde du banc : bras écartés (roulis 0,8 rad), mains loin du carton
# posé ; les autres articulations des bras à 0.
GARDE = {"left_shoulder_pitch_joint": -0.30, "right_shoulder_pitch_joint": -0.30,
         "left_shoulder_roll_joint": 0.80, "right_shoulder_roll_joint": -0.80}
# Poussée d'un pas sur ce carton tenu en pendule, m × a × d à 0,15 m/s (§27.2).
POUSSEE_PAS_NM = 0.13
CRITERE = 2.0
# Serrage vrai par main essayé en plus de ceux de l'OS, pour comparer.
SERRAGE_VRAI_N = 12.0
# Prise A : le centre de la paume en contact, au-dessus du centre de gravité
# (la paume entière sur le flanc : de 0,6 à 9,4 cm au-dessus de lui).
HAUT_A_M = 0.05
# Prise C : le centre du trépied au milieu du carton en profondeur, 3 cm
# au-dessus de son centre de gravité (tenu en pendule) : le bout du pouce à
# 2 cm de la face avant, ceux des doigts à 6 cm de la face arrière et 4,4 cm
# sous le dessus (le majeur à mi-hauteur).
HAUT_C_M = 0.03
# Essai de couple : rampe, plafond, glissement (rotation du carton par rapport
# aux mains) ; levage avant l'essai.
RAMPE_NM_S = 0.10
COUPLE_MAX_NM = 1.5
GLISSEMENT_DEG = 1.0
RETOUR_S, REPOS_S = 1.0, 1.0
LEVAGE_M = 0.05
# Le carton levé, serrage gardé, TENUE_S de plus avant de juger la prise (essai
# du 9/12, 19 h 40, docs/validation_dex3.md §9.3) : tenu en pendule, il se
# balance au levage et s'arrête ; qui glisse continue. Tenu : il ne tourne plus
# de BALANCEMENT_DEG_S la dernière seconde, et il s'est arrêté à POSE_MAX_DEG au
# plus (au-delà, l'OS arrête le port pour le redresser, docs/validation_port_carton
# §23.3) ; l'essai de couple part de là.
TENUE_S = 2.0
BALANCEMENT_DEG_S = 0.5
POSE_MAX_DEG = 3.0
# Le bord avant de la paume Dex3-1, le seul relief de sa face (maillage) : de
# 4,1 à 4,94 cm le long de la paume ; la face avant du carton à 4,6 cm (A, D),
# une bande verticale de ~3 cm porte (docs/validation_dex3.md §10.2).
BANDE_PAUME_FIN_M = 0.0494
# Le niveau qui suit la séquence de l'OS (débat du 15/12) : il serre d'abord à
# force_serrage_n, lève à ce serrage (le carton tourne pendant le levage et
# s'arrête avec lui), puis serre au port, levé ; le banc, lui, levait au
# serrage final (niveaux_sequence_os).
NIVEAU_PORT_OS = "port, levé au serrage de prise"
# Outil de couple, contrôlé avant toute mesure : le carton posé sur son plateau,
# un couple croissant autour du même axe doit le faire basculer sur son arête à
# m g p / 2 (0,49 N·m), à OUTIL_TOLERANCE près ; sinon, aucune mesure n'est dite.
OUTIL_TOLERANCE = 0.20
OUTIL_BASCULE_DEG = 2.0
# Frottement des mains Dex3-1 au banc (aucune donnée du constructeur) : celui
# que l'OS suppose (ReglagesPrise.frottement_serrage), combiné au plus petit
# avec celui du carton. Option : 1,2, celui des paumes caoutchouc des bancs.
FROTTEMENT_MAINS = 0.8

COLONNES = ["t_s", "prise", "niveau", "phase", "couple_nm", "rotation_rel_deg", "rotation_carton_deg",
            # lacet commandé positif : main refermée ; ouverture positive :
            # main ouverte (les bouts s'écartent du flanc).
            "mains_tournees_deg", "lacet_commande_deg", "ouverture_main_g_deg",
            "ouverture_main_d_deg",
            "force_vraie_g_n", "force_vraie_d_n", "force_lue_g_n", "force_lue_d_n",
            "paume_g_n", "doigts_g_n", "pouce_g_n", "paume_d_n", "doigts_d_n", "pouce_d_n",
            "enfoncement_g_m", "enfoncement_d_m", "reserve_plafonds_nm", "carton_z_m",
            "refus_garde_fou",
            # Depuis l'essai du 9/12 (docs/validation_dex3.md §8) : la force de
            # chaque partie dans toutes les directions (les colonnes d'avant n'en
            # gardent que la composante normale aux flancs : un pouce qui
            # touche la face avant ou le dessus y valait 0) ; les points de
            # contact de chaque paume et leur étendue (un seul point
            # d'ancrage du frottement en deçà de 2,5 cm : lu dans la doc de
            # PhysX, démenti par son code, qui fait la seconde ancre dès 0,1 mm)
            # ; le couple des doigts, vrai (physique) et estimé (celui que
            # lirait l'OS).
            "paume_g_tot_n", "doigts_g_tot_n", "pouce_g_tot_n",
            "paume_d_tot_n", "doigts_d_tot_n", "pouce_d_tot_n",
            "points_paume_g", "points_paume_d", "etendue_paume_g_m", "etendue_paume_d_m",
            "couple_doigts_max_nm", "couple_doigts_estime_max_nm",
            # Relecture du 15/12 : PhysX ne met que la part normale dans
            # l'impulsion d'un point ; les colonnes *_tot_n valent donc la
            # normale. Le frottement de chaque partie, lui, est aux ancres du
            # rapport complet (vide : inconnu) : qui porte le poids, levé.
            "frottement_paume_g_n", "frottement_doigts_g_n", "frottement_pouce_g_n",
            "frottement_paume_d_n", "frottement_doigts_d_n", "frottement_pouce_d_n"]


def niveaux_serrage(r: ReglagesPrise, masse_kg: float = MASSE_KG) -> List[Tuple[str, str, float]]:
    """Les serrages essayés, (nom, grandeur, newtons par main) : « lu » se
    mesure comme l'OS lit le serrage (prise.force_au_contact), « vrai » au
    contact (Isaac Sim). Le plancher : le serrage que l'OS vise d'après le
    poids (facteur securite_serrage, μ frottement_serrage, plus
    marge_serrage_n), le moins qu'il commande ; le port : au plus
    serrage_bascule_max_n, ce que l'OS commande au port d'un carton tenu en
    pendule (le serrage contre le basculement de ce carton le dépasse), sauf
    si les plafonds des bras l'arrêtent avant (marge_plafonds_bascule_nm) ; et
    SERRAGE_VRAI_N vrais, pour comparer."""
    poids = 9.81 * masse_kg
    plancher = r.securite_serrage * poids / (2.0 * r.frottement_serrage) + r.marge_serrage_n
    return [("plancher", "lu", round(plancher, 2)),
            ("port", "lu", r.serrage_bascule_max_n),
            ("12 N vrais", "vrai", SERRAGE_VRAI_N)]


def cibles_contact(prise: PriseDex3, centre: np.ndarray, axes: np.ndarray,
                   dims: Tuple[float, float, float] = (PROFONDEUR, LARGEUR, HAUTEUR),
                   ecart_m: float = 0.0, lacet_rad: float = 0.0
                   ) -> Dict[str, Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Où va chaque main (repère du bassin) : {cote : (point de contact,
    normale de la paume vers le carton, direction des doigts)}. `centre` : le
    centre du carton ; `axes` : ses axes en colonnes (x sa profondeur, loin du
    robot ; y sa largeur, vers la gauche ; z en haut) ; `ecart_m` : le plan de
    contact de la prise (la face de la paume, ou prise.saillie_m au-delà) à
    cette distance du flanc (négatif : enfoncé, le serrage).
    A : le centre de la paume en contact HAUT_A_M au-dessus du centre de
    gravité, la face avant du carton à prise.face_avant_m le long de la paume
    (le pouce derrière elle). A' : la paume centrée sur le carton en
    profondeur, son axe prise.degagement_m au-dessus du dessus (le pouce
    au-dessus). C : le centre du trépied au milieu du carton en profondeur,
    HAUT_C_M au-dessus de son centre de gravité. `lacet_rad` (prises à face
    avant : A, D) : chaque main refermée d'autant en lacet, autour de la
    verticale qui passe par la bande de sa paume (le bord avant, le seul
    relief qui porte : docs/validation_dex3.md §10.2), les bouts des doigts
    vers le flanc."""
    p, l, h = dims
    ex, ey, ez = (np.asarray(axes, dtype=float)[:, k] for k in range(3))
    cx, cz = prise.contact_m
    if prise.face_avant_m is not None:
        avance, haut = -p / 2.0 + (cx - prise.face_avant_m), HAUT_A_M
    elif prise.degagement_m is not None:
        avance, haut = 0.0, h / 2.0 + prise.degagement_m + cz
    else:
        avance, haut = 0.0, HAUT_C_M
    sortie = {}
    for cote, signe in (("left", 1.0), ("right", -1.0)):
        cote_y = signe * (l / 2.0 + DEMI_PAUME_M + prise.saillie_m + ecart_m)
        point = np.asarray(centre, dtype=float) + avance * ex + cote_y * ey + haut * ez
        n, avant = -signe * ey, ex
        if lacet_rad:
            if prise.face_avant_m is None:
                raise ValueError(f"lacet : la prise {prise.nom} n'a pas de bande de paume au bord avant")
            k = np.cross(avant, n)
            k = k / np.linalg.norm(k)       # tourne les doigts vers la normale : vers le flanc
            kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
            r = np.eye(3) + math.sin(lacet_rad) * kx + (1.0 - math.cos(lacet_rad)) * kx @ kx
            pivot = point - (cx - (prise.face_avant_m + BANDE_PAUME_FIN_M) / 2.0) * avant
            point, n, avant = pivot + r @ (point - pivot), r @ n, r @ avant
        sortie[cote] = (point, n, avant)
    return sortie


def normale_paume(cote: str, rotation: np.ndarray) -> np.ndarray:
    """La normale de la face de la paume (vers ce qu'elle serre), d'après
    l'orientation du repère de la paume : -y à gauche, +y à droite."""
    return (-1.0 if cote == "left" else 1.0) * np.asarray(rotation)[:, 1]


def bras(cote: str) -> Tuple[str, ...]:
    """Les sept articulations d'un bras, de l'épaule au poignet."""
    return tuple(f"{cote}_{a}_joint" for a in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw",
                                                "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"))


def ik_main(chaine, cote: str, point: np.ndarray, normale: np.ndarray, avant: np.ndarray,
            depart: Mapping[str, float], marge_rad: float = 0.05, poids_axes: float = 0.15,
            tol_m: float = 0.002, tol_axes: float = 0.05, iterations: int = 300
            ) -> Tuple[Optional[Dict[str, float]], float]:
    """Les sept angles d'un bras qui mettent le point de contact de `chaine`
    en `point`, la normale de la paume le long de `normale` et les doigts le
    long de `avant` (repère du bassin) ; moindres carrés amortis, à
    `marge_rad` des butées de l'URDF, en partant de `depart` (les autres
    articulations y restent). Rend (angles, erreur de position en m) ; angles
    None si la main n'y arrive pas à `tol_m` et `tol_axes` près."""
    noms = bras(cote)
    q = {j: float(v) for j, v in depart.items()}
    for j in noms:
        q.setdefault(j, 0.0)
    cible = np.concatenate([point, poids_axes * np.asarray(normale, dtype=float),
                            poids_axes * np.asarray(avant, dtype=float)])

    def f(qq):
        pos, rot = chaine.pose(qq)
        return np.concatenate([pos, poids_axes * normale_paume(cote, rot), poids_axes * rot[:, 0]])

    for _ in range(iterations):
        y = f(q)
        e = cible - y
        if np.linalg.norm(e[:3]) < tol_m and np.linalg.norm(e[3:]) < poids_axes * tol_axes:
            return {j: q[j] for j in noms}, float(np.linalg.norm(e[:3]))
        jac = np.zeros((9, len(noms)))
        for i, j in enumerate(noms):
            q2 = dict(q)
            q2[j] += 1e-5
            jac[:, i] = (f(q2) - y) / 1e-5
        dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(9), e)
        for i, j in enumerate(noms):
            bas, haut = chaine.bornes[j]
            q[j] = min(haut - marge_rad, max(bas + marge_rad, q[j] + float(np.clip(dq[i], -0.2, 0.2))))
    return None, float(np.linalg.norm((cible - f(q))[:3]))


def angle_autour(avant: np.ndarray, apres: np.ndarray, axe: np.ndarray) -> float:
    """Rotation (rad) de l'orientation `avant` à `apres` (3 × 3, repère
    monde) autour de `axe` (unitaire) : le vecteur rotation de apres · avantᵀ
    projeté sur l'axe."""
    m = np.asarray(apres) @ np.asarray(avant).T
    a = math.acos(max(-1.0, min(1.0, (float(np.trace(m)) - 1.0) / 2.0)))
    v = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
    v = v / 2.0 if a < 1e-6 else v * (a / (2.0 * math.sin(a)))
    return float(v @ np.asarray(axe, dtype=float))


class EssaiCouple:
    """Le couple appliqué au carton tenu, autour de la ligne des mains : de 0,
    croissant de `rampe_nm_s` jusqu'au glissement (le carton a tourné de
    `seuil_deg` par rapport aux mains depuis le début de la rampe) ou jusqu'à
    `couple_max` ; puis ramené à 0 en `retour_s`, laissé `repos_s`, et de même
    dans l'autre sens. pas(t, rotation) rend le couple à appliquer (signé) ;
    `glissements` : {+1, -1 : couple au glissement, None s'il a tenu jusqu'à
    couple_max} ; `rotations` : rotation relative à la fin de chaque sens ;
    `au_repere` : la rotation quand le couple passe `couple_repere` (le
    critère, 2 poussées de pas) ; `residus` : ce qu'il en reste une fois le
    couple revenu à 0 (une prise souple tourne puis revient ; une prise qui
    glisse garde sa rotation). Le glissement reste jugé à `seuil_deg`.
    `seuils` : le seuil quasi statique de chaque sens, le plus petit de deux
    estimations : `debuts`, le couple où la rotation commence, couple montant
    (plus de `arret_deg_s`) ; `arrets`, celui où elle s'arrête, couple
    redescendant (moins de `arret_deg_s`). Débat du 15/12 : la rampe gonfle
    le chiffre au glissement (D au plancher tournait dès ~0,15 N·m pour 0,266
    au 1°) ; relecture du 15/12 : l'arrêt seul lisait ~0,02 N·m au-dessus du
    début, et un glissement qui oscille le trompait (0,274 pour 0,160) — d'où
    le plus petit des deux, chacun jugé sur l'étendue de la rotation sur 0,2 s
    (pas sur ses deux bouts). Sans rotation vue en montant, le couple au bout
    de la rampe ; tournant encore couple revenu à 0, 0."""

    def __init__(self, rampe_nm_s: float = RAMPE_NM_S, couple_max: float = COUPLE_MAX_NM,
                 seuil_deg: float = GLISSEMENT_DEG, retour_s: float = RETOUR_S,
                 repos_s: float = REPOS_S, couple_repere: float = CRITERE * POUSSEE_PAS_NM,
                 arret_deg_s: float = 0.05):
        self.rampe, self.couple_max = rampe_nm_s, couple_max
        self.seuil = math.radians(seuil_deg)
        self.retour_s, self.repos_s = retour_s, repos_s
        self.couple_repere = couple_repere
        self.sens, self.phase = 1, "repos"
        self.couple, self._t, self._t_phase, self._ref = 0.0, None, None, None
        self._depart_retour = 0.0
        self.glissements: Dict[int, Optional[float]] = {}
        self.rotations: Dict[int, float] = {}
        self.au_repere: Dict[int, float] = {}
        self.residus: Dict[int, float] = {}
        self.arret = math.radians(arret_deg_s)
        self.debuts: Dict[int, float] = {}
        self.arrets: Dict[int, float] = {}
        self.seuils: Dict[int, float] = {}
        self._recents: List[Tuple[float, float]] = []

    @property
    def fini(self) -> bool:
        return self.phase == "fini"

    def pas(self, t: float, rotation_rel: float) -> float:
        dt = 0.0 if self._t is None else max(0.0, t - self._t)
        self._t = t
        self._recents = [(tt, r) for tt, r in self._recents if t - tt <= 0.2] + [(t, rotation_rel)]
        if self._t_phase is None:
            self._t_phase = t
        if self.phase == "repos":
            if t - self._t_phase >= self.repos_s:
                self.phase, self._t_phase, self._ref = "monte", t, rotation_rel
            return 0.0
        if self.phase == "monte":
            vitesse = self._vitesse()
            if vitesse is not None and vitesse > self.arret and self.sens not in self.debuts:
                self.debuts[self.sens] = self.couple
            if self.couple >= self.couple_repere and self.sens not in self.au_repere:
                self.au_repere[self.sens] = rotation_rel - self._ref
            if abs(rotation_rel - self._ref) > self.seuil:
                self.glissements[self.sens] = self.couple
                self._vers_retour(t, rotation_rel)
            elif self.couple >= self.couple_max:
                self.glissements[self.sens] = None
                self._vers_retour(t, rotation_rel)
            else:
                self.couple = min(self.couple_max, self.couple + self.rampe * dt)
            return self.sens * self.couple
        if self.phase == "retour":
            part = min(1.0, (t - self._t_phase) / max(1e-9, self.retour_s))
            vitesse = self._vitesse()
            if vitesse is not None and vitesse < self.arret and self.sens not in self.arrets:
                self.arrets[self.sens] = self.couple
            self.couple = self._depart_retour * (1.0 - part)
            if part >= 1.0:
                self.arrets.setdefault(self.sens, 0.0)
                self.debuts.setdefault(self.sens, self._depart_retour)
                self.seuils[self.sens] = min(self.debuts[self.sens], self.arrets[self.sens])
                self.residus[self.sens] = rotation_rel - self._ref
                if self.sens == 1:
                    self.sens, self.phase, self._t_phase = -1, "repos", t
                else:
                    self.phase = "fini"
            return self.sens * self.couple if self.phase == "retour" else 0.0
        return 0.0

    def _vitesse(self) -> Optional[float]:
        """L'étendue de la rotation sur les 0,2 dernières secondes, par
        seconde (rad/s) ; None tant qu'elles ne couvrent pas 0,15 s."""
        duree = self._recents[-1][0] - self._recents[0][0]
        if duree < 0.15:
            return None
        rots = [r for _, r in self._recents]
        return (max(rots) - min(rots)) / duree

    def _vers_retour(self, t: float, rotation_rel: float) -> None:
        self.rotations[self.sens] = rotation_rel - self._ref
        self.phase, self._t_phase, self._depart_retour = "retour", t, self.couple


def vitesse_fin(releve: List[Tuple[float, float]], duree_s: float = 1.0) -> float:
    """Vitesse de rotation (rad/s) sur les `duree_s` dernières secondes d'un
    relevé [(t, rotation rad)] : la pente entre son dernier point et le
    premier de cette fenêtre (0 s'il n'y a pas deux points)."""
    if len(releve) < 2:
        return 0.0
    t1, r1 = releve[-1]
    debut = [(t, r) for t, r in releve if t >= t1 - duree_s]
    t0, r0 = debut[0]
    return (r1 - r0) / (t1 - t0) if t1 > t0 else 0.0


def jugement_levage(leve_m: float, tourne_rad: float, vitesse_rad_s: float
                    ) -> Tuple[bool, str]:
    """La prise tient-elle le carton levé, avant l'essai de couple ? (vrai,
    texte) : levé de 0,6 × LEVAGE_M au moins, immobile dans les mains
    (BALANCEMENT_DEG_S au plus la dernière seconde), arrêté à POSE_MAX_DEG au
    plus. Sinon (faux, la raison) : compté 0 (W7 mesure quand même, essai
    du 13/12)."""
    vit, tour = math.degrees(vitesse_rad_s), math.degrees(tourne_rad)
    if leve_m < 0.6 * LEVAGE_M:
        return False, "le carton n'a pas suivi le levage, la prise ne le tient pas ; compté 0"
    if abs(vit) > BALANCEMENT_DEG_S:
        return False, (f"il tourne encore sous son seul poids ({vit:+.2f}°/s après {TENUE_S:g} s), "
                       "la prise ne retient même pas son couple ; compté 0")
    if abs(tour) > POSE_MAX_DEG:
        return False, (f"arrêté à {tour:+.2f}° dans les mains, au-delà de {POSE_MAX_DEG:g}° (l'OS "
                       "arrêterait le port pour le redresser) ; compté 0")
    return True, f"arrêté à {tour:+.2f}° dans les mains ({vit:+.2f}°/s)"


def tourner_cibles(cibles: Mapping[str, Tuple[np.ndarray, np.ndarray, np.ndarray]],
                   axe: np.ndarray, angle_rad: float
                   ) -> Dict[str, Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Les cibles des mains (cibles_contact : point, normale, direction des
    doigts) tournées ensemble de `angle_rad` autour de la ligne des mains : la
    droite de direction `axe` passant par le milieu des deux points (le
    redressement de l'OS au port)."""
    k = np.asarray(axe, dtype=float)
    k = k / np.linalg.norm(k)
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    r = np.eye(3) + math.sin(angle_rad) * kx + (1.0 - math.cos(angle_rad)) * kx @ kx
    milieu = sum(np.asarray(v[0], dtype=float) for v in cibles.values()) / len(cibles)
    return {c: (milieu + r @ (np.asarray(p, dtype=float) - milieu), r @ np.asarray(n, dtype=float),
                r @ np.asarray(a, dtype=float)) for c, (p, n, a) in cibles.items()}


@dataclass(frozen=True)
class Variante:
    """Une variante de prise mesurée au banc W7 seulement (dex3.PRISES ne
    change pas) : la prise de base (`base`, un nom de dex3.PRISES), chaque
    main refermée de `lacet_rad` en lacet dès le serrage (cibles_contact), les
    doigts portés à `doigts_serres` (index 0, 1, majeur 0, 1 de la main
    gauche ; la droite en miroir) dès le serrage, après la référence des
    couples (None : ceux de la prise), les `niveaux` de serrage
    (niveaux_serrage, niveaux_sequence_os) où la mesurer, et le carton posé
    `decalage_m` plus loin du robot (une répétition à l'identique ne dirait
    rien : PhysX sur CPU est déterministe)."""
    base: str
    lacet_rad: float = 0.0
    doigts_serres: Optional[Tuple[float, float, float, float]] = None
    niveaux: Tuple[str, ...] = ("port", "12 N vrais")
    texte: str = ""
    decalage_m: float = 0.0


# Débat du 15/12 (docs/validation_dex3.md §10.4) : trois avocats, un
# contradicteur. D+ en tête (doigts préchargés : à (-0,36 ; -0,41), ~6,6 N par
# main aux bouts au port, 0,52 N·m prévus), répétée ; la main refermée de 4° en
# lacet en repli ; D elle-même suivant la séquence de l'OS, et D+ aussi.
DOIGTS_D_PLUS = (-0.36, -0.41, -0.36, -0.41)
VARIANTES: Dict[str, Variante] = {
    "D (séquence OS)": Variante("D", niveaux=(NIVEAU_PORT_OS,),
                                texte="D telle quelle, levée au serrage de prise puis serrée au port"),
    "D+": Variante("D", doigts_serres=DOIGTS_D_PLUS, niveaux=("port", NIVEAU_PORT_OS),
                   texte="index et majeur préchargés à (-0,36 ; -0,41) dès le serrage"),
    "D+ (bis)": Variante("D", doigts_serres=DOIGTS_D_PLUS, niveaux=("port",), decalage_m=0.003,
                         texte="D+ répétée, le carton posé 3 mm plus loin (critère E : à ±0,05 N·m "
                               "de D+)"),
    "D lacet 4°": Variante("D", lacet_rad=math.radians(4.0), niveaux=("port",),
                           texte="les mains refermées de 4° en lacet autour de la bande de paume"),
}


def angle_redressement(leve_m: float, tourne_rad: float, vitesse_rad_s: float,
                       r: ReglagesPrise) -> Optional[float]:
    """Ce dont l'OS tournerait les mains (rad) pour redresser ce carton au port
    (service._redresser_port, un premier redressement) : levé, arrêté
    (BALANCEMENT_DEG_S), tourné dans les mains de plus de POSE_MAX_DEG mais
    sous l'alerte (min(rotation_max_deg, rotation_vue_max_deg) : au-delà,
    jamais de redressement) et à redressement_max_deg + redressee_deg au plus ;
    l'opposé de sa rotation, redressement_max_deg au plus. None sinon."""
    tour = abs(math.degrees(tourne_rad))
    if (leve_m < 0.6 * LEVAGE_M or abs(math.degrees(vitesse_rad_s)) > BALANCEMENT_DEG_S
            or tour <= POSE_MAX_DEG or tour >= min(r.rotation_max_deg, r.rotation_vue_max_deg)
            or tour - r.redressee_deg > r.redressement_max_deg):
        return None
    return -math.copysign(math.radians(min(tour, r.redressement_max_deg)), tourne_rad)


def retenu(glissements: Mapping[int, Optional[float]],
           couple_max: float = COUPLE_MAX_NM) -> Optional[float]:
    """Le couple retenu au-delà du poids : le plus petit des deux sens (le
    poids agit tout au long, l'un des sens l'ajoute) ; couple_max pour un sens
    tenu jusque-là (le retenu en est un minimum) ; None sans les deux sens."""
    if 1 not in glissements or -1 not in glissements:
        return None
    return min(couple_max if v is None else v for v in (glissements[1], glissements[-1]))


def retenu_statique(seuils: Mapping[int, float]) -> Optional[float]:
    """Le seuil quasi statique retenu (EssaiCouple.seuils) : le plus petit des
    deux sens (comme retenu) ; None sans les deux."""
    if 1 not in seuils or -1 not in seuils:
        return None
    return min(seuils[1], seuils[-1])


def niveaux_sequence_os(r: ReglagesPrise) -> List[Tuple[str, str, float, float]]:
    """(nom, grandeur, newtons par main au port, newtons au levage) : levé à
    force_serrage_n lus, puis serré à serrage_bascule_max_n lus."""
    return [(NIVEAU_PORT_OS, "lu", r.serrage_bascule_max_n, r.force_serrage_n)]


def bilan_variantes(detail, seuil_nm: float = CRITERE * POUSSEE_PAS_NM,
                    doigts_max_nm: float = 0.45) -> List[str]:
    """Le bilan des variantes du banc (docs/validation_dex3.md §10.4), à part
    du choix de la prise de l'essai de 4 m (choisir : dex3.PRISES seulement,
    l'OS ne sait pas encore faire une variante) : pour chaque (variante,
    niveau, résultat) de `detail`, le compté (critère A), le seuil quasi
    statique (critère B) et le couple des doigts au plus (critère D)."""
    lignes = []
    for nom, niveau, res in detail:
        r, s_, d = res.get("retenu"), res.get("seuil"), res.get("doigts_max")
        lignes.append(
            f"variante {nom}, {niveau} : "
            + ("pas mesurée" if r is None else
               f"compté {r:.3f} N·m (A : {'passe' if r >= seuil_nm - 1e-9 else 'ne passe pas'})")
            + ("" if s_ is None else
               f", seuil quasi statique {s_:.3f} N·m (B : "
               f"{'passe' if s_ >= seuil_nm - 1e-9 else 'ne passe pas'})")
            + ("" if d is None else
               f", couple des doigts {d:.2f} N·m au plus (D : "
               f"{'passe' if d <= doigts_max_nm + 1e-9 else 'ne passe pas'})"))
    return lignes


def controle_outil(couple_bascule: Optional[float], masse_kg: float = MASSE_KG,
                   profondeur_m: float = PROFONDEUR) -> Tuple[bool, str]:
    """L'outil de couple, contrôlé par le basculement du carton posé : il doit
    basculer sur son arête à m g p / 2, à OUTIL_TOLERANCE près."""
    attendu = 9.81 * masse_kg * profondeur_m / 2.0
    if couple_bascule is None:
        return False, (f"outil de couple : le carton posé n'a pas basculé jusqu'à "
                       f"{COUPLE_MAX_NM:g} N·m (attendu {attendu:.2f}) : aucune mesure de couple "
                       f"n'est valable")
    ok = abs(couple_bascule - attendu) <= OUTIL_TOLERANCE * attendu
    return ok, (f"outil de couple : le carton posé bascule à {couple_bascule:.3f} N·m pour "
                f"{attendu:.3f} attendus (m g p / 2), {'dans' if ok else 'hors de'} ±"
                f"{100 * OUTIL_TOLERANCE:.0f} %" + ("" if ok else " : aucune mesure de couple "
                                                    "n'est valable"))


def choisir(mesures: Mapping[str, Mapping[str, Optional[float]]], niveau: str = "port",
            seuil_nm: float = CRITERE * POUSSEE_PAS_NM) -> Tuple[Optional[str], List[str]]:
    """La prise de l'essai de 4 m : `mesures[prise][niveau]`, le couple retenu
    au-delà du poids (retenu ; None : pas mesuré). Passe la prise qui retient
    au moins `seuil_nm` au serrage `niveau` (celui que l'OS commande au port) ;
    si les deux passent, celle de la plus grande marge ; sinon aucune (rapport
    chiffré avant B). Rend (prise ou None, lignes du bilan)."""
    lignes, passent = [], []
    for nom, par_niveau in mesures.items():
        v = par_niveau.get(niveau)
        if v is None:
            lignes.append(f"prise {nom} : pas mesurée au serrage « {niveau} »")
            continue
        ok = v >= seuil_nm - 1e-9
        lignes.append(f"prise {nom} : {v:.3f} N·m retenus au-delà du poids au serrage « {niveau} »"
                      f" ({v / POUSSEE_PAS_NM:.1f} poussées de pas ; il en faut {CRITERE:g}) : "
                      f"{'passe' if ok else 'ne passe pas'}")
        if ok:
            passent.append((v, nom))
    if not passent:
        lignes.append(f"aucune prise ne retient {seuil_nm:.2f} N·m : pas d'essai de 4 m, rapport "
                      f"chiffré avant la prise B")
        return None, lignes
    v, choix = max(passent)
    # Pas encore « retenue » : le critère B, bloquant, suit (critere_b).
    lignes.append(f"critère A (compté) : {choix} le passe ({v:.3f} N·m"
                  + (", la plus grande marge" if len(passent) > 1 else "")
                  + ") ; retenue pour l'essai de 4 m seulement si elle passe aussi B")
    return choix, lignes


def critere_b(choix_a: Optional[str], lignes: List[str],
              mesures: Mapping[str, Mapping[str, Optional[float]]],
              seuils: Mapping[str, Mapping[str, Optional[float]]], niveau: str = "port",
              seuil_nm: float = CRITERE * POUSSEE_PAS_NM) -> Tuple[Optional[str], List[str]]:
    """Critère B, bloquant (décision du 16 décembre 2026, docs/validation_dex3.md
    §10.4) : après choisir (le compté, critère A), une prise n'est retenue pour
    l'essai de 4 m que si son seuil quasi statique au même serrage
    (`seuils[prise][niveau]`, None : pas mesuré, ne passe pas) atteint aussi
    `seuil_nm` ; parmi celles qui passent A et B, la plus grande marge ; aucune
    si choisir n'en retenait aucune. Rend (prise ou None, lignes du bilan)."""
    lignes, passent = list(lignes), []
    for nom, par_niveau in mesures.items():
        v, s = par_niveau.get(niveau), (seuils.get(nom) or {}).get(niveau)
        b = s is not None and s >= seuil_nm - 1e-9
        lignes.append(f"prise {nom} : seuil quasi statique "
                      + ("pas mesuré" if s is None else f"{s:.3f} N·m")
                      + f" au serrage « {niveau} » (critère B, bloquant : "
                      + ("passe)" if b else "ne passe pas)"))
        if b and v is not None and v >= seuil_nm - 1e-9:
            passent.append((v, nom))
    if choix_a is None or not passent:
        lignes.append(f"aucune prise ne passe A et B ({seuil_nm:.2f} N·m comptés et en seuil "
                      f"quasi statique) : pas d'essai de 4 m"
                      + ("" if choix_a is None else f" ({choix_a} ne passe pas B)"))
        return None, lignes
    v, choix = max(passent)
    lignes.append(f"prise retenue pour l'essai de 4 m, A et B passés : {choix} ({v:.3f} N·m "
                  f"comptés)")
    return choix, lignes

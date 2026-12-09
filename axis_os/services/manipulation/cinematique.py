"""
AXIS-OS — Cinématique des bras, lue dans la description URDF du robot.

Cinématique directe : la position des points d'un bras (épaule, coude,
poignet, main) à partir des angles de ses articulations, dans le repère du
bassin (x devant, y à gauche, z en haut). Cinématique inverse : les angles
qui mettent la main en un point donné, avec les trois articulations qui
font la prise à deux bras (tangage et roulis d'épaule, coude) ; les autres
articulations de la chaîne (taille, lacet d'épaule, poignets) gardent la
valeur donnée au départ, mesurée sur le robot (zéro si on ne la donne pas).
La chaîne va du bassin au repère de la main (rubber_hand), main comprise.

Les angles sont BRUTS, dans la convention de l'URDF, comme les postures du
service de manipulation (voir Postures). Les origines, rotations et axes
sont ceux du fichier : rien n'est recopié à la main.
"""
from __future__ import annotations

import copy
import functools
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

URDF_G1_29DOF = (Path(__file__).resolve().parents[2]
                 / "hal/drivers/unitree_g1/urdf/g1_29dof_rev_1_0.urdf")
# Le G1 avec mains Dex3-1 (unitree_ros, BSD-3 ; docs/validation_dex3.md) : la
# chaîne d'un bras s'y arrête à la paume (ModeleBras(..., main="hand_palm_link")).
URDF_G1_29DOF_DEX3 = URDF_G1_29DOF.with_name("g1_29dof_with_hand_rev_1_0.urdf")

# Points d'un bras, du bassin à la main.
EPAULE, COUDE, POIGNET, MAIN = "epaule", "coude", "poignet", "main"


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


_ANTISYMETRIQUES: Dict[bytes, np.ndarray] = {}
_I3 = np.eye(3)


def _rotation(axe: np.ndarray, q: float) -> np.ndarray:
    # La matrice de l'axe, construite une fois par axe : même calcul qu'avant,
    # ~4 fois plus rapide (la campagne de cartons en fait des centaines de mille).
    k = _ANTISYMETRIQUES.get(axe.tobytes())
    if k is None:
        k = _ANTISYMETRIQUES[axe.tobytes()] = np.array(
            [[0.0, -axe[2], axe[1]], [axe[2], 0.0, -axe[0]], [-axe[1], axe[0], 0.0]])
    return _I3 + math.sin(q) * k + (1.0 - math.cos(q)) * k @ k


def _croix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a × b, deux vecteurs de 3 : les mêmes opérations que np.cross, au bit
    près, sans son coût d'appel (13 fois plus rapide)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                     a[0] * b[1] - a[1] * b[0]])


@dataclass(frozen=True)
class _Lien:
    nom: str                       # articulation
    enfant: str                    # lien enfant
    origine: np.ndarray            # 4x4
    axe: Optional[np.ndarray]      # None : articulation fixe
    bornes: Tuple[float, float]
    masse: float = 0.0             # du lien enfant (URDF, <inertial>)
    centre: Tuple[float, float, float] = (0.0, 0.0, 0.0)   # son centre de masse, dans son repère


class ChaineBras:
    """Un bras, du bassin à la main (le lien `fin` de l'URDF). `bout_m` :
    la « main » est le point à `bout_m` du repère de la main, le long de son
    axe x (là où elle touche ; voir ModeleBras.au_contact), et `bout_z_m` plus
    loin le long de son axe z (0 : sur l'axe x, comme les paumes caoutchouc ;
    la paume Dex3-1 touche sous son axe dans la prise A', dex3.PRISES)."""

    def __init__(self, liens: Sequence[_Lien], cote: str, bout_m: float = 0.0,
                 bout_z_m: float = 0.0):
        self._liens = list(liens)
        self.cote = cote
        self.bout_m = float(bout_m)
        self.bout_z_m = float(bout_z_m)
        p = f"{cote}_"
        self.tangage, self.roulis = p + "shoulder_pitch_joint", p + "shoulder_roll_joint"
        self.coude = p + "elbow_joint"
        self._points = {p + "shoulder_pitch_link": EPAULE, p + "elbow_link": COUDE,
                        p + "wrist_roll_link": POIGNET}
        self.bornes = {l.nom: l.bornes for l in self._liens if l.axe is not None}
        # Les 16 derniers calculs des repères (_reperes), par jeu d'angles, lus
        # tels quels, jamais modifiés (lru_cache : sûr entre fils). Un seul ne
        # resservait qu'un appel sur deux (54 %) : la cinématique inverse, le
        # robot simulé et l'OS alternent leurs angles ; 16 : 81 %.
        self._calcul = functools.lru_cache(maxsize=16)(self._calculer_reperes)
        self._centres = [np.asarray(l.centre) for l in self._liens]

    @staticmethod
    def _repere_articulation(j) -> Tuple[np.ndarray, Optional[np.ndarray], Tuple[float, float]]:
        """Origine (4 × 4), axe (None : fixe) et bornes d'une articulation de l'URDF."""
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()] if o is not None \
            else [0.0, 0.0, 0.0]
        rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()] if o is not None \
            else [0.0, 0.0, 0.0]
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = _rpy(*rpy), xyz
        axe, bornes = None, (0.0, 0.0)
        if j.get("type") in ("revolute", "continuous"):
            a = np.array([float(v) for v in j.find("axis").get("xyz").split()])
            axe = a / np.linalg.norm(a)
            lim = j.find("limit")
            bornes = (float(lim.get("lower")), float(lim.get("upper")))
        return m, axe, bornes

    @classmethod
    def depuis_urdf(cls, cote: str, chemin: Path = URDF_G1_29DOF,
                    base: str = "pelvis", fin: Optional[str] = None,
                    doigts: Optional[Dict[str, float]] = None) -> "ChaineBras":
        """`fin` : le lien du bout de la chaîne (par défaut la main ; le
        pied, `{cote}_ankle_roll_link`, pour la hauteur du bassin). Les liens
        sous `fin` (les doigts d'une main Dex3-1 : 0,32 kg des 0,70 de la
        main) comptent dans sa masse et son centre de masse, à la pose
        `doigts` (angles ; 0 pour ceux qui n'y sont pas) : sans eux, le poids
        du bras serait sous-estimé de 3,2 N. Sans lien dessous (paumes
        caoutchouc, pieds), rien ne change."""
        racine = ET.parse(str(chemin)).getroot()
        par_enfant = {j.find("child").get("link"): j for j in racine.findall("joint")}
        inerties = {}
        for l_ in racine.findall("link"):
            i_ = l_.find("inertial")
            if i_ is not None and i_.find("mass") is not None:
                o_ = i_.find("origin")
                c_ = [float(v) for v in ((o_.get("xyz") if o_ is not None else None)
                                         or "0 0 0").split()]
                inerties[l_.get("name")] = (float(i_.find("mass").get("value")), tuple(c_))
        fin = fin or f"{cote}_rubber_hand"
        # Les liens sous `fin`, posés à `doigts` dans son repère : masse et
        # centre de masse réunis aux siens.
        sous, a_voir = [], [(fin, np.eye(4))]
        while a_voir:
            parent, t_parent = a_voir.pop()
            for j in racine.findall("joint"):
                if j.find("parent").get("link") != parent:
                    continue
                m, axe, _ = cls._repere_articulation(j)
                t = t_parent @ m
                if axe is not None:
                    r = np.eye(4)
                    r[:3, :3] = _rotation(axe, float((doigts or {}).get(j.get("name"), 0.0)))
                    t = t @ r
                enfant = j.find("child").get("link")
                sous.append((enfant, t))
                a_voir.append((enfant, t))
        if sous:
            m0, c0 = inerties.get(fin, (0.0, (0.0, 0.0, 0.0)))
            masse, moment = m0, m0 * np.asarray(c0, dtype=float)
            for lien_, t in sous:
                mi, ci = inerties.get(lien_, (0.0, (0.0, 0.0, 0.0)))
                masse += mi
                moment = moment + mi * (t[:3, :3] @ np.asarray(ci, dtype=float) + t[:3, 3])
            inerties[fin] = (masse, tuple(float(v) for v in moment / max(masse, 1e-12)))
        liens, lien = [], fin
        while lien != base:
            j = par_enfant[lien]
            m, axe, bornes = cls._repere_articulation(j)
            masse, centre = inerties.get(lien, (0.0, (0.0, 0.0, 0.0)))
            liens.append(_Lien(j.get("name"), lien, m, axe, bornes, masse, centre))
            lien = j.find("parent").get("link")
        return cls(liens[::-1], cote)

    def _au_bout(self, t: np.ndarray) -> np.ndarray:
        """Le point de contact, d'après le repère de la main `t` (4 × 4)."""
        p = t[:3, 3] + self.bout_m * t[:3, 0]
        return p + self.bout_z_m * t[:3, 2] if self.bout_z_m else p

    def points(self, q: Dict[str, float]) -> Dict[str, np.ndarray]:
        """Épaule, coude, poignet et main, repère du bassin (m)."""
        t = np.eye(4)
        sortie = {}
        for l in self._liens:
            t = t @ l.origine
            if l.axe is not None:
                r = np.eye(4)
                r[:3, :3] = _rotation(l.axe, float(q.get(l.nom, 0.0)))
                t = t @ r
            nom = self._points.get(l.enfant)
            if nom is not None:
                sortie[nom] = t[:3, 3].copy()
        sortie[MAIN] = self._au_bout(t)
        return sortie

    def main(self, q: Dict[str, float]) -> np.ndarray:
        # Les mêmes produits que points(), par _reperes : jacobienne() et
        # couples_gravite() aux mêmes angles réutilisent ce calcul.
        _, t = self._reperes(q)
        return self._au_bout(t)

    def pose(self, q: Dict[str, float]) -> Tuple[np.ndarray, np.ndarray]:
        """La main (voir main()) et l'orientation de son repère (3 × 3),
        repère du bassin."""
        _, t = self._reperes(q)
        return self._au_bout(t), t[:3, :3].copy()

    def _reperes(self, q: Dict[str, float]):
        """Pour chaque lien : (articulation, position et axe de l'articulation
        ou None si elle est fixe, centre de masse et masse du lien enfant),
        repère du bassin ; puis la main. À lire seulement : les derniers
        calculs sont gardés (_calcul) et rendus tels quels aux mêmes angles."""
        return self._calcul(tuple(float(q.get(l.nom, 0.0))
                                  for l in self._liens if l.axe is not None))

    def _calculer_reperes(self, angles: Tuple[float, ...]):
        t = np.eye(4)
        sortie = []
        valeurs = iter(angles)
        for l, centre in zip(self._liens, self._centres):
            t = t @ l.origine
            art = None
            if l.axe is not None:
                art = (t[:3, 3].copy(), t[:3, :3] @ l.axe)
                r = np.eye(4)
                r[:3, :3] = _rotation(l.axe, next(valeurs))
                t = t @ r
            sortie.append((l.nom, art, t[:3, :3] @ centre + t[:3, 3], l.masse))
        return sortie, t

    def jacobienne(self, q: Dict[str, float], articulations: Sequence[str],
                   rotation: bool = False) -> np.ndarray:
        """Jacobienne (3 × n, m/rad) de la position de la main (voir main())
        par rapport aux `articulations` (colonne nulle pour une articulation
        hors de la chaîne), repère du bassin : axe × (main − articulation).
        `rotation` : 6 × n, les axes des articulations en dessous (vitesse
        angulaire)."""
        reperes, t = self._reperes(q)
        main = self._au_bout(t)
        cols = {nom: np.concatenate([_croix(a[1], main - a[0]), a[1]]) if rotation
                else _croix(a[1], main - a[0]) for nom, a, _, _ in reperes if a is not None}
        return np.stack([cols.get(j, np.zeros(6 if rotation else 3)) for j in articulations],
                        axis=1)

    def couples_gravite(self, q: Dict[str, float], articulations: Sequence[str],
                        gravite=(0.0, 0.0, -9.81)) -> np.ndarray:
        """Couple (N·m) que chaque articulation doit fournir pour tenir le
        bras immobile contre son poids (masses et centres de masse de
        l'URDF), `gravite` dans le repère du bassin."""
        reperes, _ = self._reperes(q)
        g = np.asarray(gravite, dtype=float)
        sortie = {}
        # Des liens distaux vers la base : masse et moment cumulés (Σm, Σm·c),
        # d'où τ = -axe · ((Σm·c - Σm·p) × g), un produit vectoriel par articulation.
        masse, moment = 0.0, np.zeros(3)
        for nom, a, c, m in reversed(reperes):
            masse += m
            moment = moment + m * c
            if a is not None and nom in articulations:
                sortie[nom] = -float(a[1] @ _croix(moment - masse * a[0], g))
        return np.array([sortie.get(j, 0.0) for j in articulations])

    def dans_les_bornes(self, q: Dict[str, float], marge: float = 0.02) -> bool:
        return all(self.bornes[j][0] + marge <= v <= self.bornes[j][1] - marge
                   for j, v in q.items() if j in self.bornes)

    def inverse(self, cible: np.ndarray, depart: Dict[str, float], *,
                tol: float = 0.003, iterations: int = 60
                ) -> Tuple[Optional[Dict[str, float]], float]:
        """Angles (tangage, roulis, coude) qui mettent la main en `cible`
        (repère du bassin), en partant de `depart` ; moindres carrés amortis,
        dans les bornes de l'URDF. Les autres articulations de la chaîne
        restent à leur valeur dans `depart` (0 si absente ou non finie).
        Rend (angles des trois articulations, erreur en m) ; angles None si
        la main n'y arrive pas à `tol` près."""
        noms = (self.tangage, self.roulis, self.coude)
        q = {}
        for nom in self.bornes:
            v = depart.get(nom, 0.0)
            q[nom] = float(v) if v is not None and math.isfinite(float(v)) else 0.0
        cible = np.asarray(cible, dtype=float)
        erreur = math.inf
        for _ in range(iterations):
            # La main en q, calculée une fois : _reperes ne garde que le
            # dernier calcul, main(q2) l'efface (7 passes par tour sinon, 4 ici,
            # les mêmes nombres).
            m = self.main(q)
            e = cible - m
            erreur = float(np.linalg.norm(e))
            if erreur < tol:
                break
            jac = np.zeros((3, 3))
            for i, n in enumerate(noms):
                q2 = dict(q)
                q2[n] += 1e-5
                jac[:, i] = (self.main(q2) - m) / 1e-5
            dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(3), e)
            for i, n in enumerate(noms):
                lo, hi = self.bornes[n]
                q[n] = min(hi, max(lo, q[n] + float(np.clip(dq[i], -0.3, 0.3))))
        return ({n: q[n] for n in noms} if erreur < tol else None), erreur

    def avant_bras(self, q: Dict[str, float], n: int = 8) -> List[np.ndarray]:
        """Points de l'avant-bras, du coude à la main (repère du bassin)."""
        p = self.points(q)
        pts = []
        for a, b in ((p[COUDE], p[POIGNET]), (p[POIGNET], p[MAIN])):
            pts += [a + (b - a) * k / n for k in range(n)]
        return pts + [p[MAIN]]


class ModeleBras:
    """Les deux bras d'un robot à deux bras symétriques (le G1). `main` : le
    lien où s'arrête chaque bras (`{cote}_{main}` ; la paume Dex3-1 :
    "hand_palm_link", avec URDF_G1_29DOF_DEX3), ses doigts à la pose `doigts`
    (ChaineBras.depuis_urdf)."""

    def __init__(self, chemin: Path = URDF_G1_29DOF, main: str = "rubber_hand",
                 doigts: Optional[Dict[str, float]] = None):
        self.gauche = ChaineBras.depuis_urdf("left", chemin, fin=f"left_{main}", doigts=doigts)
        self.droite = ChaineBras.depuis_urdf("right", chemin, fin=f"right_{main}", doigts=doigts)

    def mains(self, q: Dict[str, float]) -> Tuple[np.ndarray, np.ndarray]:
        return self.gauche.main(q), self.droite.main(q)

    def au_contact(self, bout_m: float, bout_z_m: float = 0.0) -> "ModeleBras":
        """Le même modèle, dont les « mains » sont les points de contact, à
        `bout_m` du repère de chaque main le long de la main (et `bout_z_m`
        le long de son axe z)."""
        m = copy.copy(self)
        m.gauche, m.droite = copy.copy(self.gauche), copy.copy(self.droite)
        m.gauche.bout_m = m.droite.bout_m = float(bout_m)
        m.gauche.bout_z_m = m.droite.bout_z_m = float(bout_z_m)
        return m

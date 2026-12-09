"""
Banc des mains Dex3-1 (test_isaac_w6_dex3_posture.py) : ce qui se calcule sans
Isaac Sim, vérifié par la CI (test/test_banc_dex3.py) — le relevé de tout ce
qui sort des limites de l'URDF, le verdict, les colonnes du relevé.
"""
from __future__ import annotations

from typing import Dict, List, Mapping, Optional, Tuple

# La marche du banc : tout droit, à la vitesse de marche du suiveur de
# trajectoire de l'OS (la plus exigeante pour l'équilibre, mains au bout des
# bras), sur 4 m dans l'allée de la scène T1, devant la table de prise.
DISTANCE_M = 4.0
VITESSE_M_S = 0.30
# Doigts à cette distance (rad) de leur consigne une fois tenue : pose atteinte.
TOLERANCE_POSE_RAD = 0.10
# Une position à moins de cette distance (rad) au-delà de sa butée n'est pas une
# sortie : le bruit numérique du solveur, à une butée de l'URDF (où partent les
# doigts, à 0).
TOLERANCE_BUTEE_RAD = 0.002
COLONNES = ["t_s", "phase", "x_m", "y_m", "parcouru_m", "inclinaison_deg", "vitesse_ang_rad_s",
            "fermeture", "ecart_doigts_max_rad", "couple_doigts_max_nm", "hors_limites",
            "refus_garde_fou"]
GRANDEURS = (("position", "rad"), ("vitesse", "rad/s"), ("couple", "N·m"))


def rampe(consignes: Dict[str, float], but: Mapping[str, float], pas_rad: float) -> bool:
    """Un pas des `consignes` des doigts vers `but`, chacune d'au plus
    `pas_rad` sur la précédente (le garde-fou compare chaque consigne au retour
    de l'actionneur, qui dans le pont Isaac Sim est la dernière consigne
    acceptée) ; vrai une fois toutes à `but`."""
    for j, v in but.items():
        consignes[j] += max(-pas_rad, min(pas_rad, v - consignes[j]))
    return all(abs(consignes[j] - v) < 1e-9 for j, v in but.items())


class HorsLimites:
    """Tout ce qui sort des limites de l'URDF (position, vitesse, couple),
    articulation par articulation : la première sortie (dite au journal sur le
    moment) et la pire, avec la limite dépassée. `limites` : {articulation :
    JointLimits} (pos_min, pos_max, vel_max, torque_max)."""

    def __init__(self, limites: Mapping[str, object]):
        self.limites = dict(limites)
        self.pires: Dict[Tuple[str, str], Tuple[float, float, float, str]] = {}
        self.nombre = 0

    def relever(self, t: float, phase: str, q: Mapping[str, float],
                dq: Mapping[str, float], tau: Optional[Mapping[str, float]]) -> List[str]:
        """Une lecture : rend les lignes à écrire au journal (chaque première
        sortie d'une articulation et d'une grandeur)."""
        nouvelles = []
        for j, lim in self.limites.items():
            for grandeur, valeur, depasse, borne in self._ecarts(j, lim, q, dq, tau):
                if not depasse:
                    continue
                self.nombre += 1
                cle = (j, grandeur)
                pire = self.pires.get(cle)
                if pire is None:
                    nouvelles.append(f"[{t:7.2f}s] HORS LIMITES ({phase}) : {j}, {grandeur} "
                                     f"{valeur:+.3f} pour {borne} (URDF)")
                if pire is None or depasse > pire[2]:
                    self.pires[cle] = (t, valeur, depasse, borne)
        return nouvelles

    @staticmethod
    def _ecarts(j, lim, q, dq, tau):
        if j in q:
            v = float(q[j])
            d = max(lim.pos_min - v, v - lim.pos_max, 0.0)
            yield ("position", v, d if d > TOLERANCE_BUTEE_RAD else 0.0,
                   f"[{lim.pos_min:+.3f}, {lim.pos_max:+.3f}] rad")
        if j in dq:
            v = float(dq[j])
            yield ("vitesse", v, max(abs(v) - lim.vel_max, 0.0), f"±{lim.vel_max:g} rad/s")
        if tau is not None and j in tau:
            v = float(tau[j])
            yield ("couple", v, max(abs(v) - lim.torque_max, 0.0), f"±{lim.torque_max:g} N·m")

    def bilan(self) -> List[str]:
        """Les pires sorties, une ligne par articulation et grandeur."""
        if not self.pires:
            return ["aucune sortie des limites de l'URDF (position, vitesse, couple), sur les "
                    f"{len(self.limites)} articulations"]
        return [f"{j}, {g} : au pire {v:+.3f} à {t:.2f} s, {d:.3f} au-delà de {b}"
                for (j, g), (t, v, d, b) in sorted(self.pires.items())]


def verdict(chute: Optional[str], parcouru_m: float, ecarts_poses: Mapping[str, float],
            refus_garde_fou: int, hors_limites: HorsLimites,
            mains: str = "") -> Tuple[bool, List[str]]:
    """Le banc passe si le robot ne tombe pas, marche ses DISTANCE_M, que ses
    mains atteignent les poses ouverte puis fermée (chaque doigt à
    TOLERANCE_POSE_RAD de sa consigne), sans aucune consigne refusée par le
    garde-fou ni rien hors des limites de l'URDF. `ecarts_poses` : {pose :
    écart max des doigts (rad)} ; `mains` : pourquoi la vérification des
    mains au démarrage a échoué (vide : vérifiées). Rend (passé, raisons de
    l'échec)."""
    raisons = [f"mains : {mains}"] if mains else []
    if chute:
        raisons.append(f"chute {chute}")
    if parcouru_m < DISTANCE_M - 0.05:
        raisons.append(f"{parcouru_m:.2f} m parcourus sur {DISTANCE_M:g}")
    for nom in ("ouverte", "fermée"):
        e = ecarts_poses.get(nom)
        if e is None:
            raisons.append(f"mains jamais {nom}s")
        elif e > TOLERANCE_POSE_RAD:
            raisons.append(f"mains {nom}s : un doigt à {e:.2f} rad de sa consigne (au plus "
                           f"{TOLERANCE_POSE_RAD:g})")
    if refus_garde_fou:
        raisons.append(f"{refus_garde_fou} consigne(s) refusée(s) par le garde-fou")
    if hors_limites.pires:
        raisons.append(f"{len(hors_limites.pires)} sortie(s) des limites de l'URDF "
                       f"({hors_limites.nombre} lectures)")
    return not raisons, raisons

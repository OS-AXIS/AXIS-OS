"""
Frottement de torsion des contacts des mains (docs/validation_dex3.md, §8) : ce
qui se calcule sans Isaac Sim, vérifié par la CI (test/test_banc_torsion.py) —
le couple qu'un contact retient en rotation autour de sa normale, les rayons
de torsion réalistes et prudents des mains, les cas du banc minimal W8
(test_isaac_w8_torsion.py) et la lecture de ses mesures ; et, pour les bancs
Isaac (W7, T1, posture), regler_torsion(), qui pose ces rayons sur les formes
de collision des mains.

Ce que dit PhysX 5 (en-têtes du SDK 5.3.1, PxShape.h et PxSceneDesc.h) :
  - les points de contact à moins de frictionCorrelationDistance (2,5 cm par
    défaut) les uns des autres sont fusionnés en un seul point d'ancrage du
    frottement ;
  - torsionalPatchRadius et minTorsionalPatchRadius (0 par défaut) n'agissent
    que sur un patch qui n'a qu'un point d'ancrage, et avec le solveur TGS ;
    le premier en proportion de l'enfoncement (rien sans enfoncement), le
    second quel qu'il soit.
D'où l'hypothèse que W8 mesure : sans ces rayons, un contact presque ponctuel
(paume bombée, bout de doigt) ne retient rien en rotation autour de sa
normale ; un contact plan, avec deux points d'ancrage éloignés, retient.

MESURÉ PAR W8 le 9 décembre 2026 (torsion_w8_20261209_1919, Isaac Sim 6.1,
docs/validation_dex3.md §9) : ces rayons NE CHANGENT RIEN. Le même couple
retenu, au millième près, sans rayon et avec, pour les quatre formes (plaque
0,638 N·m ; paume Dex3-1 0,531 et 0,529 ; main caoutchouc 0,357 ; sphère 0,000
avec 0, 3 et 10 mm). Un contact à un seul point ne retient rien, rayon ou pas ;
un contact à plusieurs points d'ancrage retient par leur écart : la paume
Dex3-1 et la main caoutchouc, posées à plat, touchent par 3 points étalés sur
7,3 cm. Les rayons restent posés par les bancs (sans effet mesurable ; les
retirer changerait des tests existants) : aucun résultat n'en dépend.
"""
from __future__ import annotations

import json
import math
import struct
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Tuple

import numpy as np

# Le banc minimal : deux formes serrent le carton de T1 (0,5 kg, pesanteur
# coupée : la torsion seule) de SERRAGE_N chacune, au frottement des bancs (la
# main 0,8, combinée au plus petit avec le carton à 1,0).
MU = 0.8
SERRAGE_N = 10.0
PLAQUE_M = (0.08, 0.01, 0.08)            # face de 8 × 8 cm vers le carton
SPHERE_M = 0.03
RAMPE_NM_S, COUPLE_MAX_NM = 0.02, 1.0    # 0,005 N·m au plus perdus en inertie au glissement
# Contrôle de l'outil : le carton libre, COUPLE_OUTIL_NM pendant DUREE_OUTIL_S,
# doit tourner de ½ (C / I) t² à TOLERANCE_OUTIL près.
COUPLE_OUTIL_NM, DUREE_OUTIL_S, TOLERANCE_OUTIL = 0.005, 0.5, 0.15
# En deçà, un contact ne retient « rien » : l'inertie du carton sous la rampe
# en fait glisser un sans frottement vers 0,005 N·m (§8).
RIEN_NM = 0.02

# ---------------------------------------------------------------------------
# Rayons de torsion des mains (minTorsionalPatchRadius, m), RÉALISTES ET
# PRUDENTS : jamais plus favorables que le vrai matériel. Le couple qu'un
# contact retient autour de sa normale vaut μ N × le bras de levier moyen du
# frottement sur son patch (levier_moyen) ; PhysX applique μ N r sur un patch à
# un seul point d'ancrage (facteur mesuré par W8). On prend le plus petit
# patch plausible de chaque forme : la surface à ENFONCEMENT_M de son sommet,
# pression parabolique (fondation élastique de Winkler, Johnson, Contact
# Mechanics, 1985, §5.9), arrondi vers le bas.
#   - Paume Dex3-1 (maillage unitree_ros) : une bande en relief de ~5 mm sur
#     3,2 cm, plate à 0,2 mm près ; on n'en compte que les 2 cm du milieu
#     (patch de 2,5 × 10 mm de demi-axes) : 3,6 mm, pris 3 mm.
#   - Bouts des doigts et du pouce Dex3-1 : arrondis de ~9 et 13 mm (maillages
#     des phalanges) ; enfoncés de ENFONCEMENT_M, un patch de 1,3 × 1,6 mm :
#     0,8 mm, pris 0,5 mm.
#   - Main caoutchouc du G1 : son contact est une bosse au bout des doigts
#     repliés (~4 × 6 mm à 1 mm de son sommet, rayons de courbure ~2,6 mm) ;
#     le caoutchouc l'aplatit (Hertz, 10 N, module de 2 à 8 MPa) sur 1,9 à
#     1,2 mm de rayon : (3π/16) a, 1,1 à 0,7 mm ; pris 0,5 mm (le plus raide).
# ENFONCEMENT_M : ce dont le carton ondulé cède au moins sous un contact de
# 7 à 12 N. Hypothèse prudente, non mesurée (sa raideur dans l'épaisseur n'est
# pas publiée pour ces cartons) : le vrai patch est plus grand.
# W8 (9/12/2026) : sans effet dans Isaac Sim 6.1, ni sur un point ni sur un
# contact étalé (en-tête du module) ; gardés, aucun résultat n'en dépend.
ENFONCEMENT_M = 0.0001
RAYONS_DEX3 = {"hand_palm_link": 0.003, "hand_thumb": 0.0005, "hand_index": 0.0005,
               "hand_middle": 0.0005}
RAYONS_CAOUTCHOUC = {"rubber_hand": 0.0005, "wrist_yaw_link": 0.0005}

# Résultat de W8, lu par W7 (même lancement, dans /isaac-sim/videos).
FICHIER_W8 = "torsion_w8.json"


def levier_moyen(a_m: float, b_m: float, pression: str = "parabolique", n: int = 401) -> float:
    """Bras de levier moyen du frottement (m) sur un patch elliptique de
    demi-axes a et b autour de son centre : ∫ p r dA / ∫ p dA. Le couple
    retenu en rotation autour de la normale est μ N fois ce levier. Pression
    « uniforme » (disque : 2/3 du rayon) ou « parabolique » (fondation de
    Winkler : 8/15 du rayon ; une bande longue, 16 / (15 π) de sa
    demi-longueur)."""
    x = np.linspace(-a_m, a_m, n)
    y = np.linspace(-b_m, b_m, n)
    X, Y = np.meshgrid(x, y)
    u = 1.0 - (X / a_m) ** 2 - (Y / b_m) ** 2
    p = np.where(u > 0.0, u if pression == "parabolique" else 1.0, 0.0)
    return float((p * np.hypot(X, Y)).sum() / p.sum())


def couple_disque(mu: float, force_n: float, rayon_m: float) -> float:
    """Couple (N·m) qu'un disque de contact de rayon r, pression uniforme,
    retient autour de sa normale : (2/3) μ N r."""
    return 2.0 / 3.0 * mu * force_n * rayon_m


def rayons_physx(rayons: Mapping[str, float], facteur: Optional[float]) -> Dict[str, float]:
    """Les rayons à poser dans PhysX pour qu'il retienne au plus le couple
    réaliste : divisés par le facteur que W8 a mesuré s'il dépasse 1 (PhysX
    retiendrait plus que μ N r), jamais multipliés (en deçà, c'est prudent)."""
    k = 1.0 if facteur is None or not facteur > 1.0 else float(facteur)
    return {m: r / k for m, r in rayons.items()}


# ---------------------------------------------------------------------------
# Le banc minimal W8.

def cas_banc() -> List[Dict]:
    """Les cas de W8, chacun son carton et ses deux formes : (nom, forme,
    rayon de torsion posé sur les formes, rayon posé sur le carton). Formes :
    « plaque » (8 × 8 cm), « sphère » (3 cm, un seul point de contact),
    « paume Dex3 » et « main caoutchouc » (leurs maillages unitree_ros,
    enveloppe convexe, comme le robot de la simulation)."""
    rp, rc = RAYONS_DEX3["hand_palm_link"], RAYONS_CAOUTCHOUC["rubber_hand"]
    return [
        {"nom": "outil", "forme": None, "rayon": 0.0, "rayon_carton": 0.0},
        {"nom": "plaque, sans rayon", "forme": "plaque", "rayon": 0.0, "rayon_carton": 0.0},
        {"nom": f"plaque, {1000 * rp:g} mm", "forme": "plaque", "rayon": rp, "rayon_carton": 0.0},
        {"nom": "sphère, sans rayon", "forme": "sphère", "rayon": 0.0, "rayon_carton": 0.0},
        {"nom": f"sphère, {1000 * rp:g} mm", "forme": "sphère", "rayon": rp, "rayon_carton": 0.0},
        {"nom": f"sphère, {1000 * rp:g} mm sur le carton seul", "forme": "sphère", "rayon": 0.0,
         "rayon_carton": rp},
        {"nom": "sphère, 10 mm", "forme": "sphère", "rayon": 0.010, "rayon_carton": 0.0},
        {"nom": "paume Dex3, sans rayon", "forme": "paume Dex3", "rayon": 0.0, "rayon_carton": 0.0},
        {"nom": f"paume Dex3, {1000 * rp:g} mm", "forme": "paume Dex3", "rayon": rp,
         "rayon_carton": 0.0},
        {"nom": "main caoutchouc, sans rayon", "forme": "main caoutchouc", "rayon": 0.0,
         "rayon_carton": 0.0},
        {"nom": f"main caoutchouc, {1000 * rc:g} mm", "forme": "main caoutchouc", "rayon": rc,
         "rayon_carton": 0.0},
    ]


def theorie(cas: Mapping, mu: float = MU, force_n: float = SERRAGE_N) -> Optional[float]:
    """Couple (N·m) que les DEUX contacts d'un cas retiendraient : une plaque,
    pression uniforme sur son carré (levier moyen 0,383 × côté) ; un rayon de
    torsion r, μ N r par contact (ce que PhysX dit appliquer) ; None sans
    valeur attendue (forme sans rayon, outil)."""
    r = max(cas["rayon"], cas["rayon_carton"])
    if cas["forme"] == "plaque" and r == 0.0:
        cote = PLAQUE_M[0]
        return 2.0 * mu * force_n * 0.3826 * cote
    if r > 0.0:
        return 2.0 * mu * force_n * r
    return None


def controle_outil(rotation_rad: Optional[float], inertie: float,
                   couple_nm: float = COUPLE_OUTIL_NM, duree_s: float = DUREE_OUTIL_S
                   ) -> Tuple[bool, str]:
    """L'outil de couple, contrôlé sur le carton libre : ½ (C / I) t²."""
    attendu = 0.5 * couple_nm / inertie * duree_s ** 2
    if rotation_rad is None:
        return False, "outil de couple : le carton libre n'a pas été lu : aucune mesure n'est valable"
    ok = abs(rotation_rad - attendu) <= TOLERANCE_OUTIL * attendu
    return ok, (f"outil de couple : le carton libre a tourné de {math.degrees(rotation_rad):.2f}° "
                f"pour {math.degrees(attendu):.2f}° attendus (½ C t² / I), "
                f"{'dans' if ok else 'hors de'} ±{100 * TOLERANCE_OUTIL:.0f} %"
                + ("" if ok else " : aucune mesure n'est valable"))


def verdict(mesures: Mapping[str, Mapping]) -> Tuple[Optional[bool], Optional[float], str, List[str]]:
    """Lecture de W8. `mesures[nom du cas]` : {« retenu » : le plus petit des
    deux sens (N·m ; COUPLE_MAX_NM s'il a tenu), « points » : points de
    contact d'une forme au serrage}. Rend (hypothèse confirmée : True, False,
    ou None si les cas qui la jugent manquent ; facteur de PhysX, le couple
    mesuré sur μ N r ; la règle quand le rayon n'est que sur le carton :
    « max » ou « min » ; lignes du bilan)."""
    lignes = []

    def v(nom):
        m = mesures.get(nom)
        return None if m is None else m.get("retenu")

    rp = RAYONS_DEX3["hand_palm_link"]
    s0, s3 = v("sphère, sans rayon"), v(f"sphère, {1000 * rp:g} mm")
    s10, sc = v("sphère, 10 mm"), v(f"sphère, {1000 * rp:g} mm sur le carton seul")
    p0, pp = v("paume Dex3, sans rayon"), v(f"paume Dex3, {1000 * rp:g} mm")
    q0 = v("plaque, sans rayon")
    facteurs = []
    for val, r in ((s3, rp), (s10, 0.010), (pp, rp)):
        if val is not None:
            facteurs.append(val / (2.0 * MU * SERRAGE_N * r))
    facteur = float(np.median(facteurs)) if facteurs else None
    confirmee = None
    if s0 is not None and s3 is not None and s10 is not None:
        confirmee = (s0 < RIEN_NM and s3 > max(RIEN_NM, 2.0 * s0) and s10 > 2.0 * s3)
        lignes.append(
            f"un point de contact (sphère) : {s0:.3f} N·m retenus sans rayon, {s3:.3f} avec "
            f"{1000 * rp:g} mm, {s10:.3f} avec 10 mm (μ N r par contact : "
            f"{2 * MU * SERRAGE_N * rp:.3f} et {2 * MU * SERRAGE_N * 0.010:.3f})")
    if facteur is not None:
        lignes.append(f"PhysX retient {facteur:.2f} × μ N r sur un patch à un point d'ancrage "
                      f"(médiane de {len(facteurs)} cas ; 1 : ce qu'il dit appliquer)")
    regle = "?"
    if sc is not None and s3 is not None:
        regle = "max" if sc > 0.5 * s3 else "min"
        lignes.append(f"rayon sur le carton seul : {sc:.3f} N·m ({'comme sur la sphère : la règle est le plus grand des deux' if regle == 'max' else 'rien : la règle est le plus petit des deux, il faut le poser aussi sur le carton'})")
    if p0 is not None:
        lignes.append(f"paume Dex3 sans rayon : {p0:.3f} N·m"
                      + (" : rien, un seul point d'ancrage" if p0 < RIEN_NM else " : elle retient"))
    if q0 is not None:
        t = theorie({"forme": "plaque", "rayon": 0.0, "rayon_carton": 0.0})
        lignes.append(f"plaque plate sans rayon : {q0:.3f} N·m ({q0 / t:.2f} × la pression uniforme "
                      f"sur 8 × 8 cm, {t:.3f}) : un contact plan retient par ses points d'ancrage")
    if confirmee is None:
        lignes.append("HYPOTHÈSE NON JUGÉE : il manque un cas de la sphère")
    else:
        lignes.append("HYPOTHÈSE CONFIRMÉE : sans rayon, un contact à un seul point d'ancrage ne retient "
                      "rien en torsion ; le rayon minimal la donne" if confirmee else
                      "HYPOTHÈSE INFIRMÉE : un contact ponctuel retient en torsion sans rayon, ou le "
                      "rayon n'y change rien")
    return confirmee, facteur, regle, lignes


def ecrire_resultat(chemin: Path, confirmee: Optional[bool], facteur: Optional[float],
                    regle: str, mesures: Mapping) -> None:
    Path(chemin).write_text(json.dumps({"confirmee": confirmee, "facteur": facteur,
                                        "regle": regle, "mesures": mesures},
                                       ensure_ascii=False, indent=1), encoding="utf-8")


def lire_resultat(chemin: Path) -> Tuple[Optional[float], Optional[str], str]:
    """(facteur, règle, texte du journal) du dernier W8, ou (None, None, ce
    qui manque) : les bancs gardent alors le facteur 1 et la règle « max »
    (PhysX prend le plus grand des deux rayons ; W8 le vérifie)."""
    try:
        d = json.loads(Path(chemin).read_text(encoding="utf-8"))
        facteur = d.get("facteur")
        facteur = float(facteur) if facteur is not None and math.isfinite(float(facteur)) else None
        regle = d.get("regle") if d.get("regle") in ("max", "min") else None
    except (OSError, ValueError, TypeError) as exc:
        return None, None, f"W8 pas lu ({type(exc).__name__}) : facteur 1, rayon sur les mains seules"
    return facteur, regle, (f"W8 : facteur {facteur:.2f}" if facteur is not None else
                            "W8 : facteur non mesuré") + f", règle {regle or '?'}"


# ---------------------------------------------------------------------------
# Maillages (W8 : la paume Dex3 et la main caoutchouc en formes de contact).

def lire_stl(chemin) -> Tuple[np.ndarray, np.ndarray]:
    """Sommets (n × 3, m) et triangles (k × 3, indices) d'un fichier STL,
    binaire ou texte ; les sommets répétés d'un triangle à l'autre sont
    fusionnés."""
    d = Path(chemin).read_bytes()
    if d[:5] == b"solid" and b"facet" in d[:300]:
        v = np.array([[float(t) for t in ligne.split()[1:4]]
                      for ligne in d.decode("ascii", "replace").splitlines()
                      if ligne.strip().startswith("vertex")])
    else:
        n = struct.unpack("<I", d[80:84])[0]
        enr = np.frombuffer(d[84:84 + 50 * n], dtype=np.dtype(
            [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        v = enr["v"].reshape(-1, 3).astype(float)
    sommets, inverse = np.unique(np.round(v, 7), axis=0, return_inverse=True)
    return sommets, inverse.reshape(-1, 3)


def sommet_contact(sommets: np.ndarray, normale: np.ndarray, tolerance_m: float = 0.0003) -> np.ndarray:
    """Le point d'une forme qui touche en premier un plan de normale
    `normale` (la direction où elle avance) : le centre de ses sommets à
    `tolerance_m` près du plus avancé."""
    n = np.asarray(normale, dtype=float)
    h = np.asarray(sommets, dtype=float) @ n
    return np.asarray(sommets)[h >= h.max() - tolerance_m].mean(axis=0)


# ---------------------------------------------------------------------------
# Isaac Sim (imports à l'intérieur : ce module se lit aussi sans elle).

def regler_torsion(stage, racine: str, rayons: Mapping[str, float],
                   carton: Optional[Tuple[str, float]] = None) -> Tuple[int, str]:
    """Pose le rayon de torsion minimal (physxCollision:minTorsionalPatchRadius,
    et torsionalPatchRadius à 0 : rien qui dépende de l'enfoncement) sur
    chaque forme de collision sous `racine` dont le chemin contient un motif
    de `rayons` ({motif : rayon en m}, le premier qui va) ; avec `carton`
    (chemin, rayon), sur les siennes aussi. AVANT world.reset(). Rend (formes
    réglées, texte du journal)."""
    from pxr import PhysxSchema, UsdPhysics
    tables = [(racine, dict(rayons))] + ([(carton[0], {"": carton[1]})] if carton else [])
    compte: Dict[Tuple[str, float], int] = {}
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        chemin = str(prim.GetPath())
        for base, table in tables:
            if not chemin.startswith(base):
                continue
            motif = next((m for m in table if m in chemin), None)
            if motif is None:
                continue
            api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            api.CreateTorsionalPatchRadiusAttr().Set(0.0)
            api.CreateMinTorsionalPatchRadiusAttr().Set(float(table[motif]))
            cle = (motif or base, float(table[motif]))
            compte[cle] = compte.get(cle, 0) + 1
            break
    n = sum(compte.values())
    texte = ", ".join(f"{1000 * r:g} mm sur {k} forme(s) ({m})" for (m, r), k in sorted(compte.items()))
    return n, (f"torsion des contacts : rayon minimal {texte}" if n else
               f"torsion des contacts : AUCUNE forme de collision trouvée sous {racine}")


def formes_collision(stage, racine: str, motif: str) -> str:
    """Les formes de collision sous `racine` dont le chemin contient `motif`,
    pour le journal : combien, leur approximation (enveloppe convexe…) et la
    limite de sommets de l'enveloppe (64 par défaut dans PhysX) : ce qui fait
    qu'une paume touche en un point ou sur une face."""
    from pxr import UsdPhysics
    vus = []
    for prim in stage.Traverse():
        chemin = str(prim.GetPath())
        if prim.HasAPI(UsdPhysics.CollisionAPI) and chemin.startswith(racine) and motif in chemin:
            approx = prim.GetAttribute("physics:approximation")
            limite = prim.GetAttribute("physxConvexHullCollision:hullVertexLimit")
            vus.append(f"{approx.Get() if approx and approx.IsValid() else 'aucune (primitive)'}, "
                       f"limite {limite.Get() if limite and limite.IsValid() else 'par défaut'}")
    if not vus:
        return f"formes de collision {motif} : aucune sous {racine}"
    return f"formes de collision {motif} : {len(vus)} ({'; '.join(sorted(set(vus)))})"


def reglages_scene(stage) -> str:
    """Ce que la scène physique dit de son solveur et de son frottement
    (attributs physxScene:*), pour le journal : ce qui décide des points
    d'ancrage et de la torsion."""
    from pxr import UsdPhysics
    noms = ("solverType", "frictionType", "frictionCorrelationDistance",
            "frictionOffsetThreshold", "enableGPUDynamics")
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Scene):
            vus = []
            for nom in noms:
                attr = prim.GetAttribute(f"physxScene:{nom}")
                v = attr.Get() if attr and attr.IsValid() else None
                vus.append(f"{nom} {'(défaut)' if v is None else v}")
            return f"scène physique {prim.GetPath()} : " + ", ".join(vus)
    return "scène physique : introuvable"

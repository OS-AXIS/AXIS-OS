"""
Le contrôle avant de fermer, rejoué sur les VRAIES images de la caméra de tête de
l'essai GPU du 4 décembre 2026, 19 h 59 (docs/validation_port_carton.md §22.3).

Constat : les deux cartons rouges jamais revus de la pose de prise, « dessus vu
sur 15 à 20 cm de large, pour 24 : coupé sur le côté », à toutes les images du
contrôle (n° 7 à 9 et 11), alors qu'ils y sont entiers en largeur ; le vert
(la masse de référence) passait de justesse, le bleu aussi.
Mesuré sur ces images (test/donnees/t1_images_20261204_1959.npz : couleur et
profondeur recadrées sur la zone du contrôle, poses de la caméra, vérité) :
  1. le dessus rouge, de la pose de prise, sous les quatre lampes : rose pâle,
     saturation 0,21 à 0,29, médiane 0,24, sous le seuil de masque_couleur
     (SATURATION_MIN, 0,25) ; il n'en restait que 18 à 27 %, épars ; avec le
     seuil du contrôle (ConfigFacade.saturation_controle_min, 0,15) : tout ;
  2. le contrôle de la façade (_revoir_de_pres) sur ces images : avec 0,25,
     le message de l'essai (« coupé sur le côté ») ; avec 0,15, les rouges
     revus en largeur entière, à 0,3 cm et 0,1° de leur place vraie
     (poussés pendant l'insertion de 2,3 cm et 4,0°, puis de 2,0 cm et
     2,6° : vus poussés) ; le vert revu comme à l'essai, de bien plus de
     points ;
  3. rien d'autre dans la zone : le carton rouge retiré de l'image (sa
     profondeur effacée, d'après la vérité), le contrôle ne le revoit pas
     (moins de 200 points) : pas de prise à l'aveugle. La détection de loin,
     elle, garde SATURATION_MIN.
Sans la correction, 2 échoue (les rouges « coupés sur le côté »).
"""
import contextlib
import io
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis.couleur import SATURATION_MIN, masque_couleur  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis  # noqa: E402
from axis_os.services.navigation.service import Pose2D  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
DONNEES = Path(__file__).resolve().parent / "donnees" / "t1_images_20261204_1959.npz"
Z = np.load(DONNEES, allow_pickle=False)
# Montage de la caméra de tête du banc T1 sur le bassin (sim/validation/test_isaac_t1_tri_usine).
MONTAGE, VISEE = np.array([0.2, 0.0, 0.4]), np.array([1.5, 0.0, 0.05])


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def image(i):
    """(étiquette, colis observé, pose 2D du robot, nuage (rgb, points, caméra, t_ns),
    vérité [(couleur, centre, lacet OS en rad)]) de l'image n° i."""
    p = f"i{i:02d}_"
    eti = str(Z[p + "etiquette"])
    m = re.search(r"(\w+) vu en \(([-\d.]+), ([-\d.]+), ([-\d.]+)\), lacet ([-+\d.]+)", eti)
    obs = Colis(m.group(1), tuple(float(m.group(k)) for k in (2, 3, 4)), 0.25,
                math.radians(float(m.group(5))))
    rot, trans = Z[p + "rot"], Z[p + "trans"]
    # La pose du robot : la caméra visant le long de l'axe x du bassin.
    cap = math.atan2(float(rot[1, 2]), float(rot[0, 2]))
    c, s = math.cos(cap), math.sin(cap)
    pose = Pose2D(float(trans[0]) - c * MONTAGE[0], float(trans[1]) - s * MONTAGE[0], cap)
    nuage = None
    if p + "rgb" in Z:
        x0, y0, _, _ = (int(v) for v in Z[p + "cadre"])
        fx, fy, cx, cy = (float(v) for v in Z[p + "k"])
        rgb = Z[p + "rgb"]
        prof = Z[p + "prof_dmm"].astype(float) / 10000.0
        h, w = prof.shape
        v, u = np.mgrid[0:h, 0:w]
        d = np.where(prof > 0, prof, np.nan)
        pts = np.stack([(u + x0 - cx) / fx * d, (v + y0 - cy) / fy * d, d], axis=-1) @ rot.T + trans
        nuage = (rgb, pts, trans, int(round(float(Z[p + "t"]) * 1e9)))
    verite = [(str(cl), np.asarray(ce, dtype=float), float(la) + math.pi / 2)
              for cl, ce, la in zip(Z[p + "couleurs"], Z[p + "centres"], Z[p + "lacets"])]
    return eti, obs, pose, nuage, verite


class Service:
    """La perception, réduite à ce que lit le contrôle de près : l'image enregistrée."""

    def __init__(self, nuage):
        self.nuage = nuage

    def nuage_image(self, frame="world"):
        return self.nuage


with contextlib.redirect_stdout(io.StringIO()):
    ROBOT = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90))])
    ROBOT.start(fil=False)


def revoir(i, saturation=None, efface=None):
    """Le contrôle de près de la façade (_revoir_de_pres) sur l'image n° i : (carton
    revu ou None, pourquoi). `efface` : centre et lacet (vérité) d'un carton dont la
    profondeur est effacée de l'image (retiré)."""
    eti, obs, pose, nuage, _ = image(i)
    if efface is not None:
        rgb, pts, cam, t_ns = nuage
        c, a = efface
        u = np.array([math.cos(a), math.sin(a)])
        q = pts[..., :2] - c[:2]
        with np.errstate(invalid="ignore"):
            dedans = (np.abs(q @ u) <= 0.105) & (np.abs(q @ np.array([-u[1], u[0]])) <= 0.125) \
                & (pts[..., 2] > c[2] - 0.105) & (pts[..., 2] < c[2] + 0.105)
        pts = np.where(dedans[..., None], np.nan, pts)
        nuage = (rgb, pts, cam, t_ns)
    cfg = ConfigFacade(requete="{couleur}") if saturation is None else \
        ConfigFacade(requete="{couleur}", saturation_controle_min=saturation)
    f = FacadeServices(ROBOT.navigation, ROBOT.locomotion, ROBOT.manipulation, Service(nuage),
                       lambda: pose, lambda: 0.0, cap_prise=math.pi / 2, journal=lambda m: None,
                       cfg=cfg)
    n, _, pourquoi = f._revoir_de_pres(obs)
    return n, pourquoi, obs


ROUGES, VERTS = (7, 8, 9, 11), (1, 3, 5)

section("1. Le dessus rouge de la pose de prise : rose pâle")
for i in ROUGES:
    eti, obs, pose, (rgb, pts, _, _), verite = image(i)
    c, a = min(((ce, la) for cl, ce, la in verite if cl == "rouge"),
               key=lambda e: math.dist(e[0][:2], obs.position[:2]))
    u = np.array([math.cos(a), math.sin(a)])
    q = pts[..., :2] - c[:2]
    with np.errstate(invalid="ignore"):
        dessus = (np.abs(q @ u) <= 0.095) & (np.abs(q @ np.array([-u[1], u[0]])) <= 0.115) \
            & (np.abs(pts[..., 2] - (c[2] + 0.10)) < 0.01)
    x = rgb.astype(float) / 255.0
    sat = np.where(x.max(-1) > 0, (x.max(-1) - x.min(-1)) / np.maximum(x.max(-1), 1e-9), 0.0)[dessus]
    avant = masque_couleur(rgb, "rouge")[dessus].mean()
    apres = masque_couleur(rgb, "rouge", ConfigFacade().saturation_controle_min)[dessus].mean()
    check(f"Image {i} ({eti[:8]}) : dessus rouge, {int(dessus.sum())} pixels, saturation "
          f"{np.percentile(sat, 1):.2f} à {np.percentile(sat, 99):.2f} (médiane {np.median(sat):.2f}) ; "
          f"gardés à {SATURATION_MIN:g} : {100 * avant:.0f} %, à "
          f"{ConfigFacade().saturation_controle_min:g} : {100 * apres:.0f} %",
          dessus.sum() > 20000 and np.median(sat) < SATURATION_MIN and avant < 0.35 and apres > 0.98,
          f"{avant} {apres}")

section("2. Le contrôle de la façade sur ces images")
for i in ROUGES:
    eti, obs, pose, _, verite = image(i)
    n0, p0, _ = revoir(i, saturation=SATURATION_MIN)
    n, p, _ = revoir(i)
    c, a = min(((ce, la) for cl, ce, la in verite if cl == "rouge"),
               key=lambda e: math.dist(e[0][:2], obs.position[:2]))
    ec = 100 * math.dist(n.position[:2], c[:2]) if n is not None else 99.0
    ea = abs(math.degrees(math.remainder(n.lacet - a, math.pi))) if n is not None else 99.0
    bouge = 100 * math.dist(c[:2], obs.position[:2])
    tourne = abs(math.degrees(math.remainder(a - obs.lacet, math.pi)))
    # À 0,25, chaque contrôle rouge de l'essai n'avait gardé qu'une image sur 25 et 30 :
    # l'image 11 est celle du 2e (largeur gardée juste au-dessus de 20 cm).
    avant = (f"« {p0} » (le message de l'essai)" if n0 is None else
             f"gardée de justesse ({n0.vu}), la seule de son contrôle")
    check(f"Image {i} : à {SATURATION_MIN:g}, {avant} ; à "
          f"{ConfigFacade().saturation_controle_min:g}, {n.vu if n else p} — à {ec:.1f} cm et "
          f"{ea:.1f}° de sa place vraie (poussé de {bouge:.1f} cm et {tourne:.1f}° pendant "
          f"l'insertion, depuis l'observation)",
          (i == 11 or (n0 is None and "coupé sur le côté" in p0)) and n is not None
          and "23 ×" in n.vu and ec < 0.6 and ea < 1.0, f"{p0} / {p} / {ec} {ea}")
ESSAI = {1: (2.5, 2.4), 3: (2.2, 1.3), 5: (1.9, 1.0)}      # journal de l'essai, au seuil 0,25
for i in VERTS:
    eti, obs, *_ = image(i)
    n0, _, _ = revoir(i, saturation=SATURATION_MIN)
    n, p, _ = revoir(i)
    b0, t0 = (100 * math.dist(n0.position[:2], obs.position[:2]),
              abs(math.degrees(math.remainder(n0.lacet - obs.lacet, math.pi)))) if n0 else (99, 99)
    b, t = (100 * math.dist(n.position[:2], obs.position[:2]),
            abs(math.degrees(math.remainder(n.lacet - obs.lacet, math.pi)))) if n else (99, 99)
    pts0 = int(re.search(r"(\d+) points", n0.vu).group(1)) if n0 else 0
    pts1 = int(re.search(r"(\d+) points", n.vu).group(1)) if n else 0
    check(f"Masse, image {i} : revue à {b:.1f} cm et {t:.1f}° de l'observation (l'essai : "
          f"{ESSAI[i][0]} cm et {ESSAI[i][1]}°), de {pts1} points (à {SATURATION_MIN:g} : {pts0})",
          n is not None and abs(b - b0) < 0.5 and abs(t - t0) < 1.0 and pts1 > 5 * pts0
          and abs(b0 - ESSAI[i][0]) < 0.35 and abs(t0 - ESSAI[i][1]) < 0.5,
          f"{b} {t} / {b0} {t0} / {pts1} {pts0}")

section("3. Rien d'autre dans la zone : retiré, pas revu")
for i in ROUGES:
    eti, obs, pose, _, verite = image(i)
    c, a = min(((ce, la) for cl, ce, la in verite if cl == "rouge"),
               key=lambda e: math.dist(e[0][:2], obs.position[:2]))
    n, p, _ = revoir(i, efface=(c, a))
    check(f"Image {i}, carton rouge retiré (sa profondeur effacée) : « {p} » — pas de prise à "
          f"l'aveugle", n is None and "point(s) rouge à sa place" in p, p)
check(f"La détection de loin garde son seuil (SATURATION_MIN {SATURATION_MIN:g})",
      abs(SATURATION_MIN - 0.25) < 1e-9)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

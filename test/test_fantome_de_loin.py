"""
Filtre anti-fantôme : un carton vu de loin n'est plus écarté parce que le
bord de son masque tombe sur le fond.

Constat GPU (essai T1 du 26 novembre 2026, 15 h 29) : la calibration de
charge n'a jamais été faite, « masse de référence pas vue sur la table de
prise ». Vue robot, de 8 à 26 s : le cube vert (24 × 20 × 20 cm), seul sur la
table de prise, est détecté, mais écarté par PerceptionCouleur._fantome :
« écartée : ?.85 × 0.38 m (masque et profondeur), trop grand pour un carton »
(au plus 0,47 × 0,30). Le robot est à la pose de départ, la caméra de tête à
1,4 m du cube. Juste derrière l'arête haute du cube, dans l'image, il y a la
table C, à 5,8 m ; de part et d'autre, le sol, à 6,4 m. Les pixels du bord du
masque prennent cette profondeur. Le nuage s'étire le long des rayons, et
les centiles 5/95 de taille_metrique ne tiennent plus dès que ce fond dépasse
5 % du masque : avec 3 pixels de débord, 5,4 % du masque, 4,60 m mesurés.

Désormais (taille_metrique, PerceptionCouleur._fantome) : avant de mesurer,
les points dont la distance à la caméra s'écarte de la médiane du masque de
plus que le diamètre du plus grand objet admis (0,56 m pour ces cartons) sont
écartés.
  1. le cube du 26/11, de loin, masque débordant de 3 à 8 pixels : gardé, à
     sa taille (sans ce filtre, écarté comme à l'essai) ;
  2. le cadre qui englobe aussi la table C, comme sur la vidéo : gardé ;
  3. le filtre écarte toujours une vraie table de 0,85 m, le plateau de la
     table de prise, un objet trop petit, le cadre sur toute l'image (le sol
     bleu, fantôme du GPU) et le même cadre décollé des bords ;
  4. pendant la marche vers le poste de prise, les trois cartons de la
     table, masques débordants : plus aucun écarté (avant : les trois, de
     1,2 à 1,3 m de leur face avant) ;
  5. un objet attendu « pas vu » : le journal dit chaque détection de la
     dernière image et pourquoi elle a été écartée ; le banc T1 s'en sert
     pour la calibration de charge (avant : un échec muet).

Banc synthétique : la vraie chaîne (PerceptionService, PerceptionCouleur), la
caméra de tête du banc T1 (0,2 m devant et 0,4 m au-dessus du bassin, 15° vers
le bas, 640 × 480, focale 550 pixels), la scène T1 (table de prise, table C,
étagères), rendue par lancer de rayons (profondeur, couleur), un détecteur
idéal et un masque « SAM de loin » : celui de l'objet, élargi de quelques
pixels sur ce qu'il y a derrière.
"""
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis.couleur import PerceptionCouleur, taille_metrique  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.hal.core.frames import (  # noqa: E402
    FRAME_BASE, FRAME_CAMERA, FRAME_WORLD, FrameTree, Transform, camera_optical_to_link,
)
from axis_os.hal.core.types import CameraFrame, CameraIntrinsics, Quaternion, Vector3  # noqa: E402
from axis_os.services.base import ServiceResult  # noqa: E402
from axis_os.services.manipulation.service import Etat  # noqa: E402
from axis_os.services.navigation.service import EtatNavigation, Pose2D  # noqa: E402
from axis_os.services.perception.service import Detection, PerceptionService  # noqa: E402

FAIL = 0
K = CameraIntrinsics(fx=550.0, fy=550.0, cx=320.0, cy=240.0)
W, H = 640, 480
BASSIN_Z = 0.748
MONTAGE, VISEE = np.array([0.2, 0.0, 0.4]), np.array([1.5, 0.0, 0.05])
CAP = math.pi / 2                             # face à +y, comme dans la scène T1
DIMS = (0.24, 0.20, 0.20)
H_MAX, V_MAX = 1.5 * math.hypot(DIMS[0], DIMS[1]), 1.5 * DIMS[2]
COULEURS = {"vert": (26, 153, 51), "bleu": (26, 64, 204), "rouge": (204, 26, 26),
            "table": (230, 210, 150), "sol": (115, 179, 217)}


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def camera(x, y, cap):
    """Pose de la caméra de tête (centre, rotation optique -> monde)."""
    b = np.array([x, y, BASSIN_Z])
    cam, vise = b + rz(cap) @ MONTAGE, b + rz(cap) @ VISEE
    f = (vise - cam) / np.linalg.norm(vise - cam)
    r = np.cross(f, [0.0, 0.0, 1.0])
    r /= np.linalg.norm(r)
    return cam, np.stack([r, np.cross(f, r), f], 1)


def boite(x0, x1, y0, y1, z0, z1, couleur="table"):
    return (np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]),
            np.array([(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2]), couleur)


# La scène T1 (scene_demo.py) : table de prise (plateau à 0,80), table C au
# fond, étagères de part et d'autre.
DECOR = {"plateau": boite(3.2, 4.8, 2.0, 2.6, 0.76, 0.80),
         "table C": boite(3.5, 4.5, 6.6, 7.2, 0.0, 0.80),
         "étagère G": boite(2.4, 2.8, 3.6, 7.6, 0.0, 2.0),
         "étagère D": boite(5.2, 5.6, 3.6, 7.6, 0.0, 2.0)}


def carton(x, couleur, dims=DIMS, y=2.10):
    larg, prof, haut = dims
    return boite(x - larg / 2, x + larg / 2, y - prof / 2, y + prof / 2, 0.80, 0.80 + haut,
                 couleur)


def touche(c, d, demi):
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (-demi - c) / d, (demi - c) / d
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    return np.where((tmax >= tmin) & (tmax > 0), np.where(tmin > 0, tmin, np.inf), np.inf)


def rendre(objets, x, y, cap):
    """(profondeur, nom de l'objet par pixel, ou « sol »)."""
    cam, rot = camera(x, y, cap)
    v, u = np.mgrid[0:H, 0:W]
    ray = np.stack([(u - K.cx) / K.fx, (v - K.cy) / K.fy, np.ones((H, W))], -1).reshape(-1, 3)
    d = ray @ rot.T
    s, ident = np.full(len(d), np.inf), np.full(len(d), "sol", dtype=object)
    for nom, (c, demi, _) in objets.items():
        t = touche(cam - c, d, demi)
        ident = np.where(t < s, nom, ident)
        s = np.minimum(s, t)
    with np.errstate(divide="ignore", invalid="ignore"):
        sol = np.where(d[:, 2] < 0, -cam[2] / d[:, 2], np.inf)
    ident = np.where(sol < s, "sol", ident)
    return np.minimum(s, sol).reshape(H, W), ident.reshape(H, W)


def elargir(m, k):
    out = m.copy()
    for _ in range(k):
        o = out.copy()
        o[1:] |= out[:-1]
        o[:-1] |= out[1:]
        o[:, 1:] |= out[:, :-1]
        o[:, :-1] |= out[:, 1:]
        out = o
    return out


class Banc:
    """Robot immobile en (x, y, cap) devant la scène `objets` ; le détecteur
    rend, pour chaque nom de `cibles`, le cadre de cet objet élargi de
    `debord` pixels de chaque côté, comme ceux, un peu larges, d'un vrai
    détecteur (ou `cadre` s'il est donné) ; le masque est celui de l'objet,
    élargi de `debord` pixels sur ce qu'il y a derrière (SAM de loin)."""

    def __init__(self, objets, cibles, x=4.0, y=0.5, debord=3, cadre=None, couleurs=("vert",)):
        self.objets, self.cibles, self.debord, self.cadre = objets, list(cibles), debord, cadre
        self.prof, self.ident = rendre(objets, x, y, CAP)
        self.cam_monde = camera(x, y, CAP)[0]
        tree = FrameTree()
        a = math.atan2(-(VISEE[2] - MONTAGE[2]), VISEE[0] - MONTAGE[0])
        tree.set(Transform(FRAME_BASE, FRAME_CAMERA, translation=Vector3(*map(float, MONTAGE)),
                           rotation=Quaternion(w=math.cos(a / 2), x=0.0, y=math.sin(a / 2), z=0.0)))
        tree.set(camera_optical_to_link())
        tree.set(Transform(FRAME_WORLD, FRAME_BASE, translation=Vector3(x, y, BASSIN_Z),
                           rotation=Quaternion(w=math.cos(CAP / 2), x=0.0, y=0.0,
                                               z=math.sin(CAP / 2))))
        banc = self

        class Camera:
            def is_healthy(self):
                return True

            def initialize(self):
                return None

            def get_intrinsics(self):
                return K

            def capture(self):
                img = np.empty((H, W, 3), dtype=np.uint8)
                img[...] = COULEURS["sol"]
                for nom, (_, _, coul) in banc.objets.items():
                    img[banc.ident == nom] = COULEURS[coul]
                return CameraFrame(W, H, "rgb8", img.tobytes(), timestamp_ns=0)

            def capture_depth(self):
                return banc.prof

        class Detecteur:
            is_open_vocabulary = True
            stats = {}

            def detect(self, frame, query=None):
                dets = []
                for nom in banc.cibles:
                    if banc.cadre is not None:
                        dets.append(Detection(query, 0.4, banc.cadre))
                        continue
                    if nom == "image":
                        dets.append(Detection(query, 0.2, (0, 0, W, H)))
                        continue
                    ys, xs = np.nonzero(banc.ident == nom)
                    k = banc.debord
                    x0, y0 = max(0, xs.min() - k), max(0, ys.min() - k)
                    x1, y1 = min(W - 1, xs.max() + k), min(H - 1, ys.max() + k)
                    dets.append(Detection(query, 0.4, (int(x0), int(y0), int(x1 - x0 + 1),
                                                       int(y1 - y0 + 1))))
                return dets

        class Masque:
            def masque(self, image, bbox):
                x, y, w, h = (int(v) for v in bbox)
                dans = np.zeros((H, W), dtype=bool)
                dans[y:y + h, x:x + w] = True
                if w >= W - 1 and h >= H - 1:          # cadre sur toute l'image : le sol
                    return dans & (banc.ident == "sol")
                objet = np.isin(banc.ident, [n for n in banc.cibles if n != "image"])
                if banc.cadre is not None:             # SAM sur un cadre plus large : ce
                    objet = np.isin(banc.ident, [n for n in banc.objets if n != "plateau"])
                return dans & elargir(objet & dans, banc.debord)

        self.service = PerceptionService(Camera(), tree, Detecteur(), depth_camera=Camera(),
                                         segmenteur=Masque())
        self.service.start()
        self.percep = PerceptionCouleur(self.service, Camera(), list(couleurs),
                                        requetes=("a box",), dims=DIMS)

    def chercher(self, couleur):
        r = self.percep.find(couleur, now_ns=0)
        return r, self.percep.diagnostic["detections"]

    def sans_filtre(self, i=0):
        """Taille mesurée comme avant (sans le filtre de distance) sur les
        points de la détection n° i."""
        cle = tuple(self.percep.diagnostic["detections"][i]["bbox"])
        return taille_metrique(self.service.derniers_points[cle])


section("1. Le cube du 26/11, de loin : gardé, à sa taille")
scene = {**DECOR, "cube": carton(4.0, "vert")}
for debord in (3, 5, 8):
    b = Banc(scene, ["cube"], debord=debord)
    r, dets = b.chercher("vert")
    e = dets[0]
    av = b.sans_filtre()
    cube = b.ident == "cube"
    fond = (elargir(cube, debord) & ~cube & (b.prof > b.prof[cube].max() + 0.5)).sum()
    part = fond / elargir(cube, debord).sum()
    check(f"Masque débordant de {debord} px ({100 * part:.1f} % du masque sur le fond, à plus de "
          f"0,5 m derrière le cube) : gardé, vu vert, le milieu de sa face avant en (4.00, 2.00) "
          f"à 3 cm près ; sans le filtre de distance, {av[0]:.2f} × {av[1]:.2f} m, écarté comme "
          f"à l'essai",
          r.ok and len(r.value) == 1 and not e.get("rejet") and e.get("couleur") == "vert"
          and math.dist((r.value[0].position_3d.x, r.value[0].position_3d.y), (4.0, 2.00)) < 0.03
          and part > 0.05 and (av[0] > H_MAX or av[1] > V_MAX), f"{e} {av}")
b = Banc(scene, ["cube"], debord=3)
cube = b.ident == "cube"
check("… derrière ses bords, dans l'image : la table C à plus de 5 m, le sol à plus de 6 m "
      "(rendu de la scène T1, pose de départ)",
      {str(n) for n in np.unique(b.ident[elargir(cube, 3) & ~cube])} >= {"table C", "sol"}
      and b.prof[elargir(cube, 3) & (b.ident == "table C")].min() > 5.0
      and b.prof[elargir(cube, 3) & (b.ident == "sol")].min() > 6.0)

section("2. Le cadre qui englobe aussi la table C (vu sur la vidéo)")
ys, xs = np.nonzero(cube)
haut_c = np.nonzero(b.ident[:, (xs.min() + xs.max()) // 2] == "table C")[0].min()
cadre = (int(xs.min()), int(haut_c), int(xs.max() - xs.min() + 1), int(ys.max() - haut_c + 1))
b2 = Banc(scene, ["cube"], debord=2, cadre=cadre)
r, dets = b2.chercher("vert")
av = b2.sans_filtre()
check(f"Cadre du haut de la table C au bas du cube, masque du cube et de la table C : gardé, vert "
      f"(sans le filtre : {av[0]:.2f} × {av[1]:.2f} m)",
      r.ok and len(r.value) == 1 and not dets[0].get("rejet") and av[0] > H_MAX, f"{dets} {av}")

section("3. Le filtre écarte toujours ce qui n'est pas un carton")
table = {**DECOR, "petite table": boite(3.575, 4.425, 2.6, 3.1, 0.80, 1.05, "vert")}
b = Banc(table, ["petite table"], x=4.0, y=1.2, debord=3)
r, dets = b.chercher("vert")
check(f"Vraie table de 0,85 m, verte, vue de près, masque débordant : écartée, « trop grand » "
      f"({dets[0].get('rejet', '')[:60]})",
      r.value == [] and "trop grand pour un carton" in dets[0].get("rejet", ""), str(dets))
b = Banc(table, ["petite table"], x=4.0, y=0.5, debord=3)
r, dets = b.chercher("vert")
check("… et de loin (2,1 m) : écartée aussi",
      r.value == [] and "trop grand pour un carton" in dets[0].get("rejet", ""), str(dets))
plateau = {**DECOR, "plateau": boite(3.2, 4.8, 2.0, 2.6, 0.76, 0.80, "vert")}
for y_, ou in ((1.2, "de près (0,6 m)"), (0.5, "de loin (1,3 m)")):
    b = Banc(plateau, ["plateau"], x=4.0, y=y_, debord=3)
    r, dets = b.chercher("vert")
    check(f"Plateau de la table de prise (1,6 × 0,6 m), vert, {ou} : écarté, « trop grand » "
          f"({dets[0].get('rejet', '')[:60]})",
          r.value == [] and "trop grand pour un carton" in dets[0].get("rejet", ""), str(dets))
petit = {**DECOR, "étiquette": carton(4.0, "vert", dims=(0.06, 0.04, 0.05))}
b = Banc(petit, ["étiquette"], x=4.0, y=1.2, debord=1)
r, dets = b.chercher("vert")
check(f"Objet de 6 × 4 × 5 cm : écarté, « trop petit » ({dets[0].get('rejet', '')[:60]})",
      r.value == [] and "trop petit pour un carton" in dets[0].get("rejet", ""), str(dets))
sol = {**DECOR, "cube": carton(4.0, "vert")}
b = Banc(sol, ["image"], couleurs=("bleu",))
r, dets = b.chercher("bleu")
check("Cadre sur toute l'image, sol bleu (le fantôme du GPU) : écarté",
      r.value == [] and "quatre bords" in dets[0].get("rejet", ""), str(dets))
b = Banc(sol, ["image"], couleurs=("bleu",), cadre=(2, 2, W - 4, H - 4))
b.service._segmenteur.masque = lambda image, bbox: np.pad(
    b.ident[2:H - 2, 2:W - 2] == "sol", 2, constant_values=False)
r, dets = b.chercher("bleu")
check("… même cadre décollé des bords, masque sur le sol : écarté par sa taille, malgré le filtre "
      "de distance (le sol reste large de plusieurs mètres)",
      r.value == [] and "trop grand pour un carton" in dets[0].get("rejet", ""), str(dets))

section("4. Pendant la marche vers le poste de prise : les cartons de la table")
table3 = {**DECOR, "bleu": carton(3.6, "bleu"), "rouge 4.0": carton(4.0, "rouge"),
          "rouge 4.4": carton(4.4, "rouge")}
ecartes_avant, ecartes, vus = 0, 0, 0
for y in (0.5, 0.6, 0.7, 0.8, 0.9, 1.0):
    for nom, coul in (("bleu", "bleu"), ("rouge 4.0", "rouge"), ("rouge 4.4", "rouge")):
        b = Banc(table3, [nom], x=4.0, y=y, debord=3, couleurs=(coul,))
        r, dets = b.chercher(coul)
        vus += 1
        ecartes += bool(dets[0].get("rejet"))
        t = b.sans_filtre()
        ecartes_avant += t[0] > H_MAX or t[1] > V_MAX
check(f"Robot de y = 0,5 à 1,0 m, masques débordant de 3 px : {ecartes} carton(s) écarté(s) sur "
      f"{vus} détections (sans le filtre de distance : {ecartes_avant})",
      ecartes == 0 and ecartes_avant > 0, f"{ecartes} {ecartes_avant}")

section("5. « Pas vue » : le journal dit ce que la dernière image a vu, et pourquoi")
petit = {**DECOR, "étiquette": carton(4.0, "vert", dims=(0.06, 0.04, 0.05)),
         "bleu": carton(3.6, "bleu")}
b = Banc(petit, ["étiquette", "bleu"], x=4.0, y=1.2, debord=1, couleurs=("vert", "bleu"))
nav = SimpleNamespace(etat=EtatNavigation.ARRIVE, carte=None, annuler=lambda: None,
                      aller_vers=lambda dest: ServiceResult(ok=True))
loco = SimpleNamespace(halt=lambda: None, set_velocity=lambda *a: None, dernier_verdict=None,
                       bande_morte=0.05)
manip = SimpleNamespace(etat=Etat.LIBRE, mesures=None, reinitialiser=lambda *a: None)
facade = FacadeServices(nav, loco, manip, b.percep, lambda: Pose2D(4.0, 1.2, CAP), lambda: 0.0,
                        CAP, journal=lambda m: None, cfg=ConfigFacade(requete="{couleur}"))
vus = facade.chercher("vert")
texte = facade.detections_vues("vert")
check(f"Rien de vert retenu : « {texte[:150]}… »", vus == [] and texte.startswith("2 détection(s)")
      and "écartée : 0.05 × 0.05 m (masque et profondeur), trop petit pour un carton" in texte
      and "couleur lue : bleu" in texte, texte)
src = (Path(__file__).resolve().parents[1] / "sim" / "validation"
       / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
check("Banc T1 : la calibration de charge « pas vue » le dit avec la dernière image "
      "(facade.detections_vues), jamais un échec muet",
      "masse de référence pas vue sur la table de prise en 20 s ; " in src
      and "facade.detections_vues('vert')" in src
      and 'charge_non_faite("masse de référence pas vue sur la table de prise")' not in src)

print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)

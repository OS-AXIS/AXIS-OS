"""
Caméra de tête du banc T1, pour les tests : image de profondeur (distance au
plan image) rendue par lancer de rayons sur des boîtes orientées, au montage
et aux paramètres du banc (sim/validation/test_isaac_t1_tri_usine.py :
640 × 480, focale 18 mm pour 20,955 mm d'ouverture, montée sur le bassin en
(0,2 ; 0 ; 0,4), visant (1,5 ; 0 ; 0,05)). La géométrie seule : ni bruit, ni
mains, ni ombres.
"""
import math

import numpy as np

from axis_os.hal.core.types import CameraIntrinsics
from axis_os.services.perception.boite import points_du_masque

MONTAGE, VISEE = np.array([0.2, 0.0, 0.4]), np.array([1.5, 0.0, 0.05])
LARGEUR_PX, HAUTEUR_PX = 640, 480
FOCALE_PX = LARGEUR_PX * 18.0 / 20.955
# Couleurs rendues (octets RVB) : celle d'un objet est le premier mot de son
# nom qui en est une (« carton rouge », « masse vert »), sinon « table ».
RVB = {"rouge": (204, 26, 26), "vert": (26, 153, 51), "bleu": (26, 64, 204),
       "jaune": (220, 200, 30), "table": (230, 228, 222), "sol": (115, 179, 217),
       "fond": (200, 200, 205)}


def couleur_nom(nom):
    return next((m for m in str(nom).split() if m in RVB), "table")


def intrinseques(echelle=1.0):
    """Paramètres de la caméra, l'image réduite de `echelle` (1 : 640 × 480)."""
    f = FOCALE_PX * echelle
    return CameraIntrinsics(fx=f, fy=f, cx=LARGEUR_PX * echelle / 2.0,
                            cy=HAUTEUR_PX * echelle / 2.0, distortion=())


def r_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def r_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def camera(r_bassin, p_bassin=(0.0, 0.0, 0.0)):
    """Pose optique (œil, rotation optique -> monde ; x à droite, y en bas,
    z devant) de la caméra de tête, le bassin en `p_bassin`, tourné de
    `r_bassin` (son montage et sa visée tournent avec lui, sans roulis)."""
    oeil = np.asarray(p_bassin, dtype=float) + r_bassin @ MONTAGE
    axe = VISEE - MONTAGE
    r_lien = r_bassin @ r_y(math.atan2(-axe[2], axe[0]))
    return oeil, r_lien @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def rendre(oeil, r_opt, boites, k=None):
    """(profondeur, indice de la boîte vue ou -1) de chaque pixel ; `boites` :
    (centre, rotation boîte -> monde, demi-tailles)."""
    k = k or intrinseques()
    h, w = int(round(2 * k.cy)), int(round(2 * k.cx))
    v, u = np.mgrid[0:h, 0:w]
    d = np.stack([(u - k.cx) / k.fx, (v - k.cy) / k.fy, np.ones(u.shape)], axis=-1).reshape(-1, 3)
    dw = d @ r_opt.T
    meilleur, qui = np.full(len(dw), np.inf), np.full(len(dw), -1)
    for i, (c, rot, demi) in enumerate(boites):
        o, dd = (oeil - np.asarray(c, dtype=float)) @ rot, dw @ rot
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (-demi - o) / dd, (demi - o) / dd
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        t = np.where((tmax >= tmin) & (tmax > 0), np.where(tmin > 0, tmin, tmax), np.inf)
        plus_pres = t < meilleur
        meilleur, qui = np.where(plus_pres, t, meilleur), np.where(plus_pres, i, qui)
    prof = np.where(np.isfinite(meilleur), meilleur, 0.0).reshape(h, w)
    return prof, qui.reshape(h, w)


def points(prof, oeil, r_opt, masque, k=None):
    """Points 3D (repère monde) des pixels du masque."""
    return points_du_masque(prof, k or intrinseques(), r_opt, oeil, masque=masque, pas=1)


class PerceptionProfondeur:
    """La perception simulée du robot simulé léger (positions exactes), plus
    les points 3D de chaque carton vus par cette caméra de tête, rendue depuis
    la pose du robot : son masque et le plateau autour, ce qu'en lit la façade
    de l'app de tri (_boite). `plateaux` : (xmin, xmax, ymin, ymax, z) ; sans
    eux, un plateau sous le premier carton. `echelle` : l'image réduite."""

    def __init__(self, robot, plateaux=(), echelle=0.5):
        self.r, self.base, self.plateaux = robot, robot.perception, list(plateaux)
        self.k = intrinseques(echelle)
        self.derniers_points = {}
        self.derniere_image_ns = None

    def _rendre(self):
        """(œil, rotation optique, profondeur, objet par pixel, objets) vus
        de la pose du robot ; les plateaux après les objets."""
        r = self.r
        oeil, r_opt = camera(r_z(r.heading), (r.x, r.y, r.hauteur_bassin))
        objets = [o for o in r.objects if o is not r.held]
        plateaux = self.plateaux or [
            (o.position[0] - 0.1, o.position[0] + 0.8, o.position[1] - 1.2, o.position[1] + 1.2,
             o.position[2] - o.size[2] / 2) for o in objets[:1]]
        boites = [(np.array(o.position), r_z(o.lacet), np.array([o.size[1], o.size[0],
                                                               o.size[2]]) / 2) for o in objets]
        boites += [(np.array([(x0 + x1) / 2, (y0 + y1) / 2, z - 0.01]), np.eye(3),
                    np.array([(x1 - x0) / 2, (y1 - y0) / 2, 0.01])) for x0, x1, y0, y1, z in plateaux]
        prof, qui = rendre(oeil, r_opt, boites, k=self.k)
        return oeil, r_opt, prof, qui, objets

    def nuage_image(self, frame="world"):
        """Comme PerceptionService.nuage_image : (image H × W × 3, points du
        monde H × W × 3 (NaN hors des objets), œil, instant ns) ; chaque
        objet de sa couleur (couleur_nom), les plateaux de celle d'une table."""
        oeil, r_opt, prof, qui, objets = self._rendre()
        self.derniere_image_ns = int(self.r.clock() * 1e9)
        palette = np.array([RVB[couleur_nom(o.label)] for o in objets] + [RVB["table"]]
                           * (int(qui.max()) + 1 - len(objets)) + [RVB["fond"]], dtype=np.uint8)
        rgb = palette[np.where(qui >= 0, qui, len(palette) - 1)]
        k = self.k
        h, w = prof.shape
        v, u = np.mgrid[0:h, 0:w]
        d = np.where(qui >= 0, prof, np.nan)
        pts = np.stack([(u - k.cx) / k.fx * d, (v - k.cy) / k.fy * d, d], axis=-1) @ r_opt.T + oeil
        return rgb, pts, oeil, self.derniere_image_ns

    def find(self, query, now_ns=None, frame="base"):
        from axis_os.services.base import ServiceResult
        from axis_os.services.perception.service import Detection
        res = self.base.find(query, now_ns=now_ns, frame=frame)
        self.derniere_image_ns = self.base.derniere_image_ns
        if not res.ok:
            return res
        oeil, r_opt, prof, qui, objets = self._rendre()
        tout = points(prof, oeil, r_opt, qui >= 0, k=self.k)
        dets, self.derniers_points = [], {}
        for i, d in enumerate(res.value):
            o = next((o for o in objets if o.label == d.label), None)
            if o is None:
                continue
            pts = points(prof, oeil, r_opt, qui == objets.index(o), k=self.k)
            pres = np.all(np.abs(tout[:, :2] - np.asarray(o.position[:2])) < 0.2, axis=1) \
                & (tout[:, 2] < o.position[2] - o.size[2] / 2 + 0.005)
            bbox = (10 * i, 0, 1, 1)
            self.derniers_points[bbox] = np.concatenate([pts, tout[pres]])
            dets.append(Detection(label=d.label, confidence=d.confidence, bbox=bbox,
                                  direction=d.direction, position_3d=d.position_3d,
                                  timestamp_ns=d.timestamp_ns, frame=d.frame))
        return ServiceResult(ok=True, value=dets)


# ── La vraie chaîne de perception, sur la scène T1 rendue ───────────────────

def rendre_scene(oeil, r_opt, boites, k=None):
    """Comme rendre(), avec le sol (z = 0) : (profondeur, indice de la boîte
    vue, -2 pour le sol, -1 pour le ciel)."""
    k = k or intrinseques()
    prof, qui = rendre(oeil, r_opt, boites, k)
    h, w = prof.shape
    v, u = np.mgrid[0:h, 0:w]
    dz = np.stack([(u - k.cx) / k.fx, (v - k.cy) / k.fy, np.ones(u.shape)], axis=-1) @ r_opt[2]
    with np.errstate(divide="ignore", invalid="ignore"):
        t_sol = np.where(dz < 0, -oeil[2] / dz, np.inf)
    sol = t_sol < np.where(qui >= 0, prof, np.inf)
    return np.where(sol, t_sol, prof), np.where(sol, -2, qui)


def decor_t1():
    """La scène T1 (scene_demo) : tables, blocs pleins jusqu'à leur plateau,
    et étagères (2 m) : [(nom, centre, demi-tailles, couleur)]."""
    from axis_os.apps.tri_colis import scene_demo as sd
    tables = [("table de prise", sd.TABLE_PRISE)] + [(f"table {n}", t)
                                                     for n, t in sd.TABLES_DEPOSE.items()]
    sortie = [(nom, ((t.xmin + t.xmax) / 2, (t.ymin + t.ymax) / 2, sd.PLATEAU / 2),
               ((t.xmax - t.xmin) / 2, (t.ymax - t.ymin) / 2, sd.PLATEAU / 2), "table")
              for nom, t in tables]
    return sortie + [(f"étagère {i}", ((e.xmin + e.xmax) / 2, (e.ymin + e.ymax) / 2, 1.0),
                      ((e.xmax - e.xmin) / 2, (e.ymax - e.ymin) / 2, 1.0), "fond")
                     for i, e in enumerate(sd.ETAGERES)]


def elargir(m, k):
    """Le masque `m` élargi de `k` pixels (4-voisins)."""
    out = m.copy()
    for _ in range(k):
        o = out.copy()
        o[1:] |= out[:-1]
        o[:-1] |= out[1:]
        o[:, 1:] |= out[:, :-1]
        o[:, :-1] |= out[:, 1:]
        out = o
    return out


class ChaineT1:
    """La vraie chaîne de perception de l'app de tri (PerceptionService,
    masque, PerceptionCouleur ; `percep`, à donner à la façade) sur la caméra
    de tête du banc T1, rendue depuis la pose du robot simulé `robot` dans la
    scène T1 (sol, tables, étagères, et ses objets, chacun de sa couleur), le
    bassin penché de `tangage_bassin_deg` (2,6° debout sur GPU). Ce qu'a
    montré l'essai GPU du 4 décembre 2026 (vue robot) :
      - le détecteur (OWLv2) ne rend un objet en forme de boîte (carton,
        table, étagère) que s'il est en entier dans l'image : le carton à la
        pose d'attente, à chaque image ; de la pose de prise, son dessus
        coupé par le bas de l'image, dans aucune des 108 ; la table C, au
        fond de l'allée, vue comme « a box » (score 0,11 à 0,16) ;
      - le masque (SAM) déborde de `debord` pixels sur ce qu'il y a derrière.
    `echelle` : l'image réduite (1 : 640 × 480)."""

    def __init__(self, robot, debord=3, tangage_bassin_deg=-2.6, echelle=1.0,
                 couleurs=("rouge", "vert", "bleu")):
        from axis_os.apps.tri_colis import scene_demo as sd
        from axis_os.apps.tri_colis.couleur import PerceptionCouleur
        from axis_os.hal.core.frames import (FRAME_BASE, FRAME_CAMERA, FrameTree, Transform,
                                             camera_optical_to_link)
        from axis_os.hal.core.types import CameraFrame, Quaternion, Vector3
        from axis_os.services.perception.service import Detection, PerceptionService
        self.r, self.k, self.debord = robot, intrinseques(echelle), debord
        self.tangage = math.radians(tangage_bassin_deg)
        self.decor = decor_t1()
        self._cache = None
        self._Transform, self._Quaternion, self._Vector3 = Transform, Quaternion, Vector3
        self.tree = FrameTree()
        a = math.atan2(-(VISEE[2] - MONTAGE[2]), VISEE[0] - MONTAGE[0])
        self.tree.set(Transform(FRAME_BASE, FRAME_CAMERA, translation=Vector3(*map(float, MONTAGE)),
                                rotation=Quaternion(w=math.cos(a / 2), x=0.0, y=math.sin(a / 2),
                                                    z=0.0)))
        self.tree.set(camera_optical_to_link())
        chaine = self

        class Camera:
            def is_healthy(self):
                return True

            def initialize(self):
                return None

            def get_intrinsics(self):
                return chaine.k

            def capture(self):
                v = chaine.vue()
                return CameraFrame(v["rgb"].shape[1], v["rgb"].shape[0], "rgb8",
                                   v["rgb"].tobytes(), timestamp_ns=v["t_ns"])

            def capture_depth(self):
                return chaine.vue()["prof"]

        class Detecteur:
            is_open_vocabulary = True
            stats = {}

            def detect(self, frame, query=None):
                v = chaine.vue()
                qui, dets = v["qui"], []
                h, w = qui.shape
                for i, nom in enumerate(v["noms"]):
                    ys, xs = np.nonzero(qui == i)
                    if not len(ys) or ys.min() == 0 or xs.min() == 0 or ys.max() == h - 1 \
                            or xs.max() == w - 1:
                        continue                  # absent, ou coupé par un bord : pas vu
                    k = chaine.debord
                    x0, y0 = max(0, xs.min() - k), max(0, ys.min() - k)
                    x1, y1 = min(w - 1, xs.max() + k), min(h - 1, ys.max() + k)
                    dets.append(Detection(query, 0.13 if nom.startswith(("table", "étagère"))
                                          else 0.25,
                                          (int(x0), int(y0), int(x1 - x0 + 1), int(y1 - y0 + 1))))
                return dets

        class Masque:
            def masque(self, image, bbox):
                qui = chaine.vue()["qui"]
                x, y, w, h = (int(v) for v in bbox)
                dans = np.zeros(qui.shape, dtype=bool)
                dans[y:y + h, x:x + w] = True
                ids, n = np.unique(qui[dans & (qui >= 0)], return_counts=True)
                if not len(ids):
                    return None
                return dans & elargir((qui == ids[np.argmax(n)]) & dans, chaine.debord)

        self.service = PerceptionService(Camera(), self.tree, Detecteur(), depth_camera=Camera(),
                                         segmenteur=Masque())
        self.service.start()
        self.percep = PerceptionCouleur(self.service, Camera(), list(couleurs), requetes=("a box",),
                                        dims=(sd.LARGEUR_CARTON, sd.PROFONDEUR_CARTON,
                                              sd.HAUTEUR_CARTON))

    def vue(self) -> dict:
        """L'image de l'instant : rendue une fois par pas du robot simulé
        (pose, objets), l'arbre de repères mis à jour (sa pose : bassin penché
        compris)."""
        from axis_os.hal.core.frames import FRAME_BASE, FRAME_WORLD
        r = self.r
        objets = [o for o in r.objects if o is not r.held]
        cle = (r.clock(), r.x, r.y, r.heading, r.hauteur_bassin,
               tuple((*o.position, o.lacet) for o in objets))
        if self._cache is not None and self._cache[0] == cle:
            return self._cache[1]
        rb = r_z(r.heading) @ r_y(self.tangage)
        oeil, r_opt = camera(rb, (r.x, r.y, r.hauteur_bassin))
        boites = [(np.array(o.position), r_z(o.lacet), np.array([o.size[1], o.size[0],
                                                               o.size[2]]) / 2) for o in objets]
        boites += [(np.array(c), np.eye(3), np.array(d)) for _, c, d, _ in self.decor]
        prof, qui = rendre_scene(oeil, r_opt, boites, k=self.k)
        couleurs = [couleur_nom(o.label) for o in objets] + [c for *_, c in self.decor]
        palette = np.array([RVB[c] for c in couleurs] + [RVB["sol"], RVB["fond"]], dtype=np.uint8)
        rgb = palette[np.where(qui >= 0, qui, np.where(qui == -2, len(couleurs),
                                                         len(couleurs) + 1))]
        a, b = r.heading / 2, self.tangage / 2
        self.tree.set(self._Transform(
            FRAME_WORLD, FRAME_BASE, translation=self._Vector3(r.x, r.y, r.hauteur_bassin),
            rotation=self._Quaternion(w=math.cos(a) * math.cos(b), x=-math.sin(a) * math.sin(b),
                                      y=math.cos(a) * math.sin(b), z=math.sin(a) * math.cos(b))))
        v = {"oeil": oeil, "r_opt": r_opt, "prof": prof, "qui": qui, "rgb": rgb,
             "noms": [o.label for o in objets] + [n for n, *_ in self.decor],
             "t_ns": int(round(r.clock() * 1e9))}
        self._cache = (cle, v)
        return v

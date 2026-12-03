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

    def find(self, query, now_ns=None, frame="base"):
        from axis_os.services.base import ServiceResult
        from axis_os.services.perception.service import Detection
        res = self.base.find(query, now_ns=now_ns, frame=frame)
        self.derniere_image_ns = self.base.derniere_image_ns
        if not res.ok:
            return res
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

"""
Couleur des colis : l'IA trouve les boîtes, les pixels disent leur couleur.

Pourquoi ce partage des rôles : OWL-ViT (un modèle de détection d'objets
« à vocabulaire ouvert », qui trouve dans une image les objets décrits par
une courte phrase) reconnaît bien « une boîte ». En revanche, personne n'a
jamais vérifié qu'il distingue de façon fiable « une boîte rouge » d'« une
boîte bleue ». Plutôt que de parier là-dessus, chaque détection est gardée
ou écartée selon la teinte mesurée dans les pixels, au centre de sa boîte
englobante (le rectangle qui entoure l'objet dans l'image). C'est simple,
déterministe, testable sans GPU (carte graphique), et l'on sait qui fait
quoi : l'IA localise les boîtes, le code lit leur couleur.

`PerceptionCouleur` expose la même méthode find() que le PerceptionService
(le service de perception d'AXIS-OS) : la façade de l'app de tri
(facade.py) l'utilise sans rien savoir de ce découpage. La requête qu'elle
reçoit est le nom de la couleur, d'où ConfigFacade(requete="{couleur}").

Les valeurs dites « mesurées » ou « constatées sur GPU » viennent des essais
de la scène de démonstration en simulation physique (Isaac Sim, sur carte
graphique) ; la scène est décrite dans docs/demo_tri_usine.md. Tests :
test/test_couleur_colis.py.
"""
from __future__ import annotations

import colorsys
import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from axis_os.hal.core.frames import FRAME_WORLD
from axis_os.services.base import ServiceResult

# Couleurs de tri reconnues, chacune décrite par une ou plusieurs plages de
# teinte, en degrés sur le cercle des couleurs du modèle HSV (teinte,
# saturation, valeur ; 0° = rouge, 120° = vert, 240° = bleu). Le rouge est
# à cheval sur 0°, d'où ses deux plages. Les seuils de saturation et de
# luminosité, communs à toutes les couleurs, suivent.
TEINTES: Dict[str, Tuple[Tuple[float, float], ...]] = {
    "rouge": ((0.0, 18.0), (340.0, 360.0)),
    "vert": ((85.0, 160.0),),
    "bleu": ((195.0, 255.0),),
    "jaune": ((45.0, 70.0),),
}
# Saturation minimale (0 = gris, 1 = couleur pure) pour qu'un pixel compte
# comme coloré. Pourquoi 0.25 : mesuré sur GPU, sous un éclairage fort, un
# carton rouge devient rose (saturation 0.38) et un carton bleu devient bleu
# ciel (0.40), alors que le gris et le blanc de la scène restent sous 0.10.
SATURATION_MIN = 0.25        # en dessous : gris, blanc
# Luminosité minimale (0 = noir). Volontairement basse : un carton dans
# l'ombre du robot garde sa teinte mais devient sombre (constaté sur GPU).
# Le noir pur reste exclu, cette fois par le seuil de saturation.
LUMINOSITE_MIN = 0.08


def couleur_de(rgb: Tuple[float, float, float],
               couleurs: Iterable[str] = TEINTES) -> Optional[str]:
    """Couleur de tri d'un pixel, ou None si sa couleur n'est pas franche.

    rgb : composantes rouge, vert, bleu, chacune dans [0, 1]. Seules les
    couleurs de `couleurs` sont envisagées. Un pixel trop gris, trop sombre
    ou hors de toutes les plages de teinte rend None.
    """
    h, s, v = colorsys.rgb_to_hsv(*rgb)
    if s < SATURATION_MIN or v < LUMINOSITE_MIN:
        return None
    deg = h * 360.0
    for nom in couleurs:
        if any(a <= deg < b for a, b in TEINTES.get(nom, ())):
            return nom
    return None


def masque_couleur(rgb: np.ndarray, couleur: str,
                   saturation_min: float = SATURATION_MIN) -> np.ndarray:
    """Pixels (H × W, booléens) de la couleur de tri `couleur`, d'une image
    H × W × 3 (octets rouge, vert, bleu) : la règle de couleur_de, pour toute
    l'image d'un coup. `saturation_min` : SATURATION_MIN par défaut, plus bas
    là où les points sont déjà triés en 3D (le contrôle de près de la façade)."""
    x = np.asarray(rgb, dtype=float) / 255.0
    mx, mn = x.max(axis=-1), x.min(axis=-1)
    d = mx - mn
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(mx > 0, d / mx, 0.0)
        r, g, b = (np.where(d > 0, (mx - x[..., i]) / d, 0.0) for i in range(3))
    # La teinte de colorsys.rgb_to_hsv, en degrés.
    h = np.where(x[..., 0] == mx, b - g, np.where(x[..., 1] == mx, 2.0 + r - b, 4.0 + g - r))
    h = np.where(d > 0, (h / 6.0) % 1.0, 0.0) * 360.0
    dans = np.zeros(mx.shape, dtype=bool)
    for a, b_ in TEINTES.get(couleur, ()):
        dans |= (h >= a) & (h < b_)
    return dans & (s >= saturation_min) & (mx >= LUMINOSITE_MIN)


def couleur_boite(data: bytes, largeur: int, hauteur: int,
                  bbox: Sequence[int], couleurs: Iterable[str] = TEINTES,
                  part_centrale: float = 0.85, part_coloree_min: float = 0.08,
                  majorite: float = 0.7) -> Optional[str]:
    """Couleur d'un objet, lue dans sa boîte englobante, ou None.

    data : image au format rgb8 (trois octets par pixel, rouge, vert, bleu,
    ligne après ligne) de `largeur` × `hauteur` pixels. bbox : boîte
    (x, y, largeur, hauteur), en pixels.

    Seuls les pixels franchement colorés votent. Pourquoi : la première
    version prenait la couleur majoritaire au centre de la boîte, tous
    pixels confondus. Sur GPU, la face du carton tournée vers le robot était
    dans l'ombre, donc noire ; seul le rebord éclairé portait la couleur, et
    chaque carton était rejeté. Les pixels sombres, gris ou beiges (ombre,
    table, fond) ne votent donc pas.

    Garde-fous, pour ne jamais envoyer un colis au mauvais poste :
      - au moins `part_coloree_min` des pixels examinés doivent être
        colorés, sinon None (un objet gris n'a pas de couleur de tri) ;
      - la couleur gagnante doit réunir au moins `majorite` des pixels
        colorés, sinon None (une boîte à cheval sur deux cartons est
        ambiguë).
    Les bords de la boîte sont exclus, seule sa `part_centrale` est
    examinée : une détection déborde souvent sur l'objet voisin.
    """
    x, y, w, h = (int(v) for v in bbox)
    mx, my = int(w * (1 - part_centrale) / 2), int(h * (1 - part_centrale) / 2)
    x0, x1 = max(0, x + mx), min(largeur, x + w - mx)
    y0, y1 = max(0, y + my), min(hauteur, y + h - my)
    if x1 <= x0 or y1 <= y0:
        return None
    votes: Dict[str, int] = {}
    # Un pixel sur `pas` dans chaque direction, soit environ 25 points le
    # long du plus petit côté de la zone examinée : assez pour voter sans
    # parcourir toute la boîte.
    pas = max(1, min(x1 - x0, y1 - y0) // 25)      # ~600 pixels examinés
    n = 0
    for yy in range(y0, y1, pas):
        for xx in range(x0, x1, pas):
            i = 3 * (yy * largeur + xx)
            c = couleur_de((data[i] / 255, data[i + 1] / 255, data[i + 2] / 255), couleurs)
            n += 1
            if c is not None:
                votes[c] = votes.get(c, 0) + 1
    colores = sum(votes.values())
    if not n or colores < part_coloree_min * n:
        return None
    meilleure = max(votes, key=lambda c: votes[c])
    if votes[meilleure] < majorite * colores:
        return None
    return meilleure


def mesure_couleur(data: bytes, largeur: int, hauteur: int, bbox: Sequence[int]) -> str:
    """Texte de diagnostic, qui dit pourquoi une couleur est rejetée.

    Donne le RGB moyen au centre de la boîte (la moitié centrale, en largeur
    comme en hauteur) et, pour chaque couleur, la part des pixels jugés de
    cette couleur (« aucune » pour ceux sans couleur franche). Ce texte sert
    seulement à comprendre ; il n'intervient pas dans la décision.
    """
    x, y, w, h = (int(v) for v in bbox)
    x0, x1 = max(0, x + w // 4), min(largeur, x + 3 * w // 4)
    y0, y1 = max(0, y + h // 4), min(hauteur, y + 3 * h // 4)
    if x1 <= x0 or y1 <= y0:
        return "hors image"
    somme, n, votes = [0.0, 0.0, 0.0], 0, {}
    pas = max(1, min(x1 - x0, y1 - y0) // 20)
    for yy in range(y0, y1, pas):
        for xx in range(x0, x1, pas):
            i = 3 * (yy * largeur + xx)
            rgb = (data[i] / 255, data[i + 1] / 255, data[i + 2] / 255)
            for k in range(3):
                somme[k] += rgb[k]
            c = couleur_de(rgb)
            votes[c] = votes.get(c, 0) + 1
            n += 1
    moy = tuple(round(v / n, 2) for v in somme)
    parts = ", ".join(f"{k or 'aucune'} {100 * v // n}%" for k, v in
                      sorted(votes.items(), key=lambda kv: -kv[1]))
    return f"RGB moyen {moy} — {parts}"


def bords_touches(bbox: Sequence[float], largeur: int, hauteur: int, tol: float = 1.0) -> List[str]:
    """Bords de l'image (« gauche », « haut », « droit », « bas ») que
    touche le cadre (x, y, largeur, hauteur), à `tol` pixel près."""
    x, y, w, h = (float(v) for v in bbox)
    return [nom for nom, touche in (("gauche", x <= tol), ("haut", y <= tol),
                                    ("droit", x + w >= largeur - tol),
                                    ("bas", y + h >= hauteur - tol)) if touche]


def taille_metrique(points, camera=None,
                    profondeur_max_m: Optional[float] = None) -> Optional[Tuple[float, float]]:
    """Étendue (m) d'un nuage N × 3 (z vertical) : à l'horizontale, le long
    de ses axes principaux (la plus grande), et à la verticale, entre ses 5e
    et 95e centiles (quelques pixels du bord du masque tombés sur le fond ne
    la font pas exploser). None sous 30 points.

    Avec `camera` (sa position, dans le repère des points) et
    `profondeur_max_m` : d'abord, les points dont la distance à la caméra
    s'écarte de la médiane du masque de plus de `profondeur_max_m` sont
    écartés. Ce sont les pixels du bord du masque tombés sur le fond, à des
    mètres derrière l'objet : de loin, ils font plus de 5 % du masque, et
    les centiles n'y suffisent plus (essai GPU du 26 novembre 2026 : cube de
    24 × 20 × 20 cm à 1,4 m, la table C à 5,8 m et le sol à 6,4 m juste
    derrière ses bords ; 3 pixels de débord, 5 % du masque au fond, mesuré
    4,6 m de long au lieu de 0,22). Le seuil : deux points d'un même objet
    sont à moins de son diamètre l'un de l'autre, et la médiane du masque
    tombe sur l'objet, qui en fait la majorité ; un point plus loin d'elle
    que le diamètre du plus grand objet admis n'est pas sur l'objet."""
    if points is None or len(points) < 30:
        return None
    p = np.asarray(points, dtype=float)
    if camera is not None and profondeur_max_m is not None:
        r = np.linalg.norm(p - np.asarray(camera, dtype=float), axis=1)
        garde = np.abs(r - np.median(r)) <= profondeur_max_m
        if garde.sum() >= 30:              # sinon, comme avant : tout le nuage
            p = p[garde]
    xy = p[:, :2] - np.median(p[:, :2], axis=0)
    _, _, axes = np.linalg.svd(xy, full_matrices=False)
    lo, hi = np.percentile(xy @ axes.T, [5, 95], axis=0)
    z_lo, z_hi = np.percentile(p[:, 2], [5, 95])
    return float(np.max(hi - lo)), float(z_hi - z_lo)


def _recouvrement(a, b) -> float:
    """Recouvrement de deux boîtes (x, y, largeur, hauteur) : aire de leur
    intersection divisée par celle de leur union, 0 si elles sont
    disjointes."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


def sans_doublons(dets: List, seuil: float = 0.5) -> List:
    """Retire les détections en double, en gardant la plus sûre.

    Plusieurs formulations de la requête (« a box », « a cardboard box »)
    voient souvent la même boîte. Les détections sont parcourues de la plus
    confiante à la moins confiante ; une détection qui recouvre une
    détection déjà gardée à `seuil` ou plus (voir _recouvrement) est
    écartée.
    """
    gardees: List = []
    for d in sorted(dets, key=lambda d: -d.confidence):
        if all(_recouvrement(d.bbox, g.bbox) < seuil for g in gardees):
            gardees.append(d)
    return gardees


class PerceptionCouleur:
    """find(couleur) : boîtes détectées par l'IA, filtrées par leur couleur.

    Une recherche interroge le détecteur une fois par formulation de
    `requetes`, retire les doublons, puis classe chaque détection d'après la
    couleur lue dans l'image de la caméra. Le résultat est gardé en mémoire
    pour l'instant `now_ns` : chercher plusieurs couleurs au même instant ne
    relance pas l'inférence (le calcul du réseau de neurones), coûteuse.
    """

    def __init__(self, perception, camera, couleurs: Iterable[str],
                 requetes: Sequence[str] = ("a box", "a cardboard box"),
                 dims: Optional[Tuple[float, float, float]] = None):
        """perception : détecteur d'objets, avec la méthode find() du
        PerceptionService ; camera : source des images rgb8 dont on lit les
        pixels ; couleurs : couleurs de tri reconnues (clés de TEINTES) ;
        requetes : formulations envoyées au détecteur ; dims : (largeur,
        profondeur, hauteur) des cartons, en m.

        Fantômes. Constaté sur GPU : OWL-ViT rend aussi un cadre couvrant
        toute l'image ; le sol de la scène étant bleu, il aurait pu passer
        pour un carton bleu fantôme. Une détection est donc écartée si son
        cadre touche les quatre bords de l'image, ou si sa taille MÉTRIQUE
        (points de son masque, d'après la profondeur ; voir taille_metrique)
        ne peut pas être celle d'un carton de `dims` : plus de 1,5 fois la
        diagonale de son dessus à l'horizontale ou 1,5 fois sa hauteur à la
        verticale (le bord du masque déborde un peu), ou moins de la moitié
        de sa plus petite dimension (un reflet, une étiquette). Sans masque,
        les points du cadre comprennent le fond : seule la règle des quatre
        bords s'applique (le sol reste écarté par la hauteur admise de la
        façade). Avant, toute détection de plus de 25 % de l'image était
        écartée : essai GPU de main (novembre 2026), le carton proche, vu
        depuis la pose d'attente, l'était à chaque image, et la prise jamais
        tentée."""
        self.dims = None if dims is None else tuple(float(v) for v in dims)
        self.perception, self.camera = perception, camera
        self.couleurs = list(couleurs)
        self.requetes = tuple(requetes)
        self._cache_ns: Optional[int] = None
        self._cache: List = []
        self.stats = {"inferences": 0, "sans_couleur": 0}
        # Ce qu'a vu la dernière recherche, détection par détection. Il sert
        # à comprendre un « rien trouvé » sans deviner : l'IA n'a-t-elle rien
        # vu, la couleur a-t-elle été rejetée, la position filtrée ?
        self.diagnostic: dict = {}

    def _detections(self, now_ns, frame) -> Tuple[List, Optional[str]]:
        """Détections de l'instant `now_ns`, classées par couleur.

        Rend la liste des couples (couleur ou None, détection) et, si le
        détecteur n'a rien rendu du tout, la raison de son dernier échec.
        Remplit aussi self.diagnostic."""
        if now_ns is not None and now_ns == self._cache_ns:
            return self._cache, None
        dets, raison = [], None
        diag = {"par_requete": {}, "raisons": [], "detections": []}
        for rq in self.requetes:
            r = self.perception.find(rq, now_ns=now_ns, frame=frame)
            self.stats["inferences"] += 1
            if r.ok:
                dets += list(r.value or [])
                diag["par_requete"][rq] = len(r.value or [])
            else:
                raison = r.reason
                diag["par_requete"][rq] = 0
            if r.reason:
                diag["raisons"].append(f"{rq} : {r.reason}")
        dets = sans_doublons(dets)
        img = self.camera.capture()
        classees = []
        if img is not None:
            aire_img = float(img.width * img.height)
            for d in dets:
                bords = bords_touches(d.bbox, img.width, img.height)
                entree = {"confiance": round(float(d.confidence), 3),
                          "bbox": tuple(int(v) for v in d.bbox), "bords": bords,
                          "part_image": round(d.bbox[2] * d.bbox[3] / aire_img, 2)}
                rejet = self._fantome(d, bords)
                if rejet:
                    self.stats["fantomes"] = self.stats.get("fantomes", 0) + 1
                    entree.update(couleur=f"écartée : {rejet}", rejet=rejet, position=None)
                    diag["detections"].append(entree)
                    continue
                c = couleur_boite(img.data, img.width, img.height, d.bbox, self.couleurs)
                mesure = mesure_couleur(img.data, img.width, img.height, d.bbox)
                if c is None:
                    self.stats["sans_couleur"] += 1
                classees.append((c, d))
                p = d.position_3d
                entree.update(couleur=c, mesure=mesure, position=None if p is None else
                              (round(p.x, 2), round(p.y, 2), round(p.z, 2)))
                diag["detections"].append(entree)
            diag["taille_image"] = (img.width, img.height)
        diag["image"] = img is not None
        self.diagnostic = diag
        self._cache_ns, self._cache = now_ns, classees
        return classees, (raison if not dets else None)

    def _fantome(self, d, bords: List[str]) -> str:
        """Pourquoi la détection `d` ne peut pas être un carton ("" si elle
        le peut) ; voir __init__, fantômes."""
        if len(bords) == 4:
            return "cadre sur les quatre bords de l'image (le fond, pas un carton)"
        cle = tuple(d.bbox)
        if self.dims is None or (getattr(self.perception, "derniers_masques", None)
                                 or {}).get(cle) is None:
            return ""
        larg, prof, haut = self.dims
        h_max, v_max, mini = 1.5 * math.hypot(larg, prof), 1.5 * haut, min(self.dims) / 2
        # Les points du fond, loin derrière l'objet le long des rayons, écartés
        # d'abord : au-delà du diamètre du plus grand objet admis (h_max ×
        # v_max) de la distance médiane à la caméra (voir taille_metrique).
        t = taille_metrique((getattr(self.perception, "derniers_points", None) or {}).get(cle),
                            getattr(self.perception, "derniere_camera", None),
                            math.hypot(h_max, v_max))
        if t is None:
            return ""
        if t[0] > h_max or t[1] > v_max:
            return (f"{t[0]:.2f} × {t[1]:.2f} m (masque et profondeur), trop grand pour un "
                    f"carton (au plus {h_max:.2f} × {v_max:.2f})")
        if max(t) < mini:
            return (f"{t[0]:.2f} × {t[1]:.2f} m (masque et profondeur), trop petit pour un "
                    f"carton (au moins {mini:.2f})")
        return ""

    def find(self, query: str, now_ns: Optional[int] = None,
             frame: str = FRAME_WORLD) -> ServiceResult:
        """Détections de la couleur `query`, de la plus confiante à la
        moins confiante. Échoue seulement si le détecteur a échoué et
        qu'aucune détection n'a pu être classée.

        frame : repère des positions rendues ; FRAME_WORLD est le repère
        « monde », fixe, celui de la carte."""
        classees, raison = self._detections(now_ns, frame)
        if raison and not classees:
            return ServiceResult(ok=False, value=[], reason=raison)
        gardees = [d for c, d in classees if c == query]
        return ServiceResult(ok=True, value=sorted(gardees, key=lambda d: -d.confidence))

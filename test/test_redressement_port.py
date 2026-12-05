"""
Le port du carton entre deux mains qui le touchent presque en un point : le
modèle physique du robot simulé et le redressement à l'arrêt (essai GPU du 5
décembre 2026, 10 h 40 ; docs/validation_port_carton.md §23).

Constat (test_port_1205) : pas de lacet entre les paumes ; un basculement autour
de la ligne des mains : -3,8° en entrant au port, +6,2° au bout de 16 s de
marche, et gardé là à l'arrêt par le frottement : rotation confirmée, port
interrompu à 3,7 m de toute table.
  1. le robot simulé : le carton tenu ne suit les mains que par le frottement
     de leurs contacts. En lacet, il suit le robot qui vire (le frottement des
     deux contacts, à une largeur l'un de l'autre, retient 100 fois ce que la
     marche demande) ; il ne glisse que sous une accélération absurde. Autour
     de la ligne des mains, un pendule que retient le frottement en rotation :
     avec les contacts de l'essai (0,058 N·m retenus, ligne des mains 8,8 cm
     au-dessus de son centre, centre 0,3 cm devant), immobile, il ne bouge
     pas ; en marchant, il glisse vers l'avant, de -3,8° à plus de +6° ;
     avec les contacts par défaut (rayon de 15 mm), jamais (les tests d'avant
     ne changent pas). Les paumes qui tournent l'entraînent ;
  2. le redressement : entré au port penché (-3,8°, comme à l'essai), le
     carton est redressé à l'arrêt avant le premier pas ; en marchant, à 3° ;
     il n'atteint jamais 6° et le port n'est jamais interrompu. Sans
     redressement, il atteint 6° : alerte, confirmée à l'arrêt, port
     interrompu, comme à l'essai ;
  3. rien d'affaibli : au seuil (6°), c'est l'alerte (revérifiée, confirmée,
     port interrompu), jamais un redressement ; un redressement manqué n'est
     plus retenté pendant ce port ; la surveillance des mains (10°) ne compte
     pas la rotation voulue, et en voit toujours une autre ; la lecture depuis
     la verticale en sens contraire n'en déclenche pas (comme l'alerte).
Sans le redressement, 2 échoue.
"""
import contextlib
import io
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()
RETENU_ESSAI = 0.058         # N·m : frottement en rotation des contacts à l'essai (≥ 0,031 mesuré)
D_ESSAI, E_ESSAI = 0.088, 0.003   # la ligne des mains au-dessus du centre, le centre devant elle


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le carton de 0,5 kg pris et porté par le robot simulé. `essai` : ses
    contacts et sa géométrie au port réglés comme à l'essai du 5/12 ;
    `penche` (degrés, sens de la caméra) : penché ainsi en entrant au port."""

    def __init__(self, reglages=None, essai=True, penche=0.0):
        self.t = [0.0]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                             size=(0.24, 0.20, 0.20), masse_kg=0.5,
                                                             frottement=0.8)],
                                    horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True)
            self.r.start(fil=False)
        self.m = self.r.manipulation
        if reglages is not None:
            self.m.r = reglages
        self.journal = []
        self.m._journal = self.journal.append
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] < 40.0:
            self.pas()
        if essai:
            c = self.r._centre_tenu
            self.r._centre_tenu = np.array([E_ESSAI, float(c[1]), -D_ESSAI])
            n = min(self.r.forces_contact.values())
            self.r.RAYON_CONTACT_M = RETENU_ESSAI / (2.0 * (2.0 / 3.0) * 0.8 * n)
        self.r.rotation_objet_deg = -penche              # sens du monde simulé : l'inverse
        self.vues = []

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def marcher(self, duree, vitesse=0.30, wz=0.0):
        """La base marche (sauf quand l'OS l'arrête), `duree` secondes."""
        t0 = self.t[0]
        while self.t[0] - t0 < duree and self.m.etat is Etat.TENU and not self.m.a_reposer:
            arret = self.m.penche or self.m.attente_marge
            self.r.locomotion.set_velocity(0.0 if arret else vitesse, 0.0, 0.0 if arret else wz)
            self.pas()
            self.vues.append((self.t[0], self.r._rotation_vue(), arret))
        self.r.locomotion.set_velocity(0.0, 0.0, 0.0)

    def lignes(self, debut):
        return [ligne for ligne in self.journal if ligne.startswith(debut)]


section("1. Le robot simulé : le carton ne suit les mains que par leur frottement")
b = Banc(essai=False)
lacet0 = b.r._lacet_tenu
b.marcher(4.0, vitesse=0.0, wz=0.6)
m_, l_ = b.r._masse(b.r.held), b.r.held.size
mu_n = 0.8 * min(b.r.forces_contact.values())
retenu_lacet = 2.0 * math.sqrt(mu_n ** 2 - (m_ * 9.81 / 2.0) ** 2) * l_[0] / 2.0
iz = m_ * (l_[0] ** 2 + l_[1] ** 2) / 12.0
check(f"Lacet : le robot tourne sur place à 0,6 rad/s, le carton avec lui (lacet par rapport au "
      f"robot changé de {math.degrees(abs(b.r._lacet_tenu - lacet0)):.3f}°) ; le frottement des deux "
      f"contacts retient {retenu_lacet:.2f} N·m en lacet, {retenu_lacet / iz:.0f} rad/s² pour ce "
      f"carton (la marche : quelques rad/s²)",
      abs(b.r._lacet_tenu - lacet0) < math.radians(0.1) and retenu_lacet / iz > 100.0)
b.r._cap_prec = b.r.heading - math.pi / 2.0          # un quart de tour en un pas : absurde
b.r._suivre_lacet()
check(f"… un quart de tour en un pas ({math.degrees(math.pi / 2 / b.r._dt):.0f}°/s) : il ne suit "
      f"pas (retard de {math.degrees(abs(b.r._lacet_tenu - lacet0)):.0f}°) : le modèle glisse "
      f"au-delà de ce que le frottement retient", abs(b.r._lacet_tenu - lacet0) > math.radians(30))

b = Banc(reglages=ReglagesPrise(rotation_redressement_deg=99.0), penche=-3.8)
b.pas(250)
immobile = b.r._rotation_vue()
b.marcher(16.0)
fin = max(v for _, v, _ in b.vues)
check(f"Basculement, contacts de l'essai ({RETENU_ESSAI} N·m retenus, ligne {100 * D_ESSAI:g} cm "
      f"au-dessus du centre) : immobile 5 s, {immobile:+.2f}° (entré à -3,8°) ; en marchant 16 s à "
      f"0,30 m/s, jusqu'à {fin:+.1f}° (l'essai : +6,2°)",
      abs(immobile + 3.8) < 0.2 and fin > 6.0)
b = Banc(reglages=ReglagesPrise(rotation_redressement_deg=99.0), essai=False)
b.marcher(16.0)
check(f"… avec les contacts par défaut du robot simulé (15 mm) : {max(abs(v) for _, v, _ in b.vues):.2f}° "
      f"au plus en 16 s de marche (les tests d'avant ne changent pas)",
      max(abs(v) for _, v, _ in b.vues) < 0.5)
b = Banc()
b.pas(60)
avant = b.r._rotation_vue()
ok = True
for _ in range(60):                               # 3° en 1,2 s, sans à-coup
    ok = b.m._tourner_pose_port(0.05) and ok
    b.pas()
b.pas(50)
check(f"Les paumes tournées de +3° autour de leur ligne (la pose du port) : la caméra le voit "
      f"tourné de {b.r._rotation_vue() - avant:+.2f}° (rien glissé : {b.r.rotation_objet_deg:+.2f}°)",
      ok and abs(b.r._rotation_vue() - avant - 3.0) < 0.5 and abs(b.r.rotation_objet_deg) < 0.2)

section("2. Le redressement à l'arrêt")
b = Banc(penche=-3.8)
b.marcher(30.0)
dem, faits = b.lignes("port : carton vu tourné de"), b.lignes("port : carton redressé")
gestes = b.lignes("port : carton à ")
pire = max(abs(v) for _, v, _ in b.vues)
check(f"Entré au port penché de -3,8° (comme à l'essai) : redressé à l'arrêt, avant de marcher — "
      f"« {gestes[:1] and gestes[0][:110]}… », « {faits[:1] and faits[0][:90]}… »",
      faits and re.search(r"\(-3\.[78]° → [+-]0\.[0-5]° entre", faits[0]) and gestes
      and re.search(r"les deux mains tournent de \+3\.[78]°", gestes[0]))
rejuge = b.lignes("port : marge de frottement")
check(f"… sa marge rejugée base arrêtée, « {rejuge[-1:] and rejuge[-1][:90]}… »",
      any("avant de repartir" in x for x in rejuge))
check(f"30 s de marche, les contacts de l'essai : {len(faits)} redressement(s), jamais au-delà de "
      f"{pire:.1f}° (alerte à {R.rotation_vue_max_deg:g}°), port jamais interrompu, {b.r.x:.1f} m faits",
      len(faits) >= 2 and pire < R.rotation_vue_max_deg and b.m.etat is Etat.TENU
      and not b.m.a_reposer and b.r.held is not None and not b.lignes("transport interrompu"))
b = Banc(reglages=ReglagesPrise(rotation_redressement_deg=99.0), penche=-3.8)
b.marcher(30.0)
interrompu = b.lignes("transport interrompu")
check(f"Sans redressement : « {interrompu[:1] and interrompu[0][:150]}… » — le port interrompu, "
      f"comme à l'essai", interrompu and "confirmé à l'arrêt" in interrompu[0] and b.m.a_reposer)

section("3. Rien d'affaibli")
b = Banc()
b.pas(100)
b.r.rotation_objet_deg = -7.0                    # 7° d'un coup : le seuil, à l'arrêt
b.marcher(4.0)
interrompu = b.lignes("transport interrompu")
check(f"Au seuil (7°) : l'alerte, revérifiée à l'arrêt, confirmée — « {interrompu[:1] and interrompu[0][:120]}… » ; "
      f"jamais un redressement", interrompu and b.m.a_reposer
      and not b.lignes("port : carton à "))
b = Banc()
b.pas(100)
fige = {"v": 4.0}
b.m.mesures.rotation = lambda: fige["v"]         # une caméra qui lit toujours 4° (le carton glisse)
b.marcher(12.0)
manque = b.lignes("port : redressement manqué")
demandes = b.lignes("port : carton vu tourné de")
check(f"Le carton ne suit pas les paumes (vu à 4° quoi qu'elles fassent) : « {manque[:1] and manque[0][:120]}… » ; "
      f"plus de redressement pendant ce port ({len(demandes)} demandé), le port reprend",
      len(manque) == 1 and len(demandes) == 1 and b.m.etat is Etat.TENU and not b.m.a_reposer)
fige["v"] = 6.5
b.marcher(4.0)
check("… et l'alerte veille : vu à 6,5°, port interrompu (confirmé à l'arrêt)",
      b.lignes("transport interrompu") and b.m.a_reposer)
b = Banc(penche=-5.0)
b.marcher(8.0)
rot = b.m.rotation_port
check(f"Les mains, après un redressement de +5° : tournées de {rot and max(map(abs, rot)):.1f}° "
      f"depuis leur pose (la rotation voulue n'y compte pas), aucune alarme des mains",
      b.lignes("port : carton redressé") and rot is not None and max(map(abs, rot)) < 1.0
      and not b.lignes("port : carton tourné de") and b.m.etat is Etat.TENU)
lire = b.m.mesures.positions
tourne = {"left_wrist_pitch_joint": 0.35, "right_wrist_pitch_joint": 0.35}
b.m.mesures.positions = lambda: {j: v + tourne.get(j, 0.0) for j, v in lire().items()}
b.pas(5)
check(f"… et en voit toujours une autre : paumes mesurées tournées de ~20°, « {b.m.raison[:90]}… »",
      b.m.a_reposer and "carton tourné de" in (b.m.raison or ""))
b = Banc(penche=-4.5)
b.m.mesures.rotation_verticale = lambda: +4.5    # la verticale le voit penché de l'autre côté
b.marcher(6.0, vitesse=0.0)
check("Vu à -4,5° depuis le torse, +4,5° depuis la verticale (en sens contraire) : pas de "
      "redressement (comme l'alerte, les deux dans le même sens)",
      not b.lignes("port : carton vu tourné de") and b.m.etat is Etat.TENU)

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

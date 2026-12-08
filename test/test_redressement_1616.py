"""
Le redressement au port (#51), après l'essai GPU du 5 décembre 2026, 16 h 16
(docs/validation_port_carton.md §24.4) : ce qui veille pendant le geste, et
pourquoi un budget de 10° de rotation des paumes plutôt qu'un nombre de
redressements.

  1. le poids qui chute pendant le geste (le carton s'allège à 0,1 kg, les
     paumes à mi-geste) : vu en 0,3 s au plus, comme hors du geste ; le port
     interrompu, le geste arrêté là (plus une consigne des poignets ne
     change), les mains gardées serrées sur le carton, la base arrêtée ;
  2. les mains qui s'écartent de leur serrage pendant le geste (le carton
     s'écrase de 8 mm entre elles) : la base reste arrêtée, on resserre, et
     le geste s'arrête là (avant : les paumes tournaient jusqu'au bout pendant
     le resserrage) ; plus de redressement pendant ce port ; un second
     écartement en 10 s : port interrompu, carton tenu ;
  3. le budget : les contacts de l'essai (0,058 N·m retenus, ligne des mains
     8,3 cm au-dessus du centre, centre 0,6 cm devant), 4 m de marche à
     0,30 m/s : 3 redressements, le troisième borné par le budget, jamais de
     marche au-delà de 6° ; entré penché de -3,8° (essai de 10 h 40) : 5
     redressements, dont le premier dans l'autre sens, à 10° NETS des paumes
     (2 au plus aurait interrompu ces deux ports avant 4 m) ; des contacts
     plus glissants : le budget épuisé, l'alerte (6°) arrête le port, la base
     arrêtée au pas où elle le voit ; un redressement manqué d'avance (essai : 0,8° de
     paumes pour un carton à +4,7°) n'est plus tenté, l'alerte veille.
"""
import contextlib
import io
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()
ESSAI = (0.058, 0.083, 0.006)   # N·m retenus, ligne des mains au-dessus du centre, centre devant


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


class Banc:
    """Le carton de 0,5 kg pris et porté par le robot simulé ; `contacts` :
    (frottement retenu en rotation, N·m ; hauteur de la ligne des mains au-dessus
    du centre, m ; centre devant elle, m), None : ceux du robot simulé (il ne
    glisse pas) ; `penche` (degrés, sens de la caméra) en entrant au port."""

    def __init__(self, contacts=ESSAI, penche=0.0):
        self.t = [0.0]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                             size=(0.24, 0.20, 0.20), masse_kg=0.5,
                                                             frottement=0.8)],
                                    horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True)
            self.r.start(fil=False)
        self.m = self.r.manipulation
        self.journal = []
        self.m._journal = self.journal.append
        self.pas(20)
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while self.m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] < 40.0:
            self.pas()
        if contacts is not None:
            retenu, d, e = contacts
            c = self.r._centre_tenu
            self.r._centre_tenu = np.array([e, float(c[1]), -d])
            n = min(self.r.forces_contact.values())
            self.r.RAYON_CONTACT_M = retenu / (2.0 * (2.0 / 3.0) * 0.8 * n)
        self.r.rotation_objet_deg = -penche              # sens du monde simulé : l'inverse
        self.marche = []                                 # (vue, base arrêtée) à chaque pas

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def un_pas(self, vitesse=0.30):
        """Un pas : la base marche, sauf quand l'OS l'arrête."""
        arret = self.m.penche or self.m.attente_marge
        self.r.locomotion.set_velocity(0.0 if arret else vitesse, 0.0, 0.0)
        self.pas()
        self.marche.append((abs(self.r._rotation_vue() or 0.0), arret))

    def jusqu_au_geste(self, fait_deg=1.5):
        """Marche jusqu'à ce que les paumes aient tourné de `fait_deg` dans un
        redressement ; rend l'état du geste à cet instant."""
        while self.t[0] < 80.0:
            rd = self.m._redressement
            if rd and rd.get("phase") == "geste" and abs(rd["fait"]) >= fait_deg:
                return dict(rd)
            self.un_pas()
        return {}

    def poignets(self):
        return {j: v for j, v in self.m._q.items() if "wrist" in j}

    def lignes(self, debut):
        return [ligne for ligne in self.journal if ligne.startswith(debut)]

    def marcher(self, metres, vitesse=0.30):
        x0 = self.r.x
        while self.r.x - x0 < metres and self.t[0] < 200.0 and self.m.etat is Etat.TENU \
                and not self.m.a_reposer:
            self.un_pas(vitesse)
        self.r.locomotion.set_velocity(0.0, 0.0, 0.0)
        return self.r.x - x0

    def gestes(self):
        return [float(x.split("mains tournées de ")[1].split("°")[0])
                for x in self.lignes("port : carton redressé")]

    def pire_en_marchant(self):
        return max([v for v, arret in self.marche if not arret] or [0.0])


section("1. Pendant le geste, le poids qui chute")
b = Banc(penche=-5.0)
rd = b.jusqu_au_geste()
t0, q0 = b.t[0], b.poignets()
b.r.held.masse_kg = 0.1                          # le carton s'allège : le poids lu chute
vu, q_vu = None, None
while b.t[0] - t0 < 1.5:
    b.un_pas()
    if vu is None and b.m.a_reposer:
        vu, q_vu = b.t[0] - t0, b.poignets()
arrete = b.lignes("port : redressement arrêté en plein geste")
bouge = max(abs(b.poignets()[j] - q_vu[j]) for j in q_vu) if q_vu else None
check(f"Les paumes à {rd.get('fait', 0):+.1f}° sur {rd.get('angle', 0):+.1f}°, le carton s'allège : "
      f"vu {vu and round(vu, 2)} s après (au plus 0,3 s, comme hors du geste), « "
      f"{b.m.raison and b.m.raison[:70]}… »",
      rd and vu is not None and vu <= 0.3 and "ne pèse plus sur les mains" in (b.m.raison or ""))
check(f"Le geste arrêté là : « {arrete[:1] and arrete[0]} » ; les consignes des poignets n'ont plus "
      f"bougé ({bouge if bouge is None else round(bouge, 6)} rad en {1.5 - (vu or 0):.1f} s)",
      arrete and bouge is not None and bouge < 1e-9 and b.m._redressement is None)
check(f"Le carton gardé serré ({b.r.forces_contact['left']:.1f} et {b.r.forces_contact['right']:.1f} N "
      f"aux mains), la base arrêtée, le port interrompu (à reposer)",
      b.r.held is not None and min(b.r.forces_contact.values()) > 1.0 and b.m.penche
      and b.m.a_reposer and b.m.etat is Etat.TENU)

section("2. Pendant le geste, les mains qui s'écartent de leur serrage")
b = Banc(penche=-5.0)
rd = b.jusqu_au_geste()
o = b.r.held
o.size = (o.size[0] - 0.008, o.size[1], o.size[2])   # le carton s'écrase de 8 mm
n0, arrets = len(b.journal), []
while b.t[0] < 80.0 and (b.m._redressement is not None or len(arrets) < 2):
    b.un_pas()
    arrets.append(b.m.penche or b.m.attente_marge)
ecarte = [x for x in b.journal[n0:] if x.startswith("port : mains écartées")]
fin = b.lignes("port : redressement manqué") + b.lignes("port : carton redressé")
fait = b.m._redresse_deg
check(f"Les paumes à {rd.get('fait', 0):+.1f}° sur {rd.get('angle', 0):+.1f}°, le carton s'écrase de "
      f"8 mm : « {ecarte[:1] and ecarte[0][:80]}… »", rd and ecarte)
check(f"Le geste arrêté là, le resserrage d'abord : « {fin[:1] and fin[0][:150]}… » (les paumes à "
      f"{fait:+.1f}° pour {rd.get('angle', 0):+.1f}° visés) ; plus de redressement pendant ce port",
      fin and "arrêtées en plein geste pour le resserrage" in fin[0]
      and abs(fait) < abs(rd.get("angle", 0)) - 0.5 and b.m._redressement_bloque)
check(f"La base arrêtée sans un pas de l'écartement à la fin du redressement ({len(arrets)} pas, "
      f"{sum(1 for a in arrets if not a)} sans arrêt), puis le port reprend",
      arrets and all(arrets) and b.m.etat is Etat.TENU and not b.m.a_reposer)
o.size = (o.size[0] - 0.008, o.size[1], o.size[2])   # encore 8 mm, dans les 10 s
t0 = b.t[0]
while b.t[0] - t0 < 3.0 and not b.m.a_reposer:
    b.un_pas()
check(f"Un second écartement en {R.fenetre_ecartements_s:g} s : « {b.m.raison and b.m.raison[:95]}… », "
      f"carton tenu, base arrêtée",
      b.m.a_reposer and "mains écartées 2 fois" in (b.m.raison or "") and b.r.held is not None
      and b.m.penche)

section("3. Le budget : 10° nets des paumes, pas un nombre de redressements")
b = Banc()
fait_m = b.marcher(4.0)
g = b.gestes()
check(f"Contacts de l'essai, 4 m à 0,30 m/s : {len(g)} redressements ("
      + ", ".join(f"{x:+.1f}" for x in g) + f"°, les paumes à {b.m._redresse_deg:+.1f}°), "
      f"{fait_m:.1f} m en {b.t[0]:.0f} s, en marchant {b.pire_en_marchant():.1f}° au plus (alerte "
      f"à {R.rotation_vue_max_deg:g}°)",
      len(g) == 3 and abs(b.m._redresse_deg) <= R.redressement_max_deg + 1e-6 and fait_m >= 4.0
      and b.pire_en_marchant() < R.rotation_vue_max_deg and not b.m.a_reposer)
b = Banc(penche=-3.8)
fait_m = b.marcher(4.0)
g = b.gestes()
check(f"Entré penché de -3,8° (10 h 40) : {len(g)} redressements (" + ", ".join(f"{x:+.1f}" for x in g)
      + f"°), les paumes à {b.m._redresse_deg:+.1f}° nets, {fait_m:.1f} m ; « 2 au plus » aurait laissé "
      f"le carton aller à l'alerte, port interrompu",
      len(g) >= 4 and g[0] > 0 > g[1] and abs(b.m._redresse_deg) <= R.redressement_max_deg + 1e-6
      and fait_m >= 4.0 and not b.m.a_reposer)
b = Banc(contacts=(0.035,) + ESSAI[1:])
fait_m = b.marcher(4.0)
g = b.gestes()
check(f"Contacts plus glissants (0,035 N·m) : {len(g)} redressements, les paumes à "
      f"{b.m._redresse_deg:+.1f}°, puis l'alerte : « {b.m.raison and b.m.raison[:70]}… » à "
      f"{fait_m:.1f} m ; en marchant, {b.pire_en_marchant():.1f}° au plus (la base arrêtée au pas "
      f"où l'alerte le voit)",
      b.m.a_reposer and "confirmé à l'arrêt" in (b.m.raison or "")
      and b.pire_en_marchant() < R.rotation_vue_max_deg + 0.5
      and abs(b.m._redresse_deg) <= R.redressement_max_deg + 1e-6)
b = Banc(contacts=None)
b.pas(100)
b.m._redresse_deg = -9.2                         # deux redressements faits, comme à l'essai
b.r.rotation_objet_deg = -4.7                    # le carton à +4,7° (le monde : l'inverse)
for _ in range(1200):
    b.un_pas(0.0)
check("Les paumes à -9,2°, le carton à +4,7° (l'essai) : 0,8° de paumes pour 3,2 au moins, "
      "pas de redressement manqué d'avance",
      not b.lignes("port : carton vu tourné de") and not b.lignes("port : redressement manqué")
      and b.m.etat is Etat.TENU and not b.m.a_reposer)
b.r.rotation_objet_deg = -6.5
for _ in range(600):
    b.un_pas(0.0)
check(f"… et l'alerte veille : à +6,5°, « {b.m.raison and b.m.raison[:80]}… »",
      b.m.a_reposer and "confirmé à l'arrêt" in (b.m.raison or ""))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

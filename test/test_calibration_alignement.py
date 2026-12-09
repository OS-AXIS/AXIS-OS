"""
Calibration de charge : les mains alignées sur la masse de référence avant de
la peser (docs/validation_port_carton.md §27.4 et §28).

Pourquoi : le gain de chaque coude se calcule en partageant le poids de la
masse moitié-moitié entre les mains. Ce partage n'est sûr que pour deux bras
en postures symétriques, aux erreurs d'estimation des forces semblables. Essai
GPU du 8 décembre 2026, 19 h 36 : robot de travers devant la masse, points de
contact des mains à 5,5 cm l'un de l'autre en profondeur ; partage vrai 51/49
mais estimé 67/33 ; gains de 1,491 et 0,807, refusés. À 13 h 25, 0,9 cm :
acceptée.

La règle (ReglagesPrise.ecart_mains_calibration_m, 1 cm en profondeur et en
hauteur) : vérifiée à la confirmation de la prise, avant la pesée. Plus loin,
la masse est reposée sans être pesée, la calibration attend
(ManipulationService.cap_a_recaler) ; la façade la raccoste face à elle et la
reprend ; au plus recalages_calibration_max (2) fois, puis refus, gains
d'avant gardés.

Vérifié ici :
  1. les deux calibrations du 8 décembre (CSV, angles mesurés) : 13 h 25
     pesée, 19 h 36 pas ;
  2. l'OS seul (robot simulé, coudes faussés comme au banc Isaac), la masse
     tournée de 3° devant le robot : reposée sans être pesée, cap à recaler
     de +3° ; une autre prise pendant l'attente l'abandonne ; reprise sans
     tourner : refusée au troisième essai ; le robot tourné face à elle :
     pesée, gains retrouvés comme une calibration droite ;
  3. la façade, robot arrêté de travers (87°, la masse à 90°, comme à
     19 h 59) : nouvel accostage face à la masse, reprise, calibration faite
     les mains alignées ; la masse retirée pendant le raccostage : calibration
     abandonnée, gains d'avant ;
  4. le banc Isaac T1 attend la reprise avant de dire la calibration finie.
Sans la règle (test_calibration_charge et ses rejeux), la masse tournée de
3° était pesée les mains à 2 cm l'une de l'autre.
"""
import contextlib
import csv
import io
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis import scene_demo as sd  # noqa: E402
from axis_os.apps.tri_colis.facade import ConfigFacade, FacadeServices  # noqa: E402
from axis_os.apps.tri_colis.logique import Colis  # noqa: E402
from axis_os.services.manipulation.cinematique import ModeleBras  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_tete_t1 as CT  # noqa: E402

FAIL = 0
R = ReglagesPrise()
E = R.ecart_mains_calibration_m
DONNEES = Path(__file__).resolve().parent / "donnees"


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. Les deux calibrations de l'essai du 8 décembre 2026 : 13 h 25 pesée, 19 h 36 pas")
ART = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch",
       "wrist_yaw")
MOD = ModeleBras().au_contact(0.11)


def releve(nom):
    """Au levage de la masse de référence (bras immobiles, pesée) : l'écart des
    points de contact des mains (droite moins gauche, repère du bassin ; médiane
    des lectures), d'après les angles mesurés ; la part du poids vue par la main
    gauche, estimée par l'OS (médianes des forces verticales)."""
    par_t = {}
    for ligne in csv.DictReader(open(DONNEES / nom, encoding="utf-8")):
        if ligne["phase"] == "LEVAGE":
            par_t.setdefault(ligne["t_s"], {})[ligne["main"]] = ligne
    ecarts, fz = [], []
    for d in par_t.values():
        if len(d) != 2:
            continue
        q = {f"{c}_{a}_joint": float(d[c][f"angle_{a}_rad"]) for c in ("left", "right")
             for a in ART}
        q.update(waist_yaw_joint=float(d["left"]["taille_lacet_rad"]),
                 waist_roll_joint=float(d["left"]["taille_roulis_rad"]),
                 waist_pitch_joint=float(d["left"]["taille_tangage_rad"]))
        g, dr = MOD.mains(q)
        ecarts.append(dr - g)
        fz.append((float(d["left"]["force_z_n"]), float(d["right"]["force_z_n"])))
    gauche, droite = np.median(fz, axis=0)
    return np.median(ecarts, axis=0), float(gauche / (gauche + droite)), len(ecarts)


for nom, heure, pesee in (("t1_calib_20261208_1325.csv", "13 h 25", True),
                          ("t1_calib_20261208_1936.csv", "19 h 36", False)):
    ec, part, n = releve(nom)
    alignees = abs(ec[0]) <= E and abs(ec[2]) <= E
    check(f"{heure} : contacts à {100 * ec[0]:+.1f} cm en profondeur, {100 * ec[2]:+.1f} cm en "
          f"hauteur ({n} lectures ; au plus {100 * E:g}) : "
          + ("pesée" if pesee else "pas pesée, reposée, cap à recaler")
          + f" ; partage estimé {100 * part:.0f}/{100 - 100 * part:.0f}, vrai 51/49",
          alignees == pesee and n > 300
          and (abs(part - 0.5) < 0.05 if pesee else abs(part - 0.5) > 0.1))


section("2. L'OS seul : la masse tournée de 3° devant le robot")


class GainsCoudes:
    """Couples estimés du robot simulé, ceux des coudes faussés d'un gain."""

    def __init__(self, noms, gains):
        self.noms, self.gains = noms, gains

    def __call__(self, valeurs):
        return [v * self.gains.get(n, 1.0) for n, v in zip(self.noms, valeurs)]


GAINS_BANC = {"left_elbow_joint": 1.047, "right_elbow_joint": 0.980}
X = 0.41


class Banc:
    """Robot simulé de la CI, coudes faussés comme au banc Isaac, la masse de
    référence de 1 kg devant lui, tournée de `lacet_deg`."""

    def __init__(self, lacet_deg):
        self.t = [0.0]
        self.lacet = math.radians(lacet_deg)
        self.o = SimulatedObject("masse", (X, 0.0, 0.90), lacet=self.lacet)
        self.r = SimulatedRobot(objects=[self.o], horloge=lambda: self.t[0], contact_main_m=0.11,
                                poignets_29dof=True)
        self.r.MASSE_OBJET_KG = 1.0
        with contextlib.redirect_stdout(io.StringIO()):
            self.r.start(fil=False)
        self.r.bruit_couples = GainsCoudes(sorted(list(self.r._BRAS) + list(self.r._poignets)),
                                           GAINS_BANC)
        self.m = self.r.manipulation
        c = self.r.COUPLE_REPOS_NM
        self.m.biais_couples = {"left_shoulder_roll_joint": c, "right_shoulder_roll_joint": -c}
        self.journal = []
        self.m._journal = self.journal.append
        self.pas(20)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def objet(self):
        return Objet((X, 0.0, 0.90), 0.24, 0.20, 0.20, lacet=self.lacet)

    def calibrer(self):
        """Lance la calibration ; attend la fin de la prise, de la repose, des bras
        au port."""
        res = self.m.calibrer_charge(self.objet(), 1.0)
        t0 = self.t[0]
        while self.m.etat not in (Etat.LIBRE, Etat.ECHEC) and self.t[0] - t0 < 60.0:
            self.pas()
        return res

    def lignes(self, debut):
        return [x for x in self.journal if x.startswith(debut)]


b = Banc(3.0)
res = b.calibrer()
psi = b.m.cap_a_recaler
alig = b.lignes("calibration de charge : points de contact")
check(f"Masse tournée de 3° : « {alig[-1][:120] if alig else ''}… »",
      res.ok and len(alig) == 1 and "bras pas symétriques" in alig[0]
      and "(recalage 1/2)" in alig[0], str(b.journal[-3:]))
check(f"Reposée sans être pesée, là où elle était ({b.o.position[0]:.3f}, {b.o.position[1]:.3f}, "
      f"{b.o.position[2]:.3f}), jamais tombée ; bras au port (LIBRE), cap à recaler de "
      f"{math.degrees(psi or 0):+.2f}° (le lacet de la masse) ; aucune calibration appliquée",
      b.m.etat is Etat.LIBRE and psi is not None and abs(math.degrees(psi) - 3.0) < 0.2
      and b.m.poids_carton is None and not b.lignes("poids du carton")
      and b.r.held is None and not b.r.chutes and abs(b.o.position[0] - X) < 0.01
      and abs(b.o.position[2] - 0.90) < 0.01 and b.m.calibration_charge is None,
      f"{b.m.etat} {psi} {b.r.chutes}")
r_ = b.m.prendre(b.objet())
abandon = b.lignes("calibration de charge non faite (une autre prise")
check(f"Une autre prise pendant l'attente : « {abandon[:1] and abandon[0][:110]}… » ; la "
      f"calibration abandonnée avant de bouger, gains d'avant rendus",
      r_.ok and len(abandon) == 1 and b.m.cap_a_recaler is None
      and b.m._calibration_en_cours is None and b.m.gains_couples == {}, r_.reason)
t0 = b.t[0]
while b.m.etat not in (Etat.TENU, Etat.ECHEC) and b.t[0] - t0 < 30.0:
    b.pas()
check(f"… et cette prise n'est pas une calibration ({b.m.etat.name}) : pas de contrôle des "
      f"mains, aucune calibration de charge faite",
      len(b.lignes("calibration de charge : points de contact")) == 1
      and not b.lignes("calibration de charge du") and b.m.calibration_charge is None)

b = Banc(3.0)
for essai in (1, 2, 3):
    b.calibrer()
alig = b.lignes("calibration de charge : points de contact")
check(f"Reprise trois fois sans tourner : deux attentes (1/2, 2/2), puis refus (« "
      f"{b.m.raison[:120]}… »), gains d'avant gardés",
      len(alig) == 2 and "(recalage 1/2)" in alig[0] and "(recalage 2/2)" in alig[1]
      and b.m.etat is Etat.ECHEC and "calibration de charge refusée" in b.m.raison
      and "encore après 2 recalage(s) du cap" in b.m.raison and b.m.cap_a_recaler is None
      and b.m.gains_couples == {} and b.m.calibration_charge is None and not b.r.chutes,
      str(b.journal[-3:]))

b = Banc(3.0)
b.calibrer()
psi = b.m.cap_a_recaler
# Le robot tourné face à elle, à la même distance (ce que fait la façade).
h = b.r.heading + psi
b.r.heading, b.r.x, b.r.y = h, X - X * math.cos(h), -X * math.sin(h)
res = b.calibrer()
alig = b.lignes("calibration de charge : points de contact")
k = b.m.gains_couples
check(f"Tourné de {math.degrees(psi):+.1f}°, reprise : « {alig[-1][:110]}… » ; gains retrouvés "
      f"G {k.get('left_elbow_joint', 0):.3f}, D {k.get('right_elbow_joint', 0):.3f} (faussés "
      f"1,047 et 0,980), à 3 % près, comme une calibration droite",
      res.ok and len(alig) == 2 and "bras symétriques, masse pesée" in alig[-1]
      and b.m.etat is Etat.LIBRE and b.m.calibration_charge is not None
      and all(abs(k.get(j, 0) / v - 1) <= 0.03 for j, v in GAINS_BANC.items())
      and b.m.cap_a_recaler is None and not b.r.chutes, str(b.journal[-3:]))


section("3. La façade : robot arrêté de travers (87°) devant la masse (90°)")
CAP_ARRET = sd.CAP_PRISE - math.radians(3.0)
PLATEAUX = [(tb.xmin, tb.xmax, tb.ymin, tb.ymax, sd.PLATEAU)
            for tb in (sd.TABLE_PRISE, *sd.TABLES_DEPOSE.values())]
ZC = sd.PLATEAU + sd.HAUTEUR_CARTON / 2


class Site:
    """Le robot simulé au poste de prise de la scène T1, la masse verte de 0,5 kg
    sur la table, la façade avec une perception parfaite (la masse là où elle
    est : c'est la façade qu'on juge) ; à chaque observation, le robot arrêté de
    travers à 87° (comme à 19 h 59)."""

    def __init__(self):
        self.t = [0.0]
        self.masse = SimulatedObject("masse vert", (4.00, sd.Y_CARTON, ZC), masse_kg=0.5,
                                     lacet=math.pi / 2)
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[self.masse], horloge=lambda: self.t[0],
                                    contact_main_m=0.11, poignets_29dof=True, carte=sd.carte(),
                                    plateaux=PLATEAUX,
                                    start=(sd.POSTES["prise"].x, sd.POSTES["prise"].y,
                                           sd.CAP_PRISE))
            self.r.start(fil=False)
        self.m = self.r.manipulation
        c = self.r.COUPLE_REPOS_NM
        self.m.biais_couples = {"left_shoulder_roll_joint": c, "right_shoulder_roll_joint": -c}
        self.journal, self.journal_manip = [], []
        self.m._journal = self.journal_manip.append
        self.chaine = CT.ChaineT1(self.r, echelle=0.5)
        f = self.f = FacadeServices(self.r.navigation, self.r.locomotion, self.m, self.chaine.percep,
                                    self.r._pose2d, self.r.clock, cap_prise=sd.CAP_PRISE,
                                    journal=self.journal.append,
                                    cfg=ConfigFacade(requete="{couleur}", position_face_avant=False),
                                    postes_depose=sd.postes_depose())
        o, t = self.masse, self.t

        def vrai(couleur):
            return Colis(couleur, tuple(float(v) for v in o.position), 0.9, float(o.lacet), "",
                         "perception parfaite")

        def chercher(couleur, fusion=True):
            f.instant_image = t[0]
            return [vrai(couleur)] if o in self.r.objects else []
        f.chercher = chercher
        f._revoir_de_pres = lambda v: ((vrai(v.couleur), t[0], "") if o in self.r.objects
                                       else (None, t[0], "masse absente"))
        debut = f._debut_observation

        def de_travers():
            self.r.heading = CAP_ARRET
            debut()
        f._debut_observation = de_travers
        self.caps = []                     # cap du robot à chaque contrôle des mains
        ecrire = self.m._journal

        def journal_manip(x):
            if x.startswith("calibration de charge : points de contact"):
                self.caps.append(math.degrees(self.r.heading))
            ecrire(x)
        self.m._journal = journal_manip
        self.pas(20)

    def pas(self, n=1, chaque=None):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()
                self.f.tick()
                if chaque:
                    chaque()

    def jusqua(self, fini, duree, chaque=None):
        t0 = self.t[0]
        while not fini() and self.t[0] - t0 < duree:
            self.pas(chaque=chaque)
        return self.t[0] - t0

    def calibrer(self, chaque=None):
        f, m = self.f, self.m
        ok, raison = f.accoster(f.chercher("vert")[0])
        self.jusqua(lambda: f.navigation() in ("ARRIVE", "ECHEC"), 240.0)
        cap1 = f._insertion.cap
        ok, raison = f.calibrer_charge(f._observe, 0.5) if ok else (ok, raison)
        duree = self.jusqua(lambda: m.etat in (Etat.LIBRE, Etat.ECHEC)
                            and m._calibration_en_cours is None, 180.0, chaque)
        return ok, raison, cap1, duree


s = Site()
ok, raison, cap1, duree = s.calibrer()
m = s.m
alig = [x for x in s.journal_manip if x.startswith("calibration de charge : points de contact")]
raccoste = [x for x in s.journal if "nouvel accostage, face à elle" in x]
k = m.gains_couples
check(f"Première prise sur le cap mesuré ({math.degrees(cap1):.1f}°, comme avant) : « "
      f"{alig[:1] and alig[0][:100]}… » ; puis « {raccoste[:1] and raccoste[0][:110]}… »",
      ok and abs(cap1 - CAP_ARRET) < 0.01 and len(alig) == 2
      and "bras pas symétriques" in alig[0] and len(raccoste) == 1, f"{raison} {s.journal[-4:]}")
check(f"Reprise face à la masse (robot à {s.caps[-1] if s.caps else 0:.1f}° au contrôle, la "
      f"masse à 90°) : « {alig[-1][:100] if alig else ''}… »",
      len(s.caps) == 2 and abs(s.caps[-1] - 90.0) <= math.degrees(s.f.cfg.tol_cap_insertion) + 0.2
      and "bras symétriques, masse pesée" in alig[-1])
check(f"Calibration faite en {duree:.0f} s : gains G {k.get('left_elbow_joint', 0):.3f}, D "
      f"{k.get('right_elbow_joint', 0):.3f} (dans [{R.gain_coude_min:g} ; "
      f"{R.gain_coude_max:g}]) ; LIBRE, masse jamais tombée, sur sa table",
      m.calibration_charge is not None and m.etat is Etat.LIBRE and len(k) == 2
      and all(R.gain_coude_min <= v <= R.gain_coude_max for v in k.values())
      and not s.r.chutes and abs(s.masse.position[2] - ZC) < 0.02 and s.f._calibration is None,
      f"{m.raison} {s.journal[-3:]}")

s = Site()


def retirer():
    """L'opérateur retire la masse dès qu'elle est reposée sans être pesée."""
    if s.m.cap_a_recaler is not None and s.masse in s.r.objects and s.m.etat is Etat.LIBRE:
        s.r.objects.remove(s.masse)


ok, raison, cap1, duree = s.calibrer(chaque=retirer)
reprise = [x for x in s.journal if x.startswith("calibration de charge : reprise impossible")]
check(f"La masse retirée pendant le raccostage : « {reprise[:1] and reprise[0][:110]}… » ; "
      f"calibration abandonnée ({duree:.0f} s), gains d'avant, mains ouvertes",
      len(reprise) == 1 and s.m.calibration_charge is None and s.m.gains_couples == {}
      and s.m._calibration_en_cours is None and s.f._calibration is None
      and any("calibration de charge non faite" in x for x in s.journal_manip),
      f"{s.journal[-4:]} {s.journal_manip[-3:]}")


section("4. Le banc Isaac T1 attend la reprise")
BANC = (Path(__file__).resolve().parents[1] / "sim" / "validation"
        / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
check("Calibration de charge pas finie tant que la masse attend d'être reprise "
      "(manip.cap_a_recaler), au plus 180 s",
      "manip.etat is Etat.LIBRE and manip.cap_a_recaler is None" in BANC
      and "non finie en 180 s" in BANC)

print(f"\n{'=' * 66}\n  {'TOUT EST VERT' if FAIL == 0 else f'{FAIL} ÉCHEC(S)'}\n{'=' * 66}")


def test_calibration_alignement():
    assert FAIL == 0


if __name__ == "__main__":
    sys.exit(1 if FAIL else 0)

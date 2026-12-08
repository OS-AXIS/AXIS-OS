"""
Le redressement au port déclenché plus tôt, depuis l'axe du torse (essai GPU
du 8 décembre 2026, 13 h 25, T1 --masse-carton 0.5, main après #52 ;
docs/validation_port_carton.md §25) : le carton vu à +5,0° depuis le torse
quand la verticale atteignait +3,0°, redressement demandé à 134,8 s, mais
0,1 s plus tard l'alerte (+8°), confirmée à l'arrêt, port interrompu.

Relevé : test/donnees/t1_port_20261208_1325.csv (une ligne par main et par
pas de l'OS, de 100 à 135,1 s). Vérité : le carton entre les paumes depuis la
prise (son tangage autour de la ligne des mains, repère du torse, moins les
mains), la référence prise au levage (102 à 103 s).
  1. le relevé : la lecture depuis le torse franchit 3° à 132,2 s, sa
     médiane sur 1 s à 133,1 s, le carton à +4,0° ; celle de la verticale
     seulement à 135,0 s, le carton à +8,7° : en marchant, la verticale lit
     2,2° de moins (0,6° de plus à l'arrêt), le buste penché de 2,6° en
     arrière. La règle d'avant (les deux médianes à 3°) attendait la
     verticale ;
  2. ces lectures rejouées dans l'OS, le robot simulé qui marche : depuis le
     torse seul à 3,5° (rotation_redressement_torse_deg), la base arrêtée
     pour redresser à 133,8 s, le carton à +4,4°, avant 6° ; la règle
     d'avant (le torse seul retiré), à 135,0 s, le carton à +8,7° ; sans
     redressement, l'alerte à 6° arrête la base à la même lecture qu'à
     l'essai (135,0 s), inchangée.
"""
import contextlib
import csv
import io
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

FAIL = 0
R = ReglagesPrise()
LIGNES = [r for r in csv.DictReader(open(Path(__file__).resolve().parent / "donnees"
                                         / "t1_port_20261208_1325.csv", encoding="utf-8"))
          if r["main"] == "left"]


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def f_(v):
    return None if v in ("", None) else float(v)


def au_levage(cle):
    return float(np.median([cle(r) for r in LIGNES if 102.0 <= float(r["t_s"]) <= 103.0]))


def entre_paumes(r):
    return f_(r["carton_tangage_ligne_deg"]) - math.degrees(f_(r["taille_tangage_rad"])) \
        - (f_(r["port_tangage_deg"]) or 0.0)


def buste(r):
    return f_(r["bassin_tangage_deg"]) + math.degrees(f_(r["taille_tangage_rad"]))


REF, BUSTE0 = au_levage(entre_paumes), au_levage(buste)
# (instant, depuis le torse, depuis la verticale, vérité, buste depuis la prise, vitesse)
LUS = [(float(r["t_s"]), f_(r["rotation_vue_deg"]), f_(r["rotation_vue_verticale_deg"]),
        entre_paumes(r) - REF, buste(r) - BUSTE0, f_(r["bassin_vx_m_s"]) or 0.0)
       for r in LIGNES if r["phase"] == "TENU" and f_(r["rotation_vue_deg"]) is not None]


def vrai(t):
    """Le carton entre les paumes depuis la prise, à l'instant t du relevé."""
    return [x[3] for x in LUS if x[0] <= t + 1e-6][-1]


def mediane(t, k):
    v = [x[k] for x in LUS if t - R.fenetre_redressement_s < x[0] <= t + 1e-6
         and x[k] is not None]
    return float(np.median(v)) if v else None


def franchi(k, seuil):
    return next((x[0] for x in LUS if x[0] > 130.0 and (mediane(x[0], k) or 0.0) >= seuil), None)


section("1. Le relevé : quand chaque lecture a franchi 3°")
t_lu = next(x[0] for x in LUS if x[0] > 130.0 and x[1] >= R.rotation_redressement_deg)
t_torse, t_vert = franchi(1, R.rotation_redressement_deg), franchi(2, R.rotation_redressement_deg)
check(f"Depuis le torse : la lecture à 3° dès {t_lu:.2f} s, sa médiane sur "
      f"{R.fenetre_redressement_s:g} s à {t_torse:.2f} s, le carton alors à {vrai(t_torse):+.1f}° "
      f"entre les paumes", abs(t_torse - 133.06) < 0.05 and vrai(t_torse) < 4.5)
check(f"Depuis la verticale : sa médiane à 3° seulement à {t_vert:.2f} s, "
      f"{t_vert - t_torse:.1f} s plus tard, le carton à {vrai(t_vert):+.1f}° (au-delà de "
      f"{R.rotation_vue_max_deg:g}°) : la règle d'avant (les deux médianes) l'attendait",
      t_vert - t_torse > 1.5 and vrai(t_vert) > R.rotation_vue_max_deg)
marche = [x for x in LUS if x[0] > 131.0 and x[5] > 0.1 and x[2] is not None]
arret = [x for x in LUS if 113.0 <= x[0] <= 129.0 and x[2] is not None]
ecart_m = float(np.median([x[1] - x[2] for x in marche]))
ecart_a = float(np.median([x[1] - x[2] for x in arret]))
buste_m = float(np.median([x[4] for x in marche]))
buste_a = float(np.median([x[4] for x in arret]))
check(f"Pourquoi : en marchant, la verticale lit {ecart_m:.1f}° de moins que le torse "
      f"({ecart_a:+.1f}° à l'arrêt) ; le buste (bassin et taille) penché de "
      f"{buste_a - buste_m:.1f}° en arrière depuis l'arrêt : l'écart des deux lectures a bougé de "
      f"{ecart_m - ecart_a:.1f}°, le buste, pas le carton",
      ecart_m > 1.5 and abs((ecart_m - ecart_a) - (buste_a - buste_m)) < 0.5)


class Banc:
    """Le carton de 0,5 kg pris et porté par le robot simulé, qui marche ;
    la caméra lit le relevé de l'essai (depuis le torse, depuis la verticale),
    rejoué à partir de `t_csv` s."""

    def __init__(self, reglages=R, t_csv=127.0):
        self.t = [0.0]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                             size=(0.24, 0.20, 0.20), masse_kg=0.5,
                                                             frottement=0.8)],
                                    horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True)
            self.r.start(fil=False)
        self.m = m = self.r.manipulation
        m.r = reglages
        self.journal = []
        m._journal = self.journal.append
        self.pas(20)
        m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        while m.etat not in (Etat.TENU, Etat.ECHEC) and self.t[0] < 40.0:
            self.pas()
        while m.attente_marge and self.t[0] < 50.0:
            self.pas()
        self.t0, self.t_csv = self.t[0], t_csv
        m.mesures.rotation = lambda: self._lu(1)
        m.mesures.rotation_verticale = lambda: self._lu(2)

    def csv(self):
        return self.t_csv + self.t[0] - self.t0

    def _lu(self, k):
        avant = [x for x in LUS if x[0] <= self.csv() + 1e-6]
        return avant[-1][k] if avant else None

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def marcher(self, jusqua=135.1):
        """La base marche à 0,30 m/s jusqu'au premier arrêt pour le carton :
        l'instant du relevé où l'OS l'a arrêtée (None : jamais)."""
        m = self.m
        while self.csv() < jusqua:
            self.r.locomotion.set_velocity(0.30, 0.0, 0.0)
            self.pas()
            if m.penche or m.a_reposer or m.etat is not Etat.TENU:
                return self.csv()
        return None

    def ligne(self, debut):
        return next((x for x in self.journal if x.startswith(debut)), "")


section("2. Les lectures de l'essai rejouées dans l'OS")
b = Banc()
t_new = b.marcher()
demande = b.ligne("port : carton vu tourné de")
check(f"Pris et porté, la base en marche : « {b.ligne('port : marge de frottement')[:70]}… »",
      b.m.etat is Etat.TENU and b.m.port_pret is not None)
check(f"Depuis le torse seul à {R.rotation_redressement_torse_deg:g}° : la base arrêtée pour "
      f"redresser à {t_new or 0:.2f} s du relevé, le carton à {vrai(t_new or 0):+.1f}° entre les "
      f"paumes, avant {R.rotation_vue_max_deg:g}° (« {demande[:120]}… »)",
      t_new is not None and t_new < 134.0 and vrai(t_new) < R.rotation_vue_max_deg - 1.5
      and demande and "redressement à l'arrêt" in demande and not b.m.a_reposer)
a = Banc(replace(R, rotation_redressement_torse_deg=99.0))
t_old = a.marcher()
check(f"La règle d'avant (les deux médianes à 3°, le torse seul retiré) : à {t_old or 0:.2f} s, "
      f"{(t_old or 0) - (t_new or 0):.1f} s plus tard, le carton à {vrai(t_old or 0):+.1f}° "
      f"(essai : demandé à 134,8 s)",
      t_old is not None and abs(t_old - 134.86) < 0.15
      and vrai(t_old) > R.rotation_vue_max_deg)
c = Banc(replace(R, rotation_redressement_deg=99.0, rotation_redressement_torse_deg=99.0))
t_al = c.marcher()
alerte = c.ligne("port : carton tourné de")
check(f"Sans redressement, l'alerte inchangée : la base arrêtée à {t_al or 0:.2f} s, à la lecture "
      f"de l'essai (« {alerte[:110]}… »)",
      t_al is not None and abs(t_al - 134.96) < 0.15 and "au plus 6°" in alerte)
check("Aucune consigne refusée par le garde-fou, aucune erreur de service",
      not (a.r.errors + b.r.errors + c.r.errors), str((a.r.errors + b.r.errors + c.r.errors)[:3]))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

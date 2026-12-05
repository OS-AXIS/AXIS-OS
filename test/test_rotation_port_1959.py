"""
Rotation vue pendant le port : la fausse alerte de l'essai GPU du 4 décembre
2026, 19 h 59, et ce que l'OS fait d'une alerte (docs/validation_port_carton.md
§22.1 et §22.2).

Constat : carton bleu pris, marge 3,27 jugée base arrêtée, port lancé ; 2,8 s
plus tard, « transport interrompu : carton tourné de +6° autour de la ligne des
mains depuis la prise (caméra de tête ; au plus 6°) », mains mesurées tournées
de 1,0° au plus, mission terminée (« arrêt propre, intervention requise »).
Mesuré sur le relevé de l'essai (test/donnees/t1_port_20261204_1959.csv) :
  1. la caméra lit l'angle depuis l'axe du TORSE (#48). Dès les premiers pas,
     le torse a basculé en arrière : à l'alerte, 2,2° de plus qu'au levage,
     où la référence est lue (bassin de -2,5° à -6,5°, taille de +2,6° à
     +4,5°) ; le carton, qui pend sous la ligne des mains (prise en
     pendule, 6 cm au-dessus de son centre de gravité), est resté près de la
     verticale : 2,7° depuis la prise à l'alerte, 3,6° au plus de tout le port
     (vérité). Depuis l'axe du torse, il « tournait » de ce que le torse avait
     tourné : 4,8° (vérité), lu 6,2° (la vue, ±1° à la marche) ;
  2. l'OS, ces lectures rejouées : depuis le torse seul (avant), transport
     interrompu à 184,06 s, comme à l'essai ; depuis le torse ET la verticale
     (MesuresBras.rotation_verticale), jamais. Un carton vraiment tourné de
     6° (les deux), lui, l'est toujours ; tenu sans glisser, le torse redressé
     de 6° (verticale seule), ou pendu, le torse penché de 6° (torse seul) :
     jamais ;
  3. l'alerte au port, revérifiée à l'arrêt (ReglagesPrise,
     duree_reverification_s) : base arrêtée aussitôt ; non confirmée
     (lectures à l'arrêt sous 6°), le port reprend, sa marge rejugée base
     arrêtée ; confirmée (lectures à l'arrêt au seuil, carton qui tourne
     encore, caméra muette), le port s'interrompt, jamais de reprise ;
  4. l'app : rotation confirmée, robot encore à sa table : reposé là où il a
     été pris (repose sûre), ce colis seul abandonné et signalé, la mission
     continue ; robot parti de sa table : repose refusée (aucune table sous les
     mains), tenu, arrêt propre ; la repose « sur sa table » du service refuse
     loin de la prise, repose à sa place.
Sans la correction, 2 (alerte à 184,06 s) et 3 (port interrompu dès l'alerte)
échouent.
"""
import contextlib
import csv
import io
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from axis_os.apps.tri_colis.logique import ConfigTri  # noqa: E402
from axis_os.services.manipulation.prise import ReglagesPrise  # noqa: E402
from axis_os.services.manipulation.service import Etat, ManipulationService, Objet  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from monde_tri_factice import REGLES, MondeFactice, bien_livres, executer  # noqa: E402

FAIL = 0
R = ReglagesPrise()
DONNEES = Path(__file__).resolve().parent / "donnees" / "t1_port_20261204_1959.csv"


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def f(v):
    return float(v) if v not in ("", None) else None


L = list(csv.DictReader(open(DONNEES)))
LEVAGE = [r for r in L if r["phase"] == "LEVAGE"]
PORT = [r for r in L if r["tache"] in ("LIVRER", "ARRET")]


def torse(r):
    """Tangage du torse par rapport à la verticale (degrés, vers l'avant) : le bassin
    (vérité) et l'articulation de tangage de la taille (mesurée)."""
    return f(r["bassin_tangage_deg"]) + math.degrees(f(r["taille_tangage_rad"]))


def monde(r):
    """Le dessus du carton par rapport à la verticale (vérité), vers l'avant."""
    return f(r["carton_tangage_ligne_deg"]) + f(r["bassin_tangage_deg"])


# Les instants de la référence de la vue : le début du levage, mains montées de
# moins de montee_reference_vue_m (les lectures de la caméra pendant le levage,
# avant que sa médiane ne se fige : ref -0,83°).
REF = [r for r in LEVAGE if f(r["rotation_vue_deg"]) is not None][:5]
T0, M0 = float(np.median([torse(r) for r in REF])), float(np.median([monde(r) for r in REF]))


def verticale(r):
    """La lecture de la caméra depuis la verticale, depuis la prise : la même vue,
    plus ce dont le torse a tourné depuis la référence (ce que rend
    MesuresBras.rotation_verticale au banc)."""
    v = f(r["rotation_vue_deg"])
    return None if v is None else v + torse(r) - T0


section("1. Ce que la caméra lisait, et la vérité")
alerte = PORT[-1]
check(f"À l'alerte ({alerte['t_s']} s) : lu {f(alerte['rotation_vue_deg']):+.1f}° depuis l'axe du "
      f"torse (référence {f(alerte['rotation_vue_ref_deg']):+.2f}° au levage)",
      abs(f(alerte["rotation_vue_deg"]) - 6.2) < 0.05)
debut = PORT[0]
check(f"Le torse aux premiers pas : {torse(debut):+.1f}° de la verticale au départ, "
      f"{torse(alerte):+.1f}° à l'alerte ({torse(alerte) - T0:+.1f}° depuis la prise) ; bassin "
      f"{f(debut['bassin_tangage_deg']):+.1f}° → {f(alerte['bassin_tangage_deg']):+.1f}°, taille "
      f"{math.degrees(f(debut['taille_tangage_rad'])):+.1f}° → "
      f"{math.degrees(f(alerte['taille_tangage_rad'])):+.1f}°",
      torse(alerte) - T0 < -2.0 and f(alerte["bassin_tangage_deg"]) < -6.0)
vrai_monde = [monde(r) - M0 for r in PORT]
check(f"Vérité, le carton depuis la verticale : {max(vrai_monde):.1f}° au plus pendant le port, "
      f"{vrai_monde[-1]:.1f}° à l'alerte (le juge, repère du bassin, en comptait 6,5 : le bassin "
      f"penché de 4° de plus à la marche)", max(vrai_monde) < 4.0 and vrai_monde[-1] < 3.0,
      str(vrai_monde[-5:]))
vrai_torse = monde(alerte) - M0 - (torse(alerte) - T0)
check(f"… depuis l'axe du torse : {vrai_torse:.1f}° à l'alerte (le torse penché en arrière sous "
      f"un carton qui pend), lu {f(alerte['rotation_vue_deg']):.1f}° (la vue, à la marche)",
      4.0 < vrai_torse < 6.0)
lus_v = [(r["t_s"], verticale(r)) for r in PORT if verticale(r) is not None]
check(f"La vue depuis la verticale (les mêmes points, la gravité en z) : "
      f"{max(v for _, v in lus_v):.1f}° au plus pendant le port, {lus_v[-1][1]:.1f}° à l'alerte",
      max(v for _, v in lus_v) < R.rotation_vue_max_deg, str(lus_v[-5:]))

section("2. L'OS, ces lectures rejouées")


def service():
    """Un service nu (comme test_rejeu_port_t2137), sans référence : les lectures
    rejouées sont déjà comptées depuis la prise."""
    m = ManipulationService.__new__(ManipulationService)
    m.r = R
    m._init_mesure()
    return m


def rejeu(avec_verticale):
    m = service()
    vue = {"t": None, "v": None}
    m.mesures = SimpleNamespace(rotation=lambda: vue["t"])
    if avec_verticale:
        m.mesures.rotation_verticale = lambda: vue["v"]
    for r in L:
        if r["phase"] not in ("RAMENER", "TENU"):
            continue
        vue["t"], vue["v"] = f(r["rotation_vue_deg"]), verticale(r)
        raison = m._surveiller_rotation(None)
        if raison:
            return r["t_s"], raison
    return None, ""


t_avant, raison_avant = rejeu(False)
check(f"Depuis l'axe du torse seul (avant) : alerte à {t_avant} s, « {raison_avant[:80]}… » — "
      f"l'interruption de l'essai", t_avant == "184.060" and "il tourne entre les paumes" in raison_avant,
      f"{t_avant} {raison_avant}")
t_apres, raison_apres = rejeu(True)
check("Depuis l'axe du torse ET la verticale : aucune alerte de tout le port",
      t_apres is None, f"{t_apres} {raison_apres}")


def juge(torse_deg, verticale_deg):
    m = service()
    m.mesures = SimpleNamespace(rotation=lambda: torse_deg, rotation_verticale=lambda: verticale_deg)
    return m._surveiller_rotation(None)


cas = {"tourné de 6° (les deux)": (6.0, 6.0), "tourné de -6° (les deux)": (-6.0, -6.0),
       "tourné de 10°": (10.0, 10.0)}
check("Un carton vraiment tourné : " + ", ".join(f"{k} : alerte" for k in cas),
      all("depuis la verticale" in juge(*v) for v in cas.values()),
      str({k: juge(*v) for k, v in cas.items()}))
check("Tenu sans glisser, le torse redressé de 6° (6° depuis la verticale, 0 depuis le torse) ; "
      "pendu, le torse penché de 6° (l'inverse) : jamais",
      juge(0.0, 6.0) == "" and juge(6.0, 0.0) == "" and juge(-6.5, 1.0) == "")
check("Sans lecture depuis la verticale (None) : depuis l'axe du torse seul, comme avant",
      "il tourne entre les paumes" in juge(6.0, None) and juge(5.9, None) == "")

section("3. L'alerte au port, revérifiée à l'arrêt")


class Banc:
    """Le carton de 0,5 kg pris et porté par le robot simulé ; la caméra rend
    `vue(t)` = (depuis le torse, depuis la verticale), t depuis le début du port."""

    def __init__(self, vue_):
        self.t = [0.0]
        with contextlib.redirect_stdout(io.StringIO()):
            self.r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90),
                                                             masse_kg=0.5)],
                                    horloge=lambda: self.t[0], contact_main_m=0.11,
                                    poignets_29dof=True)
            self.r.start(fil=False)
        self.m = self.r.manipulation
        self.journal = []
        noter = self.m._noter
        self.m._noter = lambda txt: (self.journal.append(txt), noter(txt))
        self.debut = None
        etat = {"lu": (None, None)}

        def lire():
            if self.m.etat is Etat.TENU and self.debut is None:
                self.debut = self.t[0]
            etat["lu"] = vue_(None if self.debut is None else self.t[0] - self.debut)
            return etat["lu"][0]
        self.m.mesures.rotation = lire
        self.m.mesures.rotation_verticale = lambda: etat["lu"][1]
        self.pas(20)

    def pas(self, n=1):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                self.t[0] += self.r._dt
                self.r.pas()

    def porter(self, duree):
        """Pris, puis porté `duree` s : relevé de (t, penche, attente_marge, interrompu)."""
        self.m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
        t0 = self.t[0]
        while self.m.etat is not Etat.TENU and self.t[0] - t0 < 60.0:
            self.pas()
        suivi = []
        t1 = self.t[0]
        while self.t[0] - t1 < duree:
            self.pas()
            suivi.append((self.t[0] - t1, self.m.penche, self.m.attente_marge, self.m.a_reposer))
        return suivi


def alerte_puis(apres, a=0.5, alerte_v=(6.2, 6.1)):
    """La vue : 0 jusqu'à `a` s de port, l'alerte une lecture, puis `apres(t)`."""
    def vue(t):
        if t is None or t < a:
            return (0.0, 0.0) if t is not None else (None, None)
        if t < a + 0.05:
            return alerte_v
        return apres(t)
    return vue


b = Banc(alerte_puis(lambda t: (3.1, 2.8)))
suivi = b.porter(5.0)
arrete = [s for s in suivi if s[1]]
repris = [s for s in suivi if s[0] > (arrete[-1][0] if arrete else 0) and not s[1] and not s[2]]
rejugee = [j for j in b.journal if "jugée base arrêtée, avant de repartir" in j]
non = [j for j in b.journal if "rotation non confirmée à l'arrêt" in j]
check(f"Alerte à la marche (+6,2°), lectures à l'arrêt à +3,1° : base arrêtée "
      f"{arrete[-1][0] - arrete[0][0] if arrete else 0:.1f} s, « {non[0][:110] if non else ''}… »",
      bool(arrete) and bool(non) and not any(s[3] for s in suivi), f"{non} {b.m.raison}")
check(f"… puis le port reprend, sa marge rejugée base arrêtée (« {rejugee[0][:90] if rejugee else ''}"
      f"… ») : jamais interrompu", bool(rejugee) and bool(repris)
      and b.m.etat is Etat.TENU and not b.m.a_reposer, f"{b.journal[-6:]}")

for nom, apres in (("lectures à l'arrêt au seuil (+6,4°)", lambda t: (6.4, 6.3)),
                   ("carton qui tourne encore (8°/s)", lambda t: (6.2 + 8.0 * (t - 0.55),) * 2),
                   ("caméra muette à l'arrêt", lambda t: (None, None))):
    b = Banc(alerte_puis(apres))
    suivi = b.porter(4.0)
    interrompu = next((s for s in suivi if s[3]), None)
    reparti = interrompu is not None and any(not s[1] for s in suivi if s[0] > interrompu[0])
    check(f"{nom.capitalize()} : port interrompu {interrompu[0] - 0.5 if interrompu else float('nan'):.2f} "
          f"s après l'alerte, « …{(b.m.raison or '')[60:170]}… », base jamais repartie",
          interrompu is not None and "confirmé à l'arrêt" in (b.m.raison or "")
          and "il tourne entre les paumes" in (b.m.raison or "") and not reparti,
          f"{b.m.raison}")

section("4. L'app : reposé et signalé, ou arrêt propre")
RAISON = ("carton tourné de +6° autour de la ligne des mains depuis la prise, il tourne entre "
          "les paumes (caméra de tête : +6.4° depuis l'axe du torse, +6.3° depuis la verticale ; "
          "au plus 6°) ; confirmé à l'arrêt : caméra +6.4° … : à reposer")
REFUS = ("repose impossible : le robot n'est plus là où il l'a pris (34.0 cm et +1.2° de là ; au "
         "plus 2 cm et 3°), aucune table connue sous les mains ; l'objet reste tenu là où il est")


class MondeRotation(MondeFactice):
    """Au premier port, la rotation confirmée à l'arrêt (le service) ; la repose
    sûre réussit (le robot encore à sa table) ou est refusée."""

    def __init__(self, colis, repose_ok):
        super().__init__(colis)
        self.repose_ok, self.reposes, self.alerte, self.declenche = repose_ok, [], False, False

    def manipulation(self):
        if not self.declenche and self.en_main is not None and self.nav == "EN_ROUTE":
            self.declenche = self.alerte = True
        return "ECHEC" if self.alerte else super().manipulation()

    def raison_manipulation(self):
        return RAISON if self.alerte else ""

    def reposer_colis(self):
        self.alerte = False
        if not self.repose_ok:
            self.alerte = True               # tenu, toujours à reposer
            return False, REFUS
        c, self.en_main = self.en_main, None
        self.table.append(c)                 # reposé à sa place, sur la table de prise
        self.reposes.append(c["couleur"])
        self.nav = "ARRIVE"                  # navigation annulée (FacadeServices.suspendre)
        self.manip, self._reste_manip, self._manip_resultat = "POSE", 1.5, "LIBRE"
        return True, ""


m = MondeRotation([("rouge", (0.0, 0.2, 0.8)), ("bleu", (0.3, 0.2, 0.8))], repose_ok=True)
tri = executer(m, 300, ConfigTri(regles=dict(REGLES), duree_mission_s=300))
signale = next((l for l in m.logs if "SIGNALÉ" in l), "")
check(f"Robot encore à sa table : reposé ({m.reposes}), « {signale[:140]}… » ; la mission continue "
      f"({bien_livres(m)} livré(s) ensuite)",
      m.reposes and "reposé là où il a été pris, rotation confirmée au port" in signale
      and tri.bilan.colis_abandonnes == 1 and bien_livres(m) >= 1 and not m.violations,
      f"{m.reposes} {signale} {m.logs[-5:]} {m.violations}")
m = MondeRotation([("rouge", (0.0, 0.2, 0.8)), ("bleu", (0.3, 0.2, 0.8))], repose_ok=False)
tri = executer(m, 300, ConfigTri(regles=dict(REGLES), duree_mission_s=300))
alerte = next((l for l in m.logs if "aucune table connue sous les mains" in l), "")
check(f"Robot parti de sa table : « {alerte[:150]}… », arrêt propre, colis tenu",
      tri.termine and tri.etat == "ARRET" and "arrêt propre, intervention requise" in alerte
      and m.en_main is not None, f"{tri.etat} {m.logs[-4:]}")

# Le service : repose « sur sa table » refusée loin de la prise, faite à sa place.
b = Banc(lambda t: (0.0, 0.0) if t is not None else (None, None))
b.porter(0.5)
ici = b.m.poser(sur_sa_table=True)
b.pas(400)
check(f"Le service, robot à sa place : repose sûre faite (« {ici.reason or 'acceptée'} »), mains "
      f"vides, rien tombé", ici.ok and b.m.etat is Etat.LIBRE and b.r.held is None
      and not b.r.chutes and not b.m.penche and not b.m.a_reposer,
      f"{ici} {b.m.etat} {b.r.chutes}")
b = Banc(lambda t: (0.0, 0.0) if t is not None else (None, None))
b.porter(0.5)
b.r.x -= 0.30                                    # le robot a reculé de 30 cm
loin = b.m.poser(sur_sa_table=True)
check(f"… reculé de 30 cm : refusée, « {loin.reason[:120]}… », l'objet tenu",
      not loin.ok and "aucune table connue sous les mains" in (loin.reason or "")
      and b.m.etat is Etat.TENU and b.r.held is not None, f"{loin}")

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

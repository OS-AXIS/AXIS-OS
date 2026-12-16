"""
Mains Dex3-1, étape 2 : le profil du robot déclare ses mains, l'OS les vérifie
au démarrage contre le robot, et la prise dépend de l'effecteur
(docs/validation_dex3.md, §6).

Vérifié ici :
  1. le profil : mains déclarées (paumes_caoutchouc, dex3, pince, aucune),
     relues ; rien de déclaré : None, jamais deviné ;
  2. effecteur.verifier : chaque déclaration contre chaque robot (doigts
     présents ou absents, réponse des doigts) ; ce que chaque main sait faire ;
  3. dex3.essai_reponse sur le HAL (variante 29dof_dex3, son garde-fou) : les
     doigts répondent ; un doigt figé est nommé ;
  4. ManipulationService, robot simulé : par défaut les paumes caoutchouc,
     prise inchangée ; mains non déclarées ou qui ne correspondent pas :
     prise refusée avec la raison, et le robot marche toujours ; Dex3-1
     vérifiées : leur prise n'existe pas encore (étape 3), refusée ;
  5. le SDK : pick() refusé CAPABILITY_MISSING avant toute planification
     (jamais un OUT_OF_REACH trompeur) ;
  6. les bancs : T1 et W5 déclarent et vérifient les paumes, W6 les Dex3-1
     avec la réponse des doigts ; banc_prise.mains_du_banc.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import plancher_port  # noqa: E402
plancher_port.retirer()  # le plancher du port n'est pas l'objet de ce test (test_port_tenable)
sys.path.insert(0, str(RACINE / "sim" / "validation"))

from axis_os.hal.core.types import ActuatorCommand, ControlMode  # noqa: E402
from axis_os.hal.drivers.unitree_g1 import dex3  # noqa: E402
from axis_os.hal.drivers.unitree_g1.robot import UnitreeG1HAL  # noqa: E402
from axis_os.services.manipulation import effecteur as E  # noqa: E402
from axis_os.services.manipulation.service import Etat, Objet  # noqa: E402
from axis_os.services.profil_robot import enregistrer, lire_profil, mains_declarees  # noqa: E402
from axis_os.store.sdk.app_base import RobotContext  # noqa: E402
from axis_os.store.sdk.manifest import AppCategory, AppManifest, Permission  # noqa: E402
from axis_os.store.sdk.results import ObjectSpec, RefusalCode  # noqa: E402
from axis_os.testing import SimulatedObject, SimulatedRobot  # noqa: E402
import banc_prise  # noqa: E402

FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. Le profil du robot déclare ses mains")
with tempfile.TemporaryDirectory() as d:
    chemin = os.path.join(d, "g1.json")
    vide = mains_declarees(lire_profil(chemin, "g1"))
    enregistrer(chemin, "g1", "mains", {"type": "dex3", "date": "2026-12-09T08:00:00+00:00"})
    relu = mains_declarees(lire_profil(chemin, "g1"))
check(f"Rien de déclaré : {vide} (jamais deviné) ; déclaré, daté, relu : {relu}",
      vide is None and relu == "dex3")
check("Entrée illisible : None, comme rien de déclaré",
      mains_declarees({"mains": "dex3"}) is None and mains_declarees({"mains": {"type": 3}}) is None)

section("2. effecteur.verifier : la déclaration contre le robot")
corps = [f"j{i}" for i in range(29)]
doigts = list(dex3.articulations())
ok = lambda: None  # noqa: E731
cas = [
    (None, corps, ok, False, "ne déclare pas ses mains"),
    ("griffes", corps, ok, False, "inconnues"),
    ("paumes_caoutchouc", corps, None, True, "aucune articulation de doigt"),
    ("paumes_caoutchouc", corps + doigts, None, False, "14 articulations de doigts Dex3-1"),
    ("dex3", corps + doigts, ok, True, "qui répondent"),
    ("dex3", corps, ok, False, "n'a pas 14 de leurs 14"),
    ("dex3", corps + doigts[:7], ok, False, "n'a pas 7 de leurs 14"),
    ("dex3", corps + doigts, lambda: "1 doigt(s) sans réponse", False, "sans réponse"),
    ("dex3", corps + doigts, None, False, "pas vérifiée"),
    ("pince", corps, None, False, "aucune pince connue"),
    ("aucune", corps, None, True, "aucune prise"),
    ("aucune", corps + doigts, None, False, "14 articulations de doigts"),
]
for declare, arts, essai, attendu, extrait in cas:
    eff, texte = E.verifier(declare, arts, essai)
    check(f"{declare} sur un robot à {len(arts)} articulations : "
          f"{'accepté' if eff else 'refusé'} (« {texte[:80]}… »)",
          (eff is not None) == attendu and extrait in texte, texte)
check(f"Ce que chaque main sait faire : paumes, serrer entre elles seulement ; Dex3-1, serrer, "
      f"envelopper, pincer, toucher, {E.DEX3.force_max_doigt_n:g} N au bout d'un doigt "
      f"(estimés : 1,4 N·m sur deux phalanges de 4,58 cm) ; aucune : rien",
      E.PAUMES_CAOUTCHOUC.serrer_entre_paumes and not E.PAUMES_CAOUTCHOUC.envelopper
      and not E.PAUMES_CAOUTCHOUC.articulations
      and all((E.DEX3.serrer_entre_paumes, E.DEX3.envelopper, E.DEX3.pincer, E.DEX3.toucher))
      and math.isclose(E.DEX3.force_max_doigt_n, 15.3) and len(E.DEX3.articulations) == 14
      and not any((E.AUCUNE.serrer_entre_paumes, E.AUCUNE.envelopper, E.AUCUNE.pincer)))

section("3. dex3.essai_reponse sur le HAL (variante 29dof_dex3, son garde-fou)")
hal = UnitreeG1HAL(backend="sim", variante="29dof_dex3")
with contextlib.redirect_stdout(io.StringIO()):
    hal.initialize_all()
lim = {d.joint_id: (d.limits.pos_min, d.limits.pos_max) for d in hal.get_joint_definitions()
       if d.joint_id in doigts}
envoyes = []


def commander(cibles):
    statuts = hal.send_joint_commands(
        {j: ActuatorCommand(mode=ControlMode.POSITION, position=v) for j, v in cibles.items()})
    envoyes.append(statuts)


def mesurer():
    return {j: f.position for j, f in hal.get_full_state().items()}


q0 = mesurer()
rep = dex3.essai_reponse(commander, mesurer, lambda s: None, lim)
check(f"Les 14 doigts répondent ({rep}) ; consignes acceptées par le garde-fou ; revenus où ils "
      f"étaient",
      rep is None and len(envoyes) == 2 and all(str(s) == "HALStatus.OK" for st in envoyes
                                                for s in st.values())
      and all(abs(mesurer()[j] - q0[j]) < 1e-9 for j in doigts))
fige = mesurer()["right_hand_middle_1_joint"]
rep = dex3.essai_reponse(commander, lambda: {**mesurer(), "right_hand_middle_1_joint": fige},
                         lambda s: None, lim)
check(f"Un doigt figé : nommé (« {rep} »)",
      rep is not None and "right_hand_middle_1_joint" in rep and rep.startswith("1 doigt"))
rep = dex3.essai_reponse(commander, lambda: {k: v for k, v in mesurer().items()
                                             if k != "left_hand_thumb_2_joint"},
                         lambda s: None, lim)
check(f"Un doigt illisible : dit (« {rep} »)", rep is not None and "illisibles" in rep)
# Dans le pont Isaac Sim, le garde-fou compare chaque consigne à la précédente
# acceptée : un doigt en retard sur sa consigne (mesuré à 0,03 rad d'elle) ferait
# refuser un pas compté depuis la mesure ; compté depuis la consigne, accepté.
envoyes.clear()
retard = lambda: {j: v - math.copysign(0.03, sum(lim[j]) / 2.0 - v)  # noqa: E731
                  for j, v in mesurer().items() if j in lim}
dex3.essai_reponse(commander, lambda: {**mesurer(), **retard()}, lambda s: None, lim)
refus_mesure = sum(1 for st in envoyes for v in st.values() if str(v) != "HALStatus.OK")
envoyes.clear()
dex3.essai_reponse(commander, lambda: {**mesurer(), **retard()}, lambda s: None, lim,
                   depart=lambda: {j: f.position for j, f in hal.get_full_state().items()})
refus_consigne = sum(1 for st in envoyes for v in st.values() if str(v) != "HALStatus.OK")
check(f"Doigts en retard de 0,03 rad sur leur consigne : pas compté depuis la mesure, "
      f"{refus_mesure} consigne(s) refusée(s) ; depuis la consigne (le banc W6), "
      f"{refus_consigne}", refus_mesure > 0 and refus_consigne == 0)

section("4. ManipulationService : la prise selon l'effecteur")


def robot():
    t = [0.0]
    with contextlib.redirect_stdout(io.StringIO()):
        r = SimulatedRobot(objects=[SimulatedObject("carton", (0.41, 0.0, 0.90))],
                           horloge=lambda: t[0], contact_main_m=0.11, poignets_29dof=True)
        r.start(fil=False)
    journal = []
    r.manipulation._journal = journal.append

    def pas(n):
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(n):
                t[0] += r._dt
                r.pas()
    pas(20)
    return r, pas, journal


r, pas, journal = robot()
m = r.manipulation
articulations = [d.joint_id for d in r.raw_hal.get_joint_definitions()]
check(f"Par défaut : les paumes caoutchouc, aucun refus ({len(articulations)} articulations, aucune "
      f"de doigt)", m.effecteur is E.PAUMES_CAOUTCHOUC and m.prise_impossible == ""
      and not set(doigts) & set(articulations))
texte = m.appliquer_mains(None, articulations)
res = m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
x0 = r.x
r.locomotion.set_velocity(vx=0.2)
pas(50)
check(f"Rien de déclaré : « {res.reason[:100]}… » ; dit au journal ; le robot marche toujours "
      f"({100 * (r.x - x0):.0f} cm en 1 s)",
      not res.ok and res.reason.startswith("prise refusée — mains : le profil du robot ne déclare")
      and "le reste du robot fonctionne" in res.reason and m.etat is Etat.LIBRE
      and any(x.startswith("mains du robot : mains : le profil") for x in journal)
      and r.x - x0 > 0.05, f"{res.reason} {r.x - x0}")
r.locomotion.set_velocity(vx=0.0)
pas(25)
m.appliquer_mains("paumes_caoutchouc", articulations + doigts)
res2 = m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
check(f"Paumes déclarées sur un robot à doigts Dex3-1 : refusée (« {res2.reason[:90]}… »)",
      not res2.ok and "14 articulations de doigts Dex3-1" in res2.reason)

r, pas, journal = robot()
m = r.manipulation
m.appliquer_mains("paumes_caoutchouc", articulations)
res = m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
t0 = 0
while m.etat not in (Etat.TENU, Etat.ECHEC) and t0 < 1500:
    pas(1)
    t0 += 1
check(f"Paumes déclarées et vérifiées : la prise de toujours ({m.etat.name})",
      res.ok and m.effecteur is E.PAUMES_CAOUTCHOUC and m.etat is Etat.TENU, m.raison)

r, pas, journal = robot()
m = r.manipulation
m.appliquer_mains("dex3", articulations + doigts, lambda: None)
res = m.prendre(Objet((0.41, 0.0, 0.90), 0.24, 0.20, 0.20))
check(f"Dex3-1 déclarées et vérifiées : effecteur Dex3-1 ; leur prise pas encore écrite, refusée "
      f"(« {res.reason[:100]}… »)",
      m.effecteur is E.DEX3 and not res.ok and "étape 3" in res.reason and m.etat is Etat.LIBRE)

section("5. Le SDK : pick() refusé CAPABILITY_MISSING, avant toute planification")
code = RobotContext._code_refus_manipulation
# Les refus de prise existants qui parlent des mains restent OUT_OF_REACH : une
# règle sur le texte (« prise refusée — mains ») les avait faits CAPABILITY_MISSING
# (test_sdk_revue, R11) ; seul pick(), avant de planifier, dit CAPABILITY_MISSING.
check("Refus de prise existants inchangés : « mains mesurées… », « mains mal placées… », "
      "« objet hors de portée » OUT_OF_REACH ; « trop lourd » TOO_HEAVY",
      code("prise refusée — mains mesurées à 2.0 cm du modèle") is RefusalCode.OUT_OF_REACH
      and code("prise refusée — mains mal placées après 3 corrections") is RefusalCode.OUT_OF_REACH
      and code("prise refusée — objet hors de portée") is RefusalCode.OUT_OF_REACH
      and code("trop lourd : 1,3 kg pesés") is RefusalCode.TOO_HEAVY)
with contextlib.redirect_stdout(io.StringIO()), SimulatedRobot(
        objects=[SimulatedObject("carton", (0.30, 0.0, 0.90))]) as r_sdk:
    r_sdk.manipulation.appliquer_mains(
        "aucune", [d.joint_id for d in r_sdk.raw_hal.get_joint_definitions()])
    ctx = RobotContext.for_testing(r_sdk.hal, r_sdk.watchdog, AppManifest(
        app_id="com.test.effecteur", name="Effecteur", version="1.0.0", author="T",
        author_email="t@t.com", description="d", category=AppCategory.UTILITIES,
        permissions=[Permission.ACTUATORS_READ, Permission.ACTUATORS_WRITE_ARMS,
                     Permission.MANIPULATION, Permission.SENSORS_CAMERA]))
    ctx._set_clock(r_sdk.clock)
    ctx._attach_services(locomotion=r_sdk.locomotion, manipulation=r_sdk.manipulation,
                         perception=r_sdk.perception)
    res_sdk = ctx.pick(ObjectSpec((0.30, 0.0, 0.90), (0.24, 0.20, 0.20)), timeout_s=5.0)
check("pick() sur un robot déclaré sans mains : REFUSED/CAPABILITY_MISSING, sa raison, "
      "aucune exemption du gardien",
      res_sdk.status == "REFUSED" and res_sdk.code == "CAPABILITY_MISSING"
      and "aucune prise" in str(res_sdk) and r_sdk.guard.journal_exemptions == [], str(res_sdk))
SDK = (RACINE / "axis_os" / "store" / "sdk" / "app_base.py").read_text(encoding="utf-8")
debut = SDK.find("    def pick(self, target")
check("pick() lit prise_impossible avant de planifier (_planifier_pick)",
      0 < debut < SDK.find('getattr(manip, "prise_impossible", "")', debut)
      < SDK.find("prevu = self._planifier_pick(spec)", debut))

section("6. Les bancs déclarent et vérifient leurs mains")
T1 = (RACINE / "sim" / "validation" / "test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")
W5 = (RACINE / "sim" / "validation" / "test_isaac_w5_gr00t_posture.py").read_text(encoding="utf-8")
W6 = (RACINE / "sim" / "validation" / "test_isaac_w6_dex3_posture.py").read_text(encoding="utf-8")
check("T1 et W5 : paumes caoutchouc déclarées et vérifiées au démarrage ; W6 : Dex3-1, avec la "
      "réponse des doigts, dans le verdict",
      'mains_du_banc(manip, chemin_profil, robot_id, "paumes_caoutchouc", names' in T1
      and '"paumes_caoutchouc", names' in W5 and "mains_du_banc(" in W5
      and 'effecteur.verifier("dex3", names, lambda: dex3.essai_reponse(' in W6
      and "depart=lambda: dict(consigne_doigts)" in W6
      and "mains=refus_mains" in W6)


class Manip:
    def __init__(self):
        self.appels = []

    def appliquer_mains(self, declare, articulations, essai_doigts=None):
        self.appels.append(declare)
        return f"vérifiées : {declare}"


with tempfile.TemporaryDirectory() as d:
    chemin = os.path.join(d, "banc.json")
    lignes, manip = [], Manip()
    banc_prise.mains_du_banc(manip, chemin, "banc", "paumes_caoutchouc", [], journal=lignes.append)
    banc_prise.mains_du_banc(manip, chemin, "banc", "paumes_caoutchouc", [], journal=lignes.append)
    banc_prise.mains_du_banc(manip, chemin, "banc", "dex3", [], journal=lignes.append)
    final = mains_declarees(lire_profil(chemin, "banc"))
check(f"mains_du_banc : déclare les mains posées par le banc, une fois, puis leur changement "
      f"(« {lignes[-1] if lignes else ''} ») ; l'OS les vérifie chaque fois",
      len(lignes) == 2 and "à la place de « paumes_caoutchouc »" in lignes[1] and final == "dex3"
      and manip.appels == ["paumes_caoutchouc", "paumes_caoutchouc", "dex3"], str(lignes))

print(f"\n{'=' * 66}\n  {'TOUT EST VERT' if FAIL == 0 else f'{FAIL} ÉCHEC(S)'}\n{'=' * 66}")


def test_effecteur():
    assert FAIL == 0


if __name__ == "__main__":
    sys.exit(1 if FAIL else 0)

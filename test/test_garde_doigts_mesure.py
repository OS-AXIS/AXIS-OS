"""
Couples des doigts Dex3-1 au-delà de l'URDF (essai W7 du 9 décembre 2026,
docs/validation_dex3.md §8), sans GPU :

  1. la cause : les « hors limites » venaient du bruit d'estimation des couples
     (BruitCouples, réglé pour les moteurs du corps : biais ±0,5 N·m, écart type
     0,3), ajouté à des doigts de 1,4 N·m : sur un couple vrai NUL, autant de
     lectures que W7 en fait en dépassent 1,4 ; W6, sans ce bruit, n'a relevé
     que 0,025 N·m au plus ;
  2. le second garde-fou d'un doigt (G1SimulatedActuator.brancher_mesure) :
     chaque consigne face à la position MESURÉE, à couple max / kp ; un doigt
     bloqué ne peut plus être commandé au-delà de 1,4 N·m de PD, ce que le
     garde-fou d'avant (consigne face à la précédente) laissait passer ; celui-ci
     reste, inchangé ; une mesure illisible refuse ; un kp nul est refusé ;
  3. le pont Isaac Sim : l'effort maximal des entraînements des doigts ramené à
     celui de l'URDF avant le départ de la physique, jamais relevé ; le second
     garde-fou branché sur chaque doigt, la mesure lue à chaque envoi ; les
     couples vrais lisibles sans le bruit ; W6 et W7 jugent les limites sur eux.
"""
import contextlib
import io
import math
import sys
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))

from axis_os.hal.core.types import ActuatorCommand, ControlMode, HALStatus  # noqa: E402
from axis_os.hal.drivers.isaac_sim.bruit_couples import BruitCouples  # noqa: E402
from axis_os.hal.drivers.unitree_g1 import dex3  # noqa: E402
from axis_os.hal.drivers.unitree_g1.robot import (  # noqa: E402
    G1SimulatedActuator, build_g1_joint_definitions,
)

FAIL = 0


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


defs = {d.joint_id: d for d in build_g1_joint_definitions("29dof_dex3")}

section("1. La cause : le bruit d'estimation sur des doigts de 1,4 N·m")
# W7 : 43 articulations, la graine des bancs ; ~12 000 lectures par articulation
# (une par pas, une de plus pendant serrage, levage et essais de couple).
bruit = BruitCouples(43, graine=3)
pires = np.max(np.abs(np.array([bruit(np.zeros(43)) for _ in range(12000)])), axis=0)
au_dela = int(np.sum(pires > 1.4))
check(f"Couple vrai nul, 12 000 lectures estimées : {au_dela} articulations sur 43 lues au-delà de "
      f"1,4 N·m, jusqu'à {pires.max():.2f} N·m (W7 : 8 doigts sur 14, jusqu'à 1,71)",
      au_dela >= 5 and 1.4 < pires.max() < 2.2)

section("2. Le second garde-fou d'un doigt, face à la position mesurée")


def doigt(nom="left_hand_index_0_joint", mesure=None, kp=dex3.KP):
    a = G1SimulatedActuator(defs[nom])
    a.initialize()
    if mesure is not None:
        a.brancher_mesure(mesure, kp)
    return a


def rampe(a, but, pas=0.03):
    """Consignes de `pas` en `pas` jusqu'à `but` : (dernière acceptée, première refusée)."""
    q, derniere = 0.0, 0.0
    while abs(but - q) > 1e-12:
        q += max(-pas, min(pas, but - q))
        with contextlib.redirect_stdout(io.StringIO()):
            s = a.send_command(ActuatorCommand(mode=ControlMode.POSITION, position=q))
        if s != HALStatus.OK:
            return derniere, q
        derniere = q
    return derniere, None


bloque = doigt(mesure=lambda: (0.0, 0.0))                 # le doigt touche, mesuré à 0
libre = doigt()
ok_b, refus_b = rampe(bloque, -1.5)
ok_l, refus_l = rampe(libre, -1.5)
check(f"Doigt bloqué à 0, consigne en rampe de 0,03 rad vers -1,5 : acceptée jusqu'à {ok_b:+.2f} rad "
      f"(PD {dex3.KP:g} × {abs(ok_b):.2f} = {dex3.KP * abs(ok_b):.2f} N·m ≤ 1,4), refusée à "
      f"{refus_b:+.2f} ; sans lui, toute la rampe passait ({ok_l:+.2f}, PD "
      f"{dex3.KP * abs(ok_l):.2f} N·m)",
      dex3.KP * abs(ok_b) <= 1.4 + 1e-9 and refus_b is not None and dex3.KP * abs(refus_b) > 1.4
      and refus_l is None and abs(ok_l + 1.5) < 1e-9)
suivi = {"q": 0.0}
bien = doigt(mesure=lambda: (suivi["q"], 0.0))
with contextlib.redirect_stdout(io.StringIO()):
    saut = bien.send_command(ActuatorCommand(mode=ControlMode.POSITION, position=-0.10))
check("Le garde-fou d'avant reste : un saut de 0,10 rad depuis la consigne précédente est refusé, même "
      "le doigt suivi à la perfection", saut == HALStatus.ERROR_LIMIT)
illisible = doigt(mesure=lambda: (float("nan"), 0.0))
with contextlib.redirect_stdout(io.StringIO()):
    s_nan = illisible.send_command(ActuatorCommand(mode=ControlMode.POSITION, position=-0.02))
panne = doigt(mesure=lambda: 1 / 0)
with contextlib.redirect_stdout(io.StringIO()):
    s_panne = panne.send_command(ActuatorCommand(mode=ControlMode.POSITION, position=-0.02))
try:
    doigt(mesure=lambda: (0.0, 0.0), kp=0.0)
    kp_refuse = False
except ValueError:
    kp_refuse = True
check("Mesure illisible (NaN, ou exception) : commande refusée ; kp nul : refusé",
      s_nan == HALStatus.ERROR_LIMIT and s_panne == HALStatus.ERROR_LIMIT and kp_refuse)
pouce = doigt("left_hand_thumb_0_joint", mesure=lambda: (0.0, 0.0))
ok_p, refus_p = rampe(pouce, 1.0)
check(f"Rotation du pouce (2,45 N·m) : écart permis {2.45 / dex3.KP:.2f} rad, toute la course de 1 rad "
      f"passe ({ok_p:+.2f})", refus_p is None and abs(ok_p - 1.0) < 1e-9)

section("3. Le pont Isaac Sim, W6 et W7")
BR = (RACINE / "axis_os" / "hal" / "drivers" / "isaac_sim" / "bridge.py").read_text(encoding="utf-8")
setup = BR[BR.find("    def setup("):BR.find("    def _borner_doigts(")]
borner = BR[BR.find("    def _borner_doigts("):BR.find("    def couples_vrais(")]
build = BR[BR.find("    def build_hal("):BR.find("class _SimRequest")]
check("Effort max des entraînements des doigts : le plus petit de l'importé et de l'URDF (torque_max), "
      "posé sur l'entraînement angulaire de chaque doigt, avant la création du monde physique",
      'UsdPhysics.DriveAPI.Apply(prim, "angular")' in borner and "CreateMaxForceAttr().Set(" in borner
      and "min(float(v), limites[nom])" in borner and "torque_max" in borner
      and 0 < setup.find("self._borner_doigts(stage)") < setup.find("self._world = World(")
      and 'if self._variante == "29dof_dex3":' in setup)
check("Second garde-fou branché sur les 14 doigts, au kp des doigts, après l'initialisation du HAL ; la "
      "mesure lue à chaque envoi, avant le garde-fou ; les couples vrais sans le bruit d'estimation",
      ".brancher_mesure(" in build and "dex3.KP" in build and "original_init()" in build
      and build.find("lire_mesures()") < build.find("statuses = original_send(commands)")
      and "def couples_vrais(self):" in BR and "return self._lire_couples()" in BR)
W6 = (RACINE / "sim" / "validation" / "test_isaac_w6_dex3_posture.py").read_text(encoding="utf-8")
W7 = (RACINE / "sim" / "validation" / "test_isaac_w7_dex3_prise.py").read_text(encoding="utf-8")
check("W6 juge les limites sur les couples de la physique (aucun bruit ajouté) ; W7 aussi désormais "
      "(couples vrais), le bruit gardé pour ce que lit l'OS",
      "BruitCouples" not in W6 and "bruit_couples" not in W6 and "hors.relever(" in W6
      and "tau_v)" in W7 and "BruitCouples(" in W7)
print(f"\n{'=' * 66}")
print(f"  Résultats : {'Tous les tests passés' if FAIL == 0 else str(FAIL) + ' échec(s)'}")
print("=" * 66)
sys.exit(0 if FAIL == 0 else 1)

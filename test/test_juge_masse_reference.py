"""
Juge du banc T1 : la masse de référence de la calibration de charge jugée.

Constat GPU (essai T1 du 3 décembre 2026, 8 h 30 ; docs/validation_port_carton.md
§19.3) : pendant la calibration de charge, la masse de référence soulevée et
pesée à 1 % près, le juge annonçait « FAUX CONTACT » des deux mains, et le
bilan comptait 2 faux contacts : ses capteurs ne surveillaient que les cartons
du test (le rapport de contact PhysX filtré sur leurs prims).

Désormais : la masse de référence est surveillée comme un carton (son prim
passé aux capteurs), et la prise est nommée au journal (« masse de référence »).
  1. le banc passe le prim de la masse aux capteurs du juge, et nomme la
     prise de la calibration ;
  2. le juge, ses contacts lus : vrais contacts, nommés, aucun faux contact ;
     sans capteur (le cas de l'essai), ils restaient faux.
Sans la correction, 1 échoue.
"""
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))
sys.path.insert(0, str(RACINE / "sim/validation"))

from banc_prise import JugeContacts  # noqa: E402

FAIL = 0
BANC = (RACINE / "sim/validation/test_isaac_t1_tri_usine.py").read_text(encoding="utf-8")


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


section("1. Le banc surveille la masse de référence et nomme sa prise")
check("Capteurs du juge : les prims des cartons ET celui de la masse de référence",
      '[c_["obj"].prim_path for c_ in cartons] + [reference.prim_path]' in BANC)
check("La prise de la calibration (lancée, pas finie) nommée « masse de référence »",
      'juge.debut("masse de référence" if etat_charge["lance"] is not None' in BANC
      and 'and etat_charge["fin"] is None else "")' in BANC)


def prise(forces):
    """Une prise jugée : contacts estimés à 35,24 et 35,28 s (comme à l'essai),
    forces réelles `forces` lues pendant la fermeture."""
    juge = JugeContacts(lambda cote: forces[cote])
    juge.debut("masse de référence")
    estimes = {"left": {"t": 35.24, "signal": "géométrie"}, "right": {"t": 35.28, "signal": "force"}}
    for k in range(10):
        juge.pas(35.20 + 0.02 * k, fermeture=True, estimes=estimes)
    return juge, juge.fin(estimes)


section("2. Le juge, ses contacts lus : vrais contacts, nommés")
juge, lignes = prise({"left": 2.4, "right": 2.3})
check(f"« {lignes[0][:90]}… »", lignes[0].startswith(
    "juge (vérité simulation), masse de référence, main G : contact estimé par l'OS")
    and all("vrai contact" in x for x in lignes[:2]), str(lignes))
check("Bilan : 2 vrais contacts, aucun faux",
      juge.compteurs == {"contacts_vrais": 2, "contacts_manques": 0, "faux_contacts": 0},
      str(juge.compteurs))
juge, lignes = prise({"left": 0.0, "right": 0.0})
check("Sans capteur sur la masse (le cas de l'essai : force 0) : FAUX CONTACT — d'où le prim "
      "passé aux capteurs", all("FAUX CONTACT" in x for x in lignes[:2]), str(lignes))

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

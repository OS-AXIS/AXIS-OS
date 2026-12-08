"""
La suite de tests en lots parallèles, dans la CI (.github/workflows/tests.yml) :
tous les scripts de test tournent, chacun dans un seul lot.

  1. pytest, lancé comme la CI (AXIS_OS_LOT=k/4, k de 1 à 4), collecte dans
     chaque lot une part de la suite ; les quatre parts ensemble sont la
     suite entière, sans un script en double ni oublié ;
  2. les lots sont de durées voisines (test/durees_tests.txt), et chaque nom
     de cette table est un script qui existe ;
  3. le workflow : quatre lots, autant que le N de AXIS_OS_LOT, sur push et
     pull_request, un lot qui échoue n'arrête pas les autres, 90 minutes au
     plus par lot ; un AXIS_OS_LOT mal formé est refusé, jamais une suite
     vide.
"""
import os
import re
import subprocess
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE / "test"))

from conftest import DUREES, repartir  # noqa: E402

FAIL = 0
WORKFLOW = (RACINE / ".github" / "workflows" / "tests.yml").read_text(encoding="utf-8")


def check(label, cond, detail=""):
    global FAIL
    print(f"  [{'✓' if cond else '✗'}] {label}" + (f"  ({detail})" if detail and not cond else ""))
    if not cond:
        FAIL += 1


def section(t):
    print(f"\n{'=' * 66}\n  {t}\n{'=' * 66}")


def collectes(lot=None):
    """Les tests que pytest collecte (lancé comme la CI), et son code de sortie."""
    env = {k: v for k, v in os.environ.items() if k != "AXIS_OS_LOT"}
    if lot is not None:
        env["AXIS_OS_LOT"] = lot
    r = subprocess.run([sys.executable, "-m", "pytest", "test/", "--collect-only", "-q",
                        "-p", "no:cacheprovider"], cwd=RACINE, env=env, capture_output=True,
                       text=True, timeout=300)
    return [ligne for ligne in r.stdout.splitlines() if "::" in ligne], r.returncode


section("1. Chaque script dans un seul lot, tous lancés")
N = int(re.search(r'AXIS_OS_LOT: "\$\{\{ matrix\.lot \}\}/(\d+)"', WORKFLOW).group(1))
tous, code = collectes()
lots = [collectes(f"{k}/{N}") for k in range(1, N + 1)]
reunis = [t for part, _ in lots for t in part]
check(f"La suite entière : {len(tous)} scripts ; les {N} lots : "
      + " + ".join(str(len(part)) for part, _ in lots) + f" = {len(reunis)}",
      code == 0 and len(tous) > 150 and all(c == 0 for _, c in lots)
      and sorted(reunis) == sorted(tous) and len(set(reunis)) == len(reunis))
scripts = sorted(p.name for p in (RACINE / "test").glob("test_*.py"))
check(f"Ce sont tous les test/test_*.py ({len(scripts)})",
      sorted(t.split("::")[0].split("/")[-1] for t in tous) == scripts)

section("2. Des lots de durées voisines")
durees = {}
for ligne in DUREES.read_text(encoding="utf-8").splitlines():
    champs = ligne.split("#")[0].split()
    if len(champs) == 2:
        durees[champs[0]] = float(champs[1])
for n in (3, 4):
    charges = [sum(durees.get(s, 1.0) for s in lot) for lot in repartir(scripts, n)]
    check(f"En {n} lots : " + ", ".join(f"{c / 60:.1f}" for c in charges)
          + f" min (table : {sum(durees.values()) / 60:.0f} min pour toute la suite)",
          max(charges) <= 1.05 * sum(charges) / n)
inconnus = sorted(set(durees) - set(scripts))
check(f"Les {len(durees)} scripts de la table existent", not inconnus, f"{inconnus}")

section("3. Le workflow")
check(f"{N} lots dans la matrice, sur push et pull_request, sans arrêt au premier échec, "
      f"90 minutes au plus par lot",
      re.search(r"lot: \[([\d, ]+)\]", WORKFLOW).group(1).replace(" ", "")
      == ",".join(str(k) for k in range(1, N + 1))
      and re.search(r"^on:\n  push:\n  pull_request:\n", WORKFLOW, re.M)
      and "fail-fast: false" in WORKFLOW and "timeout-minutes: 90" in WORKFLOW)
for mal in ("0/4", "5/4", "un/4"):
    env = {**os.environ, "AXIS_OS_LOT": mal}
    r = subprocess.run([sys.executable, "-m", "pytest", "test/test_equilibre.py", "-q",
                        "-p", "no:cacheprovider"], cwd=RACINE, env=env, capture_output=True,
                       text=True, timeout=300)
    sortie = r.stdout + r.stderr
    check(f"AXIS_OS_LOT={mal} : refusé (code {r.returncode}), aucun test lancé",
          r.returncode != 0 and "attendu k/N" in sortie and "no tests ran" in sortie,
          sortie[-200:])

print(f"\n{'=' * 66}\n  Résultats : "
      f"{'Tous les tests passés' if FAIL == 0 else f'{FAIL} échec(s)'}\n{'=' * 66}")
sys.exit(1 if FAIL else 0)

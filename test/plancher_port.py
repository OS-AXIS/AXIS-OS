"""
Le plancher du port retiré, pour les tests dont il n'est pas l'objet.

Décision du 16 décembre 2026 (docs/validation_port_carton.md §32.4) : sous
ReglagesPrise.vitesse_port_min_m_s (0,05 m/s), pas de port. Le carton de la
scène T1 tenu par les mains caoutchouc y tombe dans le robot simulé : 0,039
m/s calculés à 1 kg, 0,050 à 0,052 à 0,5 kg. Il est donc refusé et reposé.

Les tests de la prise, de la pesée, du retour, du port, de la dépose ou du SDK
qui prennent ce carton n'éprouvent pas ce plancher : ils l'ôtent ici, pour
tout leur processus (chaque script de test/ tourne dans le sien, test/
conftest.py). La vitesse calculée reste le plafond du port : jamais plus
vite qu'elle. Le plancher lui-même : test_port_tenable et test_port_vitesse.
"""
import dataclasses

from axis_os.services.manipulation.prise import ReglagesPrise


def retirer() -> None:
    """Dans ce processus, le défaut de ReglagesPrise.vitesse_port_min_m_s
    passe à 0 : toute ReglagesPrise construite sans lui (celle du robot
    simulé, celles des tests) n'a plus de plancher."""
    noms = [f.name for f in dataclasses.fields(ReglagesPrise) if f.init]
    defauts = list(ReglagesPrise.__init__.__defaults__)
    defauts[noms.index("vitesse_port_min_m_s") - (len(noms) - len(defauts))] = 0.0
    ReglagesPrise.__init__.__defaults__ = tuple(defauts)
    assert ReglagesPrise().vitesse_port_min_m_s == 0.0

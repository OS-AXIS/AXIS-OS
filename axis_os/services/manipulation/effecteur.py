"""
Les mains du robot, vues par l'OS : ce que chacune sait faire (son interface
d'effecteur) et, au démarrage, la vérification que les mains déclarées au
profil du robot sont bien les siennes (docs/validation_dex3.md, §6).

Jamais deviner : des mains non déclarées, inconnues, ou qui ne correspondent
pas au robot (articulations des doigts présentes ou absentes, doigts qui ne
répondent pas) font refuser toute prise, avec la raison ; le reste du robot
fonctionne. Les paumes caoutchouc sont le premier effecteur, et celui de
ManipulationService tant que rien d'autre n'est appliqué : sa prise, entre
les deux paumes, inchangée.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Iterable, Optional, Tuple

from axis_os.hal.drivers.unitree_g1 import dex3


@dataclass(frozen=True)
class Effecteur:
    """Ce qu'une paire de mains sait faire. `force_max_doigt_n` : au bout
    d'un doigt, d'après le constructeur (None : pas de doigts) ;
    `articulations` : les doigts que l'OS commande."""
    type: str
    serrer_entre_paumes: bool      # tenir un objet serré entre les deux mains
    envelopper: bool               # refermer les doigts autour, ou sous une arête
    pincer: bool                   # entre le pouce et les doigts
    toucher: bool                  # capteurs de contact aux doigts
    force_max_doigt_n: Optional[float] = None
    articulations: Tuple[str, ...] = ()


PAUMES_CAOUTCHOUC = Effecteur("paumes_caoutchouc", serrer_entre_paumes=True, envelopper=False,
                              pincer=False, toucher=False)
# Dex3-1 : serrer entre paumes, le pouce au-delà d'une arête de l'objet (il dépasse
# de la paume d'au moins 3,7 cm ; prises A et A', docs/validation_dex3.md §7).
DEX3 = Effecteur("dex3", serrer_entre_paumes=True, envelopper=True, pincer=True, toucher=True,
                 force_max_doigt_n=dex3.FORCE_DOIGT_ESTIMEE_N, articulations=dex3.articulations())
PINCE = Effecteur("pince", serrer_entre_paumes=False, envelopper=False, pincer=True, toucher=False)
AUCUNE = Effecteur("aucune", serrer_entre_paumes=False, envelopper=False, pincer=False,
                   toucher=False)
EFFECTEURS = {e.type: e for e in (PAUMES_CAOUTCHOUC, DEX3, PINCE, AUCUNE)}


def verifier(declare: Optional[str], articulations: Iterable[str],
             essai_doigts: Optional[Callable[[], Optional[str]]] = None
             ) -> Tuple[Optional[Effecteur], str]:
    """Les mains déclarées au profil (`declare`, son type ; None : rien de
    déclaré) contre le robot : ses `articulations` (celles du HAL), et pour
    des doigts, leur réponse (`essai_doigts` : None s'ils répondent, sinon
    pourquoi ; dex3.essai_reponse). Rend (l'effecteur, ce qu'on en dit) s'il
    correspond, sinon (None, la raison de refuser toute prise)."""
    if declare is None:
        return None, ("le profil du robot ne déclare pas ses mains (paumes_caoutchouc, dex3, "
                      "pince ou aucune), à déclarer à la première mise en route : jamais "
                      "devinées")
    eff = EFFECTEURS.get(declare)
    if eff is None:
        return None, (f"mains « {declare} » inconnues (paumes_caoutchouc, dex3, pince ou "
                      f"aucune)")
    presents = set(articulations)
    doigts = [j for j in dex3.articulations() if j in presents]
    if eff is DEX3:
        manque = [j for j in dex3.articulations() if j not in presents]
        if manque:
            return None, (f"profil : mains Dex3-1, mais le robot n'a pas {len(manque)} de leurs "
                          f"14 articulations ({manque[0]}…)")
        pourquoi = ("réponse des doigts pas vérifiée (aucun essai possible)" if essai_doigts is None
                    else essai_doigts())
        if pourquoi:
            return None, f"profil : mains Dex3-1, mais {pourquoi}"
        return eff, "mains Dex3-1 : 14 articulations de doigts présentes, et qui répondent"
    if doigts:
        return None, (f"profil : {declare}, mais le robot a {len(doigts)} articulations de doigts "
                      f"Dex3-1 ({doigts[0]}…)")
    if eff is PINCE:
        return None, "profil : pince, mais aucune pince connue sur ce robot (ni articulation, ni pilote)"
    if eff is AUCUNE:
        return eff, "profil : pas de mains, aucune prise"
    return eff, "paumes caoutchouc : aucune articulation de doigt, comme déclaré"

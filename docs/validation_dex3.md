# Mains Dex3-1 : validation, étape par étape

Suite du §27 de docs/validation_port_carton.md : porter un carton sur 4 m en le
serrant entre des paumes caoutchouc ne tient pas (il bascule en marchant) ; la
main Dex3-1 d'Unitree, à trois doigts, est le premier « effecteur » de
l'architecture prévue. Chaque étape est une PR, testée et documentée avant la
suivante :

1. banc Isaac T1 avec le G1 équipé de Dex3-1 (ce document, §1 à §5) ;
2. profil du robot et interface d'effecteur ;
3. prise Dex3 « serrage, levage, doigts sous l'arête » ;
4. essai GPU de 4 m.

## 1. Licences des fichiers utilisés

Licences permissives uniquement ; vérifiées sur la source, pas supposées.

| Fichier | Source | Licence |
|---|---|---|
| `g1_29dof_with_hand_rev_1_0.urdf` (copié dans `axis_os/hal/drivers/unitree_g1/urdf/`) | dépôt unitree_ros, `robots/g1_description/`, révision de7f712 (30 novembre 2026) | BSD 3-Clause, Unitree Robotics : le `LICENSE` du dépôt, identique octet pour octet à `LICENSE_UNITREE_ROS.txt` déjà inclus |
| 16 maillages des mains (`left_hand_palm_link.STL`, `…_thumb_0_link.STL`…) | même dépôt, `robots/g1_description/meshes/` ; déjà copiés sur la machine GPU par l'installateur (étape 7/9, tout le dossier) | BSD 3-Clause (même `LICENSE` ; aucune licence propre aux maillages) |
| Ordre des moteurs, gains de position (kp 1,5, kd 0,1), 9 capteurs de pression par main | exemple `example/g1/dex3/g1_dex3_example.cpp` du dépôt unitree_sdk2, révision b7fec60 ; lu, rien de copié | BSD 3-Clause, Unitree Robotics |

Aucun fichier USD : le pont importe l'URDF (`import_g1_urdf`), comme pour les
mains caoutchouc. Le modèle de référence de GR00T WBC (le G1 avec mains Dex3,
43 articulations) n'est pas utilisé tel quel : c'est le même robot, décrit ici
par l'URDF d'Unitree. Les poids de GR00T WBC restent sous la NVIDIA Open Model
License (docs/integration_gr00t_wbc.md §5), comme avant.

## 2. Le robot : 43 articulations, sous le JointSafetyGuard

- **URDF** : celui des paumes caoutchouc (`g1_29dof_rev_1_0.urdf`) et celui
  des mains Dex3-1 partagent leurs 38 articulations (dont 29 mobiles) et tous
  leurs corps à l'identique ; seuls changent la fixation de la main au
  poignet et la main : caoutchouc 0,17 kg, Dex3-1 0,70 kg (paume 0,37 kg et
  six phalanges). L'URDF Dex3-1 donne aux mains une géométrie de collision
  (maillages, une boîte au pouce 1) : pas de copie dérivée, à la différence
  des paumes (`deriver_mains_collision.py`).
- **HAL** (`build_g1_joint_definitions("29dof_dex3")`) : les 29 articulations
  du corps, identiques à la variante `29dof` (inchangée), plus 7 par main,
  dans l'ordre des moteurs du SDK (`axis_os/hal/drivers/unitree_g1/dex3.py`) :
  pouce 0 (rotation, axe y), pouce 1 et 2, majeur 0 et 1, index 0 et 1
  (flexions, axe z). Groupe `OTHER` : ni `move_arms()`, ni `move_legs()` ; les
  apps n'y touchent pas.
- **Limites** : celles de l'URDF, que le JointSafetyGuard applique à chaque
  consigne :

| | course (rad) | vitesse (rad/s) | couple (N·m) |
|---|---|---|---|
| pouce 0 | -1,047 à 1,047 | 3,14 | 2,45 |
| pouce 1 (gauche ; droite en miroir) | -0,611 à 1,047 | 12 | 1,4 |
| pouce 2 (gauche) | 0 à 1,745 | 12 | 1,4 |
| majeur 0, index 0 (gauche) | -1,571 à 0 | 12 | 1,4 |
| majeur 1, index 1 (gauche) | -1,745 à 0 | 12 | 1,4 |

  Le SDK borne le pouce 1 plus large (gauche -0,724 à 1,05 ; droite -1,05 à
  0,742) : l'URDF, plus stricte, fait foi.
- **Écart consigne-position** : dans la simulation, le garde-fou le borne à
  couple_max / 40 (kp de référence du corps), soit 0,035 rad pour un doigt
  de 1,4 N·m (0,061 pour le pouce 0). Il le mesure contre le retour de
  l'actionneur, qui dans le pont Isaac Sim est la **dernière consigne
  acceptée** (l'actionneur simulé du HAL, parti de 0), pas la position
  mesurée par la physique : pour un doigt, deux consignes successives à plus
  de 0,035 rad l'une de l'autre sont refusées. Avec le kp du SDK (1,5), un
  doigt ne pousse qu'à 0,05 N·m sur cet écart : assez pour bouger à vide, pas
  pour serrer. À revoir à l'étape 2 avec les données du constructeur
  (couple_max / kp : 0,93 rad), sans jamais relâcher le garde-fou du corps.
- **Conventions de signe** : une par articulation, celles des doigts « non
  vérifiées » comme les six propres au 29 DOF : en simulation, acceptées ; sur
  un robot réel, le HAL refuse de démarrer tant que la suite S2 ne les a pas
  établies.

## 3. Le banc W6 : debout, 4 m de marche, mains ouvertes puis fermées

`bash deploy/machine_gpu/lancer_posture.sh --mains dex3` (sans option, ou
`--mains paumes` : le banc de posture W5, aux paumes caoutchouc, inchangé).
Le banc (`sim/validation/test_isaac_w6_dex3_posture.py`, avec
`banc_dex3.py`) :

1. le G1 avec mains Dex3-1 dans la scène T1 (ses tables, ses étagères, son
   éclairage), debout 3 s, bras en posture de port, mains ouvertes ;
2. marche tout droit, 4 m à 0,30 m/s, dans l'allée devant la table de prise
   (de x = 0,5 à 4,5 m, y = 1,0 m) ;
3. arrêt ; mains fermées à vide, tenues 2 s, puis rouvertes.

GR00T WBC observe et commande le corps seul (ses 29 articulations, par leur
nom) ; les doigts n'entrent pas dans son observation. Les doigts sont
commandés par le HAL, donc par le garde-fou, dans le même envoi que la
marche (un envoi, un pas de physique). Ils partent de 0, comme l'actionneur
simulé du HAL, et chaque consigne avance d'au plus 0,03 rad sur la
précédente (`banc_dex3.rampe`) : la pose ouverte envoyée d'un coup depuis 0
aurait fait refuser dix doigts sur quatorze. Gains des doigts : ceux du SDK
(kp 1,5, kd 0,1).

**Tout ce qui sort des limites de l'URDF** (position, vitesse, couple ; les 43
articulations, à chaque pas de commande) est écrit au journal à sa première
sortie, et la pire au bilan ; une position à moins de 2 mrad au-delà d'une
butée est le bruit numérique du solveur (les doigts partent à leur butée,
0), pas une sortie. Le banc passe sans chute, 4 m parcourus, mains
ouvertes puis fermées (chaque doigt à 0,1 rad de sa consigne), aucune
consigne refusée par le garde-fou, rien hors des limites.

Résultats dans `~/videos` : `dex3_posture_AAAAMMJJ_HHMM.log` (journal, verdict
« BANC DEX3 : PASSÉ » ou « ÉCHOUÉ » et ses raisons),
`dex3_posture_AAAAMMJJ_HHMM.csv` (une ligne par pas de commande) et
`dex3_posture.mp4`.

`lancer_t1.sh --mains dex3` est refusé jusqu'à l'étape 3 : la prise de l'app
de tri est celle des paumes.

## 4. Vérifié sans GPU

`test/test_banc_dex3.py` : la source et la licence de l'URDF, ses 43
articulations et ses maillages ; la variante du HAL (corps identique, doigts
aux limites de l'URDF, groupe OTHER, conventions non vérifiées) ; le
garde-fou sur un doigt (hors de la course, trop loin de la position, trop
vite, trop de couple : refusé) ; les poses ouverte et fermée (dans la course,
à 5 % des butées, en miroir) ; le relevé des sorties de limites et le
verdict ; les consignes des doigts du banc rejouées sur le HAL du pont, son
garde-fou (de 0 à ouverte, fermée, rouverte : 109 envois de 14 consignes,
aucune refusée ; d'un coup, dix refusées) ; le banc et ses lanceurs (doigts
par le HAL, jamais directement dans Isaac Sim ; paumes par défaut).

## 5. À vérifier sur GPU, et pour les étapes suivantes

- Le banc W6 n'a pas encore tourné : c'est à la machine GPU de dire si GR00T
  WBC tient le robot debout et en marche avec les mains Dex3-1 (0,53 kg de
  plus à chaque poignet, plus près de son modèle de référence que les
  paumes), et si les doigts se ferment à vide sans sortir de leurs limites.
- Étape 2 : l'écart consigne-position des doigts (§2) ; le modèle des bras de
  l'OS suppose encore les paumes (0,17 kg) : 5,2 N de plus par main avec la
  Dex3-1, à prendre en compte avant toute pesée.
- Étape 3 : le frottement des doigts (aucun matériau lié aux mains Dex3-1 à
  cette étape) ; les capteurs de pression (9 par main au SDK), jamais plus
  parfaits que les vrais.

## 6. Étape 2 : le profil déclare les mains, l'OS les vérifie, la prise dépend de l'effecteur

- **Le profil du robot** (`axis_os/services/profil_robot.py`) déclare ses mains :
  son entrée `mains` (`{"type": …, "date": …}`), écrite par `enregistrer` ;
  `paumes_caoutchouc`, `dex3`, `pince` ou `aucune`. `mains_declarees` la relit ;
  rien de déclaré, ou illisible : `None`, jamais deviné.
- **Au démarrage**, l'OS vérifie la déclaration contre le robot
  (`ManipulationService.appliquer_mains`, `effecteur.verifier`) :

| déclarées | le robot | décision |
|---|---|---|
| rien | — | prise refusée : « le profil du robot ne déclare pas ses mains » |
| paumes_caoutchouc | aucune articulation de doigt | paumes, la prise de toujours |
| paumes_caoutchouc | les 14 doigts Dex3-1 | refusée : « le robot a 14 articulations de doigts Dex3-1 » |
| dex3 | les 14 doigts, qui répondent | Dex3-1 |
| dex3 | doigts absents, en partie ou tous | refusée : combien manquent, et lesquels |
| dex3 | un doigt qui ne répond pas | refusée : le doigt nommé |
| pince | — | refusée : aucune pince connue sur le G1 |
| aucune | aucune articulation de doigt | aucune prise |

  Réponse des doigts (`dex3.essai_reponse`) : chacun commandé de 0,02 rad vers
  le milieu de sa course, par le HAL donc par le garde-fou (0,035 rad
  permis), doit avoir bougé d'au moins 0,005 rad en 0,5 s ; puis il revient.
  Le pas part de sa consigne en cours, pas de sa mesure : dans le pont Isaac
  Sim, le garde-fou compare chaque consigne à la précédente acceptée, et des
  doigts en retard de 0,03 rad auraient fait refuser 20 consignes.
  Refus : toute prise refusée avec la raison (`refus_mains`) ; le reste du
  robot fonctionne (il marche, se tourne, voit).
- **L'interface d'effecteur** (`axis_os/services/manipulation/effecteur.py`) :
  ce que chaque main sait faire.

| | serrer entre paumes | envelopper | pincer | toucher | force max par doigt |
|---|---|---|---|---|---|
| paumes caoutchouc | oui | non | non | non | — |
| Dex3-1 | oui | oui | oui | oui (9 capteurs de pression par main, pas encore lus) | 15,3 N, estimée |
| pince | non | non | oui | non | — |
| aucune | non | non | non | non | — |

  Force des doigts Dex3-1 estimée : 1,4 N·m (URDF) sur deux phalanges de
  4,58 cm (l'URDF ne donne que la première ; la seconde est supposée aussi
  longue). À mesurer dans Isaac Sim à l'étape 3.
- **La prise selon l'effecteur** : `ManipulationService.prendre()` (et donc
  `pick()` du SDK, et l'app de tri) garde la prise entre les paumes pour les
  paumes caoutchouc, sans aucun changement ; mains Dex3-1 : refusée tant que
  leur prise (étape 3) n'est pas écrite ; aucune : refusée.
  `ManipulationService.prise_impossible` dit pourquoi ; `pick()` le lit avant
  toute planification et rend `CAPABILITY_MISSING`, jamais un `OUT_OF_REACH`
  qui ferait se rapprocher l'app pour rien. Les apps ne changent pas.
- **JointSafetyGuard** : les limites des doigts sont celles de l'URDF du
  constructeur depuis l'étape 1 (§2 : course, vitesse, couple, et l'écart
  consigne-position) ; vérifiées par `test/test_banc_dex3.py` (§3). L'écart
  consigne-position (0,035 rad) n'est pas relâché ici : il borne la force à
  0,05 N·m avec le kp du SDK. Pour serrer à l'étape 3, la piste est un couple
  ajouté à la consigne (borné par le garde-fou à 1,4 N·m), pas un écart
  plus grand.
- **Les bancs** déclarent les mains qu'ils posent (`banc_prise.mains_du_banc` :
  le même robot du banc, une graine, change de mains d'un banc à l'autre ; le
  journal le dit) : T1 et W5, les paumes caoutchouc ; W6, les Dex3-1, vérifiées
  avec la réponse des doigts, dans son verdict.

Vérifié par `test/test_effecteur.py` : le profil, chaque ligne du premier
tableau, l'essai de réponse sur le HAL (un doigt figé est nommé), la prise
refusée et le robot qui marche toujours, les paumes qui prennent comme avant,
le code du SDK, les bancs. Aucun test existant modifié ; tous verts.

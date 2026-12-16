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

## 7. Étape 3a : la prise Dex3-1 mesurée avant l'essai de 4 m (banc statique W7)

Condition posée à l'essai de 4 m : sur un banc statique Isaac Sim, la prise
Dex3-1 doit retenir, au-delà du couple de son poids, au moins deux poussées de
pas (2 × 0,13 N·m, docs/validation_port_carton.md §27.2), dans les deux sens,
au serrage que l'OS commande au port ; si deux prises passent, la plus grande
marge ; aucune : rapport chiffré avant la prise B.

### 7.1 Ce que la main Dex3-1 permet (URDF et maillages unitree_ros, BSD-3)

- **Le pouce dépasse toujours de la paume** : d'au moins 3,7 cm au-delà de sa
  face, dans toutes les poses qui ne le font pas entrer dans la paume (9,7 cm
  dans la pose ouverte de l'étape 1). Une paume ne touche une face à plat que
  si le pouce passe au-delà d'une arête de l'objet. « Serrer entre paumes »
  (§6) se fait donc pouce derrière une arête.
- **Index et majeur se plient dans le plan de la paume** : paume contre un
  flanc, leur bout reste à sa hauteur ; il ne passe jamais sous le fond.
  ~~et appuie sur le flanc~~ : FAUX, corrigé au §8.5 — à la pose ouverte, leur
  bout reste 4 à 5 mm en retrait de la face de la paume, qui touche seule.
- **« Doigts sous l'arête » ne se fait pas tel quel** : le carton serré ne
  bouge plus dans les mains, le lever ne change rien, et pendant le serrage
  il est posé sur la table : rien des mains n'est plus bas que son fond. Il y
  faut une reprise (prise B, plus tard) ou un carton qui dépasse du bord.
  Main tournée doigts vers le bas : hors d'atteinte (poignet à 1,56 rad pour
  une butée à 1,61, et dans 2 positions sur 9 seulement).

### 7.2 Les deux prises mesurées (`dex3.PRISES`)

| | A | A' |
|---|---|---|
| la paume | à plat sur le flanc | à plat sur le haut du flanc |
| le pouce | derrière l'arête côté robot, tourné vers l'intérieur (0 ; −0,30 ; 0,09 rad) | au-dessus de l'arête du haut, replié (−0,94 ; 0,90 ; 0,80 rad) |
| jeu du pouce | tout le pouce à 3,56 cm le long de la paume ; face avant du carton à 4,6 cm : 1 cm | point le plus bas à 1,49 cm sous l'axe de la paume ; axe 2,5 cm au-dessus du carton : 1 cm |
| contact | 4,1 cm de paume, centre à 6,63 cm | bande de 1,9 cm de haut, centre (4,33 ; −3,45) cm |
| ligne des mains, carton de T1 | 7,7 cm derrière le centre de gravité | centrée sur lui |
| couple du poids (0,5 kg) | 0,38 N·m, en permanence | ~0,05 N·m (e ≈ 1 cm, comme les paumes caoutchouc) |
| atteignable (étude) | 18 positions sur 18, marges ≥ 0,14 rad | 9 sur 9, marges ≥ 0,40 rad |
| commandée par | le banc : l'OS la refuse sur ce carton (tolerances_cg, 4,6 cm au plus) | le banc, puis l'OS (étape 3b) si elle est choisie |

Estimation sans simulation (pression uniforme, 12 N par main, μ 0,8) : A
retient ~0,13 N·m au-delà du poids (1,0 poussée), A' ~0,39 (3,0) ; à μ 1,2,
0,39 et 0,61. Ordres de grandeur seulement : c'est ce que le banc mesure.

### 7.3 Le banc W7 (`sim/validation/test_isaac_w7_dex3_prise.py`)

Le G1 avec mains Dex3-1, debout et immobile (GR00T WBC), serre le carton de
l'essai de 4 m (T1, 0,5 kg), posé sur un plateau devant lui
(`banc_prise.poser_devant`, centre à 0,40 m), et :

1. **contrôle l'outil de couple** : le carton posé, un couple croissant
   autour de sa largeur doit le faire basculer sur son arête à m g p / 2
   (0,49 N·m) à 20 % près ; sinon aucune mesure n'est dite (un couple qui
   ne s'appliquerait pas ferait passer la prise à tort) ;
2. pour **A puis A'**, et pour **trois serrages** (`niveaux_serrage`) :
   - le **plancher** que l'OS vise d'après le poids : 7,13 N lus par main
     (facteur 2, μ 0,8, plus 1 N) ;
   - le **port** : ce que l'OS commande au port d'un carton tenu en pendule,
     10,7 N lus au plus (`serrage_bascule_max_n`), moins si une articulation
     des bras arrive à 1,5 N·m de son plafond (sa règle) ;
   - **12 N vrais**, pour comparer ;

   les mains à 8 puis 3 cm des flancs, la référence des couples prise mains
   libres, le serrage atteint et tenu 1 s, le carton levé de 5 cm, puis
   l'**essai de couple** : de 0, croissant de 0,1 N·m/s autour de la ligne des
   mains jusqu'à ce que le carton ait tourné de 1° par rapport aux mains (ou
   jusqu'à 1,5 N·m), ramené à 0, puis dans l'autre sens ; les consignes des
   bras figées pendant l'essai, comme l'OS tient son serrage au port base
   arrêtée. Le plus petit des deux sens est le couple **retenu au-delà du
   poids** (le poids agit tout au long ; l'un des sens l'ajoute). Mains en
   place et serrage atteint, un carton qui ne suit pas le levage, ou qui tourne
   de plus de 1° dans les mains sous son seul poids, avant tout couple : 0
   retenu (un résultat, pas une panne du banc ; c'est le risque de A).

« Lu » : comme l'OS lit un serrage, la hausse des couples des bras depuis la
fermeture, au point de contact de la prise (`prise.force_au_contact`, la
fonction de `ManipulationService._force_main`), couples estimés comme ceux du
G1 (`BruitCouples`, graine des bancs). « Vrai » : le rapport de contact PhysX,
par main et par partie (paume, pouce, doigts) — la force des doigts mesurée.
Les mains sont placées par la cinématique de l'OS sur l'URDF Dex3-1 (doigts
compris), corrigée par les angles mesurés ; leur orientation, pour la rotation
relative du carton, en vient aussi. Tout passe par le HAL, donc par le
JointSafetyGuard (bras par GR00T WBC, doigts dans le même envoi).

**Frottement des mains** : aucune donnée du constructeur ; 0,8 par défaut,
celui que l'OS suppose (`frottement_serrage`), combiné au plus petit avec
celui du carton (1,0) : μ = 0,8. `--frottement-mains 1.2` (celui des paumes
caoutchouc des bancs) pour comparer.

Lancer : `bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --mains dex3 --prise`
(~10 min simulées). Journal `dex3_prise_AAAAMMJJ_HHMM.log` : chaque mesure, le
tableau, « PRISE POUR L'ESSAI DE 4 M : A' » (ou A, ou « AUCUNE (rapport avant
B) »), « BANC STATIQUE DEX3 : MESURÉ » ou « NON MESURÉ » et pourquoi ; relevé
`dex3_prise_….csv` (`banc_dex3_prise.COLONNES`) ; vidéo `dex3_prise.mp4`.

### 7.4 Dans l'OS, sans rien changer aux paumes caoutchouc

- `cinematique.ModeleBras(URDF_G1_29DOF_DEX3, main="hand_palm_link")` : les bras
  jusqu'à la paume Dex3-1, ses doigts comptés dans sa masse (0,697 kg, dont
  0,324 de doigts ; sans eux, 3,2 N de poids manqueraient à chaque bras), à
  leur pose ; `au_contact(bout_m, bout_z_m)` : le point de contact décalé aussi
  le long de la largeur de la paume (A').
- `prise.force_au_contact` : la lecture d'un serrage par l'OS, sortie de
  `ManipulationService._force_main` qui l'appelle, pour qu'un banc qui serre
  lui-même lise comme l'OS.
- Les bras des paumes caoutchouc, au bit près : points, orientations,
  jacobiennes, couples de pesanteur, chaîne des pieds, sur 200 jeux d'angles
  tirés au hasard, avant et après.

### 7.5 Vérifié sans GPU (`test/test_banc_dex3_prise.py`)

Les deux prises (jeux du pouce, doigts dans leurs limites, main droite en
miroir) ; la main Dex3-1 de 0,697 kg ; les paumes caoutchouc inchangées ; une
force connue au point de contact relue à 0,6 % ; A et A' atteignables au poste
du banc (marges ≥ 0,3 rad, paume face au flanc à 3° près, pouce à sa place à
4 mm près) ; l'essai de couple sur un glissement simulé (0,30 et 0,42 N·m
retrouvés à 0,01 près) ; le contrôle de l'outil ; le choix selon la règle ; les
369 envois de 28 consignes du banc, rejoués sur le HAL du pont, jamais refusés ;
le lanceur.

### 7.6 Ce que le banc ne dira pas, et la suite

- Le frottement en rotation d'une paume à plat est celui de PhysX (quelques
  points de contact, pas une pression répartie) ; le vrai robot reste le juge.
- Le frottement réel des mains Dex3-1 n'est pas connu : 0,8, prudent.
- Ensuite : étape 3b, la prise choisie dans l'OS (robot simulé d'abord, les
  capteurs de pression jamais plus parfaits que les vrais), puis T1 ; l'essai
  de 4 m (étape 4) seulement si le critère est tenu.

## 8. Essai W7 du 9 décembre 2026 : aucune prise ne tient ; la torsion des contacts, les doigts, la prise C

Banc W7 de main (`dex3_prise_20261209_1735`, avec W6 `dex3_posture_20261209_1726`,
passé). L'outil de couple est contrôlé (0,528 N·m pour 0,491 attendus) ; le robot
ne tombe pas ; aucune consigne n'est refusée. Mais **aucune prise ne retient rien** :

| prise | serrage | serrage lu / vrai par main | levé (5 cm visés) | tourné dans les mains |
|---|---|---|---|---|
| A | plancher | 6,9 / 7,4 N | 2,6 cm | +18,7° : ne suit pas le levage |
| A | port | 10,4 / 10,6 N | 2,7 cm | +19,0° |
| A | 12 N vrais | 11,0 / 12,1 N | 2,7 cm | +18,9° |
| A' | plancher | 7,5 / 8,0 N | 4,2 cm | +3,2° : tourne sous son seul poids |
| A' | port | 10,4 / 11,5 N | 4,2 cm | +5,3° |
| A' | 12 N vrais | 10,7 / 11,3 N | 4,3 cm | +2,8° |

Dans le relevé, les paumes portent tout le contact (4 à 12 N) ; doigts et pouce
valent 0 partout. Et huit doigts sont dits « hors limites » de l'URDF, jusqu'à
-1,711 N·m pour ±1,4, même debout et sans contact.

### 8.1 Pourquoi A et A' ne tiennent pas : une paume bombée, touchée au bord du carton

> **Corrigé au §9.1** (W8 du même soir) : dans PhysX, la paume est l'enveloppe
> convexe de ce maillage ; posée à plat sur un flanc, elle touche par 3 points
> étalés sur 7,3 cm et retient 0,531 N·m. A et A' ne tiennent pas parce que
> l'arête du carton coupe ce contact à 3 à 4 cm, pas parce que la paume touche
> en un point.

Le maillage de la paume (unitree_ros) n'est pas plat : sa face est une **bande en
relief de ~5 mm sur 3,2 cm** (x de 4,6 à 5,1 cm le long de la paume, z de -1,7 à
+1,5 cm), plate à 0,2 mm près dans sa longueur, avec derrière elle un plateau
2 mm en retrait. Une paume « à plat » touche par cette bande, et nulle part
ailleurs.

- **A** : la face avant du carton passe à 4,6 cm le long de la paume (le pouce
  derrière elle). La bande tombe donc sur l'arête avant du carton : la ligne des
  mains est ~2 cm plus en arrière que prévu (à 6,6 cm, la paume est déjà 2 mm en
  retrait), le couple du poids ~0,47 N·m au lieu de 0,38, et le carton pivote
  sur son arête (vidéo : il pique du nez de ~19° au levage).
- **A'** : la bande tombe sur l'arête du haut. Le carton pend comme un pendule et
  tourne de 3 à 5° jusqu'à ramener son centre de gravité sous la ligne des mains :
  ce qu'il fait sans rien autour de la normale des contacts pour le retenir.

### 8.2 Le frottement de torsion dans PhysX (point 1)

> **Mesuré au §9.1 : hypothèse infirmée.** Les rayons de torsion ne changent rien
> dans Isaac Sim 6.1 (le même couple retenu, au millième, avec et sans) ; un
> contact à un seul point ne retient rien, rayon ou pas.

Les en-têtes du SDK PhysX 5.3.1 (`PxShape.h`, `PxSceneDesc.h` ; la version que
SAPIEN embarque, lue sans l'exécuter) disent :

- des points de contact à moins de `frictionCorrelationDistance` (**2,5 cm** par
  défaut) les uns des autres sont fusionnés en **un seul point d'ancrage** du
  frottement ;
- `torsionalPatchRadius` et `minTorsionalPatchRadius` (0 par défaut) n'agissent que
  sur un patch qui n'a **qu'un point d'ancrage**, et avec le solveur TGS ; le
  premier en proportion de l'enfoncement (rien sans enfoncement), le second quel
  qu'il soit. Le schéma Omniverse les expose : `physxCollision:torsionalPatchRadius`
  et `physxCollision:minTorsionalPatchRadius` (`PhysxCollisionAPI`). Le dépôt ne
  les réglait nulle part.

L'hypothèse est donc juste pour un contact presque ponctuel (la bande de la paume
Dex3-1, un bout de doigt) : sans rayon, il ne retient rien en rotation autour de
sa normale. Elle ne l'est pas pour un contact plan : deux points d'ancrage
éloignés retiennent, rayon ou pas. Le banc W8 le mesure ; j'ai voulu le vérifier
d'abord ici, avec PhysX 5 sur processeur (SAPIEN, MIT), mais installer et
exécuter ce paquet natif m'a été refusé dans cet environnement : la preuve est
W8, sur GPU.

**Le banc W8** (`sim/validation/test_isaac_w8_torsion.py`, `lancer_posture.sh
--torsion`, sans robot, ~2 min simulées) : onze montages côte à côte, chacun le
carton de T1 (0,5 kg, pesanteur coupée : la torsion seule) serré entre deux
formes poussées de 10 N le long de sa largeur, sur une glissière, au frottement
des bancs (μ 0,8) ; puis un couple croissant de 0,02 N·m/s autour de la normale
des contacts, jusqu'au glissement (1°), dans les deux sens (l'essai de W7). Après
le contrôle de l'outil (un carton libre, 0,005 N·m pendant 0,5 s, doit tourner de
½ C t² / I à 15 % près) :

| forme | rayon de torsion | attendu (deux contacts) |
|---|---|---|
| plaque 8 × 8 cm | 0, puis 3 mm | 0,49 N·m (pression uniforme) : un contact plan retient |
| sphère 3 cm (un point) | 0 | rien |
| sphère | 3 mm, puis 10 mm | μ N r par contact : 0,048 et 0,160 N·m |
| sphère | 3 mm sur le carton seul | la règle de combinaison des deux formes |
| paume Dex3-1 (maillage) | 0, puis 3 mm | rien, puis 0,048 N·m |
| main caoutchouc (maillage) | 0, puis 0,5 mm | rien, puis 0,008 N·m |

Il dit « HYPOTHÈSE CONFIRMÉE » si la sphère ne retient rien sans rayon (moins de
0,02 N·m, l'inertie du carton sous la rampe en perd 0,005), retient avec 3 mm et
plus de deux fois plus avec 10 mm ; le facteur de PhysX (couple mesuré sur
μ N r) et la règle de combinaison ; et l'écrit dans `torsion_w8.json`, que W7 lit.

### 8.3 Les rayons des mains : réalistes et prudents (point 1 b)

> **Corrigé au §9.2** : posés, mais sans effet mesurable (W8) ; gardés, aucun
> résultat n'en dépend. « Aucune prise qui ne serre que par la paume ne
> passera » ne vaut que pour A et A' (paume coupée par une arête) : posée à plat
> sur un flanc, la paume Dex3-1 retient 0,531 N·m (W8).

Le couple qu'un contact retient autour de sa normale vaut μ N × le bras de levier
moyen du frottement sur son patch (`banc_torsion.levier_moyen`) ; PhysX applique
μ N r sur un patch à un point d'ancrage (le facteur, W8 le vérifie). On prend le
**plus petit patch plausible** de chaque forme : la surface à 0,1 mm de son sommet
(`ENFONCEMENT_M`), pression parabolique (fondation de Winkler, Johnson, *Contact
Mechanics*, 1985), arrondi vers le bas.

| forme | ce qui touche (maillages) | patch, levier | rayon pris |
|---|---|---|---|
| paume Dex3-1 | bande de 5 mm × 3,2 cm, plate à 0,2 mm | les 2 cm du milieu : 2,5 × 10 mm, **3,6 mm** | **3 mm** |
| bouts des doigts et du pouce Dex3-1 | arrondis de ~9 et 13 mm | 1,3 × 1,6 mm, **0,8 mm** | **0,5 mm** |
| main caoutchouc du G1 | bosse de ~4 × 6 mm au bout des doigts repliés (rayons ~2,6 mm), une arête de 5 cm 2 mm en retrait | Hertz sous 10 N, caoutchouc de 2 à 8 MPa : patch de 1,9 à 1,2 mm, **1,1 à 0,7 mm** | **0,5 mm** |

**L'incertitude.** 0,1 mm d'enfoncement est une hypothèse, non mesurée : la
raideur du carton ondulé dans son épaisseur n'est pas publiée pour ces cartons
(l'essai d'écrasement à plat, ISO 3035 / TAPPI T 825, donne une résistance, pas
une raideur) ; le caoutchouc du G1 et la peau des paumes Dex3-1 (sous laquelle
sont ses capteurs de pression) ne sont pas caractérisés. Le vrai patch est plus
grand : sur la bande de la paume, jusqu'à ~3 cm de long (levier ~5 mm) ; sur la
main caoutchouc, si l'arête de 5 cm porte, jusqu'à ~8 mm. Ces rayons sont donc
**un minimum**, jamais plus favorables que le vrai matériel.

**Posés** sur les formes de collision des mains (`banc_torsion.regler_torsion`,
`torsionalPatchRadius` à 0, `minTorsionalPatchRadius` au rayon), avant le départ
de la physique : W7 (mains Dex3-1) ; T1 et le banc de posture (mains
caoutchouc, `banc_prise.preparer_scene`). Divisés par le facteur de W8 s'il
dépasse 1, jamais grossis ; si W8 trouve que PhysX prend le plus petit des deux
rayons, W7 pose aussi celui de la paume sur le carton.

**Ce qu'ils changent pour A et A'** : au plus μ N r = 0,8 × 10,7 × 0,003 =
**0,026 N·m par main**, 0,05 pour les deux, contre 0,26 N·m demandés au-delà du
poids. Aucune prise qui ne serre que par la paume ne passera : le bras de levier
doit venir des doigts.

### 8.4 Les §25 à §27 relus

> **Relus de nouveau** au §9 et dans docs/validation_port_carton.md, §30.

Voir docs/validation_port_carton.md, §29 : les valeurs de frottement en rotation
des paumes caoutchouc venaient de PhysX sans rayon ; les conclusions tiennent.

### 8.5 Pourquoi les doigts et le pouce ne touchent jamais (point 2)

- **Les doigts** : à la pose ouverte de A et A' (`dex3.pose`, à 5 % de leur butée),
  le bout de l'index et du majeur reste **4 à 5 mm en retrait** de la face de la
  paume (7 à 13 mm doigts tendus ; maillages). La paume touche, eux non. Le §7.1
  disait le contraire : c'était faux.
- **Le pouce** : à 1 cm du carton par construction — derrière la face avant (A),
  au-dessus du dessus (A'). Il ne pouvait toucher qu'après ~10° de rotation.
- **Le relevé** n'en gardait que la composante normale aux flancs : un pouce qui
  aurait touché la face avant ou le dessus y valait 0. W7 dit désormais la force
  de chaque partie dans toutes les directions, les points de contact de chaque
  paume et leur étendue (un seul point d'ancrage en deçà de 2,5 cm).
- Le carton est bien là où il devait être (centre à 0,90 m, mains placées sur sa
  pose).

### 8.6 La prise C : un trépied du pouce, de l'index et du majeur

| | C (`dex3.PRISES["C"]`) |
|---|---|
| pouce (gauche) | (-0,94 ; 0,16 ; 1,59) rad : son bout seul touche, le reste à 3 mm au moins |
| index et majeur | au contact à (-0,675 ; -0,35) rad ; commandés (-0,78 ; -0,39) : la précharge, leurs bouts 6,4 mm au-delà du plan, ~2,5 N par bout au kp de 1,5 |
| plan des contacts | **5,1 cm** au-delà de la face de la paume, qui ne touche pas |
| bouts (repère de la paume) | pouce (2,0 ; 1,0) cm, index et majeur (14,0 ; ±2,8) cm |
| centre, bras de levier moyen | (10,0 ; 0,3) cm, **5,9 cm** (la paume seule : 3 mm) |
| sur le carton | centre du trépied au milieu en profondeur, 3 cm au-dessus du centre de gravité (pendule) ; pouce à 2 cm de la face avant, doigts à 6 cm de la face arrière |
| atteignable | aux trois hauteurs du banc, marges aux butées ≥ 0,89 rad, paume face au flanc |
| charge des doigts | pouce en appui dans sa longueur (0,007 N·m par N de contact) ; doigts 0,062 et 0,026 N·m/N sur leurs deux articulations |

Estimation (μ 0,8, 10,7 N par main répartis sur les trois bouts, le poids pris par
les bouts des doigts, rigides verticalement) : de l'ordre de **0,7 N·m** retenus
par les deux mains, contre 0,26 demandés. Le pouce, lui, cède verticalement (kp
1,5 : ~850 N/m au bout) : ~0,7° de rotation élastique attendue à 0,26 N·m. Le
glissement reste jugé à 1° ; W7 dit en plus la rotation au couple du critère et
ce qu'il en reste le couple revenu à 0 (une prise souple revient, une prise qui
glisse non). Sur la vraie main, ce sont les bouts qui portent les réseaux de
capteurs de pression (3 × 1 à chaque bout ; 33 capteurs en tout ; page Unitree
Dex3-1) ; la charge par main, 0,25 kg, est sous les 500 g que le constructeur
annonce pour une main seule (objet rond dur de 5 cm, paume vers le bas).

### 8.7 Les couples des doigts au-delà de l'URDF (point 3)

- **Cause** : W7 comparait aux limites de l'URDF les couples *estimés*, ceux de
  `BruitCouples`, réglé pour les moteurs du corps (biais ±0,5 N·m, écart type
  0,3), sur des doigts de 1,4 N·m. Sur un couple vrai nul, 12 000 lectures
  (autant que W7 en fait) en lisent 27 articulations sur 43 au-delà de 1,4 N·m,
  jusqu'à **1,71** (`test_garde_doigts_mesure`) ; W7 : jusqu'à 1,711. W6, qui lit
  les couples de la physique sans bruit, n'en a relevé que **0,025 N·m** au plus,
  en marchant, en fermant et en ouvrant les mains.
- **Mais il y avait un vrai trou.** Dans le pont Isaac Sim, le garde-fou compare
  chaque consigne à la précédente acceptée (0,035 rad), pas à la position mesurée :
  un doigt bloqué par un objet peut être commandé toujours plus loin ; à kp 1,5,
  la rampe de -1,5 rad passait entière, 2,25 N·m de PD. Et l'effort maximal des
  entraînements des doigts n'était pas réglé par nous.
- **Corrigé** :
  - l'effort maximal de chaque entraînement des doigts ramené à celui de l'URDF
    (1,4 N·m ; 2,45 pour la rotation du pouce), jamais relevé, avant le départ de
    la physique, et dit au journal (`IsaacSimBridge._borner_doigts`) : le moteur
    réel sature aussi ;
  - **un second JointSafetyGuard par doigt**, face à la position MESURÉE, à
    `position_delta_max = torque_max / kp` (0,93 rad ; 1,63 pour le pouce) :
    le couple du PD, kp × écart, n'atteint jamais 1,4 N·m, comme sur le vrai
    robot (`G1DDSActuator`). Il s'ajoute au premier, qui reste inchangé
    (`G1SimulatedActuator.brancher_mesure`, branché par le pont sur les 14
    doigts) ; une mesure illisible refuse la commande ;
  - W7 juge les limites sur les couples vrais (`IsaacSimBridge.couples_vrais`),
    et relève les deux (vrai, estimé) ; le bruit reste pour ce que lit l'OS (il ne
    lit pas encore les couples des doigts).
- Pour le vrai robot : un pilote Dex3 (DDS) devra borner de même chaque consigne
  face à la position mesurée du moteur, au kp qu'il commande.

### 8.8 W7 à relancer, et ce qu'il dira

```
bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --torsion
bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --mains dex3 --prise
```

W8 d'abord (W7 lit son facteur et sa règle). W7 mesure A, A' et C, avec la torsion
réaliste, au même critère : au moins 2 × 0,13 N·m retenus au-delà du poids, au
serrage du port ; la plus grande marge si plusieurs passent ; aucune : rapport
chiffré avant B. Le journal dit en plus, pour chaque prise et chaque serrage, qui
touche (paume, doigts, pouce ; normal et total), les points de contact des paumes,
la rotation pendant le levage, et à 0,26 N·m.

### 8.9 Vérifié sans GPU

`test/test_banc_torsion.py` (le levier sur un patch, les rayons sous le modèle
du plus petit patch, les cas, la théorie, l'outil, la lecture de W8, les
maillages, W8 et son lancement, les rayons posés avant la physique) ;
`test/test_prise_dex3_c.py` (C : poses, géométrie par la cinématique de l'URDF
et les bouts relevés sur les maillages, atteignable, ses consignes jamais
refusées par les deux garde-fous, la rotation au critère, W7) ;
`test/test_garde_doigts_mesure.py` (la cause, le second garde-fou, le pont, W6 et
W7). Aucun test existant modifié.

### 8.10 Ce qui reste incertain

- L'enfoncement de 0,1 mm et les matériaux (§8.3) : les rayons sont un minimum
  (sans effet dans Isaac Sim 6.1, §9.2).
- L'enveloppe convexe des paumes dans PhysX (64 sommets au plus par défaut) peut
  lisser la bande de la paume : W7 dit l'approximation et la limite de sommets
  qu'il trouve, W8 la reproduit avec les réglages par défaut.
- Le kp des doigts (1,5, celui de l'exemple du SDK) : plus raide, C céderait moins.
- Le frottement réel des bouts de doigts sur le carton : 0,8, celui que l'OS suppose.

## 9. Essais W8 et W7 du 9 décembre 2026 (19 h 19 et 19 h 40) : ce n'est pas la torsion, c'est la façon dont les mains touchent

### 9.1 W8 : l'hypothèse de torsion infirmée ; un contact étalé retient

Outil contrôlé (le carton libre tourne de 11,07° pour 10,74° attendus). Serrage
de 10 N par forme, μ 0,8, deux contacts par carton :

| forme | sans rayon | avec rayon | points de contact, étendue |
|---|---|---|---|
| plaque 8 × 8 cm | 0,638 N·m | 0,638 (3 mm) | 4 sur 11,3 cm |
| sphère 3 cm | 0,000 | 0,000 (3 et 10 mm ; 3 mm sur le carton seul) | 1 |
| paume Dex3-1, à plat | 0,531 (à ~11 N) | 0,529 (3 mm) | 3 sur 7,3 cm |
| main caoutchouc, à plat | 0,357 (à 8,8 N) | 0,357 (0,5 mm) | 3 sur 7,3 cm |

- **Les rayons de torsion ne changent rien** dans Isaac Sim 6.1 (facteur mesuré
  0,006 au lieu de 1) : un contact à un seul point ne retient rien, rayon ou pas.
- **Un contact étalé retient**, par ses points d'ancrage : la plaque, la paume
  Dex3-1 et même la main caoutchouc, posées à plat, retiennent 0,36 à 0,64 N·m,
  1,4 à 2,5 fois le critère de l'essai de 4 m (2 × 0,13 N·m).
- Ce que ces chiffres valent pour le vrai matériel. PhysX met le frottement sur
  quelques points (les sommets de l'enveloppe convexe). Sur la plaque, il
  retient 1,30 fois ce que donne une pression uniforme sur la même face (0,490
  N·m) ; sur la main caoutchouc, 1,39 fois une pression uniforme le long de ses
  7,3 cm (0,257 N·m). Un vrai tampon souple répartit sa pression ; ses bords
  portent moins. **Risque : la simulation est optimiste d'un facteur ~1,3 à 1,7
  sur la torsion d'un contact étalé.** Une prise doit donc passer le critère au
  banc avec cette marge pour qu'on y croie sur le vrai robot.

### 9.2 Les rayons de torsion de #62 : gardés, sans effet ; pourquoi

**16 décembre 2026 : retirés** de W7, T1 et du banc de posture, avec ton accord
(test/test_banc_torsion.py vérifie maintenant qu'aucun de ces bancs ne les pose) ;
W8 seul les pose encore, pour les mesurer. Ce qui suit est l'état d'avant.

Ils sont posés par W7, T1 et le banc de posture (`banc_torsion.regler_torsion`).
W8 a montré qu'ils ne changent rien : aucun résultat n'en dépend, ni dans un sens
ni dans l'autre. Les retirer changerait des vérifications de tests existants
(`test/test_banc_torsion.py`, §2 et §5, qui contrôlent qu'ils sont posés) : je ne
le fais pas sans ton accord. S'ils restaient un jour sans effet, ils resteraient
inoffensifs ; si une version de PhysX se mettait à les appliquer, ce seraient
des valeurs prudentes (§8.3). La doc et les commentaires qui leur prêtaient un
effet sont corrigés (§8.2, §8.3, docs/validation_port_carton.md §29, CHANGELOG).

### 9.3 W7 (19 h 40) relu : qui touchait, et la règle du levage

| prise | serrage lu / vrai | qui touche (par main) | levé | tourné |
|---|---|---|---|---|
| A, port | 10,6 / 11,6 N | la paume seule, 8 points sur 3,8 à 4,2 cm | 2,7 cm | +18,8° |
| A', port | 10,5 / 10,4 N | la paume seule, 4 à 8 points sur 3,0 à 3,4 cm | 4,3 cm | +1,5° |
| C, port | 10,7 / 15,0 N | le pouce seul (14,9 et 15,2 N), doigts 0 | 2,7 cm | +16,1° |

(Les trois serrages de chaque prise disent la même chose.)

- **A** : la paume ne touche que par ses 4 cm près de l'arête avant (le pouce
  oblige à mettre l'arête sous la paume) ; la ligne des mains passe ~10 cm
  derrière le centre de gravité, le couple du poids (~0,47 N·m) la fait
  pivoter. Un vrai échec.
- **A'** : la paume ne touche que par une bande sous l'arête du haut ; le carton
  tourne de 1,5 à 3,3° au levage. La règle du banc disait « plus de 1° au
  levage : 0 retenu ». Or un carton tenu en pendule se balance au levage et
  s'arrête : la règle confondait ce balancement avec un glissement, et
  l'essai de couple n'a jamais été fait. **Corrigé** : le carton levé est
  tenu 2 s, serrage gardé ; il doit s'y arrêter (0,5°/s au plus la dernière
  seconde), à 3° au plus (au-delà, l'OS arrête le port pour le redresser,
  docs/validation_port_carton.md §23.3) ; l'essai de couple part de là
  (`banc_dex3_prise.jugement_levage`). A' passera donc l'essai de couple ;
  avec 3 à 3,4 cm de paume, j'attends ~0,25 N·m, à la limite du critère.
- **C** : les bouts de l'index et du majeur touchent les premiers (4 à 4,5 N
  pendant le serrage), puis les doigts, souples (kp 1,5), cèdent sous la
  poussée du bras, et seul le pouce, en appui dans sa longueur, porte le
  serrage : un point, qui ne retient rien. C est abandonnée.
- **Lu / vrai sur C** (7,4 / 10,8 N, 10,7 / 15,0) : l'OS lit la force aux
  couples des bras en la supposant appliquée au point de contact de la prise
  (le centre du trépied) ; elle l'était au bout du pouce, 8 cm plus loin : le
  bras de levier faux fausse la lecture. Même cause que le contact à 11 cm des
  paumes caoutchouc (ReglagesPrise.contact_main_m). Pour D, le point suivi est
  entre la paume et les bouts des doigts, là où porte le serrage (§9.5).

### 9.4 Les mains caoutchouc au T1 : posées de biais

L'OS ne résout, pour fermer et serrer, que tangage, roulis d'épaule et coude ;
le lacet d'épaule et les poignets restent à leur graine. Rejouée dans le robot
simulé (même cinématique que l'OS, mêmes réglages ; `test_banc_contact`), la
prise du T1 pose la paume caoutchouc **inclinée de 12,3° sur le flanc** au
serrage (14,9° au port), paume vers le bas : le roulis d'épaule (12,8°), que
les poignets ne compensent pas. L'arête des doigts repliés, longue de ~7 cm,
touche donc le flanc par un bout : un point. Au T1, ces paumes retenaient
0,006 N·m par newton de serrage (0,063 à 0,075 N·m, 0,011 à 0,041 N·m de marge
au-delà du poids, docs/validation_port_carton.md §27.2) ; posée à plat dans W8,
la même enveloppe convexe touche par 3 points sur 7,3 cm et retient 0,357 N·m
à 8,8 N, soit 0,041 N·m par newton : **près de 7 fois plus**.

C'est ton hypothèse, chiffrée : **le problème était l'orientation des mains au
contact.** Le T1 utilise exactement l'enveloppe de W8 (la collision des mains
caoutchouc est leur maillage visuel, `deriver_mains_collision.py`).

**À prouver sur GPU** (W8, jeu « orientation », `lancer_posture.sh --contact`) :
la même main, au même serrage et au même essai, posée à plat, comme au T1,
redressée comme l'OS la pose désormais (§9.6), puis inclinée de 3 et 6° (roulis,
le sens du T1), de 3° dans l'autre sens et de 3° en lacet ; la paume Dex3-1 à
plat et inclinée de 3°. Le corps est tourné, pas le maillage : PhysX garde la
même enveloppe. Lecture : « L'ORIENTATION EXPLIQUE » si à plat et redressée
passent le critère et pas comme au T1 ; et jusqu'où l'inclinaison est tolérée.

### 9.5 La prise D : la paume, et les bouts de l'index et du majeur

La paume posée exactement comme A (pouce derrière l'arête côté robot) ; l'index
et le majeur commandés à (-0,26 ; -0,36) rad.

| | D |
|---|---|
| doigts libres | leurs bouts 19 mm au-delà de la face de la paume |
| repoussés par le flanc | arrêtés vers (-0,065 ; -0,26) rad, bouts dans le plan de la paume à (16,3 ; ±2,8) cm, la phalange 0 à 4,6 mm du flanc |
| précharge (kp 1,5) | 0,29 et 0,15 N·m, ~3,5 N par bout (l'URDF permet 1,4 N·m) |
| garde-fous | aucune consigne refusée, doigts suivis, en retard, ou arrêtés par le flanc (0,2 rad d'écart, 0,93 admis) |
| sur le carton | les bouts à 11,7 cm de la face avant, 1,7 cm au-delà du centre de gravité, 2,1 et 7,8 cm au-dessus de lui |
| contact | de la paume (près de l'arête avant) au milieu du carton : ~11 cm |

Analyse limite de Coulomb (μ 0,8, 10,7 N par main, carton de 0,5 kg ; mon
calcul, pas une mesure) : avec ~3,5 N par bout, **~0,78 N·m retenus au-delà du
poids** (6 poussées de pas) ; A, paume seule au bord : 0,03. La part des doigts
compte : 2,5 N par bout, 0,63 ; 4,5 N, 0,57 (la paume ne porte presque plus).
Avec le facteur d'optimisme de PhysX (§9.1), D garde de la marge ; le banc le dira.

### 9.6 Dans l'OS : les mains caoutchouc posées à plat

`ReglagesPrise.mains_a_plat`, **faux par défaut, activé par les bancs Isaac T1
et de posture** :
- **au plan de la prise** : les poignets et le lacet d'épaule qui posent chaque
  main à plat là où la fermeture la fera toucher (la plus petite rotation de sa
  paume, son point de contact gardé : `_vers_pose`, la cinématique d'orientation
  qu'utilisait déjà le port), dits au journal ;
- **au placement** : commandés en douceur depuis leur consigne d'avant (jamais un
  saut), et rendus à elle quand le carton est posé ;
- **pendant la fermeture, le serrage et le levage** : le serrage tourne encore le
  roulis d'épaule (~2,5°) ; le roulis du poignet garde la paume commandée à
  plat, au plus 0,01 rad par consigne. Son axe est le long de l'avant-bras :
  le point de contact, sur l'axe de la main, ne bouge presque pas ;
- sans poignets commandables (HAL 23 DOF) : rien ne change, au bit près.

Robot simulé, prise du T1 : la paume commandée reste à moins de 0,1° de roulis
au serrage, au levage et au port ; mesurée (souplesse des bras, recalée sur
GPU), à 2,4° au plus, contre 11,8° sans. Aucune consigne refusée par le
garde-fou ; chaque consigne de poignet à 0,01 rad au plus de la précédente.
Le plan coûte ~100 ms au lieu de ~28.

**Pourquoi pas encore par défaut.** Activé partout, il change la géométrie des
bras dans le robot simulé, et avec elle trois tests existants, sur la
cinquantaine passés avant que je l'arrête : la pesée sans calibration tombe par
hasard juste (+0,0 % ; le test attend une erreur visible des coudes faussés),
l'ouverture des deux mains par les lacets d'épaule (0,08 rad) lâche désormais
le carton au lieu de le desserrer seulement, et la dépose en limite de portée.
Ce ne sont pas des défauts de sécurité, mais je ne change pas de test existant
sans ton accord ; et le vrai robot ne doit changer qu'après l'essai GPU. Si T1
le valide, je te proposerai de l'activer par défaut avec ces trois tests revus.

**Ce qui ne change pas** : le modèle de contact du robot simulé (`contacts_t1`,
recalé sur les essais T1) ne dépend pas de l'orientation des mains : les tests
n'y gagnent rien de plus favorable ; aucun garde-fou, aucun plafond, aucun
seuil de détection n'est touché ; les poignets passent comme toute consigne par
le JointSafetyGuard.

### 9.7 Les essais GPU

```
bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --contact
bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --mains dex3 --prise
bash ~/AXIS-OS/deploy/machine_gpu/lancer_t1.sh 600 4 --masse-carton 0.5
```

1. W8 « orientation » (~5 min) : l'hypothèse prouvée ou non, et la tolérance.
2. W7 (~25 min) : A, A', C, D au serrage du port ; la prise choisie si l'une
   passe 2 × 0,13 N·m.
3. T1 (10 min simulées, vidéo × 4) : les paumes caoutchouc posées à plat par
   l'OS (le banc l'active) ; le premier port de 4 m avec la nouvelle prise, et le
   dépôt.

### 9.8 Risques

- **PhysX optimiste sur un contact étalé** (§9.1, ~1,3 à 1,7 fois une pression
  uniforme) : une prise qui passe juste au banc pourrait ne pas tenir sur le
  vrai robot. D vise ~3 fois le critère pour cela.
- **Tolérance d'inclinaison inconnue** : au robot simulé, la paume reste à
  ~2,4° du flanc (souplesse) ; si W8 dit que 3° suffisent à tout perdre, il
  faudra la compenser (raideur des poignets, ou orientation corrigée sur les
  angles mesurés).
- **Les doigts de D** : leur force vient de leur précharge (kp 1,5). Sur le vrai
  robot, kp, frottement des bouts et souplesse de leurs pads sont inconnus ;
  les capteurs de pression des bouts (Dex3-1) diraient s'ils appuient : c'est
  la suite naturelle (le toucher, pas la seule cinématique).
- **La lecture du serrage** dépend du point de contact supposé (§9.3) ; pour D,
  il est pris au milieu ; une erreur de 3 cm fausserait la lecture de ~20 %.
- **Le plan des mains à plat** échoue sans bruit si un bras n'y arrive pas (les
  mains restent alors comme avant) ; le journal le dit en creux (pas de ligne
  « mains à plat »).

## 10. Essai W7 du 13 décembre 2026, 21 h 18 : le paradoxe de D, et un banc qui mesure toujours

### 10.1 Mesuré (forces vraies par main, gauche / droite)

| D | plancher (6,7 lus / 6,9 vrais N) | port (11,1 / 12,5) | 12 N vrais (9,4 / 11,9) |
|---|---|---|---|
| paume / doigts | 2,1-2,2 / 4,6-5,0 N | 8,5-9,4 / 3,3-3,8 N | 7,7-8,9 / 3,3-3,9 N |
| paume gauche | 4 points sur 3,1 cm | 4 points sur 2,4 cm | 2,5 cm |
| carton au levage, fin de tenue | −2,25° (arrêté) | +3,60° (arrêté) | +3,37° (arrêté) |
| retenu au-delà du poids | 0,266 N·m (+ 0,266, − 0,354) : 2,05 poussées, **passe de 2 %** | non mesuré (règle des 3° : 0 compté) | non mesuré |

A : +19,5° (échoue). A' : +3,35 / +5,98 / +2,96°, 0,108 N·m à 12 N. C : +16,6 à +17,8° (échoue).
Aucune limite de l'URDF dépassée ; aucun refus des garde-fous.

### 10.2 Le paradoxe : plus on serre, plus le carton penche

Mesuré : les forces du tableau, le sens et l'ampleur des rotations. Le mécanisme qui suit est **déduit** (maillages,
relevé, modèles) ; deux analyses indépendantes s'accordent sur lui, pas sur tous ses chiffres.

- **La paume ne porte qu'à son bord avant.** Sur le maillage, son seul relief est une bande à 4,1-4,94 cm le long de la
  paume (±1,56 cm de haut) ; le reste est en retrait de 0,7 à 3 mm. La face avant du carton passant à 4,6 cm, il reste
  une bande verticale de ~3 cm (les « 4 points sur 3,1 cm »), à **9,8 cm du centre de gravité, côté robot**. Les
  bouts de l'index et du majeur sont, eux, 1,7 cm au-delà du centre de gravité, du côté loin du robot.
- **Serrer plus fait basculer la main sur cette arête.** Entre plancher et port, le bras pousse ~5,6 N de plus par
  main, derrière la bande (à 2,2 cm le long de la paume selon une analyse, plus loin selon l'autre) : la main pivote
  sur l'arête avant et s'ouvre, de 2,3 à 5° selon la première, de 3,3 à 4,9° selon la seconde (estimé : aucune
  colonne ne relevait l'ouverture ; elle l'est désormais). Les bouts s'écartent du flanc et perdent ~0,18 N par mm :
  les doigts **descendent**, mesurés à 4,6-5,0 N par main au plancher et 3,3-3,8 N au port. Le surcroît va à la
  paume.
- **Or ce sont les bouts qui retiennent.** Dans le sens faible (+, le côté loin du robot qui descend), le couple du
  poids autour de la bande (~0,48 N·m) n'est retenu que par le frottement des bouts, à 11,5 cm. Analyse limite de
  Coulomb calée sur les deux mesures (μ effectif 0,60) : C+ ≈ 0,138·N_doigts + 0,019·N_paume − 0,48 N·m par main —
  un newton aux bouts vaut sept newtons à la paume. Au port : ~0,19 N·m (1,45 poussée), même redressée.
- **Le sens de rotation suit le contact le plus chargé** : au plancher, les bouts, et le centre de gravité est en
  deçà d'eux, côté robot : le côté robot descend (−2,3°) ; au port, la bande, et il est au-delà d'elle, loin du
  robot : le côté loin descend (+3,5°, comme A, mais arrêté par les bouts au lieu de +19,5°).
- La paume « réduite à 2,4 cm » n'est qu'un indice faible (les points comptent aussi des contacts à 0 N) ; la droite
  reste à 4,2 cm tout du long.

### 10.3 Ce qui change au banc W7
- L'essai de couple se fait **toujours** une fois le carton levé : le vrai chiffre, même penché, est dit à côté du
  verdict des 3°, qui seul décide du compté.
- Penché au-delà de 3° mais arrêté et sous l'alerte (6°), le même serrage est repris dans une passe « redressé » :
  juste après le levage, les deux mains tournent ensemble autour de leur ligne comme l'OS au port (réglages de
  l'OS : 3°/s, départ et arrêt en douceur, 0,5 s d'attente, 10° au plus), puis le carton est tenu 2 s, jugé par la même
  règle sur la rotation que voit l'OS, et mesuré. C'est ce chiffre-là qui compte. Poses redressées atteignables (D :
  marges ≥ 0,4 rad à ±3,6°).
- Le frottement de chaque partie de la main (paume, doigts, pouce), lu aux ancres du rapport complet de PhysX (la seule
  place où il le met : l'impulsion d'un point n'en porte que la part normale ; relecture indépendante du 15/12) : qui
  porte le poids, levé. C'est la force nette : la torsion d'une paume, faite de forces opposées, s'y annule.
- Le seuil quasi statique, à côté du chiffre au glissement de 1° (EssaiCouple.seuils) : le plus petit de deux
  estimations, le couple où la rotation commence (couple montant) et celui où elle s'arrête (couple redescendant),
  chacune jugée sur l'étendue de la rotation sur 0,2 s. La rampe de 0,10 N·m/s mesure un fluage : D au plancher
  tournait dès ~0,14-0,15 N·m (0,12°/s), à 0,51°/s à 0,20 N·m, et s'arrêtait vers 0,16 N·m en redescendant ; ses
  0,266 N·m « au 1° » viennent de la rampe. Rejoué sur ce relevé, le seuil vaut 0,14 N·m (+) et 0,215 (−). La
  relecture indépendante a montré que l'arrêt seul n'était pas prudent (~0,02 au-dessus du début ; un glissement par
  à-coups le trompait : 0,274 pour 0,160) ; le plus petit des deux l'est, sur un fluage simulé et sous des à-coups
  de 2 à 8 Hz (au pire 0,133 pour un vrai seuil de 0,160).
- Des variantes de prise mesurées au banc seulement (banc_dex3_prise.Variante, VARIANTES ; dex3.PRISES ne change pas) :
  la main refermée en lacet autour de la bande de sa paume, les doigts serrés plus fort, appliqués dès le serrage,
  après la référence des couples ; l'ouverture mesurée de chaque main (le lacet de ses doigts par rapport au flanc).
- Un niveau qui suit la séquence de l'OS (NIVEAU_PORT_OS) : serré et levé au serrage de prise (force_serrage_n,
  8 N lus), puis serré au port, levé. Le banc levait au serrage final ; l'OS non, et le carton tourne au levage.

### 10.4 Le débat, et la décision

Trois avocats et un contradicteur (agents indépendants), sur le même dossier :

| thèse | prévu au port | pour | contre |
|---|---|---|---|
| D+ : index et majeur préchargés à (-0,36 ; -0,41) | ~6,6 N par main aux bouts, 0,52 N·m (0,415 avec une paume ponctuelle) — prévisions | le gain vient des bouts, contacts séparés à 11,5 cm de levier, pas de la torsion que PhysX prête ; quatre nombres hors de dex3.PRISES | au plancher, les doigts portent seuls : le sens − tombe à 0,10-0,23 ; l'index à 0,44 N·m arrêté par le flanc (vrai Dex3-1 : 0,49 ou 0,86 dans le même sens selon le réducteur, page Unitree d'après l'agent de recherche, non revérifié) ; levé à 8 N, l'OS passe par un « trou » |
| D refermée de 3 à 5° en lacet | 0,43 (3°) à 0,57 N·m (5°) | modèle de souplesse sans calage qui retrouve les forces des doigts à 0,16 N près ; doigts moins chargés | dépend de la raideur du vrai bras (30 % plus souple : 0,264 à 3°) et d'une correction à mesurer |
| D au plancher pour la Dex3 | 0,266 mesuré au 1° | seule mesure qui passe, sur la voie ouverte par l'utilisateur | seuil quasi statique ~0,14-0,16 ; il faudrait prendre à 6 N, sous le facteur 2 jusqu'à la pesée |

Le contradicteur : l'essai de couple mesure un fluage ; le banc ne suit pas la séquence de l'OS ; la thèse du plancher
ne survit pas. (Il disait aussi la paume gauche réduite à une ancre au port, ses points sur 2,4 cm « sous un seuil de
2,5 cm » : la relecture l'a démenti, le code de PhysX fait la seconde ancre dès 0,1 mm d'écart.) **Décision : D+ en tête, répétée ; D
refermée de 4° en repli ; D et D+ aussi dans la séquence de l'OS.** Les variantes du prochain W7 :

- « D (séquence OS) » : D telle quelle, levée à 8 N lus puis serrée au port ;
- « D+ » : au port, et dans la séquence de l'OS ;
- « D+ (bis) » : au port, la répétition, le carton posé 3 mm plus loin (PhysX sur CPU est déterministe : une
  répétition à l'identique ne dirait rien) ;
- « D lacet 4° » : au port.

Critères fixés avant l'essai (les variantes ont leur bilan à part, A, B et D ; le choix de la prise de l'essai de 4 m
reste celui de choisir, sur dex3.PRISES seulement) :
- A, celui de l'utilisateur, inchangé : compté ≥ 0,26 N·m (2 × 0,13), le plus petit des deux sens ;
- B, robustesse : seuil quasi statique ≥ 0,26 N·m, le plus petit des deux sens — **bloquant** (décision de
  l'utilisateur du 16 décembre 2026) : une prise n'est retenue pour l'essai de 4 m que si elle passe A et B
  (banc_dex3_prise.critere_b, appliqué par W7 après choisir ; test/test_critere_b.py) ;
- C, mécanisme : D+ : doigts ≥ 4,2 N par main ; lacet : ouverture ≤ 2,5° et doigts ≥ 4,8 N ;
- D, matériel : couple des doigts ≤ 0,45 N·m, aucun refus des garde-fous ;
- E, répétition : D+ et D+ (bis) à ±0,05 N·m.
Si D passe telle quelle (A et B, au port et dans la séquence de l'OS), on la garde. Sinon D+, si elle passe A à E,
y compris dans la séquence de l'OS ;
sinon le lacet, à confirmer. Le plancher n'est rouvert que si D au plancher passe A et B. Une prise qui passe ouvre
l'étape suivante : la prise Dex3 dans l'OS et la scène T1 avec la Dex3 (l'OS ne commande pas encore les doigts dans
l'app de tri), puis l'essai de 4 m.

### 10.5 Les essais GPU

```
bash ~/AXIS-OS/deploy/machine_gpu/lancer_posture.sh --mains dex3 --prise
```

W7 (deux à trois fois la durée du 13/12) : A, A', C, D aux trois serrages, chacune mesurée même penchée et, penchée de 3 à 6°,
redressée puis mesurée ; puis les quatre variantes. Le journal dit pour chaque niveau le compté, le mesuré et le seuil
quasi statique ; le relevé, le frottement de chaque partie et l'ouverture des mains. Vérifier au journal
`enableGPUDynamics False` (PhysX sur CPU : le code des ancres lu est celui-là).

### 10.6 Risques

- **PhysX optimiste** : sur un patch à deux ancres, il prête μ·N·d/2 quelle que soit la vraie répartition (×1,5 à 1,85
  sur un contact étalé) ; une paume ponctuelle sur le vrai robot reprendrait 0,11 à 0,13 N·m (estimé). D+ est prévue
  à ~0,4 N·m sans ce prêt (prévision) ; le seuil quasi statique ne dépend pas de la rampe (son lien avec le vrai
  robot n'est pas vérifié).
- **Le serrage du port réel** : au T1 du 13/12, l'OS a porté à 7,4 N lus (les plafonds des bras l'arrêtaient), là où
  D+ et le lacet tombent dans leur « trou » (0,13 N·m à 7,5 N vrais, 0,28 à 8,5, prévus) : la séquence de l'OS au
  banc vise 10,7 N lus ; un T1 réel pourrait rester en dessous.
- **La marche** : verticale jamais mesurée (~ −0,05 N·m par m/s²) ; un pas retire de la marge au port réel.
- **Le vrai Dex3-1** : kp et pads des bouts inconnus ; l'index de D+ à 0,44 N·m, 90 % des 0,49 annoncés dans le
  même sens pour un réducteur (0,86 pour l'autre ; page Unitree d'après l'agent de recherche, non revérifié) ; les
  capteurs de pression des bouts diraient s'ils appuient.
- **Le μ effectif (0,60)** n'est calé que sur un tirage.

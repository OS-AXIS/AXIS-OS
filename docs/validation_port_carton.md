# Validation — prendre un carton, le porter, l'emporter (2026-09-25)

G1 29 DOF, politique GR00T Whole-Body Control, Isaac Sim 6.1, sur une
instance L4. Reproductible via `sim/validation/test_isaac_w3_gr00t_table.py`.

---

## 1. Résultat

**Le robot prend un carton d'un kilo posé sur une table, le soulève,
recule, fait demi-tour et l'emporte — sans le lâcher, sans tomber, sans
une seule consigne refusée par le garde-fou.**

| Phase | Hauteur du carton | |
|---|---|---|
| Posé sur la table | 0.900 m | |
| Soulevé | **0.95 m** (max) | +5 cm |
| Recul, 68 cm | 0.93 m min | tenu |
| Demi-tour sur place | 0.89 m min | tenu |
| Marche avant, 1.07 m | 0.87 m min | tenu |
| Arrêt | 0.84 m min | tenu |

Distance du carton au bassin : **0.38 m, constante** du soulèvement à
l'arrêt. 901 pas de locomotion, 0 chute, 0 refus.

**Réserve :** le carton glisse lentement — 8 cm en 11 s. La prise est
bonne, pas définitive : sur un long trajet, il finirait par tomber.

---

## 2. Onze essais, sept problèmes, chacun silencieux

| Essai | Symptôme | Cause | Correctif |
|---|---|---|---|
| W1 | tout passe | **mais** la posture « de port » envoyait les bras en arrière | voir §3 |
| W2-1 | plantage | taille du carton changée en cours de simulation | taille fixée à la création |
| W2-2 | mains derrière le bassin | étiquettes anatomiques inversées | posture par cinématique |
| W2-3 | carton tombe d'emblée | placé entre des mains encore ouvertes | scène sur table |
| W3-1 | robot recule de 26 cm | la table poussait sa cuisse | table avancée |
| W3-2 | **mains traversent le carton** | **URDF officiel : mains sans collision** | copie dérivée |
| W3-3 | carton bascule, glisse | poignets trop souples (raideur 4) | poignets raidis |
| W3-4 | carton tombe par le bord | 3 cm d'appui sur la table | plateau fin + pied |
| W3-5 | lâché en marche avant | frottement par défaut | matériau caoutchouc |
| W3-6 | plantage | matériau posé après l'initialisation | posé avant |
| **W3-7** | **tout tient** | | |

---

## 3. Trois découvertes qui dépassent ce test

**Les étiquettes anatomiques de la table de conventions sont fausses**
pour le tangage d'épaule et le coude. Un tangage positif recule le bras ;
un coude positif le déplie. Toute app qui demande une « flexion » obtient
le mouvement opposé. Voir `integration_gr00t_wbc.md` §8. À corriger par un
contrôle systématique en cinématique directe.

**L'URDF officiel du G1 29 DOF n'a aucune collision aux mains.** Les liens
`left_rubber_hand` et `right_rubber_hand` ne sont que des visuels. Tout
utilisateur de ce fichier pour de la manipulation a le même problème. À
signaler à Unitree. Contourné par une copie dérivée, testée pour rester
fidèle à l'original.

**Règle d'Isaac Sim** : tout ce qui touche la physique — ajout ou
suppression d'objet, taille, matériau — se pose **avant**
`world.reset()`. Après, la vue physique est invalidée. Trois plantages
de la même famille (A3, W2, W3).

---

## 4. Ce qui reste pour le Graal complet

- **Serrage plus ferme ou prise contre le torse**, pour supprimer le
  glissement lent.
- **Approche** : le robot part déjà placé devant la table. Il faudra qu'il
  la trouve, s'en approche et se positionne au centimètre.
- **Dépose** sur une autre table.
- **L'app** qui orchestre le tout, pilotée à la voix.
- **Arbitrage des actionneurs** : ici, c'est le script qui commande les
  bras via l'adaptateur de marche. Dans l'OS, l'app devra posséder les
  bras pendant que la marche possède les jambes.

---

## 5. W4 — « Va prendre le carton », sans lui dire où il est

`sim/validation/test_isaac_w4_gr00t_autonome.py`. Le robot ne reçoit **aucune position**.
Le carton est posé sur une table à 90° sur sa gauche, hors de son champ de
vision au départ.

| t | État | |
|---|---|---|
| 0.0 s | CHERCHER | il tourne sur lui-même |
| 3.3 s | APPROCHER | OWL-ViT reconnaît le carton — face avant mesurée à 4 cm près |
| 12.9 s | SAISIR | le carton est entre ses mains : il serre |
| 13.8 s | SOULEVER | |
| 15.0 s | RECULER | prise **vérifiée** avant de partir |
| 17.5 s | TOURNER | demi-tour, carton en main |
| 21.8 s | EMPORTER | |
| 25.0 s | DÉPOSER | au sol, à 2.30 m de la table |
| 27.5 s | FINI | |

0 chute, 0 refus du garde-fou.

**Ce qui relève de l'IA :** la recherche et la localisation (OWL-ViT +
profondeur), l'équilibre et la marche sous charge (GR00T WBC). **Ce qui
reste programmé :** le mouvement des bras — l'app sait *comment* prendre,
la perception lui dit *quand* et *où*. La décision de serrer vient de la
perception, pas d'une seconde fixée d'avance.

### Quatre essais, trois leçons

**La caméra doit regarder là où est l'objet.** Premier essai : rien reconnu
en une minute. La vue enregistrée par la tête du robot a montré le carton
coupé par le haut du cadre : visée reprise des tests où les cartons étaient
au sol, et angle mal calculé (36° vers le bas au lieu de 20°). **Enregistrer
ce que voit le robot** a tranché en un coup d'œil, là où on aurait accusé le
détecteur.

**Sous 0.05 m/s, GR00T WBC ne marche plus : il tient debout.** Des consignes
d'ajustement fin de 2 à 3 cm/s ne font rien bouger. Les petits pas doivent
être francs.

**La règle d'un humain vaut mieux que la précision d'une machine** (règle
de Kenzo). Exiger une immobilité parfaite près d'une table échouait : la
politique de marche ne s'immobilise jamais tout à fait. « Dès que le carton
est entre les mains, on serre » a réussi du premier coup — vérifié avec ce
que le robot sait vraiment : ses mains par ses articulations, le carton par
sa caméra.

### Limites

- **Fin d'approche à l'aveugle** : sous ~0.9 m, l'estimation est figée et
  recalée par la pose du robot, exacte en simulation. Sur le vrai robot, il
  faudra une odométrie.
- **Prise vérifiée** par la position simulée du carton. Sur le vrai robot :
  l'effort mesuré aux épaules.
- **Dépose au sol** par ouverture des bras, pas encore sur une table.
- Tout le déroulé vit dans un script de test, pas encore dans une **app** du
  Play Store : il faut d'abord l'arbitrage des actionneurs entre services et
  la correction des étiquettes anatomiques.

---

## 6. Essai T1 du 5 novembre 2026, 21 h 57 : prise parfaite, glissement au port

Prise parfaite (point de contact au milieu de la face, force estimée 6,46 N
contre 6,5 au juge, ligne des mains à 0,0 cm du centre de gravité), levée ;
puis le carton glisse au port. L'OS le voit (« le carton ne pèse plus sur
les mains (3.5 N, 11.3 au levage) ») et s'arrête proprement, aucun carton au
sol. Rejoué dans `test/test_rejeu_port_t2157.py`
(`test/donnees/t1_prise_20261105_2157.csv`).

### Ce que disent les données

| Constat | Valeur |
|---|---|
| Poids mesuré par l'OS | 10,6 N en haut du levage, 11,1 au plus (vrai : 9,8) |
| Serrage réel (juge) | 6,3 N par main |
| Marge de frottement μ (N_G + N_D) / poids, μ = 0,8 | 0,8 à 0,9 au port |
| Écart des faces mesurées au port | constant à 2 mm près ; chaque face bouge de 5 cm |
| Consigne de la main droite | desserrée de 5 mm au port, jamais resserrée |
| « Contre le torse » | à 3 N, face arrière du carton à 33 cm du bassin, torse attendu à 10 |

- **Les mains ne s'écartent pas** : la marche balance l'ensemble mains et
  carton (± 2,5 cm) ; une face prise seule semble s'écarter, l'écart des
  deux ne bouge pas.
- **La consigne qui change** : le tangage du poignet droit porte 2,0 à
  2,7 N·m, surtout du poids ; à chaque pointe au-delà de son plafond
  (2,5 N·m), `_garder_sous_la_limite` desserre d'un pas : 5 mm, soit ~1 N de
  serrage perdu, pour 0,04 N·m de moins au poignet.
- **La traction** : torse hors d'atteinte, la poussée de 3 N vers le robot
  n'était pas le torse.

### Ce qui change

- **Serrage d'après le poids** (`ReglagesPrise.securite_serrage` = 2,
  `frottement_serrage` = 0,8, `marge_serrage_n` = 1) : en haut du levage, la
  prise confirmée, l'OS serre jusqu'au serrage requis
  `securite × poids / (2 μ)` (le plus grand poids mesuré depuis le levage),
  visé avec 1 N de marge, avant de ramener. Consigne au plus
  `penetration_poids_max_m` = 6 cm dans la face touchée (raideur au contact
  ~300 N/m sur GPU : 15 N demandent ~5 cm). Plafonds de couple inchangés :
  on ne serre plus si une articulation des deux bras est à moins de 0,3 N·m
  du sien. Bloqué sous le requis pendant 3 s : le carton est reposé
  doucement, « trop lourd pour ces mains ». Faces mesurées qui se
  rapprochent de plus de 1 cm : « le carton cède sous le serrage », reposé.
  Au journal : `serrage d'après le poids : G … N, D … N par main pour … N
  de poids (requis …, visé …)`.
- **Ramener** : si le carton ramené ne peut pas toucher le torse, il est
  rapproché en position, sans arrêt sur un effort vers le robot (au journal :
  « (torse hors d'atteinte) »). Torse atteignable : l'arrêt au toucher reste.
- **Port** : la consigne desserrée par un plafond est rendue dès que les
  bras le permettent ; mains écartées de plus de 5 mm de leur serrage (somme
  des deux mains), ou marge de frottement sous 2 : la base s'arrête, on
  resserre ; sans retour en 1 s, à reposer (« serrage perdu au port »).

### Ce que le rejeu prévoit pour le prochain essai

Le serrage, au point de contact 11 cm le long de la main, charge les
poignets (lacet surtout, ~0,15 N·m par newton). Pour ce carton (11,1 N
mesurés), il faut 13,9 N par main : les poignets y seraient à 2,1 N·m en
médiane, 2,6 en pointe, pour un plafond de 2,5. L'OS s'arrêterait vers 13 N
par main (marge 1,9) et **reposerait le carton, « trop lourd pour ces
mains »**, de peu. Les leviers sont des réglages, pas du code :
`frottement_serrage` (le banc : caoutchouc 1,0, carton 0,8 en frottement
dynamique), `securite_serrage`, le poids mesuré par l'OS (13 % au-dessus du
vrai sur cet essai), ou la part du plafond des poignets.

---

## 7. Essai T1 du 6 novembre 2026, 18 h 21 : poids gardé trop haut, carton tordu au retour

Couples fiables, perception, contact et ligne des mains bons (juge : 2 vrais
contacts, 0 manqué, 0 faux). « serrage d'après le poids : G 14.6 N, D 14.4 N
par main pour 11.4 N de poids (requis 14.3, visé 15.3) » ; au port, marge de
frottement 1,58 puis 1,93 malgré le resserrage : à reposer. Le carton n'est
pas tombé. Rejoué dans `test/test_rejeu_port_t1821.py`
(`test/donnees/t1_prise_20261106_1821.csv`).

### Le poids : 11,4 N pour 9,8

- **L'estimation est juste bras immobiles :** les 15 lectures qui suivent la
  confirmation de la prise, en haut du levage, ont une médiane de 9,85 N
  (essai de 21 h 57 : 10,0 N en fin de levage).
- **La référence ne l'était pas :** c'était le plus grand poids lu depuis le
  levage. Elle a gardé 11,44 N, la toute première lecture après la remise à
  zéro de la moyenne glissante à la confirmation, une seule lecture, bruitée.
  Au retour, bras en mouvement et carton tordu, l'estimation a monté
  jusqu'à 11,8 N.
- **Ce qui n'est pas en cause :**
  - le modèle de pesanteur et le poids des avant-bras : résidu de la
    calibration 0,10 N·m au plus, pente 1,00 ; rejoué sur les couples de
    l'essai, le modèle des bras de l'URDF donne 9 à 10 N, torse supposé droit ;
  - le point de contact : le vrai est à 12,4 cm le long de la main (11 dans
    le modèle), 2,5 cm au-dessus de son axe, à la surface de la paume ; le
    prendre change l'estimation de 5 % au plus, et la fait passer sous le
    vrai poids : il reste à 11 cm, réglé sur la force normale (essai de
    16 h 06) ;
  - le frottement vertical, porté à la surface de la paume : sans effet,
    bras immobiles.

**Ce qui change :** le poids est pesé une fois, bras immobiles, en haut du
levage, avant de serrer plus : la médiane d'une fenêtre de
`filtre_force × 3` lectures (`ManipulationService.poids_carton`, au
journal). C'est sur lui que se calculent le serrage requis et la marge de
frottement au port. Le plus grand poids lu ne sert plus qu'au contrôle de
glissement du port (inchangé). Le serrage ne monte plus en levant : il monte
en haut, une fois le carton pesé.

### Le retour : les deux mains ne bougeaient pas comme un seul corps

La cinématique inverse du retour ne tenait que la **position** des points de
contact (tangage et roulis d'épaule, coude). Reconstruites sur les angles
mesurés :
- les paumes ont piqué de ~15° autour de la ligne des mains ;
- la gauche a roulé de ~10° de plus que la droite (l'épaule gauche a roulé de
  −10,5°, la droite de +0,5°) ;
- le carton s'est tordu entre elles : 9,7° de rotation, 4,6 cm de glissement
  à la main gauche, 6 N de serrage perdus du début du retour au port.

**Ce qui change :**
- **Corps rigide :** au retour, chaque main garde son orientation et suit la
  même translation, à `tol_rigide_deg` (1°) et `tol_rigide_m` (1 mm) près,
  par une cinématique inverse de la pose entière sur les articulations que
  la prise commande. Le mode reste en place, objet tenu, pour les gestes
  qui suivent (dépose). Là où il n'arrive pas, le geste est refusé (hors
  d'atteinte), comme avant : l'ancienne cinématique, partie des angles du
  serrage, ferait tourner les mains d'un coup (60° constatés sur le robot
  simulé, dans une descente vers un plateau trop bas).
- **Chemin vérifié d'avance :** étapes de 1 cm, aucune articulation qui
  saute de plus de 0,15 rad d'une étape à l'autre, avant-bras jamais plus
  près du plateau que 3 cm (ni qu'au départ, en haut du levage).
- **Sinon :** on rapproche moins, ou seulement plus haut, ou pas du tout :
  le carton est porté là où le levage l'a laissé (au journal).
- **Dépose et montée au-dessus d'un plateau, objet tenu :** tout le chemin
  est vérifié avant de bouger. La dépose le vérifie par étapes de 2 mm, le
  pas qu'elle commande à chaque tour ; la montée par étapes de 1 cm. Plateau
  hors d'atteinte : l'objet reste tenu là où il est, sans bouger (« dépose
  impossible » ; FAILED/OUT_OF_REACH pour une app).
  - Avant : une descente arrêtée en chemin ne remontait pas forcément. Sur
    le robot simulé, coude en butée, la pose rigide ne se tenait plus là où
    le retour passait.
  - L'interpolation des angles prenait alors le relais : mains tournées de
    30°, carton tombé de 7 cm, retour arrêté par la surveillance (test SDK,
    5 fois sur 6).
  - En corps rigide, les angles ne sont plus jamais interpolés : un geste
    dont la pose ne se tient plus s'arrête au dernier point tenu, et l'OS
    sait où sont les mains.
- **Prix :** les plateaux bas sortent d'atteinte en corps rigide. Sur le
  robot simulé, la limite est vers 70 cm pour un carton tenu à 30 cm du
  bassin, et 75 cm à 41 cm. Les plateaux de la scène T1 sont à 80 cm.
- **Six articulations au moins :** la pose entière d'une main demande six
  articulations commandées, tangage du poignet compris. Un bras à cinq
  (HAL 23 DOF) ne ramène pas le carton.
- **Rejoué :** sur la posture réelle de la fin du levage de l'essai, le
  chemin rigide passe (10,5 cm vers le buste, 5 cm plus haut), mains à
  0,00° de leur orientation de départ. C'est le tangage du poignet qui
  compense : de +0,03 à +0,5 rad.
- **Surveillance :** pendant le retour en corps rigide, le roulis (autour de l'axe avant) et
  le tangage (autour de la ligne des mains) du carton sont estimés sur les
  mains mesurées : rotation moyenne des paumes, et pente de la ligne des
  mains. Au-delà de `rotation_ramener_max_deg` (4°), le geste s'arrête et
  l'on resserre avant de marcher : la base reste arrêtée jusqu'au serrage
  visé, et d'au moins `marge_serrage_n` de plus à chaque main. Les couples
  ne servent pas ici : le couple de basculement passe sous leur bruit.
  Rejouée sur l'essai, cette surveillance aurait arrêté le retour à
  43,66 s, carton tourné de moins de 3°.

### Le port rejoué

Sur le poids pesé (9,85 N), avec le serrage visé gardé par le retour rigide
(13,3 N par main, que les mains ont dépassé pendant l'essai), les baisses de
force du port reprises : marge de frottement 2,13 à 2,16. Essai de 21 h 57,
sur son poids pesé (10,0 N) : les poignets laissent monter le serrage au
requis (12,5 N par main), et la marge reste entre 2,08 et 2,20 pendant tout
le port rejoué.

### À vérifier au prochain essai GPU

- Les lignes du journal :
  - `poids du carton : … N (médiane de 15 lectures …)`, près de 9,8 ;
  - `serrage d'après le poids : …`.
- Au retour, l'une de ces lignes :
  - `carton ramené sans toucher le torse : …`, sans `retour arrêté` ;
  - ou `retour : … porté là où le levage l'a laissé`.
- Sur la vérité du banc, le roulis et le tangage du carton au retour, sous 2°.

## 8. Campagne de cartons variés : la prise hors du seul carton T1

La prise a été mise au point sur un seul carton : celui de la scène T1, 24 ×
20 × 20 cm, ~1 kg, posé toujours sur la même table, à la même place. La
campagne essaie l'OS sur des cartons tirés au hasard, graine fixée, donc
rejouables (`axis_os/testing/cartons.py`, `test/test_campagne_cartons.py`).

### Ce qui est tiré, et comment c'est essayé

- **Cartons** : largeur 15 à 35 cm, profondeur 15 à 30, hauteur 10 à 30,
  masse 0,2 à 2,5 kg, frottement des mains sur leurs faces 0,5 à 1,2, lacet
  de −45 à 45°, retrait de 0 à 25 cm depuis le bord de la table (dans et
  hors de portée), décalage le long du bord.
- **Hors des moyens, exprès** : un carton sur dix trop large (45 à 60 cm),
  un sur dix trop lourd (3 à 5 kg).
- **Rejouable ailleurs** : le tirage ne dépend que de
  `random.Random(graine).random()` ; le banc Isaac tire les mêmes cartons
  (`lancer_t1.sh --cartons-varies N`, graine au journal).
- **Comme sur le banc T1** : approche face à la table à la distance de
  prise de l'OS (erreur de navigation de ±2 cm et ±3° comprise), bras ouverts
  pour ce carton, insertion, prise, port, dépose sur la table. Les couples
  estimés portent le bruit, le biais et le gain du banc (`BruitCouples`).
- **Ce qui ne doit jamais arriver** (vérité du robot simulé), sinon le test
  échoue :
  - carton tombé, ou lâché à plus de 3 cm de haut ;
  - écrasé : consigne de serrage au-delà de ses bornes, ou contact vu trop
    tard (main à plus de `tol_face_contact_m` dans la face) ;
  - couple vrai au-delà du plafond de l'OS (à l'erreur d'estimation du banc
    près) ou de la limite matérielle ;
  - prise confirmée les mains vides ;
  - carton perdu sans que l'OS le voie.
- **Chaque refus a une raison claire**, d'une catégorie connue.

### Ce qu'elle a trouvé, et ce qui est corrigé

- **Bras ouverts qui heurtent le carton à l'insertion** : la pré-saisie fixe
  (`roulis_presaisie`, réglée sur le carton T1) ne laisse que 27 cm entre
  les paumes. Tout carton plus large vu de face était heurté, plafonds de
  couple dépassés de 1 à 2 N·m.
  - `presaisir(objet)` ouvre juste assez : largeur vue de face plus
    `jeu_ouverture_m` de chaque côté, au plus `roulis_presaisie_max` (45 cm
    libres), les mains gardées à la même hauteur.
  - Un carton trop large même ouvert en grand est refusé d'avance
    (`distance_de_prise` : « trop large pour les mains »).
  - L'app de tri ne s'en sert que si on le lui demande
    (`ConfigFacade.presaisie_ajustee`, activé par la campagne GPU) : le tri
    T1 ne change pas.
- **Fond du carton porté** : les repères des mains le donnaient de 2 cm trop
  haut (carton de 13 cm enfoncé dans la table à la dépose) à 3 cm trop bas
  (carton de 30 cm « déjà sous le plateau », pas reposé sur sa table). Il est
  maintenant estimé aux points de contact, moins leur hauteur au-dessus du
  centre du carton à la prise ; les cibles de la descente et de la montée en
  tiennent compte. La dépose est exacte à quelques millimètres.
- **Carton resté sur la table** : un carton de 1,8 kg à peine tenu par le
  serrage de prise y restait, les mains glissant de 3,8 cm le long de ses
  faces ; l'OS confirmait la prise, pesait 0,2 N et partait avec. Pesé sous
  `poids_min_n` (1 N), il est reposé : « ne pèse pas sur les mains ».
- **Levage sans fin** : avec les couples bruités du banc, le délai qui juge
  « trop lourd » repartait à chaque avance aussitôt défaite par le
  garde-plafond. Il ne repart plus que sur un vrai progrès.
- **Charge plafonnée** (`masse_max_kg`, 1,2 kg) : un carton pesé au-delà est
  reposé dès la pesée, en haut du levage d'essai (4 cm), avant d'être serré
  plus ou porté : « trop lourd : X kg pesés, au plus 1.2 kg ». La masse ne
  se connaît qu'en pesant, donc qu'une fois le carton soulevé de ces 4 cm.
  - **Pesée tarée** : le plafond est jugé sur la hausse des couples depuis
    le zéro d'avant la fermeture, où leur biais s'annule, calibré ou non.
  - **Pourquoi** : sans calibration des couples, leur biais (0,5 N·m au
    plus par articulation) faisait peser un carton de 1 kg de 0,77 à
    1,23 kg ; taré, de 0,92 à 1,05 kg (16 tirages du bruit du banc). Pesé à
    1,23 kg, le carton T1 lui-même était refusé (`test_force_main` §6).
- **Dépose : mains ouvertes sur place, jamais en remontant** (voir plus bas,
  « Dépose à la limite de portée »).
- **Robot simulé**, pour que ces cas existent :
  - masse et frottement propres à chaque carton ;
  - glissement quand le frottement ne porte plus le poids ;
  - carton porté à l'équilibre des forces des deux mains (au milieu des mains
    mesurées, un carton tourné de 10° tombait au retour) ;
  - faces bornées à leur rectangle, tables en option ;
  - carton accroché là où les mains l'ont serré.

### Ce que montre le rapport (graine 20261118)

- **Tirés dans toutes leurs plages à la fois, presque aucun carton n'est
  pris** : 0 déposé sur 120, 2 reposés, 118 refusés. Hors de portée : 90 ;
  trop large : 23 ; trop lourd ou trop glissant pour le serrage de prise :
  5. Aucun cas interdit.
- **Un paramètre à la fois autour du carton T1** (balayage du test), la
  prise réussit :
  - largeur de 15 à 30 cm ;
  - profondeur de 15 à 30 cm ;
  - hauteur de 13 à 25 cm ;
  - masse jusqu'à ~1 kg ;
  - frottement dès 0,6 ;
  - lacet jusqu'à 12° (la scène T1 tire ±12°) ;
  - retrait du bord de 5 cm au plus.
- **Ses limites, raisons comprises** :
  - carton de 10 cm de haut : avant-bras trop près du plateau ;
  - dès 1,2 kg : trop lourd pour les poignets du G1 (plafonds de 5 N·m) ;
  - μ = 0,5 : il ne suit pas le levage ;
  - lacet de 13 à 20° : pris et porté, mais posé sur la table, les mains ne
    s'ouvrent plus sur place autour de lui (5 cm de jeu de chaque côté, bras
    tendus) : dépose refusée, carton reposé à sa place ;
  - lacet de 30° et plus : hors de portée, le robot abordant la table de face ;
  - à 20 cm du bord de la table : hors de portée à toute distance.

### Les réglages choisis sur le carton T1

| Réglage | Sur la campagne | Verdict |
|---|---|---|
| `frottement_serrage` 0,8 | Cartons à μ 0,5 et 0,6 portés avec une marge vraie de 1,38 à 1,46, l'OS en croyant 1,74 à 2,30 ; garantie au serrage requis : 2 × μ / 0,8, soit 1,25 à μ 0,5 | **Réglé pour T1** (μ ≥ 0,8). À 0,5, la marge vraie ne descend plus sous 2,04, mais les mains ne portent plus que ~0,6 kg : le carton T1 lui-même devient trop lourd. **Proposition** : mesurer le frottement caoutchouc/carton du site ; le garder à 0,8 pour les cartons T1 (μ = 1 au banc), le descendre à la mesure pour tout autre carton. Inchangé ici. |
| `rotation_ramener_max_deg` 4° | Rotation estimée au retour : 1,1° au plus sur la campagne, 3,3° sur une grille d'essai jusqu'à 1,2 kg. Un carton de 1,39 kg, aux plafonds de couple, l'a dépassée (4,7° estimés) sans tourner : retour arrêté à tort, mais au-delà de ce que les mains portent | **Tient**. Inchangé. |
| `penetration_poids_max_m` 6 cm | Jamais atteinte : avance de 3,4 cm au plus sur la campagne, 5,2 sur un balayage d'essai aux couples bruités ; ce sont les plafonds de couple qui limitent d'abord | **Tient**. Inchangé. |
| Seuils de contact (`force_contact_n`, `sigmas_contact`, `hausse_contact_nm`) | Contact vu la main 0,8 à 1,2 cm dans la face (au plus 1,5) quels que soient taille, masse et lacet, bruit du banc compris ; aucun refus de contact | **Tiennent**. Inchangés. |
| `roulis_presaisie` 0,32 | 27 cm entre les paumes : tout carton plus large était heurté | **Réglé pour T1** : corrigé, pré-saisie à la largeur du carton (voir plus haut). |
| `masse_max_kg` 1,0 | C'est la masse du carton T1 ; les mains portent jusqu'à ~1,2 kg | **Réglé pour T1** : passé à 1,2 kg, la charge que les mains portent (tolérance de la ligne des mains au centre de gravité : 1,45 cm au lieu de 1,7). Au-delà, reposé dès la pesée. |
| `force_serrage_n` 8 N | 8 ou 12 N ne changent rien : le serrage de prise est borné par `penetration_max_m` (2 cm, ~9 N avec les bras du G1) | **Proposition** : au second essai d'un carton qui n'a pas suivi, serrer jusqu'à la borne d'après le poids. Inchangé ici. |

### Ce qui reste

- **Aborder le carton dans l'axe de ses faces** (cap de prise tourné de son
  lacet) : c'est ce qui ferait passer les lacets de 30° et plus.
- **L'app de tri suppose un seul carton** : réglage de taille unique, et
  perception qui ajuste une boîte de cette taille. La campagne GPU lui donne
  la vraie taille de chaque carton posé ; il faudrait qu'elle la perçoive.
- **Plateaux bas** : à atteindre en pliant le corps (taille, genoux), pas en
  inclinant les mains.
- **La repose à sa place** (`poser()` sans plateau, après une dépose
  refusée) peut encore rouvrir les roulis si les mains ne s'ouvrent pas sur
  place (carton tourné de 13° et plus) : il est alors sur sa table, et les
  mains remontent de 0,4 cm en s'ouvrant.
- **Ouvrir sur place autour d'un carton tourné** : 5 cm de jeu de chaque côté
  ne passent plus dès ~13°, bras tendus. Un jeu plus petit passe (1 cm à 20°)
  et suffirait à le lâcher, si le retrait des mains qui suit est vérifié.
- **La campagne ne calibre pas les biais des couples**, le banc si : la
  pesée qui règle le serrage garde ce biais. Un carton T1 de 16 cm, pesé
  1,25 kg, y est refusé « trop lourd pour ces mains ».
- **Campagne GPU, après le premier tri réussi** :
  `bash lancer_t1.sh 3600 10 --cartons-varies 40`. Bilan par plage et
  raisons en fin d'essai, détail dans `videos/t1_campagne_cartons.json`.

### Dépose à la limite de portée : jamais lâchée en remontant

Avant, un carton de 20 cm (mains idéales) était posé jusqu'à un plateau de
71 cm, mais à 71 cm les mains ne pouvaient pas s'ouvrir sur place.
- **Le repli d'`_ouvrir`** : il rouvre les roulis de 0,3 rad, et les mains
  remontent de 2,4 cm en s'ouvrant. Le carton était lâché 3,4 cm au-dessus
  du plateau.
- **Antérieur à la campagne** : elle ne pose que sur la table de prise, et ne
  l'a pas vu.

Désormais (`test_depose_limite_portee.py`) :
- **Avant de descendre**, le chemin est vérifié, et aussi l'ouverture sur
  place des mains en bas.
  - **À quelques mm près** : `_ouvrir` part des mains mesurées, qui cèdent
    sous la charge de 3 à 5 mm, et l'ouverture d'un carton tourné en
    dépend : à 12°, elle passe 4 mm plus près du robot, pas à la consigne.
  - **Refus seulement si aucune de ces places ne la permet**, sinon le tri T1
    (±12°) perdrait des déposes.
  - **Après un refus**, l'objet reste tenu, rien ne bouge (place() :
    FAILED/OUT_OF_REACH).
- **En bas, là où sont les mains**, l'ouverture est vérifiée de nouveau.
  Impossible, l'objet n'est pas lâché : il est remonté, tenu (« vu en
  bas »).
- **Plateau par plateau**, pour ce carton :
  - jusqu'à 70,75 cm, refusé, chemin hors d'atteinte ;
  - de 71 à 71,25 cm, refusé avant de descendre ;
  - de 71,5 à 71,75 cm, descendu puis remonté, tenu ;
  - dès 72 cm, posé à 3 mm du plateau.

## 9. Portée : se rapprocher, se pencher, et ce qui reste

La campagne (§8) refusait 90 cartons sur 120 « hors de portée ». Cette étape
cherche ce qui les en empêche, et ce qu'on peut gagner sans rien affaiblir.

### Pourquoi « hors de portée » (rapport de campagne)

Chaque refus dit maintenant sa cause.
- **Longueur des bras** : sans la règle du bord de la table, jusqu'à quelle
  distance les mains atteignent-elles le milieu des faces ? De la plus
  longue au robot au plus près permis, l'écart est ce qui manque.
- **Lacet** : la distance de prise se calcule de face ; une face du carton
  tourné est plus loin qu'une main n'atteint.

Sur la graine 20261118, avec le robot à 21 cm du bord au plus près :
- 28 refus par la longueur des bras, il manque de 2 à 11 cm (médiane 5),
  et 6 cartons hors d'atteinte à toute distance (des cartons bas, que la
  garde des avant-bras refuse) ;
- 36 refus par le lacet (cartons tournés de 5 à 44°).

**Correction** : le premier rapport disait « il manque de 5 à 18 cm,
médiane 13 ». C'était faux : l'écart partait de la distance de prise la plus
COURTE qui convenait, pas de la plus longue. Il surestimait le manque de
7 cm en médiane.

### Se rapprocher : pieds contre la table, tant que la garde des avant-bras tient

- **`bord_min_m` : 15 → 10 cm.** La pointe des pieds du G1 debout est à
  9,9 cm devant le bassin (URDF), et `test_equilibre.py` vérifie que le bord
  n'est jamais plus près.
- **Découvert en chemin** : la règle du bord portait sur les repères des
  mains, 11 cm en deçà du point de contact des mains du G1
  (`distance_ideale`). Le bassin restait donc à 21 cm du vrai bord au plus
  près (26 avant), et les pieds à 11 cm de la table.
- **Seconde décision de revue : « ce qui reste des 11 cm, tant que la garde
  des avant-bras au-dessus du plateau est tenue (3 cm) ».** `distance_ideale`
  procède en deux paliers :
  1. **D'abord la distance de toujours**, règle d'avant inchangée : les
     cartons déjà pris le sont à la même distance (vérifié sur 288 cas : les
     130 distances d'avant sont identiques, 60 cas de plus sont atteints).
  2. **Seulement si les bras n'y arrivent pas** : jusqu'à `bord_min_m` du
     vrai bord (pieds contre la table). La garde des avant-bras se juge au
     vrai bord, dans la posture de l'approche ET dans celle de la prise (les
     points de contact au milieu des faces, la main comprise) : l'approche ne
     choisit jamais une distance que la prise refuserait
     (`test_rapprochement.py`).
- **Pourquoi deux paliers** : jugée partout au vrai bord, la règle
  rapprochait aussi les cartons déjà pris. Un carton T1 tourné de 10°, pris
  jusque-là à 43 cm, l'était à 36 cm, et sa dépose ne trouvait plus de
  chemin (balayage autour du carton T1).
- **Garde des avant-bras au retour** : elle supposait la table à
  `bord_min_m`, et refusait des retours où la table était bien plus loin.
  Elle prend désormais le vrai bord s'il est plus près que 15 cm (l'ancien
  bord supposé), sinon 15 cm : jamais moins prudente qu'avant.
- **Trouvé par la campagne une fois plus près** : un carton de 1,4 kg,
  saisi bras tendus, n'avait pas quitté la table. Le biais des couples
  faisait lire 1,7 N à la pesée (0,0 N tarée) : prise confirmée, carton
  serré pour 1,7 N, glissé au retour, tombé.
  - **Correction** : « ne pèse pas sur les mains » se juge désormais sur la
    plus petite des deux pesées.
- **Trouvé par la campagne pieds contre la table** : sur un carton (n° 8), la
  consigne de serrage comptée (`_delta`) dépassait sa borne de 5 µm, alors
  que la main restait 0,25 µm avant la sienne. La cinématique inverse
  s'arrête à 20 µm près par pas, et la somme des pas demandés dérivait.
  - **Correction** : chaque pas du serrage est désormais borné aussi par la
    consigne comptée. C'est plus strict, jamais moins.

### Se pencher : la consigne de posture de la marche

Le G1 29 DOF penche son torse par le tangage de la taille. La marche GR00T WBC
prend une consigne d'orientation du torse et de hauteur du bassin.

**Service de marche** (`LocomotionService.posture`) :
- **Pour l'OS seulement** : ni le SDK ni le pont des apps n'y mènent.
- **Bornes** (`BornesPosture`) : torse penché de 0 à 0,35 rad, bassin
  abaissé de 0 à 10 cm, appliqués peu à peu (0,2 rad/s, 5 cm/s). Le domaine
  d'entraînement de la politique n'est pas documenté : valeurs prudentes, à
  confirmer sur GPU.
- **Refus** :
  - robot qui marche ;
  - gardien de proximité qui arrête le robot (personne ou obstacle
    inexpliqué trop près, ou pas de balayage) ; seul le retour vers la
    posture droite reste permis, puisqu'il éloigne le torse de ce qui est
    devant ;
  - centre de masse à moins de 2 cm du bord de l'appui des pieds.
- **La marge est écrite dans la réponse**, par exemple « centre de masse à
  +6,9 cm devant le bassin, 2,5 cm dans l'appui des pieds ».
- **Une personne qui arrive en cours de route fige la penche.** Penché, le
  robot ne marche pas.

**Équilibre** (`axis_os/services/locomotion/equilibre.py`) :
- **Modèle** : centre de masse du robot entier, de l'URDF, au-dessus du
  polygone d'appui des pieds (talons et pointes).
- **Statique et prudent** : bassin de niveau, sans recul des hanches.
- **Robot debout** : 33,3 kg, marge 6,9 cm.

**Manipulation** :
- **`plan_penche(objet)`** cherche le plus petit tangage qui permet aux bras
  d'atteindre le carton et que la marche accepte, bras à la prise, avec un
  carton de 1,2 kg aux mains (on ne le pèse qu'une fois soulevé).
- **`changer_tangage(t)`**, carton tenu, penche ou redresse le torse sans que
  le carton bouge : chemin vérifié d'avance, puis les bras suivent la taille
  mesurée. Le carton reste en place à quelques millimètres près (au plus 5,
  test).

**Ce que ça donne** (carton T1, robot pieds contre la table) :
- **Debout**, le carton est atteint jusqu'à 31 cm du bord (21 cm avant le
  rapprochement).
- **Centre de masse** : c'est lui qui limite vite. Avec 1,2 kg aux mains
  bras tendus, 3° suffisent à 32 et 33 cm ; à 34 cm il en faudrait 6°, et le
  centre de masse passerait à moins de 2 cm du bord de l'appui.
- **Plafonds des poignets** : bras ainsi tendus, ce sont eux qui limitent
  ensuite le serrage d'un carton de 1 kg (« trop lourd pour ces mains »).
- **Bilan** : la penche marche et reste sûre, mais elle n'apporte qu'un ou
  deux centimètres sous la règle d'équilibre actuelle.
- **Ce qui l'élargirait** : savoir comment la politique GR00T WBC compense
  (recul des hanches), à mesurer sur GPU avant de l'accorder au modèle.

### Banc GPU de la posture (`lancer_posture.sh`)

Décision de revue : l'app de tri T1 ne se penche pas tant que ce banc n'est
pas passé ; la marge d'équilibre reste à 2 cm jusque-là.

- **Ce qu'il fait** (`sim/validation/test_isaac_w5_gr00t_posture.py`, logique
  dans `banc_posture.py`) : G1 29 DOF et GR00T WBC dans Isaac Sim, robot
  immobile, bras en posture de port. Trois séries de paliers, par la consigne
  de l'OS (`LocomotionService.posture`, ses bornes et son modèle
  d'équilibre) :
  - torse de 0,05 à 0,35 rad ;
  - bassin de 2,5 à 10 cm ;
  - les deux ensemble.
  D'abord sans carton, puis avec un carton de `masse_max_kg` (1,2 kg) serré
  entre les mains, compté dans le bilan d'équilibre. Chaque palier, une fois
  atteint, est tenu 2 s.
- **Relevé par palier** (`posture.csv`) :
  - accepté ou refusé par l'OS, marge d'équilibre prévue ;
  - tangage mesuré de la taille ;
  - inclinaison et vitesse angulaire du bassin (centrale inertielle) ;
  - glissement des pieds (vérité de la simulation, pour le banc seul) ;
  - carton tenu ou non.
- **Arrêt au premier signe de perte d'équilibre** : bassin incliné de plus
  de 10° depuis le début de la série, vitesse angulaire au-delà de
  0,6 rad/s, ou pied glissé de plus de 1 cm. La série s'arrête, et le
  robot revient droit. Ces seuils sont un point de départ, à revoir sur le
  premier relevé.
- **Passé si** aucun signe sur un palier que l'OS accepte, sans chute, sans
  consigne refusée par le garde-fou, le carton toujours tenu, le robot
  droit à la fin. Un palier que l'OS refuse n'est pas un échec : le modèle
  est prudent.
- **Ce que le modèle prévoit déjà** (essai à vide du script) : torse jusqu'à
  0,35 rad et bassin jusqu'à 10 cm acceptés, même avec 1,2 kg aux mains
  (marge 2,9 cm) ; les deux ensemble, refusés au-delà de 0,25 rad et 7 cm
  avec le carton (marge 1,5 cm), 0,30 rad et 9 cm sans.
- **Vérifié sans GPU** (`test_banc_posture.py`) :
  - les paliers, les signes, le relevé et le verdict ;
  - le script ne commande la posture que par l'OS, jamais l'adaptateur
    directement ;
  - l'app de tri et la scène T1 n'appellent ni `plan_penche`, ni
    `changer_tangage`, ni la consigne de posture.

### Étude : tirer le carton vers le bord (pas de code)

Pour un carton trop loin, l'amener à portée avant de le prendre : une main sur
sa face du dessus, ou derrière lui.

- **Main derrière lui (face arrière)** : il faudrait atteindre plus loin que
  pour le prendre (face arrière : centre + demi-profondeur). Ne règle rien
  pour les cartons trop loin.
- **Main sur le dessus, appuyer et tirer** : la main caoutchouc entraîne le
  carton par frottement si μ_main N > μ_table (m g + N).
  - **Force** : avec μ_main ≈ 1 et μ_table ≈ 0,4, il faut N > 0,67 m g,
    soit 6,5 N pour 1 kg. Les poignets la donnent même bras tendus (5 N·m
    sur ~15 cm : ~30 N).
  - **Basculement** : tiré par le dessus, le carton bascule autour de son
    arête avant si μ_table h > p / 2. Pour 30 cm de haut et 20 de
    profondeur, 0,12 > 0,10 : il bascule. Les cartons hauts et peu profonds
    sont exclus, ou tirés plus bas.
  - **Écrasement** : appuyer sur le dessus d'un carton chargé ; N borné et
    mesuré (couples), comme le serrage.
  - **Savoir qu'il a suivi** : la main peut glisser sur le dessus. La
    perception doit revoir la boîte après chaque traction (boîte ajustée,
    banc P2), et la force horizontale mesurée retomber quand la main
    glisse.
  - **Sûreté** : exemption du gardien étendue au chemin du carton, couples
    plafonnés, arrêt sur basculement vu (inclinaison du dessus) ou sur
    glissement.
- **Gain attendu** : les cartons de 15 à 25 cm du bord (40 sur 120 dans la
  campagne) ramenés à ~5 cm, là où la prise marche ; mais 36 cartons sont
  aussi tournés, qu'il faudrait d'abord aborder dans l'axe de leurs faces.
- **Recommandation** : d'abord aborder dans l'axe des faces (plus de gain,
  moins de risque) ; puis un prototype de traction sur le banc GPU
  (frottements et basculement de PhysX), avec perception de la boîte
  après chaque traction.

### Avant / après (graine 20261118, banc T1 du robot simulé léger)

| | Avant (main, ef95280) | Se rapprocher de 5 cm, se pencher (#33) | Pieds contre la table |
|---|---|---|---|
| 120 cartons tirés : déposés / reposés / refusés | 0 / 2 / 118 | 0 / 8 / 112 | 0 / 8 / 112 |
| Hors de portée | 90 | 65 (28 longueur des bras, 36 lacet, 1 autre) | 45 (44 lacet, 1 autre) |
| … dont longueur des bras | — | 28 (il manque 2 à 11 cm ; 6 à toute distance) | **0** |
| Trop large | 23 | 28 | 38 |
| Trop lourd ou trop glissant pour le serrage de prise | 5 | 12 | 11 |
| Avant-bras trop près du plateau | (comptés hors de portée) | 8 | 19 (14 à l'approche, 5 à la prise) |
| Balayage, carton T1 loin du bord | à 20 cm, hors de portée | à 20 cm, pris, « trop lourd pour ces mains » | à 25 et 30 cm, pris puis reposés (plafonds des poignets ; serrage perdu au port) |
| Penchés | — | 4 (2,9 à 5,7°), refusés ensuite | 1 (2,9°), trop large |
| Cas interdits (tombé, écrasé, plafond, à vide) | 0 | 0 | 0 |

- **Le gain du rapprochement** : plus aucun refus pour la longueur des
  bras (28 → 0), et le carton T1 est saisi jusqu'à 30 cm du bord (20 avant),
  puis reposé.
- **Aucun carton de plus n'est déposé.** Les cartons désormais atteints
  butent sur la suite :
  - largeur (+10 : trop larges, ils n'étaient pas atteints) ;
  - garde des avant-bras (+11, dont 4 refus à la prise, avec l'erreur de
    navigation) ;
  - lacet (+8) ;
  - et, bras tendus, plafonds des poignets et glissement au port.
- **Ce qui ferait gagner** :
  - aborder le carton dans l'axe de ses faces (44 refus) : la PR suivante ;
  - le tirer vers le bord (étude ci-dessus) ;
  - une politique qui recule les hanches en se penchant, mesurée sur GPU
    (banc ci-dessus).

## 10. Planificateur de prise : où se placer, face à quelle paire de faces

Décision de revue de la PR #34 : 44 cartons de la campagne étaient refusés
« carton tourné, abordé de face ». Au lieu d'aborder seulement dans l'axe
des faces, le robot planifie sa prise. Il choisit la paire de faces à
serrer et l'endroit d'où le faire, et vérifie tout sans bouger.

### Ce qu'il fait

`axis_os/services/manipulation/planificateur.py` et
`ManipulationService.planifier_prise`. En entrée : la boîte estimée (ses 8
coins, repère de la pièce) et le bord de la table qui la porte.

1. **Candidates.** Chacune des deux paires de faces verticales opposées,
   le robot face à elle, du côté de la table. Pour chaque paire, des
   positions du bassin de 2 en 2 cm : de 30 à 62 cm du centre de la boîte
   le long du cap, et jusqu'à 8 cm de part et d'autre en travers. Cela
   fait 153 positions par paire, 306 en tout.
2. **Contrôles, sans bouger** (`evaluer_prise`). Ce sont ceux de la prise,
   à leurs seuils : aucun seuil nouveau. Ils vont du moins cher au plus
   cher, et le premier refus arrête :
   - **pieds** derrière le bord de la table, erreur d'approche de la marche
     comprise, bord vu en biais (plus bas) ;
   - **largeur** : entre les paumes ouvertes en grand, avec le jeu de
     chaque côté ;
   - **portée** : mains ouvertes, au contact et au-delà, comme la prise les
     planifie ;
   - **garde des avant-bras** à 3 cm au-dessus du plateau ;
   - **ligne des mains** par le centre de gravité ;
   - **couples des bras** pour le serrage que demande le poids estimé.
     Le poids estimé est celui de `masse_max_kg`, 1,2 kg : le carton n'est
     pesé qu'une fois soulevé. Couple prévu : gravité des bras plus Jᵀ·F,
     contre le plafond de chaque articulation, poignets compris ;
   - **équilibre**, le carton aux mains (marge de 2 cm) ;
   - **chemins**, pour les 4 meilleures seulement, jusqu'à ce que l'une
     passe : levage, retour vers le buste et dépose à sa place, en corps
     rigide, chemins et ouverture des mains en bas vérifiés comme la prise
     les ferait. L'état du service est posé, puis rendu. Le test vérifie
     que rien n'a bougé : base, bras, état de la prise.
3. **Score.** C'est la plus faible des marges, chacune rapportée à son
   propre seuil : 0 au seuil, négative si refusée. La retenue est celle qui
   passe tout, chemins compris, au meilleur score. Son explication donne
   ses deux marges les plus faibles.
4. **Refus.** Si aucune ne passe, la raison est celle de la meilleure :
   celle qui va le plus loin dans les contrôles. Exemple tiré de la
   campagne : « même la meilleure prise : trop lourd pour ces mains, là où
   il est : poignet (tangage) gauche à 2.60 N·m pour 2.50 (serrage de
   15.7 N par main pour 1.2 kg estimés) ».
5. **Exécution.** Le robot va à la pose retenue, face à la paire, puis
   prend comme avant. `prendre` refait tous ses contrôles sur place, à la
   pose atteinte. Rien n'est affaibli : JointSafetyGuard, gardien de
   proximité, VLAService, plafonds de couple, contrôles de prise. Le
   planificateur ne fait que refuser plus tôt, ou choisir mieux.
6. **Journal et vue plongeante.** Une ligne par plan : le nombre de
   candidates, combien passent, les refus par contrôle, et la retenue avec
   ses marges les plus faibles. `planificateur.dessiner` trace la vue
   plongeante : candidates vertes si elles passent, rouges sinon, la
   retenue cerclée avec son cap.

![Le carton T1 tourné de 20° : 306 candidates, 16 passent, la retenue cerclée, face au carton](images/planificateur_carton_tourne.png)

Le carton T1 tourné de 20°. Paire 0 (24 cm entre les mains), cap +20°.
Marges les plus faibles : poignet droit à 2,19 N·m pour 2,50, avant-bras à
3,5 cm du plateau. Les candidates de l'autre paire (à gauche) mettraient
les pieds au-delà du bord.

![Un carton de 33 cm : aucune candidate ne passe, la raison de la meilleure](images/planificateur_refus.png)

Un carton de 33 cm de large : aucune candidate ne passe. La meilleure va
jusqu'aux chemins : ses mains ne s'ouvriraient pas pour la dépose.

### `pick()` du SDK (API 1.4.0)

Les apps ne voient que `pick()`, qui choisit mieux. Le planificateur entre
en jeu quand la carte de navigation du site connaît la table sous l'objet :
un obstacle qui le contient et déclare sa hauteur (`zmax`). Il suffit du
plateau, ou du plateau plus la hauteur de chargement, comme le gardien de
proximité le veut. `pick()` planifie alors, sans bouger :
- si la pose du robot passe, il prend d'ici, comme avant ;
- sinon, rien ne bouge. Il rend `OUT_OF_REACH` avec la pose d'où la prise
  est possible (« y aller par go_to, puis pick »), ou, si aucune ne passe,
  la raison de la meilleure.

Sans la table dans la carte, `pick()` fait comme avant. `pick()` ne fait
pas marcher le robot jusqu'à la pose. La prise suppose le robot à 2 cm et
3° près de sa pose, alors que `go_to` s'arrête à 8 cm et 0,1 rad. Il y
faut un accostage, comme celui de l'app de tri (question ouverte,
ci-dessous).

### Trouvé en route, corrigé côté sûreté

- **Pieds au-delà du bord.** Sur la campagne, 5 approches sur 94 posaient
  un pied 0,7 à 1,8 cm au-delà du bord de la table. La règle du bord (#34)
  ne gardait qu'1 mm, alors que la marche arrive à ±2 cm et ±3° de la pose
  visée. Sur le vrai robot, la pointe du pied aurait heurté la table.
  - La règle compte maintenant cette erreur d'approche
    (`ReglagesPrise.erreur_approche_m` 2 cm, `erreur_cap_rad` 3°).
  - Elle compte aussi le bord vu en biais : les pieds avancent de 9,9 cm
    vers un bord de face, de 14,4 cm à 20° et de 16,1 cm à 30° (talons et
    pointes de l'URDF).
  - Au plus près, le bassin s'arrête à 12,8 cm du bord au lieu de 10.
  - Deux tests suivent, même intention, plus stricts. `test_rapprochement`
    compte cette erreur dans sa limite (12,8 cm). `test_pencher` fait les
    mêmes vérifications 3 cm plus près : penché à 29 cm (32 avant),
    refusé pour l'équilibre à 32 (35 avant).
  - La campagne compte un nouveau cas interdit, « pied au-delà du bord de
    la table ».
- **Pesée faussée (n° 106).** Le carton n'avait pas vraiment quitté la
  table : la pesée l'a trouvé bien plus léger qu'au levage. Le serrage,
  réglé d'après elle, était trop faible, et le carton est tombé au port.
  La pesée ne vérifiait que le poids minimal et le maximal. Elle repose
  maintenant le carton si le poids sur les mains tombe sous 40 % de celui
  du levage. C'est le seuil que la surveillance du port applique déjà
  (`part_poids_min`).
- **Repose après une dépose impossible (n° 1005, carton de 33 cm).** Le
  planificateur avait vérifié la dépose depuis la pose prévue. Arrivé à
  ±2 cm près, le robot l'a trouvée impossible et a reposé le carton. Cette
  repose passe par une interpolation des angles des bras (POSE), qui a
  relâché le serrage en chemin : le carton est tombé. Pour cette PR,
  l'essai de dépose du planificateur compte les mains serrées au plus
  (`penetration_max_m` plus `penetration_poids_max_m`) : il refuse les
  prises dont la dépose serait juste. Coût : quelques cartons que la
  dépose fidèle aurait pris (le n° 2, le carton de 13 cm de haut du
  balayage). La vraie correction est une repose sûre, en corps rigide puis
  en desserrant vers l'ouverture. Elle touche une faiblesse antérieure au
  planificateur : elle est proposée à part.

### Avant / après (graine 20261118, banc T1 du robot simulé léger)

`python -m axis_os.testing.cartons 20261118 120` : les mêmes cartons, sans
puis avec le planificateur. Les deux colonnes viennent de cette branche :
règle des pieds avec l'erreur d'approche, et pesée corrigée. Sur main
(#34) : 0 déposé, 8 reposés, 112 refusés.

**Les impossibles par construction, à part.** Chaque carton est classé une
fois, quelle que soit la façon de le prendre, par les contrôles de la
prise faits sans bouger (`impossible_par_construction`). Il reçoit la
première de ces raisons :
- **trop lourd** : au-delà de `masse_max_kg` (1,2 kg), la charge pour
  laquelle la prise est vérifiée ;
- **trop large** : aucune paire de faces ne tient entre les mains ouvertes
  en grand (35 cm au plus, jeu compris), alors que l'une serait à portée
  si le carton n'était pas plus large ;
- **hors de toute portée** : même ramené à cette largeur, robot debout,
  pieds contre la table (erreur d'approche comprise), d'aucune position
  les mains n'atteignent le milieu des faces d'une paire.

Sur 120 cartons, 87 sont impossibles par construction : 79 trop lourds,
1 trop large, 7 hors de toute portée. Aucun n'est déposé, ni avant ni
après. Les trop lourds sont si nombreux parce que le tirage des masses
(jusqu'à 2,5 kg, et 3 à 5 kg exprès) date d'avant `masse_max_kg` à 1,2 kg.

| | Sans planificateur | Avec le planificateur |
|---|---|---|
| **33 cartons faisables : déposés / reposés / refusés** | 1 / 6 / 26 : **3 %** | 6 / 3 / 24 : **18 %** |
| … leurs refus et reposes | hors de portée 15 (tournés, abordés de face), trop large 5 (de face), avant-bras 5, dépose 4, trop lourd ou trop glissant 2, trop lourd 1 | dépose impossible 14 (13 au plan), avant-bras 5, trop lourd pour 1,2 kg là où il est 4, trop lourd ou trop glissant 3, serrage insuffisant 1 |
| **Sur les 120 cartons tirés**, déposés / reposés / refusés (et, ci-dessous, leurs raisons) | 1 / 8 / 111 | 6 / 5 / 109 |
| Déposés (n°) | 2 | 15, 64, 70, 85, 90, 105 |
| Limites vues (déposés) | 0,61 kg ; μ dès 1,07 ; lacet 5° | 0,97 kg ; μ dès 0,55 ; lacet 39° |
| Hors de portée | 46 (44 lacet, abordés de face) | 39 (28 bras, 11 pieds) |
| Trop large | 37 | 9 (même par la paire étroite) |
| Avant-bras trop près du plateau | 18 | 15 (7 au plan, 8 à la prise) |
| Trop lourd (plafonds des bras, pesée) | 1 | 12 (10 au plan, 2 pesés) |
| Trop lourd ou trop glissant pour le serrage de prise | 11 | 14 |
| Dépose refusée ou impossible | 4 | 24 (23 au plan, essai prudent) |
| Pied le plus avancé | 0,9 cm devant le bord | 2,2 cm devant le bord |
| Cas interdits (tombé, écrasé, plafond, à vide, pied au-delà) | 0 | 0 |

- **Le gain** : sur les 33 cartons faisables, 18 % déposés au lieu de 3 %
  (6 au lieu d'1), dont des cartons tournés jusqu'à 39°. Le planificateur
  retient la seconde paire de faces 23 fois sur 32, et serre le carton
  dans sa dimension la plus courte 25 fois sur 32.
- **Les refus disent mieux leur raison.** « Lacet, abordé de face »
  disparaît. Restent la portée réelle des bras, les pieds, les couples
  prévus et la dépose, chacun avec sa marge.
- **Des 32 prises planifiées**, 13 portent sur des cartons faisables : 6
  déposés, 3 reposés et 4 refusés à la prise (2 avant-bras, 1 serrage
  insuffisant, 1 qui n'a pas suivi le levage).
- **Les 19 autres portent sur des cartons trop lourds.** Le plan ne peut
  pas les reconnaître avant la pesée : il prévoit 1,2 kg. 11 n'ont pas
  suivi le levage, 2 ont été reposés après la pesée, et 6 ont été refusés
  à la prise, l'avant-bras à 2,5–2,9 cm du plateau (l'erreur d'approche
  mange la marge prévue).
- **Balayage autour du carton T1** : gagnés, la hauteur de 30 cm, le
  frottement de 1,2, le lacet de 30° et le retrait de 10 cm. Perdus, la
  hauteur de 13 cm (essai de dépose prudent) et le frottement de 0,6
  (serrage perdu au port, marge 1,95 pour 2).

### Ce qui reste

- **Repose sûre** (n° 1005, ci-dessus). C'est la première perte sur les
  faisables : 13 sont refusés au plan, « dépose impossible ensuite ». Avec
  une repose sûre, l'essai de dépose peut redevenir fidèle et rendre ceux
  qu'il écarte à tort (combien : à mesurer).
- **La garde des avant-bras sous l'erreur d'approche** : 8 refus à la
  prise, dont 2 sur des faisables. Évaluer la garde aux bornes de l'erreur
  d'approche (±2 cm, ±3°) écarterait ces candidates dès le plan, sans
  seuil nouveau.
- **`pick()` qui va lui-même à la pose** : il faut un accostage à 2 cm
  près, pas `go_to`.

## 11. Essai T1 du 19 novembre 2026, 17 h 16 : porté 20 s, tourné de 25°, pas de dépose

Le meilleur essai jusqu'ici :
- prise parfaite ;
- poids pesé 9,8 N (9,8 en vrai), serrage 12,5 N par main ;
- carton porté 20 s sur ~3 m jusqu'au plateau B, jamais tombé.

Mais pas de dépose : « ALERTE colis mal tenu » à 66,2 s, arrêt propre,
carton en main. Le juge a vu le carton tourner, l'OS rien du tout. Le rejeu
du port est dans `test/test_rejeu_port_t1716.py`.

### Ce que disent les données

- **Le carton a tourné autour de la ligne des mains.** Le « roulis » du
  juge (angles ZYX, repère du bassin) est, pour ce carton tourné de -88° en
  lacet, une rotation autour de son axe propre, couché le long de la ligne
  des mains. Il passe de +1° à -24° à 67,5 s, puis -38°. La force du juge
  reste à ~12,5 N par main.
- **Les paumes mesurées, elles, n'ont pas tourné.** Calculées sur les
  angles mesurés des bras, dans le repère du torse, elles bougent de 3° au
  plus. Les angles d'épaule et de poignet dérivent (lacet d'épaule G -0,05
  → -0,20 rad), mais surtout dans la redondance du bras à 7 articulations,
  sans changer la pose de la main. Le carton a donc tourné entre les
  paumes, ou avec le torse. La taille n'était pas relevée : elle l'est
  maintenant.
- **Le resserrage n'a pas serré, il a fait glisser la paire.** Les faces
  commandées des deux mains glissent ensemble de 2,2 cm vers la droite,
  leur écart constant. Le tangage du poignet droit dépassait sa limite
  d'effort (2,5 N·m) sur 51 lignes du port sur 226 : son plafond faisait
  reculer la main droite pendant que le resserrage poussait la gauche.
- **La marge de frottement est restée collée au seuil.** Reconstruite
  d'après les couples de l'essai, elle vaut 2,03 en moyenne (de 1,80 à
  2,24). Chaque creux sous 2,0 arrêtait la base ; le moindre retour à 2,0
  la relançait. D'où 32 arrêts de la base.

### Pourquoi rien ne s'est déclenché

- **La rotation estimée sur les mains** (4°, `_rotation_estimee`) ne
  surveillait que le retour vers le buste, pas le port.
- **L'inclinaison** est celle de la droite qui joint les mains, dans le
  repère du monde (centrale inertielle). Elle ne voit pas, par
  construction, un carton qui tourne autour de cette droite.
- **La caméra de tête** (`rotation_tete`) ne mesure le carton qu'en entier
  dans l'image. Tenu contre le buste, il est coupé par le bas de l'image :
  `rotation_vue` est restée vide pendant tout le port.
- **Les couples** ne voient pas le couple de basculement, qui passe sous
  leur bruit.

### Ce qui change

- **Pose figée au début du port**, repère du torse. Le serrage et le
  desserrage ne bougent les mains que le long de la normale du carton,
  les deux du même pas. Les bras sont recalculés depuis la posture figée :
  le même serrage donne les mêmes bras. Au plafond d'un poignet, les deux
  mains reculent ensemble, en rendant autant de serrage qu'avant.
- **Dérive des mains mesurées** : comparées à la pose figée, en moyenne
  glissante d'une seconde. Au-delà de 1 cm ou 2°, elles sont ramenées vers
  elle, pas à pas (jamais un saut de consigne), au plus 3 cm et 6° en tout.
- **Carton surveillé pendant tout le port**, du début du port jusqu'à la
  montée au plateau : roulis et tangage de la ligne des mains, lacet de la
  paire, sur les paumes mesurées. Au-delà de 4°, base arrêtée et mains
  ramenées ; au-delà de 10°, transport interrompu, à reposer, avec la
  raison.
- **Hystérésis du resserrage** : arrêt sous 2,0, reprise au-dessus de 2,2,
  pas avant 0,5 s. Les bras à leurs plafonds, la reprise est un choix,
  plus bas.
- **Au journal**, le bilan de chaque port : resserrages, corrections,
  rotation la plus forte.
- **Bancs Isaac** : `IsaacSimBridge.remettre_debout`, code commun des deux
  bancs, remet le robot debout en dernier avant la boucle. Le banc de
  posture était déclaré tombé à 0,00 s, avant tout palier. Il ne décide
  plus de chute avant le premier pas de physique. Le relevé du banc T1
  ajoute la taille, ce que l'OS voit du port et la marge.

### Ce que montre le rejeu

- **Dérive vue avant 4°** : sur les angles mesurés, la dérive des mains
  dépasse 1 cm à t = 52,7 s, quand le carton n'avait tourné que de 2,4°.
  La rotation des paumes, elle, ne passe jamais 3° : un carton qui tourne
  entre elles reste invisible aux bras.
- **Resserrage sans glissement** : sur la posture réelle du début du port,
  5 mm de serrage de chaque côté rapprochent les mains de 10 mm, sans que
  la paire glisse (0,0 mm, contre 2,2 cm à l'essai).
- **Arrêts de la base**, sur la marge reconstruite : 20 en repartant au
  seuil, 4 en hystérésis stricte, 18 avec le repli aux plafonds (les bras
  y sont sur 124 lignes sur 226).

### La reprise aux plafonds : un choix

Avec un serrage symétrique, quand un poignet est à son plafond, les bras ne
peuvent plus pousser la marge au-dessus de ce qu'il tient : ~2,0 ici. Deux
règles sont possibles, réglage `reprise_aux_plafonds` :
- **repli (par défaut)** : aux plafonds, la base repart dès que la marge
  tient 2,0, jamais en dessous, comme avant. Ailleurs, l'hystérésis
  complète ;
- **stricte** : la base ne repart jamais sous 2,2. Sans reprise en une
  seconde, à reposer.

| Campagne (graine 20261118) | main | Repli (par défaut) | Stricte |
|---|---|---|---|
| 120 cartons : déposés / reposés / refusés | 6 / 5 / 109 | 6 / 5 / 109 | 5 / 6 / 109 |
| Faisables déposés | 6 / 33 | 6 / 33 | 5 / 33 |
| Balayage autour du carton T1, déposés | 19 / 35 | 19 / 35 | 14 / 35 (T1 lui-même reposé) |
| Arrêts de la base pendant les ports | 29 | 25 | 17 |
| Cas interdits | 0 | 0 | 0 |

La stricte tient la consigne demandée et n'est jamais plus faible, mais le
carton T1 du balayage n'est plus déposé : il faudrait changer le test de
campagne, qui l'exige. Le repli garde les mêmes livraisons que main, sans
dérive des bras, mais réduit peu les arrêts quand les bras sont à leurs
plafonds. Sur l'essai GPU, la stricte aurait arrêté le port proprement au
premier creux, au lieu de marcher 20 s au ras du coefficient de sécurité.

### Garde des avant-bras sous l'erreur d'approche

Décision de revue de #35. Le planificateur juge maintenant la garde aussi
à chaque borne de l'erreur d'approche de la marche, une erreur à la fois :
±2 cm en avant, puis de côté, puis ±3° en cap. La pire compte. Les huit
coins, les trois erreurs ensemble, écartaient presque tout : 2 candidates
sur 306 pour le carton T1 tourné de 30°.

Campagne : prises refusées au moment de prendre pour les avant-bras, de 8
à 0, écartées dès le plan (7). Les livraisons restent les mêmes : 6
faisables sur 33 (le n° 75 au lieu du n° 90), 19 sur 35 au balayage.

### Ce qui reste

- **Un carton qui tourne entre les paumes ne se voit pas sur les bras.**
  Seule la caméra de tête le peut. Elle exige aujourd'hui le carton en
  entier dans l'image ; son dessus suffirait à mesurer sa pente.
- **La marge plafonne à ~2,0 quand un poignet est à son plafond.** Pour
  repartir avec de la réserve, il faut une prise qui charge moins les
  poignets (le planificateur en tient compte via les couples prévus), ou
  un poids et un frottement mieux connus.
- **Repose sûre** : la PR suivante (même chemin rigide vérifié que la
  dépose, serrage gardé jusqu'au contact, ouverture vérifiée ; un carton
  qui tombe en repose devient un cas interdit de la campagne).

## 12. Essai T1 du 19 novembre 2026, 22 h 04 : pesé 10,6 N pour 9,8, port interrompu, carton tenu

- prise parfaite ;
- « transport interrompu : serrage perdu au port malgré le resserrage
  (marge de frottement 1.94 (au moins 2, 2.2 pour repartir)) », après 4
  resserrages et 2 s de port ;
- le carton était pourtant tenu : tourné de 1° au plus (mains mesurées),
  force du juge de 12 à 13,3 N par main.

Banc de posture du même jour (21 h 51) : sans carton, tout passe ; le
carton de 1,2 kg est « LÂCHÉ par la seule prise ». Le rejeu est dans
`test/test_rejeu_port_t2204.py` (`test/donnees/t1_prise_20261119_2204.csv`,
levage et port ; `t1_levage_20261119_1716.csv`, le levage de 17 h 16).

### La marge du port : déjà sur le poids pesé

- **Calcul.** La marge vaut 0,8 × (somme des forces normales) / poids,
  avec le poids pesé une fois, bras immobiles (`poids_carton`, depuis le
  §7). Jamais avec le poids lu en marchant (`poids_os_n`, de 9,6 à
  11,2 N). Le 1,94 vaut 0,8 × 25,7 N / 10,6 N ; sur les 9,81 N vrais,
  2,10.
- **Ce qui la faisait baisser :**
  - le poids pesé 8 % trop lourd ;
  - le serrage réel, qui varie à la marche : juge de 10,5 à 14,3 N par
    main. Sur 1 s, avec le vrai poids, la marge réelle va de 2,03 à 2,12 :
    tenu, au ras de 2 (poignets à leurs plafonds).
- **Désormais** : le journal le dit (« marge de frottement … ; sur les
  10.6 N pesés »), le relevé du banc T1 a une colonne `poids_pese_n` à
  côté de `poids_os_n`, et `test_port_sans_derive` (§6) le vérifie : le
  poids lu monte de 9,9 à 11,2 N, la marge ne bouge pas.

### La pesée : d'où viennent les +8 %

- **Bras immobiles : oui.** 1 mrad au plus pendant la fenêtre, et la
  confirmation tombe à la fin du levage commandé (2 s, profil adouci).
- **Dynamique de la base : non.** Aux mêmes instants, les couples du
  relevé pèsent 9,65 N (−1,6 %). C'est une autre lecture du même état
  physique : le banc tire un bruit neuf à chaque lecture des couples. Une
  vraie charge (base qui accélère) aurait relevé les deux. Le poids estimé
  est d'ailleurs peu sensible à l'inclinaison du bassin (0,09 N par degré
  au plus).
- **La fenêtre : oui.** 15 lectures (0,3 s), quand une lecture a ~1 N
  d'écart type (bruit des couples estimés, 0,3 N·m par articulation) :
  ±2,5 % (un écart type). L'OS est tombé haut ; 1716, par chance, juste.
- **Et un biais de +2 à +5 %, côté lourd.** Sans les erreurs de gain des
  couples estimés du banc (±5 % par moteur, comme l'estimation par le
  courant du vrai G1 ; connues pour sa graine), les couples du relevé
  pèsent 9,79 N (−0,2 %).
  - Presque tout l'écart vient des deux coudes (gains 1,047 et 0,980), par
    où passe le poids du carton.
  - Leur pesanteur varie trop peu d'une posture de calibration à l'autre
    pour en mesurer le gain (la calibration exige 1 N·m d'écart).
- **Pas le point de contact.** Le vrai (juge) est à 12,3 cm le long de la
  main, à la surface de la paume (4,7 cm de l'axe), 2,4 à 3,3 cm au-dessus
  de l'axe. Le prendre allège la pesée de 4 %, mais la force normale
  passerait de 2 à 4 % sous le juge, et le robot simulé de la CI génère
  ses couples à 11 cm : inchangé.
- **Pas plus serré.** L'estimation baisse quand on serre plus (−0,06 à
  −0,12 N par newton de serrage par main) : la pesée reste au serrage de
  prise, avant de serrer plus.

### Ce qui change : la pesée longue (`poids_pese`, `_peser`)

- **50 lectures** (`lectures_pesee`) en 1 s, en haut du levage, avant de
  serrer plus.
- **Bras immobiles, vérifiés** : une lecture prise pendant qu'une
  articulation des bras bouge de plus de 0,05 rad/s
  (`vitesse_pesee_max_rad_s`) est écartée.
- **Moyenne tronquée** (`part_ecartee_pesee`, 10 % de chaque côté) : la
  première lecture après la remise à zéro (12,06 N à 22 h 04) n'y pèse
  pas.
- **Au plus 2 s** (`duree_pesee_max_s`), puis sur ce qu'on a (au moins
  15 lectures, la fenêtre d'avant), sinon le carton est reposé.
- **Jamais au serrage de prise avec une main qui se relâche** : une main
  sous `force_min_n` (le serrage qui confirme la prise) écourte la pesée,
  au moins 15 lectures, et le serrage d'après le poids reprend. Trouvé par
  `test_force_main` (§7) : carton pris 2 cm à côté de sa perception, la
  main la moins enfoncée passait de 6,8 à 3,6 N en 1 s d'attente.
- **Carton qui bouge entre les mains** : plus de lectures écartées
  qu'immobiles (au moins 15), il est reposé sans attendre, « trop lourd ou
  trop glissant pour le serrage de prise ». Trouvé par la campagne : un
  carton de 1,27 kg glissait de 12 mm/s au serrage de prise, l'épaule
  broutait ; reposé en 0,3 s, comme sur main.
- **Au journal**, son incertitude (deux écarts types).

| Rejoué | 15 lectures (avant) | Pesée longue |
|---|---|---|
| 22 h 04 | 10,61 N (+8,1 %) | 10,27 N (+4,7 %, 35 lectures du palier) |
| 17 h 16 | 9,79 N (−0,2 %) | 9,97 N (+1,6 %) |
| D'un tirage à l'autre (95 %) | ±4,6 % | ±1,4 % |

**À 3 % près : pas encore.** La pesée est trois fois plus reproductible,
mais le biais des gains des coudes reste : +2 à +5 % sur ces essais, côté
lourd.

### Le port rejoué : un carton de 1 kg à la limite de ces mains

La règle du port de l'OS, rejouée sur sa marge de l'essai ramenée à
chaque poids :
- **10,6 N (l'essai)** : base arrêtée de 47,44 s jusqu'au bout du relevé ;
  l'essai abandonne à 48,4 s, 1 s après ;
- **9,81 N (le vrai)** : chaque arrêt est repris ;
- **10,27 N (la pesée longue)** : le dernier arrêt n'est toujours pas
  repris à la fin du relevé.

La marge réelle va de 2,03 à 2,12. Les poignets sont à leurs plafonds
(tangage et lacet, 2,5 N·m) : le serrage plafonne vers 12,7 N par main.
Pour porter ce carton sans s'arrêter, il faut le peser à ~2 % près.
Coefficient de sécurité (2), frottement (0,8) et plafonds sont inchangés.
Les voies possibles, à décider :
- calibrer le gain des coudes (une pesée de référence d'une masse connue,
  par robot) ;
- des cartons plus légers : 0,8 kg laissent une marge de ~2,6 au même
  serrage ;
- accepter qu'un carton de 1 kg arrête souvent la marche.

### Test modifié : l'hystérésis stricte (`test_port_sans_derive`, §5)

La pesée dure 1 s : la suite des tirages du bruit des couples pendant le
port en est décalée. Le scénario « stricte, reprise 0,1 au-dessus » finit
alors sur un arrêt propre au lieu d'un port mené au bout.
- **Sur 8 tirages du bruit**, c'est 3 fois sur 8 : quand les bras
  n'atteignent pas la reprise à temps, la stricte s'arrête proprement.
  C'est son rôle. Le contrôle d'avant tenait à un tirage.
- **Il vérifie désormais** ce qu'elle garantit : chaque reprise au-dessus
  de la reprise (toutes, plus seulement la première), carton toujours
  tenu, plafonds et garde-fou respectés, et en cas d'arrêt, un arrêt
  propre.
- **Le repli aux plafonds** (le réglage par défaut) mène le port au bout
  dans les 8 tirages.

### Banc de posture : la même prise que T1, la scène éclairée

- **Avant** : carton de 1,2 kg glissé entre des mains molles (poignets à
  kp 4, sans caoutchouc), lâché ; caméra spectateur sans image après 120
  rendus (le seul dôme du pont).
- **Désormais** : le carton T1 (1 kg), posé sur un plateau devant le
  robot, là où T1 le prend, et pris par l'OS (`ManipulationService.prendre`)
  avec la prise de T1 :
  - ses gains de bras, raidis pendant la prise (`gains_prise`) ;
  - mains caoutchouc ;
  - couples estimés (même graine) ;
  - calibration des couples et des mains.
- Le plateau est retiré une fois le carton tenu.
- **Éclairage** : celui de T1, code commun (`banc_prise.eclairer`,
  `mains_caoutchouc`).
- **Caméras** : l'attente d'une image non nulle regarde toute l'image, plus
  seulement son coin haut gauche.

### Scène T1 : cartons plus légers pour la vidéo

`--masse-carton` (1,0 kg par défaut, le carton T1), par exemple
`bash lancer_t1.sh 1800 10 --masse-carton 0.5 --vue-sans-calques`.

### À vérifier au prochain essai GPU

- T1 :
  - `poids du carton : … (moyenne tronquée de 50 lectures en 1.0 s, bras
    immobiles : …)` ;
  - `port : marge de frottement … (… ; sur les … N pesés)` ;
  - la colonne `poids_pese_n` du relevé.
- Banc de posture :
  - `prise de l'OS : TENU` ;
  - `carton tenu par la seule prise` ;
  - la série « avec carton » ;
  - `[spectateur] premières données après …`.

## 13. Calibration de charge, marge sur une foulée (décisions sur la PR #37)

Deux décisions : calibrer la pesée une fois par robot, avec une masse
connue ; juger la marge du port sur une foulée (1 s), à condition que la
surveillance directe du glissement reste à 0,3 s au plus. Coefficient de
sécurité (2), frottement (0,8) et plafonds de couple : inchangés.

### La calibration de charge (`calibrer_charge`, profil du robot)

- **Le geste** : la masse de référence (un carton lesté en son milieu, de
  0,5 à 1,2 kg) est prise comme un carton (la prise de T1), levée, pesée
  bras immobiles plus longtemps qu'un carton (250 lectures, 5 s), puis
  reposée là où elle a été prise ; ni serrée plus, ni portée. Gains de prise
  rendus et exemption du gardien levée à la fin, comme après un dépôt.
- **Le calcul** (`prise.gain_coude`) : son poids, partagé moitié-moitié
  entre les deux mains (charge centrée, prise par ses deux faces), donne
  une équation par main ; l'inconnue de chaque bras est le gain du couple
  estimé de son coude. Les coudes font presque tout le biais : un gain de
  +5 % sur une articulation change la pesée de 2204 de −0,38 N (coude
  gauche), −0,39 N (coude droit), −0,09 et −0,10 N (tangage des poignets),
  −0,06 N (tangage de l'épaule gauche), 0,02 N au plus pour les autres.
- **Pourquoi pas plus d'articulations** : une pesée ne donne qu'une
  équation par main. Ajusté sur les 14 couples (moindres carrés, forces des
  mains inconnues), le gain de chaque articulation absorbe aussi l'erreur
  du modèle de contact : sur le palier de 1716, coudes trouvés à 1,084 et
  1,012 (banc : 1,047 et 0,980), et la pesée des autres essais faussée de
  3 à 5 %. Le calcul moitié-moitié retrouve les gains du banc : 1,048 et
  0,998 (1716), 1,048 et 0,981 (2204).
- **Où elle sert** : dans la force à la main (`_force_main`), comme les
  biais : couple corrigé de son biais, puis de son gain. Elle change le poids
  (la composante verticale) ; à peine les forces normales (port de 2204 :
  somme des normales 25,53 → 25,61 N, juge 25,19). Les plafonds de couple
  restent jugés sur le couple mesuré.
- **Le profil du robot** (`axis_os/services/profil_robot.py`) : un fichier
  JSON par robot, écrit d'un coup (fichier temporaire, puis remplacement),
  la calibration avec sa date, sa masse, ses lectures. Illisible ou d'un
  autre robot : refusé, jamais écrasé. Relu au démarrage
  (`appliquer_calibration_charge`) ; sans calibration, l'OS le dit au
  démarrage et à chaque pesée (« sans calibration de charge ») et pèse
  comme avant. Gains hors de [0,85 ; 1,15] : refusée (masse décentrée ou
  mal déclarée), la précédente reste.

Sur les CSV des essais GPU (même robot simulé : même graine des erreurs
de gain), avec le calcul de l'OS, calibrée sur les AUTRES essais :

| Essai | Pesée de l'OS, sans | Avec la calibration | Calibrée sur |
|---|---|---|---|
| 17 h 16 (35 lectures) | 9,97 N (+1,6 %) | 9,82 N (+0,1 %) | 22 h 04 et 21 h 57 |
| 22 h 04 (35 lectures) | 10,27 N (+4,7 %) | 10,00 N (+1,9 %) | 17 h 16 et 21 h 57 |
| 21 h 57 (couples du relevé, 15 lectures) | +0,5 % | −1,9 % | 17 h 16 et 22 h 04 |

Ce que cela dit honnêtement :
- la calibration enlève le biais ; le bruit reste. Une pesée de 35
  lectures n'est sûre qu'à ±3 % (deux écarts types) : 22 h 04, tiré lourd
  (+4,7 % pour un biais de ~+2,5 %), finit à +1,9 % ;
- une pesée de 50 lectures (1 s, la règle de l'OS) l'est à ±2,8 %. Pour
  2 % à 95 %, il en faudrait ~100 (2 s par carton) : non changé, à décider ;
- 21 h 57 n'a que les couples du relevé, sans la centrale inertielle (le
  relevé lit ~1,5 à 2 % plus léger que l'OS).

Robot simulé de la CI (test_calibration_charge) : coudes faussés comme au
banc (1,047 et 0,980) ; la calibration les retrouve (1,042 et 0,975) ;
relue au démarrage suivant, cartons de 0,5, 1,0 et 1,2 kg pesés à 0,6 % près.

En simulation : au démarrage du banc T1 (après la calibration des bras),
si le profil du robot du banc (sa graine) n'a pas de calibration de charge,
une masse de référence de 1 kg est posée sur un plateau devant le robot,
prise, pesée, reposée ; plateau et masse retirés, le tri commence. Le banc
de posture relit ce profil.

### La marge sur une foulée, le glissement surveillé à 0,3 s

- **La marge** (μ ΣN / poids pesé) se juge sur la dernière foulée
  (`fenetre_marge_s`, 1 s ; dès 0,3 s de lectures au début du port) : la
  variation du serrage au pas de la marche n'arrête plus la base.
- **Un plancher sur 0,3 s** : la marge des 15 dernières lectures ne passe
  jamais sous `securite_glissement` (1 : le serrage ne porte plus le carton
  au frottement prudent). La marche ne la fait varier que de quelques
  centièmes ; un vrai desserrage la fait tomber.
- **Poids qui chute** : jugé sur les 5 dernières lectures (0,1 s), pendant
  `duree_perte_s` (0,15 s). Avant : une moyenne de 0,3 s, puis 0,3 s, soit
  ~0,5 s pour un carton qui s'échappe.
- **Mains écartées, rotation** : à chaque pas, inchangés.
- **Base arrêtée pour resserrer**, la reprise se juge sur 0,3 s, comme
  avant : la marche ne fait plus varier le serrage, et sur la foulée la
  reprise ne verrait l'effet du resserrage qu'au bout de 1 s, l'échéance de
  l'abandon (`duree_resserrage_s`). Trouvé sur la campagne de cartons : le
  carton T1 et un autre y étaient reposés de plus (marge 1,97 et 1,82 sur la
  foulée) ; avec la reprise sur 0,3 s, la campagne retrouve celle de main
  (6 déposés, 3 reposés, aucun cas interdit).
- **À la reprise**, la foulée repart des 0,3 s qui l'ont justifiée : encore
  pleine des lectures d'avant le resserrage, elle arrêtait la base aussitôt
  (trouvé sur le rejeu de 22 h 04, ci-dessous).

Robot simulé (test_desserrage_port), carton de 1 kg porté, une panne du
monde simulé, jamais lue par l'OS :

| Desserrage | Vu (désormais) | Vu (main) | Par |
|---|---|---|---|
| la main droite lâche (lacet d'épaule qui glisse de 0,10 rad) | 0,04 s | — | mains écartées, rotation ; poids 0,24 s |
| le bras droit faiblit (moteurs à 30 %) | 0,02 s | — | rotation |
| les deux mains s'ouvrent ensemble de 2,3 cm | 0,26 s | 0,12 s | plancher (main : marge sur 0,3 s) |
| les deux mains lâchent ensemble | 0,20 s | 0,10 s | mains écartées, rotation |
| le carton se vide (0,1 kg) | 0,24 s | 0,52 s | poids qui chute |
| le carton s'écrase de 1 cm | 0,02 s | 0,02 s | mains écartées |
| une main s'ouvre de 1,7 cm, le carton ne bouge pas | 0,96 s | 0,28 s | marge sur la foulée |

La dernière ligne est le compromis accepté : un desserrage qui ne fait ni
bouger, ni tourner, ni s'alléger le carton se juge sur la foulée. Un
serrage estimé qui varie de ±30 % au pas (0,8 s), mains immobiles :
marge sur 0,3 s jusqu'à 1,80 (elle aurait arrêté la base), sur la foulée
de 2,22 à 2,49, base jamais arrêtée.

Rejoué sur les 2,5 s de port de 22 h 04 (marge de l'OS au relevé, ramenée à
chaque poids), la règle d'aujourd'hui contre celle sur 0,3 s : avec le vrai
poids, un arrêt au lieu de deux ; avec la pesée calibrée (10,0 N), deux
arrêts, repris, comme sur 0,3 s ; avec les 10,6 N de l'essai, trois, le
dernier encore ouvert à la fin du relevé, comme sur 0,3 s. Ce carton reste à
la limite de ces mains (marge réelle de 2,03 à 2,12 sur 1 s) : le poids juste
compte plus que la fenêtre.

### Tests modifiés

- `test_port_sans_derive`, §5 (hystérésis) : « avant » (repartir au seuil)
  se joue désormais explicitement sur la marge de 0,3 s d'alors
  (`fenetre_marge_s=0,3`), la règle d'avant l'hystérésis ; les scénarios
  stricts et aux plafonds jouent la règle d'aujourd'hui (foulée, reprise
  sur 0,3 s). Même critère qu'avant (au moins deux fois moins d'arrêts) :
  41 arrêts avant, 6 en stricte. Sur la foulée, « avant » ne s'arrêtait plus
  que 9 fois : le critère ne mesurait plus l'hystérésis, mais la foulée ;
  une vérification ajoutée le dit (la foulée seule : 9 arrêts, au plus les
  41 de la marge sur 0,3 s).
- `test_calibrage_mains` : la boucle du banc T1 lue telle qu'elle est
  désormais, la calibration de charge entre celle des bras et la mission
  (même intention ; plus strict : la mission attend les deux).
- `test_rejeu_port_t1716` et `test_rejeu_port_t2204` : l'OS réduit à ses
  forces reçoit aussi ses gains de couples, vides (sans calibration, comme
  aux essais) ; rien d'autre ne change. Dans t1716, le commentaire de la
  marge reconstruite dit que 0,3 s était la fenêtre de l'OS à l'essai.

### À vérifier au prochain essai GPU

- Au premier lancement : `pas de calibration de charge dans le profil du
  robot…`, puis `calibration de charge du … : 1 kg de référence, 250
  lectures…`, gains des coudes près de 1,047 et 0,980, `masse reposée`.
- Chaque pesée : `… ; gains des coudes de la calibration de charge du …`.
- Au port : `marge de frottement … sur la dernière foulée` ; `marge de
  frottement sur 0,3 s` ne doit apparaître que sur un vrai desserrage.

## 14. Pesée sur 100 lectures (décision sur la PR #38)

La calibration de charge enlève le biais de la pesée, pas son bruit : sur 50
lectures (1 s), une pesée n'était sûre qu'à ±2,8 % (95 %), quand le carton de
1 kg, poignets à leurs plafonds, ne se porte qu'avec un poids juste à ~2 %
près. Décision : 100 lectures (`lectures_pesee`, 2 s ; `duree_pesee_max_s`
3 s, la même seconde de marge qu'avant pour les lectures écartées).

- Sur le palier de 22 h 04 (70 lectures des deux flux, tirées avec remise,
  4 000 tirages) : ±2,0 % avec 100 lectures (95 %), contre ±5,3 % avec 15 ;
  l'OS annonce ±1,96 % (deux écarts types, `poids_pese`). Au ras de 2 %.
- Rien d'autre ne change : coefficient de sécurité 2, frottement 0,8, plafonds,
  contrôles de prise (une main sous `force_min_n` écourte toujours la pesée ;
  le carton qui bouge entre les mains la refuse toujours sans attendre).
- Campagne de cartons : inchangée (6 déposés sur 120, 3 reposés, aucun cas
  interdit).

Tests modifiés :
- `test_rejeu_port_t2204` §2 : la reproductibilité se tire désormais AVEC
  remise (des lectures indépendantes, comme celles de l'OS). Sans remise, n
  lectures prises parmi les 70 du palier variaient de moins en moins à mesure
  que n approchait 70 (100 n'y tient plus ; 50 y donnaient ±1,5 %, optimiste).
  Même seuil (2 %), sur l'incertitude que l'OS annonce, et le tirage doit la
  retrouver ; même rapport (au moins deux fois plus serré que 15 lectures).
- `test_port_sans_derive` §5 : le scénario « reprise hors de portée des
  bras » met la reprise 0,5 au-dessus du seuil au lieu de 0,2. La pesée dure
  1 s de plus, la suite des tirages du bruit du port en est décalée ; dans
  ce tirage, resserrés, les bras gagnaient 0,21 : 0,2 n'était pas hors de
  portée. Vérifications inchangées (pas de reprise sous elle, arrêt propre,
  le journal du port).

À vérifier au prochain essai GPU : `poids du carton : … (moyenne tronquée de
100 lectures en 2.0 s, … ; à ±0.2 N près, deux écarts types …)`.

## 15. Essai T1 du 20 novembre 2026, 21 h 37 : le carton a tourné entre les paumes

Ce que montrent le relevé (`t1_prise_20261120_2137.csv`), le journal et la
vidéo : pris, levé, ramené, le carton a tourné de -4° à -50° autour de la
ligne des mains (le « roulis » du juge) et glissé de ~8 cm vers le bas
(point de contact réel de +0,2 à +9 cm au-dessus de son centre) ; la force du
juge est restée de 13 à 16 N par main ; les mains mesurées n'ont pas tourné de
plus de 3,8°. L'OS n'a vu que « mains écartées de 5 à 13 mm », 8 fois,
chaque fois resserrées, puis « ne pèse plus » à 72 s. La caméra de tête ne
mesurait le carton qu'en entier dans l'image : coupé par son bord bas, elle
n'a rien rendu.

Pourquoi il a tourné : un pendule presque sans bras. La ligne des mains
passait 0,2 à 1 cm au-dessus du centre de gravité (l'OS la croyait 1,9 cm
dessous), le centre 0,9 cm devant elle (l'OS : 0), et le caoutchouc ne
retenait presque rien en rotation (rayon de contact effectif sous 5 mm) :
l'équilibre est à tan θ = e / d, ~60°.

Et l'essai de 20 h 27 ne s'est jamais mis en route : la masse de référence
de la calibration de charge était posée sur un plateau ajouté devant le
robot, que la carte du site ne connaissait pas ; le gardien de proximité l'a
vu comme un obstacle inexpliqué à 0,49 m.

### 15.1 Prise en pendule (ReglagesPrise : marge_pendule_m, affaissement_prise_m, bord_face_m)

- La ligne des mains doit passer AU-DESSUS du centre de gravité : estimée par
  l'OS au serrage (mains mesurées), de `marge_pendule_m` (3 cm) au moins,
  8,3 cm au plus (la tolérance d'avant, gardée). Avant : « à 8,3 cm au plus »,
  dessus comme dessous.
- Justification (commentaire de `ReglagesPrise`) : sous la ligne d'au moins
  d, le poids ramène le carton (couple de rappel m g d sin θ) ; au-dessus,
  rien. Les accélérations de la marche (~1 m/s²) le balancent de atan(a / g)
  ≈ 6° au plus quel que soit d, et il revient (22 h 04 : ±3° au pas) ; un
  décalage en profondeur e non vu le penche de atan(e / d). 3 cm : plus que
  l'erreur de l'OS sur la hauteur de la ligne à 21 h 37 (2,4 cm).
- Visée : `marge_pendule_m` + `affaissement_prise_m` (3 cm : les mains se
  posent plus bas que visé, 1,9 cm à 21 h 37, 2,6 cm sur le robot simulé),
  soit 6 cm au-dessus du centre, le contact à `bord_face_m` (3 cm) au moins
  sous l'arête : un carton de moins de 18 cm de haut est refusé, avec la
  raison (« trop bas pour une prise en pendule »).
- La fermeture ne tourne que le roulis d'épaule : la main décrit un arc
  autour de l'épaule et descend en fermant, d'autant plus qu'elle est haut
  (robot simulé, carton T1 de la campagne : 5,5 cm ; il touchait 0,6 cm
  au-dessus du centre, refusé au serrage), et avance de 3,4 mm (la ligne des
  mains devant le centre de gravité : son moment, lu comme une force,
  faussait la pesée et la calibration de charge). Les mains ouvertes sont
  visées plus haut de ce qu'elles descendront et plus en arrière de ce
  qu'elles avanceront, tant que les bras y arrivent
  (`_ouvert_pendule`) ; si elles toucheraient encore à moins de 4 cm
  au-dessus du centre, la prise est refusée avant de bouger (« prise en
  pendule impossible d'ici : changer la distance ») et le planificateur
  (contrôle « fermeture ») choisit une autre place.
- Vérifié atteignable : planificateur (contrôles « pendule » et
  « fermeture », la ligne jugée sur le centre de gravité), distance de
  prise, garde des avant-bras, dépose (la hauteur de prise comptée), se
  pencher (plan_penche) ; le retour vers le buste ne va que là d'où le torse
  peut se redresser.
- Robot simulé : le carton tourne autour de la ligne des mains dans le sens
  qui annule son bras de levier (e cos θ - z sin θ), au-delà de ce que le
  frottement des mains retient. Rejeu de la géométrie de 21 h 37 (frottement
  en rotation de 1 mm de rayon effectif) : il tourne de 45° ; ligne 2 cm sous
  le centre : il bascule et tombe ; ligne 6 cm au-dessus, écarté de 20° : il
  revient vers son équilibre (test_prise_pendule).
- Ce que ça coûte (campagne de cartons, plus bas) : les cartons de moins de
  18 cm, et des cartons lourds bras plus hauts (épaules à leur plafond).

### 15.2 Rotation entre les paumes, vue et arrêtée

- Au 2e écartement des mains en 10 s (`ecartements_max`,
  `fenetre_ecartements_s`), ou dès que l'écart grandit de 2 mm malgré le
  resserrage (`croissance_ecart_m`, après `delai_croissance_s` = 0,2 s, le
  temps qu'il agisse) : transport interrompu, à reposer, « carton qui tourne
  entre les paumes ».
- Caméra de tête : la pente du dessus mesurée même quand il n'est vu qu'en
  partie (banc T1, `rotation_dessus` : nombre de points, plan net) ; l'OS
  arrête à `rotation_vue_max_deg` (6°, jamais plus que `rotation_max_deg`).
  Elle n'autorise rien : un carton vu droit ne fait que se taire.
- Rejeu de 2137 (test_rejeu_port_t2137) : vue en retard de 0,1 s et 2° sous
  la vérité, arrêt à 7,7° (10° passés 0,7 s plus tard) ; caméra aveugle, les
  écartements vus à l'essai l'arrêtent à 55 s (25°) au lieu de 72 s.
  Hypothèse à vérifier sur GPU : ce que la vue partielle du dessus donne
  vraiment (ici, la vérité du juge dégradée).

### 15.3 Pesée : les -14 % expliqués ; la marge sur le poids le plus prudent

- Le poids de 2137 (8,4 N pour 9,8) : le moment du contact (le carton qui
  tourne entre les paumes) lu comme une force. Moindres carrés force +
  moment sur les 101 lectures : 9,72 N (-0,9 %), mais 4,5 N d'écart type par
  lecture (contre 0,99) : trop bruité comme méthode.
- La marge de frottement se juge désormais sur le plus prudent de la pesée
  et de la médiane du poids lu sur la foulée : une pesée trop légère ne la
  rend plus optimiste (test_port_sans_derive §6). Remplacé depuis : jamais
  le poids lu en marchant, le poids lu base arrêtée à la fin du retour, ou
  la pesée seule avec une calibration de charge (§16.3).

### 15.4 Calibration de charge sur une table connue du site

- La masse de référence est posée par l'opérateur sur un emplacement libre de
  la table de prise (dans la carte du site) ; le robot la cherche, l'accoste
  et la prend par la façade de l'app (`FacadeServices.calibrer_charge`),
  exactement comme un carton (la prise de T1, la même exemption du gardien).
  Une personne qui approche est détectée et arrête le robot pendant la
  calibration (test_calibration_charge_site). T1 calibre par défaut ;
  `--sans-calibration-charge` reste pour les essais.

### 15.5 Préparation commune des bancs (banc_prise)

- `preparer_scene` (mains caoutchouc et éclairage après les corps rigides,
  puis ce qui précède le départ de la physique, puis `world.reset()`),
  `demarrer_services`, `objets_inconnus` / `plateau_site` (aucun objet posé
  devant le robot hors des tables du site) : appelés par T1 et par le banc
  de posture. Trois défauts de banc en trois soirs venaient de cet ordre,
  recopié à la main.

### 15.6 Se pencher et plier les jambes, dans l'app de tri et le planificateur

- Limites du banc de posture, inchangées (`BornesPosture`) : torse 0,35 rad au
  plus demandé, bassin 10 cm au plus, marge d'équilibre 2 cm au moins ; toute
  consigne passe par `LocomotionService.posture` (bornes, gardien de
  proximité, équilibre).
- Les jambes d'abord pour descendre (`plan_posture` : mains plus haut que le
  carton, ou bras qui n'atteignent pas ; `abaissement_pour_deposer` : plateau
  bas), le torse pour aller plus loin (`plan_penche`).
- La prise se calcule sur la taille et le bassin MESURÉS (`_planifier`) : la
  marche ne suit la taille qu'en partie (65 à 95 %, banc de posture) ; le
  journal de l'app dit le torse demandé et le mesuré.
- App de tri (façade) : posture prise une fois la base arrêtée à la pose de
  prise, ARRIVE seulement atteinte ; on ne repart que droit (le torse
  redressé l'objet tenu en place, puis les jambes) ; plateau bas : jambes
  pliées, puis dépose.
- Planificateur (`planifier_prise(postures=True)`) : si rien ne passe debout,
  les candidates refusées pour la portée, la garde des avant-bras ou des
  mains plus haut que le carton sont réévaluées jambes pliées puis torse
  penché (couples, équilibre et chemins compris, redressement vérifié).
- Robot simulé : carton sur une table de 66 cm pris jambes pliées de 7,5 cm ;
  dépose sur un plateau de 64 cm (sous les 68 cm qu'atteignent les bras
  debout) jambes pliées de 5 cm, à 3 mm près ; 56 cm : refusé avant de
  bouger (test_posture_tri).

### 15.7 Campagne de cartons

Les 120 cartons de la campagne (graine 20261118 ; même robot simulé, mêmes
erreurs de couples), essayés comme sur le banc T1 (planificateur, prise,
port, dépose à leur place). « Faisables » : ni trop lourds, ni trop larges,
ni hors de toute portée, ni (désormais) trop bas pour une prise en pendule.

Table de la scène T1 (80 cm) :

| | main | cette PR, debout | cette PR, postures |
|---|---|---|---|
| faisables | 33 | 21 | 21 |
| déposés | 6 | 3 | 3 |
| reposés (dont faisables) | 3 (1) | 7 (5) | 7 (5) |
| refus des faisables | dépose 18, trop lourd 5, avant-bras 3, glisse 1 | trop lourd 11, dépose 3, glisse 3, trop lourd ou glissant 1 | les mêmes |
| cas interdits | 0 | 0 | 0 |

- 12 faisables de moins : 13 cartons de moins de 18 cm, trop bas pour une
  prise en pendule (dont 2 déposés sur main, n° 15 et 75) ; un de plus (n° 40).
- Déposés sur main, reposés ici : n° 85, la marge jugée sur le poids lu
  (11,0 N, plus que les 10,1 pesés ; vrai 9,55) passe à 1,94 aux plafonds des
  bras (§15.3 : la prudence demandée) ; n° 105 (0,22 kg), « ne pèse plus »
  sur un poids lu bruité (0,8 N pour 2,5 au levage) : arrêt sûr, à tort.
  Gagné : n° 69.
- Avec le poids qui chute jugé depuis le niveau du début du port (§15.11) :
  4 déposés (n° 105), le reste inchangé.
- Les postures n'y changent rien : sur cette table, rien n'est trop bas
  pour les mains, et les cartons trop loin qu'un torse penché atteindrait
  font dépasser leur plafond aux épaules (10 N·m) avec la masse maximale
  (1,2 kg), bras tendus.

La même campagne sur une table de 66 cm (les cartons posés dessus, déposés
à leur place) :

| | debout | jambes et torse |
|---|---|---|
| déposés | 1 | 6 |
| reposés | 1 | 4 |
| refus des faisables | trop bas pour les mains 14, dépose 1 | trop bas pour les mains 6 (plus de 10 cm de jambes), dépose 1, contact 1, trop lourd ou glissant 1, glisse 1 |
| postures | — | jambes pliées de 2,5 cm (4), 5 cm (6), 7,5 cm (5), 10 cm (2) |
| cas interdits | 0 | 0 |

### 15.8 Après la revue et la première CI

La première CI dépassait ses 45 min (annulée à 90 %) et 8 tests échouaient.

- Temps : la cinématique inverse recalculait la main au même angle 3 fois
  de plus par tour (4 passes au lieu de 7, les mêmes nombres) ; campagne de
  cartons 193 → 154 s, comme sur main ; suite de la CI 38,6 min. Puis la
  cinématique directe garde ses 16 derniers calculs au lieu du dernier
  (retrouvés : 54 → 81 % ; les mêmes nombres au bit près) : tests de port
  −30 à −36 %, campagne 154 → 133 s (la CI du commit de l'hystérésis,
  sur une machine deux fois plus lente en calcul, avait dépassé 45 min).
- Se pencher : `plan_penche` vérifie les chemins comme le planificateur, et
  que le torse se redresse l'objet tenu là où le retour ou le levage le
  laisse (table de 70 cm, carton à 29 cm : il était pris penché, puis plus
  moyen de se redresser ni de marcher).
- Redressement : la consigne du torse reste droite sous 1 mrad mesuré (une
  taille lue à 0,05° bloquait le départ) ; un délai, l'échec dit au-delà.
- Placement : en profondeur, les mains à la moitié de ce que la ligne des
  mains admet autour du centre de gravité (`tolerances_cg`), corrigées avant
  de fermer ; `corrections_max` 2 → 3 (bras affaissés de 0,25 rad : la prise
  tient de nouveau).
- Planificateur : la graine de la cinématique inverse des candidates
  suivantes vient d'une candidate à portée (`pick()` du SDK refusait un
  carton que le planificateur retenait seul).
- Distance de prise : refusée si les mains ouvertes n'atteignent pas les
  faces.
- Calibration de charge, au robot simulé (décision de revue) : gains des
  coudes retrouvés à 3 % près (−2,7 %) ; la pesée de ce robot simulé lit
  1 % de moins aux gains vrais (poignets très souples, efforts calculés sur
  les bras non déformés), la calibration l'absorbe ; la pesée calibrée reste
  à 2 % près.
- Carton tourné de 11°, au robot simulé (décision de revue) : poignets
  × 0,5 ; à × 0,25, son modèle de contact n'a plus d'équilibre pendant le
  levage.

Campagne de cartons refaite avec ces corrections (chiffres du §15.7) : 3 déposés,
7 reposés, aucun cas interdit, comme avant elles ; un refus « trop lourd »
devient « glisse au port ». Table de 66 cm : inchangée.

### 15.9 Campagne : de 6 à 3 déposés depuis la PR #35, carton par carton

La campagne refaite au commit de fusion de chaque PR depuis #35, puis aux
commits de cette PR (les mêmes 120 cartons, la même graine) :

| code | déposés |
|---|---|
| #35 | 6 : n° 15, 64, 70, 85, 90, 105 |
| #36 | 6 : n° 90 perdu, n° 75 gagné |
| #37 à #41 (main) | 6 : n° 15, 64, 70, 75, 85, 105 |
| cette PR, marge sur le poids le plus prudent (§15.3) | 5 : n° 85 perdu |
| cette PR, rotation entre les paumes (§15.2) | 5 |
| cette PR, prise en pendule (§15.1) | 3 : n° 15, 75 et 105 perdus, n° 69 gagné |
| cette PR, jusqu'à l'hystérésis | 3 : n° 64, 69, 70 |
| cette PR, poids qui chute depuis le niveau du port (§15.11) | 4 : n° 105 retrouvé |

- n° 90 (#36 ; 17,5 cm de haut, 0,44 kg) : refusé avant de bouger, « dépose
  impossible ensuite » : la garde des avant-bras vérifiée aussi aux bornes
  de l'erreur d'approche (§11). Voulu ; et il serait trop bas pour la prise
  en pendule. n° 75, gagné par #36 : ses mains s'ouvrent sur place.
- n° 85 (0,97 kg) : la marge jugée sur le poids lu sur la foulée (11,0 N ;
  pesé 10,2 ; vrai 9,55), 1,94, sous le coefficient 2, et les bras à leurs
  plafonds n'en serrent pas plus : reposé, jamais lâché. Voulu (§15.3) : la
  marge n'est plus jamais calculée sur un poids plus léger que celui lu ; ce
  carton-ci, le poids lu est trop lourd de 15 % (sur le vrai poids, marge
  2,2) ; à 21 h 37, la pesée était trop légère de 14 %.
- n° 15 (17 cm) et n° 75 (18 cm) : refusés avant de bouger, « trop bas pour
  une prise en pendule » (mains au moins 3 cm au-dessus du centre de
  gravité, contact 3 cm sous l'arête du dessus). Voulu (§15.1) : la prise qui
  a laissé tourner le carton de 21 h 37 n'est plus faite.
- n° 105 (0,224 kg, 2,2 N) : « le carton ne pèse plus sur les mains » au port,
  alors qu'il est tenu (marge vraie 6,6, rotation 0°) : reposé, à tort. Un
  défaut, que la prise en pendule a fait apparaître : dans sa posture, le
  poids lu sur les couples est 1,6 fois plus bruité (0,43 → 0,68 N
  d'écart-type sur 0,1 s, bruit des couples du banc GPU), et son décalage,
  qui dépend de la posture, n'est plus celui du levage, où se prend la
  référence (le plus grand poids lu depuis le levage) : 40 % de cette
  référence tombe au niveau du poids lu au port. Sur 16 tirages du bruit
  des couples, port de 10 s : 15 déposés avant la prise en pendule, 11
  après ; le poids taré (le biais des couples s'y annule) n'y change rien
  (11). Corrigé, sur décision (§15.11) : la chute jugée depuis le niveau lu
  au début du port, dans sa posture.
- n° 69 (1,08 kg), gagné par la prise en pendule : refusé avant (« dépose
  impossible ensuite »), posé.

### 15.10 Hystérésis des écartements des mains (`hysteresis_ecart_m`, 3 mm)

Sans elle, après un vrai écartement des mains (au-delà de
`ecart_face_port_m`, 5 mm), le resserrage s'arrêtait l'écart revenu à 5 mm,
au ras du seuil ; l'écart lu, bruité, le repassait aussitôt : un 2e
écartement compté, transport interrompu, le carton tenu.

- Le bruit de l'écart lu, en marchant : 0,2 à 0,45 mm par lecture
  (écart-type autour de sa médiane sur 0,3 à 0,5 s, hors l'arrondi au mm du
  journal ; essais GPU 17 h 16, 18 h 21, 21 h 37), 2 mm au plus d'une lecture
  à l'autre. Les grands écarts du journal (jusqu'à 11 mm) sont ceux de la
  consigne (les resserrages), pas du bruit.
- Boucle simulée : un vrai écartement de 7 mm, que le resserrage résorbe
  (0,25 à 1 mm par lecture tant que la base est arrêtée), puis 10 s d'écart
  lu avec ce bruit (0,3 ou 0,45 mm, 4 000 essais par cas). Transport
  interrompu à tort :

| hystérésis | sur le compte seul | le compte et la reprise de la base |
|---|---|---|
| aucune (avant) | 59 à 100 % | 59 à 100 % |
| 1 mm | 19 à 100 % | 10 à 87 % |
| 2 mm | 1 à 83 % | 0 à 8,5 % |
| 3 mm | 0 à 1 % | 0 à 0,1 % |

- Retenu : 3 mm, sur le compte et sur la reprise de la base, comme
  l'hystérésis de la marge (arrêt sous 2,0, reprise au-dessus de 2,2) :
  arrêtée pour un écartement, la base ne repart que l'écart revenu sous
  2 mm (le resserrage l'y amène) ; alors seulement l'écartement finit et le
  suivant peut compter. Sur le compte seul, le resserrage s'arrêtant à 5 mm,
  l'écartement ne finirait presque jamais : un vrai 2e écartement ne
  compterait plus.
- Les bras à leurs plafonds (rien de plus à serrer ; carton de 1 kg en
  pendule : lacets des poignets à 0,1 N·m du leur) : la base repart l'écart
  revenu sous 5 mm, comme avant l'hystérésis (comme la marge,
  `reprise_aux_plafonds`) ; l'écartement reste en cours : repasser le seuil
  arrête la base, sans compter un 2e écartement.
- Ce qu'elle coûte, à 21 h 37 : l'écart lu est redescendu à 0 mm entre les
  deux premiers écartements de l'essai (52,9 s) ; le 2e compte au même
  instant (55,0 s, rejeu). Recalculé sur le journal (arrondi au mm), l'écart
  est revenu au seuil 0,6 s après le premier écartement, sans être
  redescendu sous 3 à 4 mm : sans hystérésis, il pouvait compter pour un 2e
  (52,7 s, carton tourné de 21°) ; avec, le 2e compte à 54,1 s (23°). La
  caméra reste le premier signal (arrêt à 7,7°, §15.2).
- Inchangés : le seuil (5 mm), 2 écartements en 10 s, l'écart qui grandit
  de 2 mm malgré le resserrage, la durée du resserrage (1 s), les plafonds.

### 15.11 Poids qui chute, depuis le niveau du début du port (décision sur la PR #42)

Avant : le poids lu sur 0,1 s sous 40 % du plus grand poids lu depuis le
levage, pendant 0,15 s. Ce plus grand se prenait dans d'autres postures
(levage, retour) : le décalage des couples, qui change avec la posture, ne
s'y annulait pas, et il retenait les pointes du bruit. Prise en pendule, le
carton n° 105 (0,22 kg, 2,2 N) tenu y était lu sous le seuil (§15.9).

Maintenant : le poids lu sur 0,1 s plus bas que le niveau du début du port
de plus de 60 % du poids pesé (1 - `part_poids_min`), pendant 0,15 s.

- Le niveau : la moyenne des lectures de la première foulée du port (1 s),
  dans sa posture, sans celles des 0,3 s les plus récentes tant qu'elle se
  remplit (`recentes_niveau_s`), puis figée ; repris à chaque nouvelle
  posture (fin d'un geste du port). Pas encore lu (ses 0,4 premières
  secondes) : le plus bas de la pesée et du poids lu sur 0,1 s en entrant au
  port (ci-dessous). Une chute en cours garde le niveau d'avant elle (lâché
  dans la première seconde, les lectures d'après l'abaisseraient : jamais
  vu, prise normale).
- Encore jeune, le niveau est incertain : la chute doit le dépasser aussi de
  deux fois son incertitude (`sigmas_niveau_port` ; l'écart-type de ses
  lectures, jamais moins que celui d'une lecture à la pesée, sur la racine
  de leur nombre). Sans elle, sur le bruit réel des essais GPU, plus de
  fausses alertes que l'ancienne règle à 5 et 10 N ; sans le plancher de la
  pesée, deux lectures presque égales par hasard (7,90 et 7,89 N) la
  faisaient tomber à rien.
- Sans pesée : l'ancienne règle.

`test_poids_qui_chute` (robot simulé, carton de 1 kg ; prise en pendule, et
normale : mains visées au centre de gravité) :

| | prise en pendule | prise normale |
|---|---|---|
| lâcher total, les deux mains ouvertes de 2,9 cm | lâché à 0,18 s ; poids 0,18 s après ; vu d'abord à 0,04 s (rotation) | lâché à 0,14 s ; poids 0,12 s après ; vu à 0,04 s (rotation) |
| lâcher total, le bras droit à 30 % de sa raideur | lâché à 0,06 s ; poids 0,24 s après ; vu à 0,02 s | lâché à 0,06 s ; poids 0,24 s après ; vu à 0,02 s |
| lâcher total dès l'entrée au port (niveau pas encore lu), les deux mains ouvertes | lâché à 0,16 s ; poids 0,18 s après ; vu d'abord à 0,16 s (mains écartées) | lâché à 0,14 s ; poids 0,12 s après, le premier à le voir |
| lâcher total dès l'entrée au port, le bras droit à 30 % | lâché à 0,06 s ; poids 0,24 s après ; vu à 0,04 s (rotation) | lâché à 0,06 s ; poids 0,24 s après ; vu à 0,04 s |
| lâcher total 0,2 s après l'entrée au port, les deux mains ouvertes | lâché à 0,16 s ; poids 0,18 s après ; vu à 0,04 s | lâché à 0,14 s ; poids 0,12 s après ; vu à 0,04 s |
| lâcher partiel : glisse sans tomber | 4,7 cm (mains ouvertes de 0,089 rad) ; poids lu −11 % ; marge sur 0,3 s à 0,26 s, 0,24 s après le début du glissement | 5,3 cm (0,083 rad) ; poids lu −13 % ; marge à 0,26 s, 0,24 s après |

- Le lâcher partiel n'était pas vu par le poids avant non plus : pendant le
  glissement, les mains portent encore ce que leur frottement retient ; le
  poids lu ne baisse que de 4 à 22 % (glissés de 1,3 à 8,8 cm), sous les 60 %
  de la règle et sous les 40 % de l'ancienne. Ce qui le voit : la marge de
  frottement sur 0,3 s (les forces normales, avec le frottement prudent 0,8 ;
  ce carton en a 1,2) sous 1, « un vrai desserrage », 0,20 à 0,24 s après le
  début du glissement.
- La limite, inchangée : un carton plus glissant que le frottement prudent
  (0,7) tombe 0,2 à 0,3 s après que les mains s'ouvrent, vu au même moment
  (mains écartées, marge), puis par le poids 0,22 s après. Rien de ce que
  l'OS lit ne le voit glisser avant.

Les 0,4 premières secondes du port, avant que le niveau soit lu : d'abord
sans référence, un lâcher y était vu tard par le poids, ou jamais (la panne
de 0 à 0,6 s après l'entrée au port) : dès l'entrée, jamais, ses lectures
dans le niveau ; prise normale, seule la marge l'avait vu (base arrêtée,
« on resserre »), le port jamais interrompu, le carton par terre ; les deux
mains ouvertes à 0,04 s, jamais non plus ; de 0,04 à 0,22 s, 0,20 à 0,46 s
après que le carton a quitté les mains. L'ancienne règle, elle, avait
toujours sa référence.

Maintenant, tant que le niveau n'est pas lu : le plus bas de la pesée et du
poids lu sur 0,1 s au premier pas du port, à l'incertitude d'une moyenne de
5 lectures (celle d'une lecture à la pesée sur racine de 5). La panne à tout
instant de ces 0,4 s : vu par le poids 0,12 à 0,24 s après que le carton a
quitté les mains, comme plus tard.

- Ni la pesée seule (une autre posture) : sur les 21 ports de la campagne
  (n° 29, 64, 69, 70, 85 et 105 ; 15 tirages du bruit des couples du n° 105,
  le 16e refusé à la pesée), la plus grande baisse du
  poids lu dans les 0,4 premières secondes, carton tenu, atteint 1,09 fois le
  seuil sous la pesée : le n° 105 (pesé 1,95 N) lu −0,2 N en entrant au port
  en pendule, une fausse alerte. Ni le poids lu en entrant seul (la fin du
  geste, en mouvement) : 0,80 fois le seuil au pire. Le plus bas des deux :
  0,59 fois au pire (n° 105, tirage 0).
- Sur le bruit réel des essais GPU (tableau plus bas), les mêmes fausses
  alertes qu'avant : la référence du début du port n'en ajoute aucune.
- Limite : un carton que les couples lisent déjà presque nul en entrant au
  port (n° 105 : −0,2 N pour 2,2) n'a pas de chute de poids à montrer ; un
  lâcher n'y est vu que par les autres contrôles (rotation, mains écartées,
  marge).

Fausses alertes sur le bruit réel des essais GPU (17 h 16, 22 h 04, 18 h 21 :
27 s de port ; 25 ports de 10 s au plus, commencés chaque seconde ; un carton
de W N lu W + le bruit de l'essai autour de son niveau ; la règle de l'OS
rejouée, `_surveiller_port`) :

| carton | relevé par l'OS (0,3 s) : nouvelle / ancienne | recalculé à chaque lecture : nouvelle / ancienne |
|---|---|---|
| 2,2 N | 0 / 0 | 1 / 17 |
| 3 N | 0 / 0 | 0 / 10 |
| 5 N | 0 / 0 | 0 / 0 |
| 10 N | 0 / 0 | 0 / 0 |

- Relevé par l'OS : la moyenne de 0,3 s qu'il a écrite au journal (plus
  lisse que les 0,1 s de la règle : borne optimiste). Recalculé : le poids
  de chaque lecture refait depuis les couples et angles relevés, comme
  `_force_main` (pesanteur verticale, biais des couples inconnus : un
  décalage constant ; une lecture au lieu de cinq : borne pessimiste) ;
  vérifié sur le levage de 21 h 37 à 50 Hz (sa moyenne sur 15 lectures contre
  le relevé de l'OS : corrélation 0,992). Bruit d'une lecture bras
  immobiles : 0,95 N (17 h 16), 1,02 N (21 h 37) ; en marchant, 2,8 N.
- Les vrais glissements GPU : 21 h 57, vu par les deux règles au même
  instant ; 21 h 37 (tourné de 50°, glissé de 8 cm), le poids lu est resté
  vers 10 N jusqu'à la fin, vu par les écartements et la caméra (§15.2).
- Robot simulé, n° 105 porté 10 s, 16 tirages du bruit des couples : 1
  fausse alerte (pesé 1,6 N pour 2,2 vrais) au lieu de 4 ; un tirage reste
  refusé à la pesée (« ne pèse pas sur les mains », 0,8 N, au moins 1),
  inchangé. Campagne : 4 déposés (n° 64, 69, 70, 105), le reste inchangé.

## 16. Essai T1 du 25 novembre 2026, 16 h 43 : prise en pendule tenue, calibration non faite, port interrompu

Essai GPU de main après la PR #42 (zip `t1_20261125_1643`).

- La prise en pendule tient : « ligne des mains au serrage : +0.2 cm en
  profondeur, +5.7 cm en hauteur » ; le carton ne tourne plus au port (mains
  1,6° au plus ; juge : roulis −1,3°, tangage 0,5°, contre −50° à 21 h 37).
  Contacts : 2 vrais, 0 manqué, 0 faux.
- Calibration de charge non faite : « accostage en échec (EN_ROUTE) », le
  robot arrêté 90 s par le gardien devant un obstacle en (3.23, 0.41),
  « PAS une personne » (§16.1, §16.2).
- « transport interrompu : marge 1.89 … sur les 11.0 N lus sur la foulée,
  plus que les 9.3 pesés », le carton tenu (vrai 9,81 N) (§16.3).

### 16.1 La masse de référence au sol

La vue extérieure montre, à 6,9 s, la masse de référence (verte) projetée
au-dessus du carton rouge de l'emplacement du milieu, puis au sol, à gauche
du robot, en (3.23, 0.41) : dans la zone de marche, hors des tables du site.
Elle n'était pas créée deux fois : le banc T1 remplissait la table de prise
AVANT la boucle (`operateur(0.0, stats)`, « table remplie au départ »), puis
posait la masse sur l'emplacement du milieu, déjà occupé (le carton rouge
était là : « cartons : rouge réel (1.685, 0.020, …) » au journal de la
calibration des couples). Deux corps posés l'un dans l'autre : la physique a
éjecté la masse. Le gardien l'a vue, à raison, comme un obstacle inconnu à
0,9 m : on ne le touche pas.

Corrigé dans le banc (rien dans l'OS) :
- la table de prise n'est remplie qu'une fois la calibration de charge finie
  (dans la boucle, comme le disait déjà son commentaire) ;
- la masse n'est posée que sur un emplacement libre (`banc_prise.
  chevauchements` : aucun carton du banc dessus), sinon pas posée, et dit ;
- tombée au sol, l'opérateur la retire et le journal le dit (comme les
  cartons tombés) ; la calibration est alors « non faite ».

`test_banc_posture` : deux objets jamais posés l'un dans l'autre (la masse
sur l'emplacement du milieu de la table remplie comme à 16 h 43 : occupé ;
table vide, voisins à 40 cm, parcs éloignés : libre) ; aucun objet posé par
le banc T1 dans la zone de marche inconnu du site (table remplie après la
calibration, emplacement vérifié avant de poser, masse tombée retirée) ; ceux
du banc de posture sur son plateau déclaré.

### 16.2 L'alerte « même cause » n'est pas partie pendant la calibration

Arrêté 90 s pour la même cause, aucune alerte au journal : l'alerte (20 s,
`ConfigTri.alerte_meme_cause_s`) est celle de la mission (`TriColis.pas`),
qui ne commence qu'après la calibration de charge ; la calibration, elle, est
menée par le banc, par la façade, hors de la mission. Maintenant la
surveillance est une classe à part (`logique.ArretMemeCause`), la même pour
la mission et pour la calibration du banc : « ALERTE (calibration de charge)
robot arrêté par la sécurité depuis 20 s, toujours pour la même cause : … ».
`test_arret_meme_cause` §5 : 90 s d'arrêt hors de la mission, une alerte à
20 s, avec la cause.

### 16.3 Le poids de la marge, jamais lu en marchant (décision sur l'essai)

Décision : le poids de la marge de frottement n'est jamais lu en marchant
(`securite_serrage` couvre déjà les charges de la marche, elles étaient
comptées deux fois) ; avec une calibration de charge valide, la pesée seule ;
sans, le plus grand de la pesée et du poids lu base arrêtée.

Le poids lu base arrêtée : la médiane des `fin_retour_s` (0,5 s) dernières
secondes du retour (la base ne marche qu'au port, les bras arrivent en
posture de port, le serrage est fait), figée à l'entrée au port et dite au
journal. Pas les arrêts du port : le resserrage y change le serrage, et le
poids lu avec. Sans retour (prise sans mesure), la médiane du poids lu sur la
foulée, comme avant (la plus prudente).

Ce que disent les relevés (`test_rejeu_port_t1643`, `test_rejeu_port_t2137`
§4, `test_rejeu_port_t2204` §3) :

| essai | pesé | fin du retour, base arrêtée | au port, en marche | au port, base arrêtée (resserrage) | vrai |
|---|---|---|---|---|---|
| 16 h 43 | 9,28 (−5 %) | 10,36 (+6 %) | 10,31 | 10,69 | 9,81 |
| 21 h 37 | 8,41 (−14 %) | 10,89 (+11 %) | 10,48 (tout le port) | — | 9,81 |

- Le poids lu en marchant n'est pas plus haut que base arrêtée : l'excès sur
  le vrai poids (+6 % à 16 h 43) est un biais de l'estimation sans
  calibration dans la posture de port (gains des coudes, serrage), pas les
  secousses.
- 16 h 43, rejoué sur la règle du port de l'OS (la marge du relevé ramenée
  au poids retenu ; le poids de l'essai pris au journal à chaque arrêt) :
  sans calibration, la règle retient 10,36 N, l'issue ne change pas (7 arrêts,
  le dernier jamais repris) ; avec la calibration de charge (la pesée seule) :
  au vrai poids, 2 arrêts repris, 2 % en dessous aucun, le port continue ;
  2 % au-dessus, le dernier arrêt est encore en cours à la fin du relevé. La
  marge réelle (juge) va de 2,06 à 2,19 : ce carton de 1 kg, aux plafonds des
  bras, ne se porte qu'avec un poids juste. La pesée seule sans calibration
  (9,28 N) n'arrêterait pas la base, mais elle est optimiste de 6 % : jamais
  retenue sans calibration.
- 21 h 37 : sans calibration, 10,89 N (fin du retour) contre 8,41 pesés : la
  marge n'est pas optimiste (sur la pesée seule, elle l'aurait été de 17 %).
- 22 h 04 : sans calibration, au moins la pesée longue (10,27 N) : le dernier
  arrêt n'est toujours pas repris ; avec la calibration, à 2 % près, chaque
  arrêt est repris.

`test_port_sans_derive` §6 : pesée trop légère → la marge sur le poids lu
base arrêtée ; pesée plus lourde → sur elle ; calibration valide → la pesée
seule ; le poids lu au port qui monte (comme en marchant) → la marge ne le
suit plus (avant : elle le suivait) ; le journal dit sur quel poids ; sans
retour, la foulée, comme avant.

## 17. Repose sûre (décision sur la PR #35)

Décision : « Repose sûre : même chemin rigide vérifié que la dépose,
serrage gardé jusqu'au contact avec la table, ouverture vérifiée ; un carton
qui tombe en repose devient un cas interdit de la campagne. »

### 17.1 Ce qui faisait tomber le carton

- `poser()` sans plateau, en prise mesurée (la repose à sa place, après une
  dépose refusée ou impossible), interpolait les angles des bras jusqu'à
  ceux du serrage (état POSE) : les mains ne restaient pas un corps rigide
  avec le carton. Rejoué sur main : le n° 1004 du balayage (30 cm de large),
  l'essai de dépose du planificateur fidèle (mains au contact, et non
  serrées au plus) : pris, porté, dépose à sa place impossible en bas
  (« les mains ne s'y ouvriraient pas sur place (vu en bas) »), puis reposé
  par POSE : « mains qui ne serrent plus », tombé. (Le n° 1005 de #35 est
  aujourd'hui refusé plus tôt, couple du poignet.)
- La repose au levage (carton qui tourne, pèse mal, calibration de charge)
  descendait par la cinématique de la prise, position seule ; là où elle
  échouait, elle passait à l'interpolation des angles : n° 51 (1,37 kg,
  pesée impossible), les mains 2,8 cm plus bas d'un pas. Et elle desserrait
  vers l'ouverture du placement : la fermeture en pendule descend en
  fermant, donc à l'envers les mains remontent, ~2 cm encore au contact
  (n° 1004 : 2,2 cm).
- Le robot simulé ne portait pas le carton pendant la repose : ni équilibre
  entre les mains, ni glissement, et une main qui lâchait n'y était pas une
  chute. Le n° 1004 finissait au sol sans chute comptée ; le n° 51 retombait
  « à sa place » sans rien dire.

### 17.2 La repose, désormais

`ManipulationService._redescendre`, pour toutes les reposes :
1. le chemin de la dépose, en corps rigide : devant, à la hauteur où il est,
   puis vers le bas, jusqu'à sa place (le milieu des mains au serrage) ; tout
   le chemin vérifié avant de bouger (`_chemin_rigide`, pas de 2 mm), comme
   `_depose_possible` ; au levage aussi, le corps rigide partant d'ici
   (`_figer_rigide`, commun avec le retour) ;
2. serrage gardé jusqu'à sa place sur la table, au plus à 5 cm/s ; arrêtée en
   chemin (une pose qui ne se tient plus), la repose n'ouvre pas : l'objet
   reste tenu, à reposer (« repose interrompue avant sa place sur la
   table ») ;
3. l'ouverture de la dépose, sur place : serrage relâché, mains écartées de
   `jeu_ouverture_m` de plus que le contact, sans remonter (à 5 mm près, comme
   la dépose), vérifiée avant de bouger ; plus l'ouverture du placement ;
4. rien de vérifié : rien ne bouge, l'objet reste tenu, avec la raison
   (« repose impossible : … »). Jamais d'interpolation des angles avec
   l'objet tenu.

`poser()` sans plateau (`_reposer_a_sa_place`) : ce geste, jusqu'à la
hauteur de la prise. Le robot encore là où il a pris l'objet, à l'erreur
d'approche près (2 cm, 3° : la position de l'objet perçue à la prise, revue
d'ici), il le repose à sa place, sur sa table, le décalage et la hauteur du
bassin rattrapés. Plus loin, aucune table n'est connue sous les mains : posé
devant lui à la hauteur de sa prise, comme avant, et le journal le dit
(« le robot n'est plus là où il l'a pris … aucune table connue sous les
mains »). Bras sans corps rigide (moins de six articulations commandées) :
comme avant.

Ce que ça change ailleurs :
- app de tri (postes sans plateau : colis ramené au poste de prise, ou posé
  sur place quand le retour échoue), collecte et évaluation VLA (la repose
  juste après la prise) : les mêmes gestes qu'avant, sans l'interpolation
  des angles ; refusés, l'objet tenu, si le chemin ou l'ouverture ne passent
  pas (l'app de tri réessaie, puis s'arrête proprement, colis en main) ;
- SDK : `ctx.place(None)` par ce geste ; refusé avec `OUT_OF_REACH`
  (« repose impossible »), l'objet tenu, si le chemin ou l'ouverture ne
  passent pas (API 1.4.1, correction sans changement d'interface). L'exemple
  `fetch` et `test_sdk_services_haut_niveau` lâchent ainsi la boîte au point
  de dépose, sans table : faut-il refuser `place(None)` loin de la prise ?
  À décider.

### 17.3 Robot simulé et campagne

- La descente de la repose est un geste du port pour le robot simulé
  (`SimulatedRobot._porte`) : le carton s'y met entre les mains, y glisse, et
  une main qui lâche est une chute ; pour la campagne aussi (perdu sans que
  l'OS le voie).
- Posé sur une table, un carton ne la traverse plus quand les mains
  descendent plus bas que leur prise (n° 51, glissé de 3,8 cm entre elles :
  elles glissent le long de ses faces).
- `essayer_carton(reposer=True)` : le carton porté est reposé à sa place au
  lieu d'être déposé. `test_campagne_cartons` §4 bis : chaque carton du
  balayage tenu, reposé ; un carton tombé en repose y est un cas interdit,
  comme au port.

### 17.4 Mesuré (graine 20261118, 120 cartons et le balayage)

- Réglages actuels : mêmes issues qu'avant, carton par carton (4 déposés, 6
  reposés, 110 refusés ; balayage 16 / 6 / 13), aucun cas interdit, n° 51
  compris (que le robot simulé corrigé aurait compté tombé avec l'ancienne
  repose).
- Balayage, chaque carton tenu reposé au lieu d'être déposé : sur main
  (POSE), 3 des 22 tombent pendant la repose, « mains qui ne serrent plus »
  (n° 1021 et 1022, frottement 0,6 et 0,7 ; n° 1030, retrait de 10 cm) ; avec
  la repose sûre, les 22 sont reposés à leur place, aucun cas interdit.
- L'essai de dépose fidèle du planificateur (mains au contact) ne rend aucun
  carton déposé : des 7 qu'il écarte aujourd'hui (n° 18, 114, 116, 1004, 1031
  à 1033), 6 échouent ensuite pour une autre raison (n° 18 : il glisse entre
  les mains, refusé ; les 5 autres : pesée impossible ou serrage
  insuffisant, reposés au levage) ; le n° 1004 voit sa dépose impossible en
  bas et est reposé (avant : tombé). Gardé prudent : il évite des prises qui
  finiraient refusées ou reposées.

`test_repose_sure` : repose du carton T1 (sur sa table, à sa place, serrage
gardé pendant la descente, lâché à l'ouverture seulement, sans remonter) ;
chemin ou ouverture qui ne passent pas : refusé, rien ne bouge
(`OUT_OF_REACH` pour une app) ; robot à 1 cm : reposé à sa place, le
décalage rattrapé ; à 5 cm : posé devant lui, à la hauteur de sa prise, et
dit ; pose perdue en chemin : pas d'ouverture en l'air ; repose pendant le
retour ; le n° 1004 avec l'essai fidèle, reposé sans chute.

---

## 18. Essai T1 du 26 novembre 2026, 15 h 28 : calibration jamais faite, poids lu incohérent

Essai GPU de main après les PR #43 et #44 (zips `t1_20261126_1528` et
`t1_20261126_1529`), T1 sans option, cartons de 1 kg. La prise réussit
(juge : 2 vrais contacts, 0 manqué, 0 faux ; lacet −3,6° tenu de la prise au
port) ; le transport est interrompu au départ du port. Trois points.

### 18.1 La masse de référence écartée comme « fantôme » : les pixels du fond

Journal : « calibration de charge non faite : masse de référence pas vue
sur la table de prise », sans dire pourquoi. Le diagnostic de la perception
disait le cube vert « écarté : 0.85 × 0.30 m (masque et profondeur), trop
grand pour un carton » (au plus 0,47 × 0,30).

**Cause, mesurée** (`test/test_fantome_de_loin.py`, scène T1 rendue par
lancer de rayons, caméra de tête, robot à la pose de départ) : à 1,3–1,5 m,
le cube de 24 × 20 × 20 cm fait ~100 px de large. Juste au-dessus de son
arête haute, la table C, à 5,8 m ; de part et d'autre, le sol, à 6,4 m. Un
masque qui déborde de 3 px met 5,4 % de ses points sur ce fond, à plus de
0,5 m derrière le cube : la taille, prise entre les 5e et 95e centiles, ne
s'en protège plus (5 %), et le cube mesure 4,60 × 0,41 m. À 1 px, 1,9 % ;
à 2 px, 3,7 % : 0,22–0,23 m, gardé. L'hypothèse est confirmée.

**Pourquoi le bleu, lui, a été repéré** (confiance 0,20) : même mécanisme,
même débord. Mais le cube vert est au milieu de la table (x = 4,0), droit
devant la table C : dans l'image, celle-ci est collée à son arête haute
(lignes 124–150 contre 149–239), alignée et presque aussi large (95 px contre
101). Le cadre du détecteur l'englobe avec lui (vu sur la vidéo), et son
masque avec : écarté à chaque image. Le bleu (x = 3,6) a l'étagère et le sol
derrière lui : gardé dès que le débord de l'image reste sous 3 px, écarté
au-delà (1,86 m à 3 px). Le débord varie d'une image à l'autre.

**Correction, à la racine** (`taille_metrique`) : avant les centiles, les
points dont la distance à la caméra s'écarte de la médiane du masque de plus
du diamètre du plus grand objet admis, hypot(0,47, 0,30) = 0,56 m, sont
écartés. Justification : deux points d'un même objet sont à moins de son
diamètre l'un de l'autre, et la médiane tombe sur l'objet, qui fait la
majorité du masque ; un point plus loin d'elle n'est pas sur l'objet. Moins
de 30 points restants : tout le nuage, comme avant.

Ce que le filtre écarte toujours (`test_fantome_de_loin` §3) : le cadre plein
image (fantôme du GPU, règle des 4 bords, inchangée) ; le même cadre décollé
des bords, masque sur le sol (le sol reste large de plusieurs mètres) ; une
vraie table de 0,85 m, de près comme à 2,1 m (0,76 × 0,24 m) ; le plateau de
la table de prise, 1,6 × 0,6 m, à 0,6 m comme à 1,3 m (0,92 et 1,43 m
mesurés) ; un objet de 6 × 4 × 5 cm (« trop petit »). Le cube du 26/11 est gardé à 3, 5 et 8 px de
débord (5,4 %, 8,4 % et 12,4 % du masque sur le fond), et avec le cadre qui
englobe la table C. `test_cadrage_attente` et `test_couleur_colis` passent
sans changer leurs attentes.

**De vrais cartons écartés pendant la marche ?** Oui, avant : le journal de
l'essai compte 2142 détections écartées pour 1962 inférences. Reproduit
(§4 du test) : robot de y = 0,5 à 1,0 m (caméra à 0,8–1,3 m des cartons),
débord de 3 px, 6 des 18 détections de vrais cartons écartées sans le
filtre de distance, toutes à 1,2–1,3 m (cartons des côtés mesurés 1,77 à
1,87 m, celui du milieu 4,60 m) ; avec lui, aucune.

**Plus jamais un échec muet** : quand la calibration échoue « pas vue », le
journal donne la dernière image, chaque détection et la raison de son rejet
(`FacadeServices.detections_vues`), par exemple « 2 détection(s) : détection
0.40 (1 % de l'image) écartée : 0.05 × 0.05 m (masque et profondeur), trop
petit pour un carton (au moins 0.10) ; … » ; un vert vu ailleurs que sur la
table de prise est dit aussi.

### 18.2 Poids lu 8,6 N puis 10,6 N pour 9,81 : un biais de posture, pas un défaut de mesure

Relevé `t1_prise_20261126_1529.csv` (couples et angles bruts, 50 Hz) :

| | pesée (57–59 s) | fin du retour (61,6–62,1 s) | TENU, bras immobiles (62,16–62,40 s) |
|---|---|---|---|
| OS (journal, CSV) | 8,56 (−13 %) | 10,6 (+8 %) | 10,8 |
| rejeu, couples et angles du CSV, bassin droit | 8,69 | 11,69 | 11,32 |
| rejeu, gain de coude 0,89 | 9,73 | 11,96 | 11,57 |

- **Pas la dynamique.** En TENU, bras immobiles (0,06 rad/s au plus), le
  poids lu reste entre 10,7 et 11,2 N (62,16–62,36 s, avant le resserrage).
  Pendant le retour, il passe de 8,3 à 11,0 N
  entre 60,0 et 60,5 s (coude de +0,11 à −0,13 rad), puis reste entre 10,2
  et 11,1 N quand les bras vont de 0,3 à 0,7 rad/s, et après leur arrêt : il
  suit la posture, pas la vitesse. Accélération du carton : 0,14 N au plus.
- **Les gains des coudes, en partie seulement.** Un gain de 0,89 sur les
  coudes (ce que la calibration de charge trouverait) rend la pesée juste
  (9,73 N), pas le retour : bras pliés, le coude ne porte qu'environ 1 N de
  la charge de chaque main, il faudrait un gain de 5,45 à gauche et 2,92 à
  droite. Aucun jeu commun aux deux postures (le meilleur, 0,725 et 1,310,
  rend 9,43 et 11,79 N).
- **Où naît l'écart** (couple mesuré − biais − pesanteur du modèle − Jᵀ ×
  charge vraie, par articulation) : à vide, 0,23 N·m au plus (+0,2 N sur le
  poids). Bras tendus, −1,0 N, venus du roulis et du lacet d'épaule, en
  miroir (−0,70/+0,54 et −0,72/+0,66 N·m). Bras pliés, +1,2 N, venus du
  tangage d'épaule (−0,41/−0,25 N·m : +1,5 N à lui seul).
- **Ni un point de contact faux, ni les moments des paumes.** Point de
  contact de 0,05 à 0,17 m : le rapport plié/tendu reste de 1,28 à 1,33,
  aucune valeur ne rend les deux justes. Force et moment de chaque paume (6D,
  7 articulations) : 8,8 N à la pesée, 16,9 N en TENU, trop bruité.
- **La chaîne de mesure est juste** : rejouée sur les couples bruts, la
  pesée de l'OS à 0,15 N près ; au retour, le rejeu est de 0,6 à 1,2 N
  au-dessus, ce que l'inclinaison du bassin (absente du CSV ; 0,25 à 0,3 N
  par degré bras pliés) suffit à expliquer.

**Conclusion** : sans calibration de charge, l'estimation du poids a un biais
statique qui dépend de la posture (modèle URDF des bras contre le bras simulé
et ses mains caoutchouc) : −13 % bras tendus, +8 % bras pliés. Le même motif
qu'aux essais du 25/11 (−5 % / +6 %) et du 20/11 (−14 % / +11 %), §16.3. Ce
n'est pas un défaut de mesure du code : rien n'est corrigé ici. *Revu au §19.1
(essai du 3 décembre) : bras tendus, ce n'était pas un biais de posture, mais
le carton pesé encore en partie sur la table ; bras pliés, le biais est réel
(+6 à +7 % quand le carton reste immobile entre les paumes).*

**Ni une limite physique des mains à 1 kg** : au vrai poids, le serrage
requis est de 2 × 9,81 / (2 × 0,8) = 12,3 N par main (visé 13,3). Les mains
ont atteint 12,6 et 11,9 N à cet essai sans aucun plafond au journal, et
14,6 et 14,4 N le 6 novembre (§7).

**L'arrêt était juste.** Serré pour 8,6 N, le carton était tenu, en TENU, à
22,7 N au total (juge) : marge réelle 0,8 × 22,7 / 9,81 = 1,85, sous 2. Le
poids lu bras pliés (+8 %) l'a seulement fait voir plus tôt (1,72). Le serrage
réel a baissé de 7 % entre la fin du serrage (24,5 N, bras tendus) et le port
(22,7 N, bras pliés).

**Le remède** est la calibration de charge, que le point 18.1 débloque : gain
de coude ≈ 0,89, pesée ≈ 9,7 N, serrage requis 12,2 N, visé 13,2 N par main,
et la marge du port sur la pesée seule (§16.3). Rien n'est affaibli :
facteur 2, μ 0,8, hystérésis 2,0 / 2,2, seuil d'écartement des mains, lecture
base arrêtée, tous inchangés.

### 18.3 Cartons de 0,5 kg (`--masse-carton 0.5`) : confirmé, avec une réserve

- **Serrage** : requis 2 × 4,905 / (2 × 0,8) = 6,1 N par main, visé 7,1 N. Le
  serrage de prise seul est déjà de ~7 N par main (6,99 et 6,73 lus à cet
  essai, juge de 6,9 à 7,2 N) ; les mains sont montées à 12,6 et 14,6 N à
  d'autres essais : dans leurs capacités, largement.
- **Marge au port** : avec la calibration, ~0,8 × 13,3 / 4,9 = 2,2 (serrage
  visé, moins les 7 % perdus bras pliés comme à cet essai) : la base ne
  s'arrête pas. Sans elle, avec les biais de cet essai (−13 % / +8 %), le
  serrage de prise gardé (6,4 N visés, moins que les ~7 N déjà là) :
  0,8 × 12,8 / 5,3 = 1,93, sous 2.
- **Réserve, un obstacle dans le code** : au départ du port, la base marche
  avant le premier jugement de la marge. Celle-ci attend 15 lectures
  (`filtre_force` × 3, ~0,3 s) après l'entrée en TENU (`_garder_serrage`), et
  la façade n'arrête la base que sur `manip.penche`. À cet essai : TENU à
  62,16 s, la marge jugée à 62,4 s ; entre-temps le robot avait reculé de
  2,7 cm (cartons rouges vus depuis le robot), et encore 2,7 cm en
  s'arrêtant ; entre 62,36 et 62,66 s, le carton a roulé de −2,9° à −10,8°
  et descendu de 1 cm entre les mains (juge), et le resserrage qui a suivi n'a pas repris le serrage (mains
  écartées de 4 mm, serrage réel tombé à 9,0–9,3 N par main) : port
  interrompu. Avec la calibration, la marge des cartons de 0,5 kg passe et
  cet arrêt n'a pas lieu ; sans elle, il aurait lieu de la même façon.
  Non corrigé dans la PR #45 (« rien à changer » sur ce point) ; corrigé
  ensuite, sur décision : la marge jugée base arrêtée, avant le premier pas
  (§18.4).
- Le reste du chemin port → dépôt (poids qui chute, rotation vue par la
  caméra, écartements des mains, franchissement du plateau, dépose et
  ouverture vérifiées) n'a pas de seuil qui dépende de la masse en dessous de
  1 kg, hors `poids_min_n` (1 N) : la campagne de cartons variés dépose
  un carton de 0,22 kg (n° 105, §15.11).

### 18.4 La marge jugée base arrêtée, avant le premier pas (décision sur la PR #45)

Décision : « Oui pour la vérification de la marge base arrêtée, avant le
premier pas du port. »

- `ManipulationService.attente_marge` : vrai de la fin du retour au premier
  jugement de la marge de frottement, sur `filtre_force` × 3 lectures du
  serrage (15, ~0,3 s à 50 Hz), bras et base immobiles. La façade de l'app de
  tri arrête la base tant qu'il l'est, comme pour `penche`.
- Au premier jugement, la marge au moins `securite_serrage` (2) : la base
  part. En dessous : on resserre d'abord, base arrêtée, par le resserrage du
  port, inchangé (reprise au-dessus de 2,2, ou port interrompu). Le journal
  le dit : « port : marge de frottement X jugée base arrêtée, avant le
  premier pas (au moins 2 ; sur … N …) ».
- Aucune lecture du serrage pendant `duree_resserrage_s` (1 s) au départ du
  port : port interrompu, à reposer, « marge de frottement pas jugée au
  départ du port » ; ni attente muette, ni départ à l'aveugle (avant : la
  base partait, « serrage figé »).
- Couples non fiables (`couples_fiables` faux, serrage jugé en géométrie) :
  pas de marge à juger, pas d'attente, comme avant.
- Coût : ~0,3 s d'attente au départ de chaque port.

Rien d'affaibli : facteur 2, μ 0,8, hystérésis 2,0 / 2,2, seuil
d'écartement des mains, poids de la marge, lecture base arrêtée, inchangés ;
aucun test existant modifié.

`test_marge_avant_port` : carton T1 (jugée à 320 ms, marge 2,83, la base
part au même pas) ; le cas de l'essai (poids lu à la fin du retour au-dessus
de la pesée, marge du départ 1,67 : resserrage, base arrêtée, la base n'a
jamais eu le droit de partir) ; couples illisibles au départ (port
interrompu au bout de 1 s, la base jamais partie) ; la façade (aucune
consigne à la base tant que la marge est attendue, puis le recul de sortie).
Sur le code d'avant, 6 des 8 vérifications échouent : la base était libre
20 ms après la fin du retour, et la façade la faisait reculer à 0,12 m/s.

Hors de cette PR, signalé : les apps du SDK (`go_to`) ne lisent ni `penche`
ni `attente_marge` ; la marge du port n'y arrête pas la base, avant comme
après.

## 19. Essai T1 du 3 décembre 2026, 8 h 30 : pesée de 8,5 N malgré la calibration, port aux plafonds

Essai GPU de main après les PR #45 et #46 (zip `t1_20261203_0830`, le même
que `0829`), T1 sans option, cartons de 1 kg. La calibration de charge est
faite (masse de 1 kg pesée 9,69 N ; gains des coudes 1,042 et 0,936), la prise
du carton rouge réussit (juge : 2 vrais contacts ; ligne des mains 5,8 cm
au-dessus du centre de gravité), la marge est jugée base arrêtée avant le
premier pas (1,89, resserrage, 2,02). La base part, s'arrête 0,7 s plus tard
(1,99), et le carton glisse : « le carton ne pèse plus sur les mains », port
interrompu à 92,7 s, aucun carton au sol.

### 19.1 Pesé 8,5 N pour 9,81 : le carton n'avait pas quitté la table

Relevé `t1_prise_20261203_0830.csv`, les deux pesées comparées :

| | masse de référence | carton rouge |
|---|---|---|
| emplacement sur la table | x = 4,00 | x = 3,60 |
| lectures | 250 en 5,0 s | 100 en 2,0 s |
| gains des coudes | non (calibration) | 1,042 et 0,936 |
| poids lu par l'OS | 9,69 N | 8,53 N (taré 8,1) |
| rejoué, sans gain : main G / main D | 5,2 / 4,7 N | 5,1 / 3,6 N |
| mains mesurées montées depuis le serrage (4 cm commandés) | 0,9 cm | 1,2 cm |

- **Les postures sont presque les mêmes** : tangage d'épaule droite −2,3°,
  roulis des épaules +2,9° et +1,4°, taille à 0,2° près. Pour la même charge,
  le modèle prévoit des couples qui changent de 0,1 à 0,2 N·m. Bras gauche :
  c'est ce qui est mesuré, et la main gauche lit autant sur les deux (5,1 et
  5,2 N). Bras droit : ses couples changent de 0,3 à 0,5 N·m, et la main
  droite lit 1,1 N de moins ; la posture ne l'explique pas.
- **Ni la durée, ni le nombre de lectures, ni la tare** : les deux pesées sont
  stables (à ±0,09 et ±0,16 N), bras immobiles.
- **La cause : le carton reposait encore en partie sur la table.** Pour 4 cm
  commandés, les bras cèdent sous la charge : aux quatre pesées, les mains
  mesurées ne sont montées que de 1,0 à 1,4 cm depuis le serrage. Au début
  du retour, posture à peine changée (mains reculées de 1,4 cm au plus), le
  poids lu atteint le vrai poids à 3 % près une fois les mains montées de
  1,5 à 1,95 cm, puis le dépasse :

  | essai | pesée : mains montées, poids lu | retour : 97 % du vrai poids dès | puis, au plus (mains +1,6 cm au plus) |
  |---|---|---|---|
  | 20/11, 21 h 37 | 1,4 cm, 8,4 N | 1,95 cm (10,1 N) | 12,2 N |
  | 25/11, 16 h 43 | 1,0 cm, 9,3 N | 1,54 cm (9,5 N) | 10,9 N |
  | 26/11, 15 h 29 | 1,1 cm, 8,5 N | 1,74 cm (10,1 N) | 11,1 N |
  | 3/12, 8 h 30 | 1,2 cm, 8,5 N | 1,63 cm (9,5 N) | 10,6 N |

  Bras pliés, carton en l'air, les deux mains lisent autant (3/12 : 5,6 et
  5,9 N).
- **Les « −13 % bras tendus » de §18.2 étaient donc ce carton posé**, pas un
  biais de posture : la masse de référence, pesée bras tendus dans la même
  posture à 3° près et portée tout entière, se lit 9,69 N (−1,2 % ; 9,79 au
  rejeu sans gain). La calibration a corrigé les coudes d'après elle ; elle ne
  pouvait rien pour un carton resté sur la table.

**Correction, à la racine** (`ReglagesPrise.decollement_min_m`, 2 cm ;
`ManipulationService._monter_encore`) : la prise n'est confirmée et le carton
pesé qu'une fois le milieu des mains mesurées monté de 2 cm depuis le serrage,
au-dessus des 1,5 à 1,95 cm des quatre essais. Sinon le levage continue, du
manque, à la vitesse du levage d'essai, la commande au plus `hauteur_test_m` +
`levage_supplementaire_max_m` (4 + 4 cm) ; au-delà, ou hors de portée :
reposé, « carton pas décollé de la table … trop lourd pour ces bras ». Le
journal le dit : « levage prolongé : mains mesurées montées de 1,2 cm pour
4,0 commandés … ». La calibration de charge passe par le même levage : la
masse de référence est pesée décollée elle aussi. Le robot simulé (2,3 cm
mesurés) n'en est pas changé. Le seuil ne garde que 0,05 cm sur le 20/11 : le
prochain essai GPU le dira (montée mesurée et poids pesé au journal), à
relever si un carton y est encore posé à 2 cm.

**Bras pliés** (fin du retour, base arrêtée) : même posture à 1,5 cm et 3°
près au 25/11, au 26/11 et au 3/12 (le 20/11, OS d'avant, porte 7 cm plus
bas). Rejoué sans gain : 25/11 10,37 N (+5,7 %), 26/11 10,54 (+7,4 %), 3/12
9,75 (−0,6 %), 20/11 10,65 (+8,6 %) ; avec les gains des coudes du 3/12,
presque pareil (10,41 ; 10,56 ; 9,73 ; 10,63). Le 3/12 lit 7 % de moins que
le 26/11 dans la même posture : le carton y roulait entre les paumes (−6,7° à
−10,8°) et s'est échappé 1,2 s plus tard. Un modèle par articulation, deux
gains communs aux deux bras (tangage d'épaule 1,02 à 1,03, coude 0,96 à 0,98),
calé sur la masse bras tendus et un port bras pliés, ramène la masse à 9,72 à
9,79 N, le 25/11 et le 26/11 à 2 % près, mais met le 3/12 à −9 % et le 20/11
à +11 %.

**Critère « ±3 % bras tendus et bras pliés, sur les quatre essais » : pas
atteint, et aucune calibration ne l'atteint sur ces relevés.** Bras tendus,
aucun n'a de pesée statique du carton décollé (la seule d'une charge libre,
la masse du 3/12, est à −1,2 %) : la nouvelle pesée se vérifiera au prochain
essai GPU. Bras pliés, deux des quatre cartons tournaient ou glissaient entre
les paumes. Le biais bras pliés est réel (+6 à +7 % sur les deux ports où le
carton est resté immobile), mais aucune décision ne lit ce poids-là en absolu
avec une calibration valide : la marge du port se juge sur la pesée seule
(§16.3), la chute de poids depuis le niveau lu dans la même posture ; sans
calibration, il ne sert qu'au plus prudent des deux. Le corriger demanderait
de peser aussi la masse de référence en posture de port, et changerait le
contrat de la calibration (gains des deux coudes seuls, partagés
moitié-moitié, `test_calibration_charge`). **Décision (3 décembre 2026, PR
#47) : pas de calibration en posture de port pour l'instant, le déroulé
actuel est gardé ; à revoir après le premier dépôt sur GPU.**

### 19.2 Trop lourd pour ces mains en posture de port

- **Ce qui existait** : « trop lourd pour ces mains » n'était jugé qu'en haut
  du levage, bras tendus, d'après le serrage atteint dans cette posture
  (`_trop_lourd`). En posture de port, aux plafonds, la base repartait dès 2
  (`reprise_aux_plafonds`), et sous 2 le port s'interrompait, carton tenu.
- **Mesuré au 3/12**, en posture de port (face arrière du carton à 22 cm du
  bassin, torse hors d'atteinte), au resserrage : tangage du poignet droit à
  2,16 N·m pour un plafond de 2,2 (la moitié des 5 N·m du garde-fou, moins
  0,3 de garde), le gauche à 1,5 à 1,7. Serrage total ~21,5 N (estimé ; juge
  21 à 23 N) : marge 2,02 sur les 8,5 N pesés, 1,75 sur le vrai poids.
- **Désormais** : la marge jugée base arrêtée avant le premier pas sous 2, le
  resserrage aux plafonds des bras (ou aux bornes du serrage) sans y arriver
  en `duree_resserrage_s` : trop lourd pour ces mains là où on le porte. Le
  carton est reposé à sa place (repose sûre), la prise échoue « trop lourd
  pour ces mains en posture de port … jamais porté » (TOO_HEAVY pour une app
  du SDK). La prise n'est finie qu'une fois la marge du départ jugée et tenue
  (`port_pret`) : l'app de tri la voit EN_COURS jusque-là, une app du SDK ne
  reçoit HELD qu'alors (port interrompu au départ, à reposer : HELD comme
  avant, jamais lâché par le `reinitialiser()` d'un délai dépassé), le banc
  de campagne et le banc de posture attendent de même. `port_pret` est lu
  d'un autre fil par `pick()` : la fin de l'attente de la marge s'écrit après
  la décision du resserrage du départ, jamais avant (le test de bout en bout
  du SDK l'a trouvé : HELD rendu un instant avant le refus).
- **Masse maximale** à la marge 2 (μ 0,8) dans cette posture, mesurée :
  0,8 × 21,5 / 2 = 8,6 N, **0,88 kg**. Le carton T1 de 1 kg ne s'y porte pas
  avec la marge ; à `--masse-carton 0.5`, oui (§18.3). Le modèle donne 1,14 à
  1,16 kg tout le long du retour, de x = 0,44 à 0,34 m, mais il est optimiste
  aux poignets (13,2 à 15,3 N de serrage par main au plafond du tangage, 10,75
  mesurés) : plier les bras ne l'augmente guère (+2 %, le tangage du poignet
  limite partout, la main garde son orientation). L'appui contre le torse
  l'augmenterait (un troisième appui, 0,8 × la force contre le torse), mais
  le torse est hors d'atteinte dans cette posture (face arrière à 22 cm,
  buste à 10) : à essayer, un geste qui amène le carton contre le torse.
- Campagne du robot simulé : les cartons n° 29 et 85 (et 1003, 1013, 1021 du
  balayage), dont le port s'interrompait au départ (« serrage perdu au port
  malgré le resserrage », marges 1,79 à 1,94 aux plafonds) puis reposés par
  le banc, sont désormais refusés trop lourds au départ du port et reposés
  par l'OS : même issue, carton reposé à sa place, la raison classée « trop
  lourd ».

### 19.3 Juge : la masse de référence jugée

Ses capteurs ne surveillaient que les cartons du test : pendant la
calibration, « FAUX CONTACT » des deux mains, comptés au bilan. Le prim de la
masse de référence est passé aux capteurs, et la prise est nommée au journal
(« juge (vérité simulation), masse de référence, main G : … »).

### 19.4 Mains vides au port

Port interrompu, le poids lu sous `poids_min_n` et le serrage de chaque main
sous `force_min_n` pendant `duree_mains_vides_s` (0,5 s) : mains vides, l'état
passe en ECHEC (`mains_vides`), la raison au journal avec la cause vue
d'abord (« … ; avant : le carton ne pèse plus sur les mains … »), la base
toujours arrêtée. L'app de tri le dit, rouvre les bras
(rien à lâcher), les ramène au repos, puis s'arrête, intervention requise pour
le colis. Carton encore tenu : à reposer, comme avant.

Tests : `test_pesee_decollee` (les relevés des quatre essais, robot simulé
aux bras souples), `test_port_trop_lourd`, `test_juge_masse_reference`,
`test_mains_vides` ; aucun test existant modifié.

## 20. Essai T1 du 3 décembre 2026, 14 h 08 : fausse rotation vue, carton poussé, calibration non faite

Essai GPU de main après la PR #47 (zip `t1_20261203_1408`), T1 avec
`--masse-carton 0.5`, arrêté à 131 s, aucun carton trié. La calibration de
charge (masse de 1 kg) est reposée : « carton tourné de +6° autour de la ligne
des mains (caméra de tête ; au plus 6°) ». 1er essai du carton rouge : poussé
par la main gauche pendant l'insertion, mains fermées sur sa place d'avant
(« fermeture au bout de sa course sans contact »). 2e essai : reposé à la fin du
levage prolongé, « tourné de +6° », le juge disant « −1,8° ». Relevés de
l'essai rejoués : `test/donnees/t1_rotation_20261203_1408.csv` (levages de la
masse et du 2e essai, les deux mains).

### 20.1 La rotation vue : l'axe du bassin pris pour la verticale, sans référence à la prise

Mesuré :
- les angles du juge sont des angles d'Euler dans les axes du CARTON, dont la
  largeur (axe x) est le long de la ligne des mains (lacet −91 à −94° dans le
  repère du bassin) : son « roulis » est la rotation autour de la ligne des
  mains, son « tangage » (le « −1,8° ») celle autour de l'axe avant (une main
  plus haute). Le banc écrit désormais aussi les angles dans les axes du
  robot (`penche_carton`), le bassin par rapport à la verticale et la
  référence de l'OS (cinq colonnes de plus au relevé) ;
- la caméra suivait la vraie rotation autour de la ligne des mains à 0,20°
  près (98 lectures du levage ; +6,00° pour +6,11°). Mais le carton encore
  posé à plat se lisait déjà à +2,55° (la masse à +2,30°) : l'angle était
  compté depuis l'axe du bassin, penché de 2,6° debout, et l'OS jugeait cet
  angle comme une rotation entre les paumes. Depuis la prise : 3,5° pour le
  carton, 3,7° pour la masse, sous les 6° ;
- le cadre de la vue supposait le carton centré sur la ligne des mains (5,8 à
  6,1 cm trop haut : prise en pendule) et l'abandonnait dès qu'un coin du
  dessus passait à moins de 10 cm du plan de la caméra : vue vide au ramené
  (68 lectures sur 126 à 8 h 30) et à toutes les lectures du port (0 sur 15 à
  8 h 30, 0 sur 14 le 26 novembre).

Corrigé :
- OS : la rotation vue se juge depuis la prise. La référence
  (`rotation_vue_ref`) est la médiane des lectures du levage tant que les
  mains mesurées ne sont pas montées de `montee_reference_vue_m` (0,5 cm)
  depuis le serrage, le carton encore posé (à 14 h 08 il commence à bouger à
  0,6 cm de montée, quitte la table de 1,5 à 2 cm) ; seuil atteint (6°
  compris), reposé. Seuils inchangés (6° pour la vue, 10° pour les mains).
- Banc : l'angle compté depuis l'axe du TORSE (centrale inertielle et
  articulations de la taille ; `MesuresBras.rotation`), le repère où les mains
  sont tenues ; le carton cadré sous la ligne des mains (`ligne_cg`) et, ses
  coins proches passés sous le plan de la caméra, toute l'image (la sélection
  en 3D garde son dessus). Pas la verticale : un carton tenu sans glisser y
  tourne avec le bassin qui tangue à la marche (±2°) et avec le torse qui se
  redresse après une prise penchée (§20.4).

À 14 h 08, avec la correction : la masse, 3,7° depuis la prise, et le carton
du 2e essai, 3,5° (lectures rejouées dans l'OS : référence +2,53°, 3,47° au
plus), n'auraient pas été reposés. Tourné de 6° (6° compris), 10° ou −6°
depuis la prise : reposé. Carton immobile soulevé de 2 à 8 cm, et au port :
0,00° depuis la prise (caméra du banc rendue).

Tests : `test_rotation_vue_depuis_prise`.

### 20.2 Carton poussé pendant l'insertion

Mesuré : le carton revu à la pose d'attente à sa place (0,0 cm) ; arrêté à la
pose de prise, il était à 2,4 cm de l'axe du robot (2,0 au 2e essai ;
l'accostage tolère 1,5 cm et 2,3° de cap). La pré-saisie fixe
(`roulis_presaisie`) ne laisse que 27,2 cm entre les paumes aux points de
contact, 1,6 cm de chaque côté d'un carton de 24 cm : la main gauche entrait
de 0,8 cm dans sa face (0,4 au 2e essai). Pendant l'insertion (74 à 75 s),
elle l'a poussé de 9,6 cm et tourné de −7,2° (juge) ; l'OS ne l'a pas revu et
a fermé les mains sur sa place d'avant.

Corrigé :
- pré-saisie à la largeur du carton visé, `ConfigFacade.jeu_presaisie_m`
  (3,5 cm) de chaque côté, par défaut (`presaisie_ajustee`) : 1,1 cm de reste
  au décalage de 2,4 cm, et 1,1 cm au carton voisin (40 cm d'axe à axe) ;
  5 cm (`jeu_ouverture_m`) touchaient le voisin. Un carton seul sur sa table
  (campagne du banc) garde 5 cm ;
- contrôle avant la prise (phase CONTROLE de la façade) : arrivé à la pose de
  prise, robot immobile, le carton revu sur deux images prises après l'arrêt,
  son dessus en partie (le bord avant sort de l'image : boîte comptée depuis
  le bord du fond, `ajuster_boite(bord="fond")`). À plus de 2 cm ou 4° de
  l'observation : poussé, pas de prise ; recul à la pose d'attente, revu en
  entier (un réalignement, au plus `realignements_max`). Pas revu en 3 s :
  pas de prise non plus, nouvel accostage. Sans caméra de profondeur : pas de
  contrôle, comme avant.

À 14 h 08, avec la correction : à 2,4 cm de l'axe, la main ne touche plus le
carton ; poussé quand même (9,6 cm, 7,2°), il est vu à la pose de prise, sans
fermeture à l'aveugle ; l'effleuré du 2e essai (1,5 cm, 2,5°) reste sous les
tolérances (le recalage au toucher s'en charge).

Tests : `test_carton_pousse`.

### 20.3 Masse de référence de la calibration : 0,5 kg

Mesuré à 14 h 08 : pour 4 cm commandés au levage d'essai, les mains montent de
1,0 cm sous la masse de 1 kg, de 1,8 cm sous le carton de 0,5 kg. La
calibration pèse la masse au serrage de prise, sans serrer plus : 7,0 N par
main sous 1 kg (médiane du levage), une marge de frottement de 1,14, sous le
facteur 2 que l'OS exige pour porter ; 7,3 N sous 0,5 kg, 2,39. Au serrage
visé (`force_serrage_n`, 8 N) et au frottement prudent (0,8), la marge 2 tient
jusqu'à 0,65 kg. La calibration elle-même a échoué sur la rotation vue
(§20.1), pas sur la masse.

Choisi : 0,5 kg (banc T1 par défaut, `lancer_t1.sh`,
docs/PREMIERE_MISE_EN_ROUTE.md) : la plus lourde des masses rondes que le
serrage de prise tient avec la marge 2, la masse des cartons que ces mains
portent (0,88 kg au plus en posture de port, §19.2). Vérifications de la
calibration inchangées (masse déclarée de 0,5 à 1,2 kg, gains des coudes de
0,85 à 1,15).

Contrepartie, mesurée (robot simulé dans la scène T1, huit tirages du bruit
des couples du banc, calibration des couples du démarrage puis celle de la
façade) : calibration acceptée 4 fois sur 8 à 0,5 kg, 6 à 0,75 kg, 7 à 1 kg ;
plus légère, la masse laisse plus de poids aux biais résiduels des couples.
Refusée, rien ne change (gains d'avant), l'OS le dit et pèse sans les
corriger (de −5,3 à +9,5 % sur ces tirages) ; acceptée, le carton de 0,5 kg
est pesé ensuite à 3,4 % près (0,5 kg) ou 3,7 % (1 kg). Sur le banc (8 h 30,
1 kg : 5,06 et 4,62 N par main pour 4,91), les mêmes écarts donneraient à
0,5 kg des gains de 1,04 à 1,09 et de 0,88 à 0,94 : dans les bornes, plus près
d'elles.

Tests : `test_masse_reference`.

### 20.4 Le rejeu complet, et ce qui bloquait encore sur le chemin du port

`test_rejeu_1408_complet` : le robot simulé dans la scène T1 (carte, table de
prise, postes de dépose), le bruit des couples du robot du banc (graine 3),
la calibration des couples du démarrage (résidu 0,11 N·m ; 0,10 à 14 h 08), la
vue de la caméra de tête décalée de +2,55° comme à 14 h 08, la caméra de
profondeur rendue :
1. calibration à 0,5 kg : masse revue avant de fermer (0,3 cm), pesée
   4,8 N, gains des coudes 0,874 et 1,047, reposée ;
2. carton rouge de 0,5 kg : revu avant de fermer (0,1 cm), pesé 5,07 N pour
   4,91 (+3,3 %), référence de la vue +2,55°, 0,00° depuis la prise, marge 3,34
   jugée base arrêtée avant le premier pas ;
3. porté jusqu'au poste A, aucun transport interrompu ;
4. posé sur le plateau du poste A, mains ouvertes, jamais tombé, aucune
   consigne refusée par le garde-fou.

Trouvé en chemin :
- la caméra voit désormais le port (vide avant, §20.1) : comptée depuis la
  verticale, un carton tenu sans glisser y aurait tourné avec le bassin qui
  tangue à la marche (±2,00° pour ±2°) — ajoutés aux 3,5° du pendule de
  14 h 08, près des 6° — et de 6,00° avec un torse redressé de 6° : reposé à
  tort au port. Depuis l'axe du torse : 0,00° dans les deux cas
  (`test_rotation_vue_depuis_prise`) ;
- le robot simulé portait pour la première fois un carton en virant (cap de
  90 à 34° vers le poste A) : le carton tenu gardait le lacet du monde,
  tournait entre les paumes et leur échappait (69,6 s). Il tourne désormais
  avec le robot, comme un carton serré ;
- le rejeu doit faire, comme le banc, la calibration des couples du
  démarrage : sans elle, les biais du bruit des couples restent, et la
  calibration à 0,5 kg trouve des gains de 0,46 et 1,15, refusée.

Ce qui reste à voir sur GPU : aucun port d'un carton de 0,5 kg n'a encore été
relevé. Au port de 22 h 04 (19 novembre), le juge dit 0,7 à 3,8° depuis la
prise ; les cartons de 1 kg portés à une marge sous 2 ont tourné au-delà
(26 novembre, 15 h 29 : −10,8° à 1,72), de vraies rotations, que la vue
détecte.

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les
plafonds de couple, le facteur 2, μ 0,8, les hystérésis, la marge jugée base
arrêtée, la détection de rotation (6° et 10°), le poids qui chute.

## 21. Essai T1 du 4 décembre 2026 : le contrôle avant de fermer ne revoyait aucun carton

Essai GPU de main après la PR #48 (zip `t1_20261204_1723`, le même que
`1724`), T1 avec `--masse-carton 0.5`, arrêté depuis la page de suivi à
148 s, aucune prise. Quatre accostages (la masse de référence verte, les
cartons rouges de x = 3,60 et 4,40, le bleu de x = 4,00), quatre contrôles
avant de fermer (§20.2) ratés : 25 à 30 images neuves en 3 s, chacune
« détection 0.11–0.15 (3 % de l'image) écartée : 0.73 × 0.75 m (masque et
profondeur), trop grand pour un carton (au plus 0.47 × 0.30) », puis « pas de
prise à l'aveugle, nouvel accostage » ; calibration de charge non faite. Les
mêmes cartons revus à la pose d'attente, à 0,1 à 0,6 cm près.

### 21.1 Ce que voyait la caméra de tête à la pose de prise

Mesuré sur la vue robot de l'essai (image à 33 s, pendant le contrôle de la
masse) et sur la caméra de tête du banc rendue à la même pose (bassin à
0,748 m, penché de 2,6°, à 0,417 m du carton) :
- le cadre écarté entoure la TABLE C, au fond de l'allée, à 4,8 m : sur la
  vue robot de x = 256 à 372, y = 158 à 242 (640 × 480) ; rendu, de x = 262 à
  378, y = 157 à 252 (centres à 8 pixels) ; 3 à 4 % de l'image ; sa taille
  mesurée, 0,90 × 0,77 m rendue (0,73 × 0,75 à l'essai) : une vraie table,
  que le filtre anti-fantôme (#45) écarte, à raison ;
- le carton visé, lui, n'a de cadre dans aucune image : de la pose de prise,
  il n'est plus qu'un dessus (17 à 20 % de l'image, à 0,31 m) coupé par le
  bas de l'image, sans arête ni face avant ; le détecteur (OWLv2) le voit en
  entier de la pose d'attente (« 8 coins, marge 6 % »), dans aucune des 108
  images de la pose de prise. Le contrôle de #48 le cherchait par le
  détecteur : il ne pouvait que conclure « pas revu ».
L'hypothèse d'un masque qui déborde sur la table, de près, n'est pas ce qui
s'est passé : le carton n'ayant pas de détection, il n'avait pas de masque ;
les 0,73 × 0,75 m sont ceux de la table C. Le calcul « bord = fond » de #48 est
juste : de la pose de prise, le dessus est vu sur 12 cm de ses 20 ; compté
depuis le bord du fond, le centre tombe à 0,2 cm ; depuis la coupure de
l'image, il tomberait à 8,1 cm.

### 21.2 Revu de près, sans détecteur

À la pose de prise, la façade ne demande plus rien au détecteur. La
perception rend l'image et le point 3D de chaque pixel
(`PerceptionService.nuage_image`) ; la façade garde les pixels de la couleur
du carton (`couleur.masque_couleur`, la règle de `couleur_de`) dont le point
tombe autour de sa place observée : `marge_controle_m` (12 cm) de chaque
côté, moins que les 16 cm jusqu'au carton voisin, plus que les 9,6 cm du
carton poussé de 14 h 08, de 1 cm au-dessus de la table à 3 cm au-dessus de
son dessus ; au moins `points_controle_min` (200). La boîte est ajustée à ces
points depuis le bord du fond. Tolérances et décisions inchangées (2 cm et
4° ; poussé : pas de prise, recul ; pas revu en 3 s : pas de prise à
l'aveugle).

Mesuré (banc de `test_vue_pose_de_prise` : la vraie chaîne de perception,
PerceptionService, masque, PerceptionCouleur et la façade, sur la caméra de
tête rendue dans la scène T1, sol, tables, table C et étagères compris, le
détecteur tel que l'essai l'a montré) :
- la masse en place, revue à 0,2 cm et 0,0° (dessus vu sur 23 × 12 cm,
  52 951 points verts) ; un carton rouge entre deux rouges, masques
  débordant de 8 pixels : 0,2 cm ; poussée comme à 14 h 08 : vue à 9,5 cm et
  7,2° ; retirée : pas revue (« 0 point(s) vert à sa place »), pas de prise ;
- sans la correction (le contrôle de la façade avec la lecture d'avant, par
  le détecteur) : « carton vert pas revu à la pose de prise en 3 s : 30
  image(s) neuve(s), 0 retenue(s), images écartées : n°1–30 : détection
  0.13 (4 % de l'image) écartée : 0.90 × 0.77 m (masque et profondeur), trop
  grand pour un carton » : l'échec du 4/12.
Le filtre anti-fantôme ne change pas : il écarte toujours la table C, et,
`test_fantome_de_loin` inchangé, le cadre plein image, la vraie table de
0,85 m, le plateau, l'objet trop petit ; le cube vu de loin reste gardé.

Réserve, pour le vrai G1 : sa caméra de tête (RealSense) ne mesure la
profondeur qu'à partir de 0,2 à 0,3 m environ, et le dessus vu de la pose de
prise est à 0,2 à 0,35 m ; Isaac Sim la coupe à 1 cm. À vérifier sur le robot.
Comme pour `find()`, la profondeur doit être alignée sur l'image couleur,
pixel à pixel : d'une autre taille, ou l'image pas en « rgb8 », `nuage_image`
ne rend rien, et le carton n'est pas revu (pas de prise).

### 21.3 Pas revu à la pose de prise, au même endroit : abandon signalé

La façade dit désormais la raison du contrôle raté (`raison_navigation`).
L'app (`ConfigTri.controles_rates_max`, 2) : un carton revu immobile à la
pose d'attente, pas revu à la pose de prise deux fois au même endroit, est
abandonné et signalé avec la raison (« colis rouge SIGNALÉ et laissé en
place : contrôle avant de fermer : 2 fois au même endroit, carton rouge pas
revu à la pose de prise en 3 s : … ») ; la première fois, nouvel accostage. Avant : compté comme un accostage raté quelconque (abandon au 3e,
« en échec (ECHEC) ») ; le 4/12, en 148 s, chaque carton essayé une fois,
puis le suivant, sans fin.

### 21.4 Le rejeu complet, par l'observation de la pose de prise

`test_rejeu_0412_complet` : le robot simulé dans la scène T1, la vraie chaîne
de perception sur la caméra de tête rendue (demi-résolution), comme au banc
le bruit des couples (graine 3) et la calibration des couples du démarrage :
1. calibration de charge : la masse revue à la pose de prise avant de fermer
   (0,7 cm, 0,0°, dessus vu sur 24 × 16 cm, 20 602 points), levée, pesée,
   gains des coudes 0,900 et 1,099, reposée ;
2. retour au poste de prise ; le carton rouge (x = 3,60, le premier essayé
   le 4/12) vu de là, revu à la pose de prise (0,3 cm, 1,4°), pris, pesé
   4,59 N pour 4,91, marge 3,49 jugée base arrêtée ;
3. porté jusqu'au poste A ; 4. posé sur son plateau, jamais tombé.
Vu en chemin : le robot simulé arrive au poste de prise avec 5,7° de cap ;
le carton de x = 4,40 y touche alors le bord droit de l'image, et le
détecteur ne le voit pas (l'app prend un carton vu en entier).

### 21.5 Banc et installateur

- Banc T1 : à chaque essai, les images de la caméra de tête pendant
  l'observation (pose d'attente) et le contrôle (pose de prise) : couleur,
  profondeur, pose, vérité et ce que l'OS en fait, au plus une par seconde
  simulée et 12 par essai (1 à 1,5 Mo chacune : 2 à 4 par carton, assez
  pour les premiers contrôles), dans `videos/t1_images_prise` ;
  `recuperer_t1.sh` les met dans le zip (`t1_images_prise_AAAAMMJJ_HHMM/`).
- Installateur : `HF_HUB_DISABLE_XET=1` passé aux trois pré-téléchargements
  (OWL-ViT figé deux fois plus de 15 min le 4/12, 29 s avec), chacun au plus
  `DELAI_TELECHARGEMENT_S` (600 s) compté dans le conteneur, puis un échec
  clair ; à l'étape 1, `systemctl disable --now --no-reload` (sans recharger
  systemd : relancé le 4/12 conteneur lancé, celui-ci avait perdu le GPU,
  « Failed to initialize NVML: Unknown Error ») ; à la fin, nvidia-smi et
  PyTorch DANS le conteneur, un redémarrage du conteneur s'il ne voit pas le
  GPU, un échec net s'il ne le voit toujours pas. `test_installateur_gpu`
  exécute ces fonctions de l'installateur avec un faux `sudo` (téléchargé,
  délai dépassé, autre erreur ; GPU vu, retrouvé au redémarrage, perdu).

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les
plafonds de couple, le facteur 2, μ 0,8, la marge jugée base arrêtée, la
détection de rotation (6° et 10°), la vérification « pas de prise à
l'aveugle » (mêmes tolérances, même délai), le poids qui chute, le filtre
anti-fantôme.

## 22. Essai T1 du 4 décembre 2026, 19 h 59 : rotation vue à la marche, rouges pas revus de près, insertions qui poussent

Essai GPU de main après la PR #49 (zips `t1_20261204_1958` et `1959`,
identiques), T1 avec `--masse-carton 0.5`, 0 trié. La calibration de charge
refusée (masse poussée deux fois à l'insertion, prise décentrée, gain du coude
gauche 1,415) ; les deux cartons rouges jamais revus de près (« dessus vu sur
15 à 20 cm de large, pour 24 : coupé sur le côté ») ; le carton bleu pris
(marge 3,27 jugée base arrêtée), port lancé, interrompu 2,8 s plus tard
(« carton tourné de +6° autour de la ligne des mains depuis la prise (caméra
de tête ; au plus 6°) »), mission terminée. Pour la première fois, les images
de la caméra de tête à la pose d'attente et à la pose de prise (#49) : 12,
gardées en extrait dans `test/donnees/t1_images_20261204_1959.npz` ; le
relevé du port du carton bleu dans `t1_port_20261204_1959.csv`.

### 22.1 La fausse rotation au port

La caméra compte l'angle du dessus depuis l'axe du TORSE (#48 :
`MesuresBras.rotation`), où un carton tenu sans glisser garde le sien. Mesuré
sur le relevé (`test_rotation_port_1959`, 1) :
- dès les premiers pas, le torse a basculé en arrière : à l'alerte, 2,2° de
  plus qu'au levage, où la référence est lue (bassin de -2,5° à -6,5°, taille
  de +2,6° à +4,5° ; 2,8° en arrière dans les 0,3 premières secondes du
  port) ;
- le carton, qui pend sous la ligne des mains (prise en pendule, la ligne
  6 cm au-dessus de son centre de gravité), est resté près de la verticale :
  3,6° au plus pendant le port depuis la prise, 2,7° à l'alerte (vérité) ; le
  juge, qui compte dans le repère du bassin, en voyait 6,5 (le bassin penché
  de 4° de plus) ;
- depuis l'axe du torse, il « tournait » de ce dont le torse avait tourné :
  4,8° (vérité), lu 6,2° (la vue, ±1° à la marche). Les mains, elles, n'ont
  tourné que de 1° (mesurées) : c'est le carton qui pend.
La référence « depuis la prise » de #48 ne retire qu'un tangage constant ;
celui que la marche ajoute, non. Correction : `MesuresBras.rotation_verticale`,
le même dessus vu par la même caméra, compté depuis la verticale (au banc :
les mêmes points, dans le repère redressé). Le carton n'est jugé tourné, depuis
la prise, que s'il l'est dans les deux ; sans cette lecture, depuis le torse
seul, comme avant. Les lectures de 19 h 59 rejouées : avant, alerte à
184,06 s, comme à l'essai ; après, aucune (4,0° au plus depuis la verticale).
Un carton vraiment tourné de 6° (les deux) l'est toujours ; tenu sans glisser,
le torse redressé de 6° (la verticale seule, le cas que #48 écartait), ou
pendu, le torse penché de 6° (le torse seul) : jamais.

### 22.2 L'alerte au port : revérifiée à l'arrêt

Une seule lecture de la caméra, prise en marchant, terminait la mission.
Désormais (`ReglagesPrise.arret_reverification_s`, 0,6 s ;
`duree_reverification_s`, 1,5 s ; `croissance_rotation_deg`, 1°) :
- l'alerte arrête la base, toujours, aussitôt ;
- la rotation est revérifiée à l'arrêt : les lectures de la caméra prises à
  partir de 0,6 s (la marche arrêtée, le torse revenu debout), jusqu'à 1,5 s ;
  leur médiane encore au seuil (les deux lectures), ou plus de lecture du tout
  : confirmée ; un carton qui tourne encore (trois lectures qui montent, la
  dernière 1° au-delà de l'alerte) : confirmée sans attendre ; les mains
  mesurées (10°) et le poids qui chute jugent pendant ce temps ;
- non confirmée : le port reprend, sa marge rejugée base arrêtée (« jugée
  base arrêtée, avant de repartir ») ;
- confirmée : le port s'interrompt (jamais de reprise). L'app (état REPOSER) :
  le robot encore à sa place de prise, le carton reposé là où il a été pris
  (repose sûre de #45, `poser(sur_sa_table=True)`), ce colis seul abandonné et
  signalé, la mission continue ; parti de sa table, aucune table n'est connue
  sous les mains : repose refusée, colis tenu, arrêt propre, intervention
  requise (la raison dite).
`test_prise_pendule` (carton qui tourne en pendule) : interrompu à 8,8° (au
plus 10°), la base arrêtée dès l'alerte comme avant.

### 22.3 Le contrôle de près : le dessus rouge pâle

Mesuré sur les images de contrôle (`test_controle_images_1959`) : de la pose de
prise, sous les quatre lampes, le dessus rouge est rose pâle, saturation 0,21 à
0,29, médiane 0,24, sous le seuil de `masque_couleur` (`SATURATION_MIN`, 0,25,
réglé pour la détection de loin) ; il n'en restait que 18 à 27 %, épars. Le
vert (0,22 à 0,23 médiane) passait de justesse. Correction :
`ConfigFacade.saturation_controle_min` (0,15) pour le seul contrôle de près, où
les points sont déjà triés en 3D (12 cm autour de la place observée). Sur les
images de l'essai : les rouges revus en largeur entière (23 × 15 cm), à 0,3 cm
et 0,1° de leur vraie place (vus poussés : 2,3 cm et 4,0°) ; la masse, de 58 000
points au lieu de 350 à 820 ; le carton retiré de l'image : 0 point, pas revu,
pas de prise à l'aveugle. La détection de loin garde 0,25.

### 22.4 L'insertion qui pousse

Mesuré (`test_insertion_1959`) sur les poses du robot (celles de la caméra de
tête), la vérité des cartons rouges et le journal :
- toutes les insertions poussent le carton : vers l'avant (+1,7 à +2,3 cm),
  vers la droite du robot (+0,1 à +0,8 cm), tourné dans le sens direct (+1,3 à
  +4,0°) : la main GAUCHE frotte la face gauche en avançant ;
- le robot immobile à la pose d'attente avait un cap de 86,2 à 87,5° (91,5
  une fois) pour un cap de prise de 90° ; la pose de prise comptée sur 90°, les
  mains longeaient le carton décalées vers la droite. Rejouées en géométrie
  (paumes de la pré-saisie au modèle) : reste du côté gauche 2,1 à 3,3 cm, du
  côté droit 2,6 à 5,3 ; mains finies 0,9 à 1,7 cm à côté du centre ;
- la main gauche grande ouverte reste 1,1 cm en deçà de sa consigne (mesuré à
  la fermeture) ;
- après la 1re poussée, les bras restés ouverts pour la masse à 90°, revue à
  96° puis 103° (`presaisir` ne faisait rien, bras déjà ouverts).
Corrections (`FacadeServices`, `ManipulationService.presaisir`) :
- la pose de prise comptée le long du cap mesuré à la pose d'attente : le milieu
  des mains sur le centre du carton ; réaligné seulement si le carton a bougé ;
- les bras rouverts pour le carton tel que revu (son lacet, le cap du robot),
  de l'ouverture d'où ils sont (jamais un saut de consigne) ; ce dont les mains
  mesurées restent en deçà de leur consigne ajouté à l'ouverture, et le
  carton centré entre elles (`milieu_paumes`).
Les mêmes insertions, rejouées avec la correction (la base arrivée sur sa
cible) : le côté le plus serré passe de 2,1 à 3,7 cm, les mains finies sur le
centre. Dans la façade, le robot de travers à 87° : la pose de prise comptée
sur 87,0°, le milieu des mains arrivé à 1,5 cm du centre, la tolérance de
position de la base, qui reste (dans un sens ou dans l'autre, plus toujours à
droite comme à l'essai). Reste aussi le balancement de la marche (vu sur la vue de
diagnostic, quelques degrés de lacet à chaque pas), que le jeu de 3,5 cm doit
absorber ; une poussée de plus de 2 cm reste vue par le contrôle de près (pas
de prise à l'aveugle).

### 22.5 Le rejeu complet

`test_rejeu_1959_complet` : le robot simulé dans la scène T1, la vraie chaîne
de perception, le robot immobile de travers à 87° à chaque pose d'attente ; la
calibration de charge (gains 0,918 et 1,132) ; le carton bleu revu de près,
pris, pesé, marge jugée base arrêtée ; porté jusqu'au poste C, la caméra
rejouant les lectures de 19 h 59 (jusqu'à +6,2° depuis le torse, +4,1° depuis
la verticale) : jamais interrompu ; posé sur le plateau du poste C. Le même
rejeu sur main s'arrête à la calibration : gain du coude droit 1,162, hors de
[0,85 ; 1,15], la pose de prise comptée sur 90° pour un robot à 87° (à
l'essai : gauche 1,415).

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les plafonds
de couple, le facteur 2, μ 0,8, la marge jugée base arrêtée, les seuils de la
détection de rotation (6° et 10°), le contrôle « pas de prise à l'aveugle »
(mêmes tolérances, même délai), le refus de calibration hors de [0,85 ; 1,15],
le poids qui chute, le filtre anti-fantôme et la détection de loin
(`SATURATION_MIN`).

## 23. Essai T1 du 5 décembre 2026, 10 h 40 : le carton bascule entre les paumes en marchant ; prise de travers

Essai GPU de main après la PR #50 (zips `t1_20261205_1038` et `1040`), T1 avec
`--masse-carton 0.5`, 0 trié. Calibration de charge acceptée (coudes 1,112 et
1,005), la masse insérée sans être poussée ; les cartons rouges revus de près ;
le carton rouge de x = 4,40 poussé une fois à l'insertion (2,3 cm, vu au
contrôle, recul), puis pris (pesé 5,1 N pour 4,91), marge 3,00 jugée base
arrêtée, port lancé vers le poste A. 16 s plus tard, alerte de rotation
(+7,5° depuis le torse, +6,7° depuis la verticale), non confirmée à l'arrêt,
le port reprend ; deux fois ; la troisième (+6,3° et +6,7°) confirmée à
l'arrêt (+6,0° et +6,8°) : port interrompu, repose refusée (à 3,7 m de sa
table), carton gardé, arrêt propre. Le relevé du port, les poses du robot sur
les images de contrôle et le journal du port gardés en extrait dans
`test/donnees/t1_port_20261205_1040.csv`, `t1_caps_20261205_1040.npz` et
`t1_journal_20261205_1040_port.txt`.

### 23.1 Mesuré : pas de lacet, un basculement autour de la ligne des mains

`test_port_1205`, sur le relevé et le journal :
- **pas de lacet entre les paumes** : le lacet du carton par rapport au
  bassin va de -74,7° à -73,5° de bout en bout (±2,3° au pas), celui de la
  paire de mains de 1,0° au plus. Le « tourné de -21° » du journal est son
  lacet dans le MONDE (le banc donnait la position dans le repère du bassin,
  le lacet dans le monde) : le robot a tourné de -29° (cap 76,7° à la prise,
  47,7° vers 124 s), le carton avec lui (+2,0° → -25,6° dans le monde ; le
  journal : +1,2° et -25°). Le frottement des deux contacts, à 24 cm l'un de
  l'autre, retient 2,04 N·m en lacet : 500 rad/s² pour ce carton, quand la
  marche et les virages en demandent quelques-uns ;
- **un basculement autour de la ligne des mains** (vérité, par rapport au
  torse) : -3,8° en entrant au port (le levage l'avait penché), +0,7° après
  14 s de marche (+0,31°/s), +4,4° à 123,3 s (la base arrêtée par l'alerte
  de 122,9 s), +6,2° au bout. La caméra le voyait
  de -3,7° à +6,0°. À l'arrêt, il ne revient pas (+4,4° → +5,5° en 2,8 s) :
  le frottement en rotation des contacts le retient contre son poids, au
  moins 0,031 N·m (0,5 kg, la ligne des mains 8,8 cm au-dessus de son centre,
  penché de 4,2° de son équilibre) : deux contacts presque ponctuels. Les
  mains, elles, n'ont tourné que de 1,4° au plus (mesurées) : le carton
  glisse entre les paumes, poussé vers l'avant à chaque pas ;
- **la prise de travers** : le cap du robot à l'observation puis au
  contrôle : 86,8°, 83,4°, 79,6°, 76,7°, pour un carton à 90,0–91,3°. #50
  comptait chaque pose sur le cap mesuré, qui en gardait l'erreur, et chaque
  déplacement en ajoutait 3° : pris de travers de 13,7°, les contacts en
  diagonale.

Les pistes du lacet, chiffrées : limiter la vitesse et l'accélération de lacet
de la base d'après le frottement (500 rad/s² retenus ; la navigation, au pire
0,6 rad/s en un pas de 20 ms, 30 rad/s²) ne changerait rien ; tourner sur
place ou resserrer avant un virage non plus (rien ne glisse en lacet) ; c'est
le basculement que la caméra surveille désormais, pour arrêter et redresser le
carton bien avant l'alerte (23.3).

### 23.2 Le robot simulé cachait ce défaut

Depuis #48, l'objet tenu restait collé au robot en lacet (`_lacet_tenu`) et ne
tournait autour de la ligne des mains que sous son poids : la marche n'y
faisait rien, les rejeux de #48 à #50 annonçaient un dépôt. Désormais
(`robot_simule`), il ne suit les mains que par le frottement de leurs
contacts :
- en lacet, il suit le robot tant que le frottement des deux contacts, à une
  largeur l'un de l'autre, retient son accélération de lacet (Iz α) ; au-delà,
  il prend du retard (un quart de tour en un pas : 78°) ;
- autour de la ligne des mains, un pendule collé-glissé : son poids, la
  poussée de chaque pas (`MARCHE_PAS_HZ` 2,9 Hz, `MARCHE_ACCEL_M_S2` 2,4 m/s²
  au plus à 0,30 m/s, en proportion de la vitesse que la base a prise, de
  moyenne nulle), l'accélération centripète dans les virages et les paumes qui
  tournent (leur accélération, celle d'un bras asservi qui suit sa consigne en
  `REPONSE_BRAS_S`, 0,05 s), contre le frottement en rotation des contacts
  (`RAYON_CONTACT_M`) ; collé tant qu'il suffit, il glisse au-delà et
  s'arrête là où il le retient de nouveau ;
- la caméra de tête simulée le voit dans le sens du banc (positif, le dessus
  vers l'avant) : ce dont les paumes ont tourné depuis le début du port, plus
  ce dont il a glissé entre elles.
Calé sur l'essai (`test_redressement_port`, 1) : les contacts de l'essai
retenant 0,058 N·m, la ligne des mains 8,8 cm au-dessus du centre, lui 0,3 cm
devant : immobile, il ne bouge pas ; entré à -3,8°, il atteint 6° après 12 s
de marche (l'essai : 15,8 s) et y reste à l'arrêt (+7°). Les contacts par
défaut (15 mm) retiennent plus de trois fois plus : la marche n'y fait rien, et
les tests d'avant ne changent pas. Limite : la forme du glissement diffère (le
modèle part vite puis s'essouffle vers 7° ; l'essai, lent, puis 3,7° de plus
dans les 2 s avant l'alerte), et l'amplitude de la poussée
des pas selon la vitesse est une hypothèse : le banc relève désormais la
vitesse du bassin, ses accélérations au plus bas et au plus haut entre deux
lignes du relevé, et sa vitesse de lacet (`bassin_vx_m_s`,
`bassin_ax_min_m_s2`, `bassin_ax_max_m_s2`, `bassin_vlacet_deg_s`), pour le
vérifier au prochain essai ; le journal dit le lacet du carton tenu dans le
monde et par rapport au bassin.

### 23.3 Au port : le carton redressé à l'arrêt, bien avant l'alerte

`ReglagesPrise` : `rotation_redressement_deg` (3°), `fenetre_redressement_s`
(1 s), `vitesse_redressement_deg_s` (3°/s), `attente_redressement_s`
(0,5 s), `redressee_deg` (1,5°), `redressement_max_deg` (10°),
`calme_mains_redressement_s` (3 s).
- ce que la caméra voit, moins ce dont les mains mesurées ont tourné autour de
  leur ligne depuis le début du port (le carton qui a glissé entre les
  paumes) : sa médiane sur 1 s, depuis le torse ET depuis la verticale, dans
  le même sens, à 3° : base arrêtée ;
- à l'arrêt, relu (mêmes délais que la revérification de l'alerte) : au seuil
  de l'alerte, c'est elle, confirmée (port interrompu, jamais de
  redressement) ; à 1,5° près, ou les deux lectures en sens contraire, rien
  (la marche le balançait ; le prochain arrêt 1° plus loin) ; sinon les deux
  mains tournent ensemble autour de leur ligne (la pose figée du port, un seul
  corps rigide, bras vérifiés), du milieu des deux lectures, à 3°/s au plus,
  départ et arrêt en douceur ; les références de la surveillance des mains
  tournées d'autant (la rotation voulue n'y compte pas, une autre si) ;
- 0,5 s après, relu : à 1,5° près, redressé ; sinon, manqué, plus de
  redressement pendant ce port (l'alerte à 6° veille) ; dans les deux cas, le
  port reprend, sa marge rejugée base arrêtée ;
- entré au port penché (le levage le penche), il est redressé à l'arrêt avant
  le premier pas (les lectures de la marge jugée base arrêtée) ;
- les mains d'abord : pendant que leur surveillance les ramène, et 3 s après,
  pas de redressement ; jamais à plus de 10° de leur pose du début du port
  (somme signée : la marche le fait glisser toujours du même côté) ; au-delà,
  l'alerte décide.
Façade : un arrêt demandé par les bras (redressement, revérification de
l'alerte, marge à juger) ne compte plus comme un blocage de l'accostage (le
délai de blocage repart à la reprise, comme après une attente de sécurité) :
le redressement du départ arrête la base 4 s pendant le recul de la table,
« accostage BLOQUÉ (RECUL) » sinon.
`test_redressement_port` (2, 3) : entré à -3,8°, redressé à l'arrêt avant le
premier pas (-3,7° → 0,0°), puis à 3° en marchant : jamais 6°, port jamais
interrompu ; sans redressement, alerte, confirmée, port interrompu, comme à
l'essai ; au seuil, l'alerte, jamais un redressement ; un redressement manqué
n'est pas retenté ; la surveillance des mains ne compte pas la rotation
voulue et en voit toujours une autre.

### 23.4 La prise de travers : le cap ramené face à la table

`ConfigFacade.tol_cap_prise_deg` (4°) : la pose de prise reste comptée le
long du cap mesuré (#50) s'il est à 4° près du cap de prise (face à la table ;
le lacet du carton se rattrape en rouvrant les bras pour lui) ; au-delà, le
robot se réaligne face à la table (un réalignement), puis c'est un nouvel
accostage ; le recul d'un carton poussé aussi. `test_cap_prise_1205` : à
86,8° (le premier cap de l'essai), la pose de prise comptée sur 86,8°, comme
#50 ; à 79,6° (le troisième), « robot de travers », réalignement face à la
table, pris à 87,7°, les mains à 1,5 cm du centre du carton ; sans la
correction, la pose de prise comptée sur 79,6°, à 10,8° du carton. Reste ce
que la base dérive en s'arrêtant (3° à l'essai) : pris au plus à 7° de travers
environ (4° + 3°) au lieu de 13,7°.

### 23.5 Le rejeu de cet essai, avec le nouveau modèle

`test_rejeu_1205_complet` : le robot simulé dans la scène T1, le carton rouge
de x = 4,40, la façade dans l'ordre du banc (navigation, façade, locomotion,
manipulation) ; comme à l'essai, chaque arrêt à la pose d'attente 3,3° à
droite de son cap, la première insertion qui pousse le carton (2,5 cm), les
contacts de l'essai (0,058 N·m, ligne des mains 8,8 cm au-dessus du centre),
le carton entré au port à -3,8°. Perception parfaite : au-delà de 84° de cap,
l'image synthétique du banc ne détache plus le carton de la table. Le rejeu ne
reprend pas la dérive de l'insertion : à 13° de travers, les bras du robot
simulé ne se posent pas pour la pesée, la prise est refusée.
- **sans les corrections** : arrêts à 86,7°, 86,7°, 83,4°, 83,4° ; pris à
  83,4° (7,0° de travers), pesé 5,17 N, marge jugée base arrêtée ; vers le
  poste A, il bascule jusqu'à 6,0° : alerte, confirmée à l'arrêt, port
  interrompu à 3,5 m de sa table (l'essai : 3,7 m) ; repose refusée (« le
  robot n'est plus là où il l'a pris (367,6 cm…) ») ; carton gardé, rien de
  lâché, 0 trié : l'essai ;
- **avec** : après la poussée, « robot de travers, cap 83,4° » : réalignement
  face à la table, pris à 86,7° (3,7° de travers) ; redressé à l'arrêt avant le
  premier pas (-3,7° → -1,2°, un bras arrêtant le geste à +2,5°), puis trois
  fois en marchant (+3,4 à +3,5° → 0,0°), les mains finies à -7,9° de leur
  pose du début du port ; la caméra jamais au-delà de 3,8° ; jamais
  interrompu ; posé sur le plateau du poste A, mains ouvertes, jamais tombé.
`test_rejeu_1959_complet`, inchangé : la caméra y rejoue les lectures de
19 h 59, qui ne voient pas les mains tourner ; un redressement demandé
(+4,5° depuis le torse, +2,0° depuis la verticale, à l'arrêt : -3,3°), manqué,
plus retenté ; le port continue, déposé au poste C comme avant.

### 23.6 Le carton qui ne peut plus être porté, loin de sa table : proposition

Rien n'est changé : rotation confirmée loin de sa table, la repose est
refusée, le carton tenu, arrêt propre (« jamais de marche sur une rotation
confirmée »). Les deux issues, chiffrées :
- **où le robot était** : à l'essai, la rotation confirmée à 3,7 m de sa
  table de prise, le robot en (7,30 ; 3,50), à 0,36 m de la pose du poste A,
  sa destination ; au rejeu, à 3,5 m, à 0,08 m de cette pose ; marge de
  frottement 2,94 (au moins 2), carton à +6,0° (vu) ;
- **revenir à la table de prise, lentement, pour l'y reposer** : 3,5 à 3,7 m,
  37 s à 0,10 m/s. Le modèle : un carton à +6° n'y bouge plus à 0,10, 0,15 ou
  0,20 m/s (la poussée des pas sous le frottement et le poids qui le
  ramène), mais il monte à +6,9° en 12 s à 0,30 m/s. Risques : marcher plus
  d'une demi-minute avec une rotation confirmée, sur une dépendance à la
  vitesse que seul le relevé du prochain essai confirmera ; l'allée traversée
  (une personne à 0,98 m à l'essai) ; sa place sur la table peut ne plus être
  libre ;
- **le poser sur la table de dépôt la plus proche, si sa marge le permet** :
  à l'essai, sa destination, à 0,36 m ; quelques secondes à 0,10 m/s, puis la
  dépose ordinaire (ouverture vérifiée en bas, serrage gardé jusqu'au
  contact). Penché de 6°, son dessous a 2,1 cm d'écart d'avant en arrière
  (0,20 m) : l'arête basse touche d'abord, le plateau le remet à plat entre les
  paumes en descendant (le couple du plateau, quelques dixièmes de N·m, bien
  au-delà des 0,058 N·m du frottement en rotation). Risques : une table
  d'une autre couleur (colis mal trié : le dire, le signaler) ; la dernière
  approche, si elle demande plus que quelques décimètres.
Recommandation, à décider : la table de dépôt la plus proche, si c'est la
sienne ou en le signalant, à moins de 0,5 m, à 0,10 m/s au plus, sa marge
rejugée base arrêtée (au moins 2) ; sinon, comme aujourd'hui, tenu et arrêt
propre. Le retour à la table de prise, seulement après le relevé du bassin au
prochain essai (la poussée des pas selon la vitesse).

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les plafonds
de couple, le facteur 2, μ 0,8, la marge jugée base arrêtée, la détection de
rotation (6° et 10°, mêmes revérifications), « pas de prise à l'aveugle », le
refus de calibration hors de [0,85 ; 1,15], le poids qui chute, la repose
refusée loin de sa table.

## 24. Essai T1 du 5 décembre 2026, 16 h 16 : lectures absurdes devant le plateau, une vraie rotation pendant la montée

Essai GPU de main après la PR #51 (zip `t1_20261205_1616`), T1 avec
`--masse-carton 0.5`, 0 trié. Calibration de charge non faite : la masse
poussée deux fois à l'insertion (2,7 cm, puis 1,0 cm et 4,4°), « 2
réalignement(s) déjà ». Le carton rouge de x = 3,60 pris (marge 3,56 jugée base
arrêtée), redressé deux fois au port (+5,0° → +0,5°, marge rejugée 3,73 ;
+3,8° → +0,5°, 3,92), 34,9 s de port jusqu'au poste A, monté au-dessus de son
plateau. Devant le plateau, la caméra lit -76°, -73°, -72° entre des lectures
de +4 à +8° ; deux alertes non confirmées, puis « confirmé à l'arrêt : il
tourne encore (74,1, 74,9 puis 75,0°) » : port interrompu, carton gardé. Le
relevé du port, les poses du robot sur les images de contrôle et le journal
gardés en extrait dans `test/donnees/t1_port_20261205_1616.csv`,
`t1_caps_20261205_1616.npz` et `t1_journal_20261205_1616_extrait.txt` ;
mesuré par `test_port_1616`.

### 24.1 Les lectures absurdes : la face tournée vers la caméra mêlée au dessus

Mesuré : de 136,9 à 145 s, neuf lectures de -70,8 à -76,6°, chacune isolée
entre des lectures de +2,2 à +7,7° ; les mains mesurées à 3,2° près, le poids
lu de 4,4 à 5,9 N. Pourquoi : pour passer au-dessus du plateau, la montée
avance les mains de 0,317 à 0,445 m devant le bassin ; le rayon de la caméra
de tête au dessus du carton ne plonge plus que de 21° (41° au port) et le
dessus penche de 11° vers l'avant : vu sous 10° au lieu de 33°, presque de
profil (cinématique sur les angles mesurés du relevé). Le cadre de la
sélection (le carton estimé par l'OS, 3 cm de plus, au-dessus de son centre)
porte alors plus de points de la face tournée vers la caméra que du dessus ;
l'ancienne mesure cherchait le plan du dessus (normale à moins de 60° de la
verticale) et l'affinait sur tous ses points : un plan mêlant les deux faces.
Reconstitué (`test_vue_plateau_1616`, la profondeur rendue, la sélection du
banc) : -66 à -76° pour +8,3 à +12° (bruit de profondeur de 0 à 2 mm), et 0,8
à 1,3° de moins de +3 à +6° ; au port, exacte.

Corrigé à la racine (`perception.boite.rotation_dessus`) : le carton est
rigide, toutes ses faces perpendiculaires à la ligne des mains tournent du même
angle autour d'elle ; la mesure prend la face la mieux vue parmi elles (normale
perpendiculaire à la ligne des mains à 20° près), l'affine sur ses seuls points
(3 puis 2 mm, jamais sous 2,5 fois son bruit : l'arête, sur l'autre face, n'y
compte plus), la refuse floue (plus de 3 mm), en bande plutôt qu'en face (moins
de 8 mm d'étendue), et ramène l'angle au quart de tour. À 0,6° près de -20 à
+20° dans les trois postures (port en marchant, port arrêté, devant le
plateau), bruit de 0 à 2 mm ; une vraie rotation de 6° et de 10° devant le
plateau lue à 0,6° près.

Au service, une deuxième ligne (`ReglagesPrise.saut_vue_max_deg`,
`ecart_poids_saut`, `duree_nouveau_niveau_s`, `ecart_nouveau_niveau_deg`) :
une lecture qui saute de plus de 15° depuis la médiane des lectures cohérentes
de la dernière seconde, les mains mesurées n'ayant pas tourné de la moitié
autant et le poids lu restant à 25 % du pesé, est écartée (ni alerte, ni
confirmation, ni redressement ; la première au journal, « caméra : lecture
écartée ») ; un nouveau niveau lu 0,5 s de suite à 2° près est repris (un
carton qui a vraiment tourné d'un coup le reste). « Il tourne encore » ne se
confirme plus que sur trois lectures dans le sens de l'alerte. Les lectures de
l'essai rejouées au service : toutes les absurdes écartées, aucune alerte ni
confirmation sur elles ; un vrai saut de +1 à +17° repris en 0,5 s, l'alerte
confirmée.

### 24.2 Pas seulement une fausse rotation : le carton a tourné pendant la montée

La vérité du relevé (le carton dans le repère du bassin, plus le bassin) :
-0,8° dans le monde depuis la prise juste avant la montée, +6,1° juste après,
dont 5,3° glissés entre les paumes (les mains mesurées +1,5°) ; puis, base
arrêtée devant le plateau, de +7,1° à +9,6° en 7 s : il tournait encore. Les
lectures plausibles de la caméra en lisaient 1,5 à 1,9° de moins (le même plan
mêlé) : deux fois « non confirmée » (+4,3° et +5,9° depuis le torse), le port
aurait repris un carton tourné de plus de 6°.

La montée n'était surveillée que par les mains (10°) ; la caméra n'y était pas
lue, et le relevé s'y interrompait (130,4 → 136,6 s). Maintenant : pendant la
montée, la caméra est lue ; vu tourné de `rotation_max_deg` (10°) depuis le
torse et depuis la verticale, la montée s'arrête là, le carton tenu, la
rotation revérifiée à l'arrêt ; en deçà, l'alerte de 6° se juge dès la montée
finie, devant le plateau, à l'arrêt ; la montée figure au relevé. Avec la
caméra corrigée, l'essai aurait fini par l'alerte confirmée devant le plateau,
port interrompu, carton gardé : à raison. Ce glissement pendant la montée
(5,3° en 6 s) est le prochain défaut à mesurer ; le relevé de la montée le
donnera au prochain essai.

### 24.3 L'écart caméra / juge au port : le repère du bassin

Le juge (« tangage réel au plus +10,0°, roulis +5,7° ») compte le carton dans
le repère du BASSIN, depuis rien : à la prise, il y penchait déjà de +2,3°
(+0,15° dans le monde, le bassin à -2,1°) ; en marchant, le bassin penche en
arrière de 6 à 7°, ce qui ajoute autant à un carton resté droit. Son plus haut
au relevé, +9,6° à 109,5 s en marchant, le bassin à -6,6° : +2,8° dans le monde
depuis la prise, que la caméra lisait +2,1° depuis la verticale. La caméra,
elle, se compte depuis la prise (sa lecture au levage), depuis l'axe du torse
et depuis la verticale : en marchant, sa lecture depuis la verticale suivait la
vérité du monde à 0,3° près (+1,00° pour +0,84°) ; à l'arrêt du premier
redressement, +5,26° pour +5,20°, le plus haut du port dans le monde (+5,3° à
111,5 s). Le roulis (+5,7°) aussi est dans le repère du bassin, qui roule de
±3,6° en marchant ; c'est la ligne des mains qui penche, que les mains
surveillent. Une vraie rotation de 10° n'échappe pas à la surveillance : lue à
0,6° près dans toutes les postures, l'alerte à 6° revérifiée à l'arrêt, la
montée surveillée à 10°, les mains à 10°.

### 24.4 Le redressement : ce qui veille pendant le geste ; 10° nets plutôt qu'un nombre

Pendant le geste (`test_redressement_1616`), le poids qui chute est vu comme
hors du geste (en 0,24 s : le carton allégé à mi-geste), le port interrompu, le
geste arrêté là (plus une consigne des poignets ne change), le carton gardé
serré ; c'était déjà le cas sur main, sans le dire : le journal le dit
maintenant (« redressement arrêté en plein geste »). Les mains qui s'écartent
de leur serrage (le carton écrasé de 8 mm) : on resserre, base arrêtée, et un
second écartement en 10 s interrompt le port ; mais sur main, les paumes
tournaient jusqu'au bout pendant le resserrage (+3,3°), et la fin du
resserrage relâchait la base un pas en plein redressement. Maintenant, un
resserrage (mains écartées ou marge trop basse) arrête le geste là, le
redressement compté manqué s'il ne l'a pas redressé, et la base reste arrêtée
jusqu'à la fin d'un redressement ou d'une revérification.

Pourquoi 10° de rotation des paumes (`redressement_max_deg`, somme signée) et
non « deux redressements au plus » : ce qui compte est l'angle des paumes par
rapport à leur pose du début du port, celle où la prise a été jugée ; le nombre
n'en dit rien (deux redressements à l'essai : 9,2°). Signé, deux redressements
en sens contraires s'annulent. Chacun est sûr en lui-même (base arrêtée, relu
à l'arrêt, marge rejugée) : il coûte du temps (5 s environ), pas de sûreté. Un
redressement manqué d'avance (l'essai : 0,8° de paumes pour un carton à +4,7°)
n'est plus tenté : l'alerte veille. Au pire sur 4 m (robot simulé, contacts de
l'essai, 0,30 m/s) : 3 redressements (-3,8°, -3,5°, -2,7°, les paumes à
-10,0°), 4 m en 37 s, jamais plus de 5,7° en marchant ; entré penché de -3,8°
(l'essai de 10 h 40) : 5 redressements, dont le premier dans l'autre sens, à
10° nets ; des contacts plus glissants (0,035 N·m) : le budget épuisé après
deux, l'alerte (6°) arrête le port à 1,5 m (main : 1,8 m, un geste de 0,7° de
plus). « Deux au plus » aurait interrompu les deux premiers ports avant 4 m.

### 24.5 La masse poussée à l'insertion : le cap qui dérive en s'arrêtant

Mesuré sur les poses des images de contrôle : le cap a dérivé pendant chaque
insertion (-1,0°, -2,8°, -3,1°), la base arrêtée et relancée par le gardien de
proximité (une personne à 1,5-1,8 m : vitesse ×0,6 à ×0,8, sous la bande morte
de la marche ; 1 puis 7 attentes de sécurité) ; l'accostage s'arrêtait à 2,3°
de son cap (`tol_cap`), la marche (consigne suivie en 0,4 s) le dépassait
encore ; les mains, 0,4 m devant le bassin, finies 0,8 cm à droite du centre
de la masse (dont 0,7 cm par le cap), les paumes de biais, sur 3,5 cm de jeu,
et la marche balance encore : poussée. Corrigé : pendant l'insertion, le cap
tenu à `ConfigFacade.tol_cap_insertion` (1°), le dépassement de la marche
(1,4° au plus) retombant dans la tolérance. Façade et robot simulé, la marche
et la dérive de l'essai (`test_insertion_1616`) : avant, arrivé à 2,3° de
travers, les mains 2,6 cm de côté, 0,9 cm de jeu du côté le plus serré ;
après, à 1,0°, 1,3 cm, 2,2 cm de jeu. Écarté : une tolérance de position plus
serrée (la marche, 0,06 m/s au moins et 0,4 s de retard, la dépasserait de
2,4 cm).

### 24.6 Le rejeu de cet essai

`test_rejeu_1616_complet` : la ligne des mains 8,3 cm au-dessus du centre du
carton, lui 0,6 cm devant elle (le relevé) ; leur frottement en rotation,
0,08 N·m, calé sur le glissement mesuré à l'essai (+1° toutes les 3 s de
marche entre les paumes) : deux redressements au port, comme à l'essai ; la
montée surveillée, finie ; devant le plateau, une personne à 1 m retient la
base 8,4 s (le gardien, inchangé) et la caméra lit ce qu'elle lisait à l'essai
: 31 lectures écartées, aucune alerte ni confirmation sur elles, l'alerte sur
les plausibles revérifiée à l'arrêt, non confirmée ; puis la dépose : posé sur
le plateau du poste A, 1 trié. Avec la vérité de l'essai devant le plateau,
telle que la caméra corrigée la lit : l'alerte confirmée à l'arrêt, port
interrompu, repose refusée loin de sa table, carton gardé, 0 trié, à raison.

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les plafonds
de couple, le facteur 2, μ 0,8, la marge jugée base arrêtée, la détection de
rotation (6° revérifiés à l'arrêt, 10° des mains), « pas de prise à
l'aveugle » (2 cm et 4°), le refus de calibration hors de [0,85 ; 1,15], le
poids qui chute (60 % en 0,3 s), la tolérance de cap hors de l'insertion
(2,3°) et de position (1,5 cm).

## 25. Essai T1 du 8 décembre 2026, 13 h 25 : le carton bascule en marchant, le redressement arrive trop tard

Essai GPU de main après #52 (zip `t1_20261208_1325`), T1 `--masse-carton 0.5`.
La calibration de charge est acceptée (coudes 1,090 et 1,137), la pesée juste
(4,7 N pour 4,91), la prise propre, la marge jugée base arrêtée 3,35. Après
25 s de port, le carton est vu à +5,0° depuis le torse (+3,0° depuis la
verticale) : redressement demandé à 134,8 s ; 0,1 s plus tard, l'alerte (+8°),
confirmée à l'arrêt (7,9, 9,6 puis 9,6°), port interrompu, carton gardé. La
rotation est vraie. 0 trié. Une troisième chose, avant l'essai : l'installateur
a échoué à la première location (§25.5).

### 25.1 Le basculement, mesuré sur les deux essais

`test_port_1325` (relevés `t1_port_20261208_1325.csv`, et pour 16 h 16
`t1_port_20261205_1616.csv` et `t1_serrage_20261205_1616.csv`) :

| | 13 h 25 | 16 h 16 |
|---|---|---|
| poids pesé (vrai 4,91 N) | 4,7 N, calibration | 5,3 N, sans |
| serrage d'après le poids, lu par l'OS | 7,1 et 7,2 N (visé 6,9) | 7,6 et 7,8 N (visé 7,6) |
| serrage vrai au port (juge), en marchant | 10,5 N par main | 12,5 N |
| ligne des mains / centre de gravité | 1,05 cm en profondeur, 8,8 au-dessus | 0,70 et 8,2 |
| angle d'équilibre du pendule, atan(e / d) | 6,8° | 4,9° |
| vitesse de marche (médiane) | 0,32 m/s | 0,27 m/s |
| glissement entre les paumes, en marchant | **1,18°/s** | **0,32°/s** |

L'hypothèse se vérifie, mais n'explique pas tout. Le frottement en rotation
des paumes suit le serrage : 0,006 N·m par newton de serrage vrai (§25.2). Il
retient 0,063 N·m à 13 h 25 (0,075 à 16 h 16) ; le couple du poids, m g e, en
prend **82 %** (46 %) ; il en reste peu contre la poussée des pas, qui le
dépasse à chaque pas et fait glisser le carton du même côté. Le robot simulé
recalé départage : à la géométrie de 13 h 25 et à 0,37 m/s, le serrage vrai de
16 h 16 (12 N) donnerait 0,91°/s au lieu de 1,25 ; à la géométrie de 16 h 16,
0,33. Le serrage plus bas compte pour un tiers de l'écart, le centre de gravité
plus loin de la ligne des mains (1,05 cm au lieu de 0,70, que l'OS voyait
0,3 et 0,2) pour les deux autres tiers ; la marche plus rapide l'aggrave.

### 25.2 Le robot simulé recalé

`SimulatedRobot.contacts_t1(haut, devant)` : le carton tenu par les paumes du
G1 comme à T1. Le frottement en rotation de leurs contacts suit le serrage vrai
de chaque main (rayon effectif `RAYON_CONTACT_T1_M` = 5,6 mm, μ 0,8 : 0,006 N·m
par newton), et le glissement est amorti (`AMORTISSEMENT_BASCULE_T1_NMS`,
0,25 N·m·s/rad) ; la marche, inchangée (`MARCHE_ACCEL_M_S2` 2,4 m/s², pleine
dès 0,30 m/s). Sans amortissement, un seul frottement ne retrouvait pas les deux
essais (rapport de 9,7 entre eux au lieu de 3,7). À la géométrie et à la vitesse
de chaque essai, le serrage étant celui que l'OS obtient : 0,31°/s pour 0,32
mesurés à 16 h 16, 1,07 pour 1,18 à 13 h 25 (le robot simulé serre à 11,3 N
vrais, le GPU à 10,5), 0,26 pour 0,31 à 10 h 40 (`test_rejeu_1325_complet` §1).
Hors de `contacts_t1`, rien ne change (aucun amortissement par défaut).

Glissement en marchant droit (°/s), robot simulé recalé, selon le serrage vrai
par main et la vitesse :

| géométrie | serrage vrai | 0,10 | 0,15 | 0,20 | 0,25 | 0,30 | 0,37 m/s |
|---|---|---|---|---|---|---|---|
| 13 h 25 | 10,4 N (l'essai) | 0,11 | 0,19 | 0,42 | 0,81 | 1,20 | 1,25 |
| 13 h 25 | 12,0 N | 0,06 | 0,14 | 0,23 | 0,55 | 0,91 | 0,91 |
| 13 h 25 | 13,5 N | 0,01 | 0,10 | 0,18 | 0,33 | 0,67 | 0,67 |
| 13 h 25 | 15,2 N (≈ 10,7 N lus) | 0,00 | 0,04 | 0,13 | 0,21 | 0,44 | 0,43 |
| 16 h 16 | 12,2 N (l'essai) | 0,00 | 0,02 | 0,10 | 0,19 | 0,33 | 0,33 |
| 16 h 16 | 15,2 N | 0,00 | 0,00 | 0,01 | 0,09 | 0,17 | 0,16 |

### 25.3 Le serrage du port contre le basculement : les plafonds ne suffisent pas

En haut du levage, le serrage visé est désormais le plus grand de celui
d'après le poids (facteur 2, μ 0,8 : le minimum, inchangé) et de celui qui
retient le basculement (`prise.serrage_basculement`) : le frottement en
rotation (`rayon_contact_port_m` 6,4 mm avec `frottement_main` 1,0, soit
0,0085 N·m par newton lu par l'OS, qui lit ~0,7 du serrage vrai au port) contre
le couple du poids et la poussée des pas à pleine vitesse (`poussee_marche_m_s2`,
dès `vitesse_poussee_pleine_m_s`), la ligne des mains au pire (ce que l'OS voit
au serrage, plus sa plus grande erreur sur les trois essais : `erreur_cg_prof_m`
0,8 cm, `erreur_cg_haut_m` 3 cm). Pour le carton de 13 h 25 : **18 N par
main** ; même centré (e = 0), la poussée seule en demande 12.

Au-delà du serrage d'après le poids, les bras ne serrent que tant qu'aucune
articulation n'est à moins de `marge_plafonds_bascule_nm` (1,5 N·m) de son
plafond (0,3 pour le poids), et jamais au-delà de `serrage_bascule_max_n`
(10,7 N, le plafond mesuré en posture de port, §19.2). Cette réserve, mesurée :
- GPU, 13 h 25, au port : le tangage du poignet droit, biais retiré, est à
  **0,74 N·m** de son plafond (2,5 N·m) base arrêtée, au serrage d'après le
  poids ; **la marche l'y amène à 0,16 N·m** (les poignets prennent 0,55 à
  1,2 N·m en marchant sur les deux essais) ;
- robot simulé, serré jusqu'à 0,3 N·m de ses plafonds (15,5 N) : aux premiers
  pas un poignet les passe, la consigne est desserrée, les mains s'écartent de
  6 mm, port interrompu (`test_rejeu_1616_complet`, `test_redressement_1616`) ;
  à 1 N·m (10,8 N), plus de quoi resserrer après un vrai desserrage
  (`test_desserrage_port`) ; à 1,5 N·m, plus rien au-delà du poids pour ce
  carton.

Les plafonds ne laissent donc rien de plus pour le carton de T1 tenu en pendule
(7,5 N par main dans le robot simulé, comme avant). Le journal le dit à chaque
prise : « contre le basculement de la marche, il faudrait 17,6 N par main
(…) : 7,5 N obtenus dans les plafonds des bras (au plus 10,7 N, à 1,5 N·m
d'eux), il ne le retient qu'en marchant à 0,05 m/s au plus »
(`prise.vitesse_qui_tient`). Ailleurs (carton plus léger, posture avec de la
marge), le serrage monte jusqu'à ce qu'il faut, ou jusqu'à la réserve
(`test_serrage_bascule`).

**La vitesse de marche qui tient.** Aucune vitesse utile ne retient tout à
fait le carton de 13 h 25 : 0,03 m/s au serrage de l'essai, 0,12 m/s même au
plafond de 10,7 N. Proposé : **0,15 m/s au port** pour un carton tenu en
pendule. À la géométrie de 13 h 25, il y glisse de 0,19°/s au lieu de 1,2
(le rejeu : un redressement au lieu de deux) ; à celle de 16 h 16, de 0,02°/s
(il tient). À 0,20 m/s : 0,42 et 0,10°/s. Non appliqué : la vitesse du port
est celle de la navigation (`Suiveur.v_max`, 0,30 m/s), à régler si cette
proposition est retenue (ou une zone lente).

### 25.4 Le redressement : la verticale le retardait

`test_redressement_1325`, sur le relevé : la lecture depuis le torse franchit 3°
à 132,2 s, sa médiane sur 1 s à 133,1 s (le carton à +4,0° entre les paumes) ;
celle depuis la verticale seulement à 135,0 s (+8,7°). La règle exigeait les
deux : c'est la verticale qui a tardé, pas la médiane. En marchant, la
verticale lit 2,2° de moins que le torse (0,6° de plus à l'arrêt) : le buste
penche de 2,6° en arrière, et l'écart des deux lectures bouge d'autant (2,7°).
Les mains étant figées dans le repère du torse, la lecture depuis le torse est
le glissement entre les paumes.

Désormais : les deux lectures au seuil (3°, comme avant), **ou celle depuis le
torse seule à `rotation_redressement_torse_deg` (3,5°)**, la verticale pas de
sens contraire. 3,5° et non 3 : les lectures fausses de 19 h 59 (+3,1° depuis
le torse, +2,8° depuis la verticale, après une alerte non confirmée) restent
sans redressement (`test_rotation_port_1959`). Les lectures de l'essai rejouées
dans l'OS (le robot simulé marche, la caméra lit le relevé) : **la base arrêtée
pour redresser à 133,8 s, le carton à +4,4°**, avant 6° ; la règle d'avant, à
135,0 s (+8,7°) ; sans redressement, l'alerte à 6° arrête la base à la même
lecture qu'à l'essai, inchangée. La marge est réelle mais mince : à l'arrêt de
l'essai, le carton a pris encore +1,4° au plus (8,7° à 134,96 s pour 7,4° juste
avant) ; marcher à 0,15 m/s la rend large (§25.3).

### 25.5 L'installateur : les mises à jour d'Ubuntu au démarrage

À la première location, l'étape 2/9 a échoué : « Could not get lock
/var/lib/apt/lists/lock … held by process (apt-get) », puis « nvidia-ctk:
command not found », et l'installateur continuait. Désormais
(`deploy/machine_gpu/installer.sh`) : chaque apt-get attend que ni apt-get, apt,
dpkg ni unattended-upgrades ne tournent et qu'aucun verrou d'apt ou de dpkg ne
soit tenu (message toutes les 10 s, qui le tient ; au plus `ATTENTE_APT_MAX_S`,
20 min, puis ÉCHEC et arrêt) ; le NVIDIA Container Toolkit installé, nvidia-ctk
introuvable (ou apt-get en échec) : ÉCHEC avec la raison, arrêt net.
`test_installateur_apt` exécute ces fonctions avec de faux apt-get, pgrep et
fuser.

### 25.6 Le rejeu de cet essai

`test_rejeu_1325_complet` : la scène T1, le carton rouge de 0,5 kg pris, la
ligne des mains de l'essai (1,05 cm, 8,8 cm), le modèle recalé, la marche à
0,37 m/s comme à l'essai, la verticale moins le buste penché en marchant. Au
journal, le serrage dimensionné (17,6 N faudraient, 7,5 obtenus, il ne tient
qu'à 0,05 m/s) ; deux redressements, demandés depuis le torse seul (+3,5°
depuis le torse, +1,3° depuis la verticale), les paumes à -8,2° de leur pose
(budget 10°) ; jamais plus de 4,4° en marchant, ni alerte ni port interrompu ;
posé sur le plateau du poste A, 1 trié. À 0,15 m/s : un seul redressement, posé
de même. Le robot simulé ne rend pas l'à-coup de l'arrêt (§25.4) : avec la
règle d'avant, il porte aussi ce carton ; la preuve du déclenchement est donc
sur les lectures de l'essai (`test_redressement_1325`).

Ne change pas : JointSafetyGuard, GardienProximite, VLAService, les plafonds
de couple (la réserve du serrage contre le basculement s'ajoute en dessous), le
facteur 2 et μ 0,8 (le serrage d'après le poids reste le minimum), la marge
jugée base arrêtée, la détection de rotation (6° revérifiés à l'arrêt, 10° des
mains), le redressement à 3° sur les deux lectures, « pas de prise à
l'aveugle », le refus de calibration hors de [0,85 ; 1,15], le poids qui chute,
les tolérances de la ligne des mains à la prise (`rayon_contact_main_m`, trois
fois optimiste d'après ces essais : à revoir à part, car le corriger refuserait
toutes les prises en pendule).

## 26. La base à 0,15 m/s pendant le port

Décision du 8 décembre 2026, après l'essai de 13 h 25 (§25.3) : la vitesse de
marche proposée, appliquée au port seulement. `ReglagesPrise.vitesse_port_max_m_s`
(0,15 m/s) est rendu par `ManipulationService.vitesse_max_marche` tant qu'un
objet est entre les mains (levage, retour, port, montée, descente, pose ; None
sinon), et appliqué par `LocomotionService.plafond_marche` : toute consigne,
d'où qu'elle vienne (navigation, accostage, app), y voit sa translation ramenée
au plafond, sa direction et la rotation sur place gardées ; un plafond
illisible arrête la base. Le banc GPU T1 le branche
(`sim/validation/test_isaac_t1_tri_usine.py`). Le robot simulé léger ne le
branche pas de lui-même : ses tests de port marchent à 0,30 m/s, inchangés ; un
test le branche en une ligne, comme le banc.

`test_port_vitesse`, le rejeu de l'essai de 13 h 25 (mêmes contacts, même
modèle, même verticale que `test_rejeu_1325_complet`), la navigation à
0,37 m/s comme à l'essai : vers la table de prise, mains vides, 0,33 m/s ; le
port à 0,15 m/s au plus, 52 s jusqu'au poste A (39 s à 0,37 m/s) ; un
redressement, 3,5° au plus en marchant (deux et 4,4° à 0,37 m/s), ni alerte ni
port interrompu ; posé sur le plateau du poste A ; les mains vides, la base
repart à 0,37 m/s.

Le prix : une douzaine de secondes de plus par carton sur ce trajet. Le délai de
navigation de l'app (`delai_nav_s`, 90 s) couvre 13 m de port à cette vitesse.
Pas plafonnée : la rotation sur place ; à l'essai, le demi-tour de 129 à 131 s
(36°/s) a fait glisser le carton de 1,75° : à surveiller au prochain essai.

## 27. Essai T1 du 8 décembre 2026, 19 h 36 : à 0,15 m/s, le carton bascule autant — analyse et options

Essai GPU de main après #54 et #55, T1 `--masse-carton 0.5`, port limité à
0,15 m/s. La calibration de charge est refusée (gains des coudes 1,491 et
0,807). La prise est propre, avec une marge de 3,14. Le redressement réussit
après 6 s (+4,7° → 0,0°). 4 s plus tard, le carton passe de +3,5° à +6,1° en
0,3 s : l'alerte est confirmée et le port interrompu. Le journal indique « il
faudrait 20,0 N par main ; 7,8 N obtenus dans les plafonds ».

**Aucun correctif ici :** l'analyse chiffrée, pour décider ensuite.
`test_port_1936` fige les mesures. Ses données sont les extraits du relevé et
du journal de 19 h 36, plus les calibrations de 13 h 25 et de 19 h 36.

### 27.1 La limite de 0,15 m/s porte sur la consigne ; la démarche oscille

- **La moyenne respecte la limite.** Sur les deux marches du port, le bassin
  avance à 0,156 et 0,157 m/s en moyenne. En revanche, sa vitesse oscille de
  0,07 à 0,25 m/s à chaque foulée (deux pas, ~0,6 s).
- **Le plafond fait ce qu'il doit.** `LocomotionService.plafond_marche` borne
  la consigne, et GR00T WBC la suit en moyenne. L'oscillation, elle, est celle
  de la démarche : elle ne se commande pas.
- **Le virage sur place n'est pas borné.** Vers 113 s, il monte à 53°/s, pour
  34°/s au plus commandés par la navigation (`Suiveur.w_max`, 0,6 rad/s). La
  politique dépasse donc sa consigne de ~50 %, et le plafond du port ne vise
  que la translation.

### 27.2 Porter 0,5 kg sur 4 m en serrant par les côtés : confirmé, avec une nuance

| | 16 h 16 | 13 h 25 | 19 h 36 |
|---|---|---|---|
| vitesse du bassin en marchant (moyenne) | 0,26 m/s | 0,30 m/s | 0,15 m/s |
| à-coups du bassin (crête à crête, médiane) | 11,6 m/s² | 12,1 m/s² | 5,8 m/s² |
| serrage vrai par main (juge) | 12,5 N | 10,5 N | 11,5 N |
| ligne des mains / centre de gravité | 0,70 cm, 8,2 au-dessus | 1,05 cm, 8,8 | 1,15 cm, 8,8 |
| frottement en rotation (0,006 N·m par N) | 0,075 N·m | 0,063 N·m | 0,069 N·m |
| couple du poids, m g e | 0,034 N·m | 0,051 N·m | 0,056 N·m |
| **marge** (frottement − poids) | **0,041 N·m** | **0,011 N·m** | **0,012 N·m** |
| glissement entre les paumes en marchant | 0,32°/s | 1,07°/s | 1,18°/s |

Méthode : pentes en médianes par 0,5 s. Avec la méthode du §25 (médianes par
seconde), 13 h 25 donne 1,18°/s. Pour 19 h 36, de bout en bout, le carton
gagne 6,2° en 4,3 s de marche.

**Le mécanisme.** Le carton est tenu en pendule. Le frottement en rotation des
paumes ne laisse que 0,012 N·m au-delà du couple du poids. Un pas pousse le
carton de m × a × d : à 0,15 m/s, avec a la demi-crête des à-coups,
0,5 × 2,9 × 0,088 ≈ **0,13 N·m**, dix fois la marge. Chaque foulée le fait
donc glisser, d'environ 0,7° à 19 h 36. Diviser la vitesse par deux a divisé
les à-coups par deux, mais pas le glissement : la poussée reste très au-delà
de la marge. Le modèle du robot simulé prédisait 0,19°/s à 0,15 m/s (§25.3) ;
il avait été calé entre 0,27 et 0,37 m/s, et son extrapolation (poussée
proportionnelle à la vitesse) est fausse. Le virage sur place fait glisser le
carton de 0,9°/s, comme la marche, pas plus.

**Les leviers, un par un :**
- **Le serrage, dans les plafonds.**
  - Au mieux ~10,7 N lus (~15 N vrais) : 0,09 N·m de frottement, soit une
    marge de 0,04 N·m au plus avec e = 1 cm. C'est encore trois fois moins que
    la poussée d'un pas.
  - Les poignets n'ont de toute façon pas cette marge en posture de port : le
    tangage du poignet droit est à 0,16 N·m de son plafond en marchant
    (§25.3).
- **La vitesse.**
  - Les à-coups ne descendent pas sous ~5 m/s² crête à crête : 4,6 et
    5,2 m/s² entre 0,05 et 0,15 m/s (relevés de 16 h 16 et de 19 h 36), soit
    une poussée de 0,10 N·m au moins, huit fois la marge.
  - Seul l'arrêt les supprime. GR00T WBC n'a pas d'autre commande de démarche
    que la vitesse (§27.3 c).
- **Les redressements.**
  - 4 m à 0,15 m/s font 27 s de marche, soit ~31° de glissement au rythme de
    19 h 36.
  - Deux redressements (~4,8° chacun, 10° nets au plus) et l'alerte (6°) en
    admettent ~16. Le port échoue donc vers 2 m ; à l'essai, après ~0,9 m de
    marche.
  - Les 10° et les 6° ne s'affaiblissent pas.

**La nuance : 16 h 16.** Avec la ligne des mains à 0,70 cm du centre de
gravité, la marge était de 0,041 N·m. Le carton glissait alors de 0,32°/s à
0,27 m/s : 4 m coûtaient ~5°, un redressement. Ce port est allé jusqu'au poste
A ; il a échoué plus tard, pendant la montée (§24). L'issue tient donc à 0,4 cm
de géométrie. Or l'OS voyait la ligne des mains à 0,2 ou 0,3 cm du centre dans
les trois essais, pour 0,70 à 1,15 cm vrais : son erreur est de l'ordre de
l'écart qui sépare la réussite de l'échec. Mesurer cet écart après le levage
n'est pas possible non plus : 0,05 N·m, sans mouvement, se perd sous le bruit
des couples (±0,3 N·m).

**Conclusion : confirmé.** Avec deux paumes caoutchouc qui serrent par les
côtés et la démarche actuelle de GR00T, aucun réglage (serrage dans les
plafonds, vitesse, redressements) ne rend fiable le port d'un carton de
0,5 kg sur 4 m. Le port n'aboutit que lorsque la prise tombe par chance assez
près du centre de gravité, ce que l'OS ne sait ni voir ni régler.

### 27.3 Les options

Le principe commun : le basculement doit être retenu par des **forces normales
avec un bras de levier**, et non plus par le frottement en rotation de deux
contacts presque ponctuels (0,006 N·m par newton).

**a) Porter « comme un humain » : carton plaqué contre le torse, ou posé sur
les avant-bras.**
- **Principe.** Le torse bloque la rotation autour de la ligne des mains :
  l'arête basse ou haute de la face arrière vient s'y appuyer. Avec 3 à 5 N
  d'appui à ~10 cm de la ligne, il retient 0,3 à 0,5 N·m. C'est 2 à 4 fois la
  poussée d'un pas à 0,15 m/s (0,13 N·m), 1,2 à 2 fois à 0,30 m/s (0,26 N·m).
  Posé sur les avant-bras, le carton ne bascule qu'en se soulevant d'une
  arête : m g × demi-appui ≈ 0,3 N·m.
- **Faisabilité sur le G1 29 DDL à paumes caoutchouc**, mesurée avec le modèle
  des bras de l'OS :
  - avec l'orientation de main de la prise actuelle (atteinte à la table), le
    carton ne vient pas plus près que 22 cm (face arrière), comme le disent
    les journaux de tous les essais ;
  - face arrière contre le buste (x = 0,10 m), il faut des mains tournées de
    −60 à −75° autour de la normale des faces, avant-bras tombants. Cette
    pose est atteinte, avant-bras au ras du buste (x = 0,086 m) ;
  - mais ces orientations sont **inatteignables à la table** : tournées de
    −45 à −75°, 4 à 10 cm et 33 à 41° d'erreur, hors des bornes à −60 et
    −75° ;
  - tourner les mains en tenant le carton le ferait tanguer d'autant, sur
    l'axe même du basculement.
  
  Il faudrait donc une **reprise** : reposer le carton (bord de table, appui)
  et le reprendre autrement. Les avant-bras dessous exigent aussi une reprise
  par-dessous, impossible tant que la table est là.
- **Isaac :** possible, la scène T1 telle quelle.
- **Code :**
  - une posture de port et le geste de reprise ;
  - l'appui du torse comme contact prévu (`appui_torse` existe) ;
  - le poids et la marge rebâtis, une partie de la charge passant par le
    torse ;
  - le contact du torse dans le robot simulé, et les tests.
- **Risques :** la chute pendant la reprise, et le contact avant-bras/buste.
  La faisabilité de la reprise reste incertaine.
- **Effort :** élevé, plusieurs semaines.

**b) Main Dex3-1 en simulation : prise enveloppante.**
- **Principe.** Les paumes serrent et lèvent de 2 cm (comme aujourd'hui), puis
  les doigts se referment sous l'arête du fond, ou autour des arêtes de la
  face. Le basculement exige alors de soulever le carton de ses doigts : les
  forces des doigts et le poids, avec des bras de levier de plusieurs cm,
  retiennent de l'ordre du N·m (à mesurer), soit plusieurs fois la poussée
  d'un pas.
- **GR00T WBC :** son modèle de référence est le G1 29 DDL **avec Dex3**
  (43 articulations, les 14 des doigts non observées : voir
  docs/integration_gr00t_wbc.md, §3 et §4). La politique a été entraînée avec
  la masse de ces mains : c'est nos paumes caoutchouc qui s'en écartent.
- **Faisabilité :**
  - sur le G1 à paumes caoutchouc : sans objet, c'est un autre matériel ;
  - sur Isaac : le modèle du G1 avec Dex3 existe, à importer dans le banc T1.
- **Code :**
  - le HAL : 14 articulations de doigts, une interface d'effecteur (paumes
    caoutchouc et Dex3) ;
  - la manipulation : la primitive de prise par effecteur (approche, serrage
    et levage, fermeture des doigts sous l'arête, vérification), et la force
    et le poids estimés avec les couples des doigts ;
  - le robot simulé : un modèle d'effecteur Dex3, l'appui par-dessous ;
  - le banc T1 et les tests. Ceux des paumes caoutchouc restent inchangés.
- **Risques :**
  - les doigts contre la table en se refermant (d'où le levage d'abord) ;
  - l'arête de carton qui s'écrase ;
  - la force des doigts dans Isaac ;
  - plus tard, le passage au réel.
- **Effort :** élevé, quelques semaines. C'est le premier effecteur de
  l'architecture prévue, réutilisable.

**c) Démarche plus douce pendant le port.**
- **Principe.** Moins d'à-coups, donc moins de poussée.
- **Limite.** GR00T WBC ne prend que la vitesse (vx, vy, wz), la hauteur du
  bassin et l'orientation du torse : rien sur la longueur ni la cadence des
  pas (`gr00t_wbc_policy.py`).
- **Ce que disent les mesures.**
  - Diviser la vitesse par deux a divisé les à-coups par deux, sans réduire
    le glissement. Entre 0,05 et 0,15 m/s, il reste 4,6 à 5,2 m/s² crête à
    crête.
  - Borner le lacet pendant le port, et adoucir départs et arrêts, ne coûte
    que quelques jours. Le gain n'est que de quelques dixièmes de degré par
    virage (0,9°/s pendant un virage d'une seconde) : ce n'est pas une
    solution.
  - Ré-entraîner une démarche « de port » sort du cadre (apprentissage par
    renforcement).
- **Effort :** faible pour les bornes, mais sans effet sur la cause.

**d) Autres pistes.**
- **Recentrer la prise sur le centre de gravité.** Avec e ≤ 0,5 cm, la marge
  serait celle de 16 h 16, et 4 m passeraient. Mais l'OS ne connaît e qu'à
  0,5–0,9 cm près, et ne peut pas le mesurer après le levage (§27.2) : ce
  n'est pas fiable.
- **Un bac à poignées**, que les paumes prennent par-dessous. Il donne la même
  fermeture de forme sans nouvelles mains, mais change la tâche : c'est une
  décision de produit.

**Recommandation : (b), la main Dex3-1 en simulation.** Elle change la
physique de la prise : le basculement y est retenu par des forces normales,
pas par le frottement. C'est la configuration sur laquelle GR00T WBC a été
entraîné, et le premier effecteur de l'architecture prévue. (a) bute sur la
cinématique du G1 : il faut une reprise, à l'issue incertaine. (c) n'agit pas
sur la cause.

Ordre de travail :
1. Banc Isaac T1 avec le G1 29 DDL + Dex3-1 : debout et marche avec GR00T WBC
   (équilibre, à-coups du bassin), doigts tenus.
2. HAL : interface d'effecteur, pilote Dex3 (positions et couples des
   doigts) ; les paumes caoutchouc comme première implémentation, inchangée.
3. Robot simulé et OS : la prise « serrage, levage, doigts sous l'arête »,
   avec ses tests.
4. Essai GPU T1 avec Dex3 : port de 4 m à 0,30 m/s, en mesurant le
   basculement par foulée, puis la dépose.

Indépendants et peu coûteux, à faire quand on veut : la calibration (§27.4),
et la borne de lacet pendant le port.

### 27.4 La calibration de charge refusée : le partage vrai était 51/49

| | 13 h 25 (acceptée) | 19 h 36 (refusée) |
|---|---|---|
| mains (points de contact) en profondeur, de l'une à l'autre | 0,9 cm | **5,5 cm** |
| serrage vrai (juge), gauche / droite | 7,5 / 7,5 N | 7,7 / 7,6 N |
| partage vertical **estimé** par l'OS | 52 / 48 | **67 / 33** |
| gains des coudes calculés | 1,090 / 1,137 | 1,491 / 0,807 |

- **Le partage vrai n'est pas déséquilibré.** Le centre de la masse (0,428 ;
  0,024 m) se projette au milieu de la ligne des mains. Par la statique, le
  partage vrai est de **51/49**. La différence de profondeur ne change pas ce
  partage : seule la position du centre le long de la ligne des mains le
  change. Le serrage vrai, égal des deux côtés, le confirme.
- **Le déséquilibre est dans l'estimation.** Les +4,0 et +1,5 N du journal
  sont des forces estimées à partir des couples des sept articulations de
  chaque bras. Deux bras en postures différentes ont des erreurs
  d'estimation différentes : la force estimée à la main droite dépasse
  d'~1,1 N la force vraie (normale et poids réunis), celle de gauche est
  juste. La calibration impute tout l'écart aux coudes, d'où 1,491 et 0,807.
  Le refus était juste : ces gains auraient faussé toutes les pesées
  suivantes.
- **Les deux corrections proposées :**
  - le **partage calculé selon la géométrie** donnerait 51/49 ici. Il serait
    juste pour une masse décentrée le long de la ligne des mains, mais n'aurait
    pas fait passer cette calibration : l'erreur est dans l'estimation, pas
    dans le partage ;
  - les **mains alignées avant de peser**, comme à 13 h 25 : les deux bras
    dans des postures symétriques ont des erreurs semblables, et l'hypothèse
    50/50 est vraie. Les gains mesurent alors les coudes.
- **Recommandé : l'alignement.**
  - Avant la pesée de calibration, vérifier l'écart des points de contact :
    au plus 1 cm en profondeur et en hauteur.
  - Sinon, reposer la masse, réaligner le cap du robot sur elle, et la
    reprendre. 5,5 cm sur 34 cm d'écart entre les mains, c'est ~9° de cap :
    à vérifier, mais comme pour les cartons, dont le cap est ramené avant
    l'insertion.
  - Toujours asymétrique : refusée, comme aujourd'hui.
  - Le partage géométrique pourra s'ajouter plus tard, pour une masse que
    l'on ne sait pas centrer.

Ne change pas : aucun code de l'OS (JointSafetyGuard, GardienProximite,
VLAService, plafonds, facteur 2, μ 0,8, marge base arrêtée, détection de
rotation, redressement, calibration et ses bornes) ; aucun test existant
modifié.

## 28. Calibration de charge : les mains alignées sur la masse avant de la peser

Suite du §27.4 (recommandé : l'alignement). Le gain de chaque coude se calcule
en partageant le poids de la masse de référence moitié-moitié entre les mains ;
ce partage n'est sûr que pour deux bras en postures symétriques, aux erreurs
d'estimation des forces semblables.

- **La règle, dans l'OS** (`ReglagesPrise.ecart_mains_calibration_m`, 1 cm) :
  à la confirmation de la prise de la masse (en haut du levage), avant la
  pesée, les points de contact des deux mains (angles mesurés, repère du
  bassin) à 1 cm près l'un de l'autre, en profondeur et en hauteur. Plus loin,
  la masse n'est pas pesée : reposée là où elle a été prise, bras au port ; la
  calibration attend (`ManipulationService.cap_a_recaler` : le lacet de la
  masse dans le repère du bassin, celui de la prise planifiée). Au plus
  `recalages_calibration_max` (2) fois ; la troisième, refus, gains d'avant
  gardés. Une autre prise pendant l'attente abandonne la calibration (jamais
  un carton pesé comme masse de référence). Le refus hors de [0,85 ; 1,15],
  après la pesée, est inchangé.
- **La reprise, dans l'app de tri** (`FacadeServices`) : nouvel accostage de
  la masse (recul, navigation, visée, observation après l'arrêt, revue de près
  avant de fermer : pas de prise à l'aveugle), l'insertion face à elle
  (`accoster(aligner_sur_colis=True)` : le cap de la masse revue, s'il est à
  `tol_cap_prise_deg`, 4°, près du cap de prise ; au-delà, face à la table,
  comme avant), puis la même prise. Accostage ou reprise en échec : calibration
  abandonnée, gains d'avant, mains ouvertes en grand. Le recul de sortie ne
  réinitialise plus la prise pendant l'attente : il aurait abandonné la
  calibration, et les bras sont déjà au port.
- **Banc T1** : la calibration n'est dite finie qu'une fois la masse reprise
  et pesée (`manip.cap_a_recaler`), en 180 s au plus (60 avant).

| | écart des contacts, profondeur / hauteur | décision |
|---|---|---|
| essai du 8/12, 13 h 25 | +0,9 / +0,2 cm | pesée (acceptée à l'essai) |
| essai du 8/12, 19 h 36 | +5,5 / +1,2 cm | reposée, cap à recaler (gains 1,491 et 0,807 à l'essai, refusés) |
| robot simulé, masse tournée de 1° | 0,7 cm | pesée |
| … de 2° | 1,5 cm | reposée, cap à recaler de 2,0° |
| … de 3° | 2,2 cm | reposée ; le robot tourné face à elle : 0,0 cm, pesée, gains 1,023 et 0,957 pour 1,047 et 0,980 faussés (2,3 %) |
| … de 5° | 3,6 cm | reposée, cap à recaler de 5,0° |
| rejeu de 19 h 59 (robot à 87°, masse à 90°) | 2,0 cm, puis 0,7 cm après le raccostage (robot à 89,0°) | reposée, raccostée, pesée ; gains 0,890 et 1,070, dans les 90 s que le rejeu lui laisse |

- **Sans la règle**, dans le robot simulé, la masse tournée de 1,5 à 5° n'est
  pas pesée du tout : les bras ne restent pas immobiles (15 à 36 lectures sur
  les 100 exigées), calibration impossible. Dans Isaac, à 19 h 36, elle était
  pesée, avec des gains faux, refusés.
- **L'angle à recaler** : celui de la ligne des contacts surestime de 25 % le
  lacet de la masse sur le robot simulé (3,8° pour 3°) ; celui de la prise
  planifiée le donne exactement. L'app, elle, se replace sur le lacet de la
  masse revue par la caméra.
- **Seuil serré** : 13 h 25 était à 0,9 cm, à 1 mm du seuil. Une reprise de
  plus coûte ~40 s ; elle ne fausse rien.
- **À vérifier sur GPU** (prochain essai T1) : la reprise face à la masse
  dans Isaac, le cap tenu à 1° à l'insertion (~0,6 cm d'écart attendu), et sa
  durée.

Tests : `test/test_calibration_alignement.py` (les deux calibrations du
8 décembre, l'OS seul, la façade de travers à 87°, la masse retirée pendant le
raccostage, le banc T1). Sans le correctif, ce test échoue
(`cap_a_recaler` absent). Le rejeu de 19 h 59 (`test_rejeu_1959_complet`),
inchangé, passe désormais par le raccostage.

Ne change pas : JointSafetyGuard, GardienProximite (la même exemption que
toute prise), VLAService, les plafonds de couple, le facteur 2, μ 0,8, la
marge jugée base arrêtée, la détection de rotation, « pas de prise à
l'aveugle », le refus de calibration hors de [0,85 ; 1,15], le poids qui
chute ; aucun test existant modifié.

## 29. Les §25 à §27 relus après l'essai W7 du 9 décembre 2026 : la torsion des contacts dans PhysX

> **Corrigé au §30** (W8, 9 décembre 2026, 19 h 19). La prémisse de ce
> paragraphe est fausse : PhysX ne retient rien sur un contact à un seul point,
> rayon de torsion ou pas, et les rayons posés ne changent rien. Et la
> conclusion « a fortiori » sur le §27.2 ne tient plus : posée à plat, la main
> caoutchouc retient 0,357 N·m à 8,8 N par main ; au T1, l'OS la pose inclinée
> de 12° sur le flanc.

L'essai W7 du 9 décembre (docs/validation_dex3.md, §8) a montré que PhysX ne
retient rien en rotation autour de la normale d'un contact à un seul point
d'ancrage (moins de 2,5 cm d'étendue) tant que `physxCollision:torsionalPatchRadius`
et `minTorsionalPatchRadius` valent 0 — et le dépôt ne les réglait nulle part. Les
§25 à §27 reposaient sur des frottements en rotation mesurés dans Isaac.

**Ce qui venait du simulateur** :
- le frottement en rotation des paumes caoutchouc : 0,006 N·m par newton de
  serrage vrai (§25.2, `RAYON_CONTACT_T1_M` 5,6 mm), 0,0085 par newton lu par l'OS
  (§25.3, `rayon_contact_port_m` 6,4 mm) : ce que PhysX donnait pour l'enveloppe
  convexe de ces mains, sans rayon de torsion, pas un patch de contact modélisé ;
- ce qui en découle : « 18 N par main » (§25.3), « il faudrait 20 N » (§27), et le
  « trois fois optimiste » de `rayon_contact_main_m` (CHANGELOG).

**Ce qui reste vrai** :
- le mécanisme (le carton tenu en pendule, poussé à chaque pas) et la poussée
  d'un pas, ~0,13 N·m à 0,15 m/s : ils viennent des accélérations du bassin
  mesurées et de la géométrie, pas du frottement des contacts ;
- **la conclusion du §27.2**, a fortiori. La main caoutchouc touche par une bosse
  au bout de ses doigts repliés (~4 × 6 mm à 1 mm de son sommet ; maillage) :
  sous 10 N, un caoutchouc de 2 à 8 MPa l'aplatit sur 1,2 à 1,9 mm de rayon
  (Hertz), soit 0,0011 à 0,0018 N·m par newton pour les deux mains ; si l'arête de
  5 cm, 2 mm en retrait, porte aussi, jusqu'à ~0,008. La valeur d'Isaac, 0,006,
  est dans cette fourchette, vers le haut. Retenir la poussée d'un pas et le
  couple du poids demanderait donc **au moins** les ~20 N par main du §27, et
  jusqu'à cinq fois plus : bien au-delà des 10,7 N que les plafonds des bras
  permettent ;
- `rayon_contact_main_m` (2 cm) : dans la convention de l'OS (2 × ⅔ μ N r), le
  rayon réaliste vaut 1,1 à 1,7 mm (la bosse) à ~7,5 mm (l'arête) : **3 à 18 fois
  optimiste**. Le point ouvert du CHANGELOG tient, plus fort ;
- les redressements (§23.3, §25.4) : la détection de la rotation et le geste n'en
  dépendent pas. Inchangés.

**Le robot simulé** : `contacts_t1` (5,6 mm, amortissement 0,25 N·m·s/rad)
reproduit les essais GPU des 5 et 8 décembre, ce que vérifient leurs rejeux. Il
reste tel quel : c'est le modèle de ces essais, et le recaler sur une estimation
casserait cette fidélité pour rien. **Rien n'y change aujourd'hui.** Désormais,
T1 et le banc de posture posent le rayon de torsion minimal des mains
caoutchouc (0,5 mm ; docs/validation_dex3.md, §8.3) : si W8 montre que leur
contact n'a qu'un point d'ancrage, cela ajoute au plus 0,8 × 10,7 × 0,0005 =
0,004 N·m par main (+0,0008 N·m par newton, ~13 %) à ce qu'Isaac donnait ; sinon,
rien. Le prochain essai T1 le dira, et c'est sur lui, comme toujours sur des
mesures GPU, que `contacts_t1` sera recalé s'il le faut.

## 30. Les §27 et §29 relus après W8 (9 décembre 2026, 19 h 19) : la main caoutchouc touchait de biais

docs/validation_dex3.md, §9.1 et §9.4. Ce que W8 et le robot simulé ont montré :
- les rayons de torsion ne changent rien dans Isaac Sim 6.1 ; un contact à un
  seul point ne retient rien, un contact étalé retient par ses points d'ancrage ;
- la main caoutchouc posée à plat sur le flanc (son enveloppe convexe, celle du
  T1) touche par 3 points sur 7,3 cm et retient **0,357 N·m à 8,8 N par main**,
  0,041 N·m par newton ;
- au T1, l'OS la posait **inclinée de 12,3° sur le flanc** (paume vers le bas ;
  le roulis d'épaule, que les poignets laissés à leur graine ne compensaient
  pas ; 14,9° au port) : l'arête des doigts repliés touchait par un bout.

**Ce qui ne tient plus.**
- La conclusion du §27.2 (« avec deux paumes caoutchouc qui serrent par les
  côtés, aucun réglage ne rend fiable le port d'un carton de 0,5 kg sur 4 m »)
  et le « a fortiori » du §29 : les 0,006 N·m par newton mesurés au T1 sont ceux
  d'une main posée de biais, pas ceux des paumes caoutchouc. Posées à plat, elles
  retiennent près de 7 fois plus : au serrage du port (11 à 15 N vrais par main),
  ~0,45 à 0,6 N·m dans PhysX ; une fois retirés le facteur d'optimisme de PhysX
  sur un contact étalé (1,3 à 1,7, docs/validation_dex3.md §9.1) et le couple du
  poids (0,03 à 0,06 N·m), il reste de 0,21 à 0,44 N·m, **1,6 à 3,4 poussées de
  pas** (il en faut 2) : au mieux confortable, au pire juste en dessous. Ma
  conclusion de #56, et ta lecture qui la suivait, sont donc **à revoir** : ce
  n'est pas prouvé que les paumes caoutchouc ne peuvent pas porter 4 m ; le T1
  avec les mains à plat le dira.
- §29, « la main caoutchouc touche par une bosse de ~4 × 6 mm » : c'est le
  maillage au bout des doigts repliés ; PhysX, lui, touche par l'enveloppe
  convexe (64 sommets au plus), qui pose à plat une face de 7,3 cm.
- `rayon_contact_main_m` (2 cm), dit « 3 à 18 fois optimiste » au §29 : à plat,
  W8 donne l'équivalent de 3,8 cm dans la convention de l'OS (2 × ⅔ μ N r), 2,2
  à 2,9 cm une fois l'optimisme de PhysX retiré. Il redevient plausible pour des
  mains à plat ; il reste à mesurer, avant tout essai sur le vrai robot (le point
  ouvert du CHANGELOG tient).

**Ce qui reste vrai** : la poussée d'un pas (~0,13 N·m à 0,15 m/s), le mécanisme
(le carton tenu en pendule, poussé à chaque foulée), les redressements, et la
conclusion pour des mains posées comme l'OS les posait jusqu'ici.

**Ce qui change** : `ReglagesPrise.mains_a_plat` (docs/validation_dex3.md §9.6) :
au plan de la prise, les poignets et le lacet d'épaule qui posent chaque main à
plat ; pendant la fermeture, le serrage et le levage, le roulis du poignet garde
la paume commandée à plat. Faux par défaut (trois tests existants du robot simulé
en dépendent, à revoir avec ton accord) ; **activé par les bancs T1 et de
posture**. Le robot simulé (`contacts_t1`, 5,6 mm, le contact de biais des
essais) reste tel quel : il sous-estime désormais la prise des mains à plat, du
côté prudent, jusqu'à son recalage sur le prochain T1.

## 31. Essai T1 du 13 décembre 2026, 21 h 34 (mains caoutchouc à plat) : où le carton tourne, ce que W8 mesurait, et le redressement qui vérifie sa course

Journal `t1_20261213_2134`, CSV `t1_prise`, angles mesurés repassés dans la
cinématique de l'OS (taille comprise). Port parti à 96,5 s, marge 3,49 jugée
base arrêtée. Deux redressements réussis (+4,9° puis +2,1°, les mains à +7,0°
de leur pose du début du port). Le 3e est manqué à 119 s : « un bras n'allait
pas plus loin ». Le coude gauche, commandé vers −58,8°, touche sa borne utile
(−60° + 0,02 rad). Viennent ensuite cinq alertes à 6° non confirmées à l'arrêt
(−4,7 à −5,1°), puis une sixième confirmée à −7,1° à 139,5 s. Le port est
interrompu à 2,1 m de la prise (le robot en x = 5,3 m) : 0 trié, rien au sol,
sécurité respectée.

### 31.1 Où le carton tourne (mesuré)

| | carton | mains (G/D) | carton − paumes |
|---|---|---|---|
| levage (89,5 → 93,6 s) | −2,83° | −2,76 / −2,83° | −0,04° |
| RAMENER (93,6 → 96,2 s) | −1,44° | −1,50 / −1,45° | +0,05° |
| port, en marchant (101 → 126 s) | | | 0 → −6,1° |
| port, base arrêtée | | | ne bouge plus |

- **Il ne glisse pas au levage ni au RAMENER : il tourne avec les mains.**
  - Au levage, l'IK ne tient que la position. Environ −6° sont commandés, en
    partie compensés par l'affaissement des bras et la taille.
  - Au RAMENER, la pose commandée reste la même, mais l'affaissement des bras
    sous la charge change avec la posture : −1,5°, à 0,1° près du modèle PD.
- **Le « −5,1° entre les paumes » du premier redressement est donc la rotation
  des mains depuis le levage.** La caméra est référencée au levage, les mains au
  début du port. Les deux premiers redressements ont tourné mains et carton
  ensemble : le carton redevenait droit, au prix de ~7° de course du coude
  gauche.
- **Le vrai glissement ne vient que de la marche** : à 0,10-0,13 m/s, −0,23 à
  −0,38°/s, jusqu'à −6,5°. Il est nul à l'arrêt et à 0,03 m/s ou moins. Le
  bassin y est secoué de ±3 à 5 m/s² (|a| médian 2,75 m/s²), soit, sur ~8 cm
  de ligne des mains au-dessus du centre de gravité, m·a·h ≈ 0,11-0,15 N·m.
- **L'OS l'avait prévu.** Au levage, il note « il ne le retient qu'en marchant
  à 0,06 m/s au plus » (`vitesse_qui_tient`, 7,4 N lus). La base, plafonnée à
  0,15 m/s (§26, décision du 8/12), a marché à 0,10-0,13 m/s.
- Le serrage vrai monte de 7,0 à 10,7 N par main au RAMENER (+53 %), sans
  glissement. Il déplace le contact gauche vers l'arête du dessus (barycentre
  à 0,7 cm d'elle).

### 31.2 Pourquoi W8 ne reproduisait pas le T1

- **PhysX** (frottement « patch », sources 5.6, lues par deux analyses
  indépendantes) :
  - un patch réunit les points du collecteur, y compris ceux qui ne touchent
    pas (spéculatifs, à moins de 4 cm) ;
  - ses deux ancres sont la paire la plus éloignée, et chacune retient
    0,5·μ·ΣN ;
  - le couple vaut donc ≈ μ·N·d, quelle que soit la vraie répartition des
    forces.
  Les 3 points sur 7,3 cm de W8 donnent l'échelle 0,20 / 0,39 / 0,58 N·m, et
  ses mesures (0,217 à 0,504) y tombent à ±11 %, sauf le roulis de +3° (0,301,
  à −23 %). Estimé : les ancres n'ont pas été observées ; le T1 instrumenté
  (§31.3) les relèvera.
- **Physiquement**, la main caoutchouc touche par une seule bosse, le bout des
  doigts repliés, dans les orientations essayées, sauf le roulis de +3°, qui en
  met une deuxième à ~2,5 cm (0,14-0,20 N·m physiques, §31.4 point 3). Pour un
  enfoncement du caoutchouc de 0,25 à 1 mm (non mesuré), elle retient 0,02 à
  0,05 N·m à 10 N (Coulomb, contact souple), **7 à 20 fois moins que W8**
  (estimé).
  - Le classement des orientations de W8 n'a pas de sens physique.
  - « Comme au T1 » (0,500) reprenait la posture d'avant les mains à plat.
- **Au T1, la réserve que PhysX prête n'est là que par moments**, pour quatre
  raisons :
  - le contact est près de l'arête, ce qui rogne le collecteur ;
  - les bras cèdent : le point chargé saute de plus de 3 mm 1,5 fois par
    seconde, et les ancres d'un patch sont reconstruites quand ses contacts
    changent (estimé : la cause exacte dans le code n'est pas établie) ;
  - le poids porte sur le contact ;
  - la marche secoue le carton.
- **Le frottement du T1 est plus favorable que celui de W7 et W8.** La scène
  combine en moyenne le caoutchouc (1,2/1,0) et le carton ordinaire (1,0/0,8),
  soit 1,1/0,9 ; W7 et W8 combinent en « min » à 0,8. Le carton glisse quand
  même. **Écart à la règle « μ 0,8 / rien de plus favorable »**, présent depuis
  la scène T1 du 20/11 ; non changé ici (c'est la physique de la scène T1), à
  décider.

**Ce qui ne tient plus** :
- au §30, « posées à plat, elles retiennent près de 7 fois plus » (le chiffre
  de W8) ;
- et donc ma révision du §27.2.
La prise est physiquement ponctuelle. Tenu en pendule, le carton suit les
accélérations : à l'équilibre, il penche de atan(a/g), soit 6° dès ~1 m/s². Il
faut un appui de plus, ou des accélérations aux mains sous ~0,5 m/s², pour le
retenir vraiment. Le §27.2 (« aucun réglage ne rend fiable le port sur 4 m avec
deux paumes caoutchouc qui serrent par les côtés ») redevient la lecture la plus
juste.

### 31.3 Ce qui change

- **Banc T1** : le contact réel de chaque main est relevé pendant le port
  (`banc_prise.CapteursContactIsaac.geometrie`, `geometrie_contact`).
  - Pour chaque main : les points, ceux qui portent, leur étendue, les forces
    normale et tangentielle, les ancres du frottement et leur écart (rapport
    complet de PhysX s'il existe, sinon dit une fois) et les formes qui
    touchent.
  - 11 colonnes `contact_*` dans `t1_prise.csv`.
  - « juge (vérité simulation), contact (…) » au journal : à l'entrée en
    serrage, levage, ramené et port, puis toutes les 5 s.
  - La force et le point du juge sont inchangés (`test_contact_t1`).
- **OS : le redressement vérifie sa course avant de commencer**
  (`ManipulationService._course_redressement`). Le geste est rejoué sans rien
  commander, par pas de 0,5°.
  - Tout passe : le geste d'avant, « course des bras vérifiée ».
  - La course suffit pour remettre le carton à `redressee_deg` près : le geste
    va jusque-là, et l'OS dit quel bras et quelle articulation le limitent.
  - Sinon, le geste ne commence pas : « pas de redressement, … les bras n'ont
    pas la course, il en faudrait +X°, ils vont jusqu'à +Y° (bras gauche,
    left_elbow_joint à 0,0Z rad de sa butée) ». Plus de redressement pendant ce
    port ; le port reprend, l'alerte de 6° veille.

  Le prix : avant, le geste partait et s'arrêtait en butée, laissant le carton
  un peu moins penché. Désormais, il ne part pas vers une butée qu'il
  n'atteindrait pas ; quand la course suffit tout juste, il va jusqu'à elle (à
  0,02 rad des bornes, comme avant). Relecture indépendante : plus sûr (pas
  d'arrêt brusque en plein geste), au prix de plus d'arrêts : c'est de la
  disponibilité, pas de la sécurité.
  `test_redressement_course` ; huit tests de redressement et de rejeu existants
  inchangés et verts.

### 31.4 Ce qui ne change pas, et les propositions (à décider)

Inchangés : JointSafetyGuard (les deux), GardienProximite, VLAService, les
plafonds de couple, le facteur 2 et μ 0,8 du serrage, la marge jugée base
arrêtée, la détection de rotation (6° revérifiés à l'arrêt, 10° des mains),
« pas de prise à l'aveugle », le refus de calibration, le poids qui chute, la
scène T1.

1. **Le port à la vitesse que l'OS calcule** (`vitesse_qui_tient`) au lieu de
   0,15 m/s fixes. C'est votre décision du 8/12 : je ne la change pas sans
   accord. Ici, 0,06 m/s, soit ~90 s pour 5,3 m au lieu de ~45 s.
   - Sous la bande morte de la marche (0,05 m/s), le port ne pourrait pas
     partir : il faudrait alors le refuser proprement.
   - Le modèle est calé sur les essais du 5/12 et du 8/12, de biais. Sur ce
     contact, il a vu juste : glissement au-dessus, rien à ≤ 0,03 m/s.
2. **Le frottement du T1 aligné sur la règle** (« min », 0,8). C'est la
   physique de la scène : à votre décision.
3. **La racine, pour les paumes caoutchouc : un appui de plus.**
   - Le carton serré contre le torse, ou deux zones de contact par main : un
     roulis de +3° en met deux à 2,5 cm l'une de l'autre, 0,14-0,20 N·m
     physiques, à vérifier en place.
   - C'est un changement de prise : proposition chiffrée avant tout code.
4. **Tenir l'orientation des mains au levage et au RAMENER** (compenser
   l'affaissement, q + τ/kp) : le carton resterait droit sans redressement.
   Cela touche toutes les prises : proposé, pas fait.

## 32. Décisions du 16 décembre 2026 : le frottement à la règle, les rayons de torsion retirés, le critère B bloquant ; le port à la vitesse calculée, mesuré avant d'être branché

### 32.1 Le frottement des mains caoutchouc ramené à la règle (μ 0,8)

- **Avant** : T1 (depuis sa création, le 13 octobre) et le banc de posture
  (depuis le 20 novembre) posaient des mains à 1,2 (statique) / 1,0
  (dynamique). Le carton du banc est à 1,0 / 0,8, et PhysX combinait les deux
  en moyenne : 1,1 et 0,9. Les cartons de campagne de T1 étaient déjà
  combinés au plus petit, mais avec μ tiré jusqu'à 1,2.
- **Maintenant** : mains à 0,8 en statique comme en dynamique, combinées au
  plus petit (`banc_prise.FROTTEMENT_CAOUTCHOUC`), comme les mains de W7 et
  les formes de W8. On a donc 0,8 / 0,8 avec le carton du banc, et
  min(0,8, μ tiré) en campagne. `test/test_frottement_bancs.py` le vérifie.
- **Effet sur les essais passés.** Chaque T1 et chaque banc de posture a tenu
  son carton avec 37 % de frottement de plus que la règle au repos
  (1,1 / 0,8) et 12 % de plus en glissant (0,9 / 0,8).
  - Marge sur le poids : l'OS la jugeait déjà à μ 0,8 (`frottement_serrage`),
    donc sa logique ne change pas. Mais dans la scène, la vraie marge était
    1,37 fois celle qu'il croyait : les « rien n'a glissé à la marge 2 » de
    ces essais étaient optimistes.
  - Basculement : la torsion de PhysX est proportionnelle à μ. Deux modèles
    ont été calés sur ces essais à 0,9-1,1 :
    - celui de l'OS : μ·r = 0,0085 N·m par N, `rayon_contact_port_m`, calé
      sur le 5/12 et le 8/12 ;
    - celui du robot simulé : `contacts_t1`.
  - Pour la nouvelle scène, ces deux modèles sont donc optimistes : d'environ
    12 % en glissant, jusqu'à 27 % au repos.
  - Ce qu'il faut donc relire de §25 (serrage du port dimensionné contre le
    basculement), §26 (0,15 m/s) et §31 (13/12 : glissement à 0,10-0,13 m/s,
    aucun à 0,03 ou moins) : à μ 0,8, le carton glisserait plus vite, et dès
    une vitesse plus basse. Les 0,06 m/s calculés le 13/12 seraient moindres.
  - Prochaine étape : recaler ces modèles sur le prochain T1, avec les
    colonnes `contact_*` du §31.
  - W7 et W8 étaient déjà à 0,8 au plus petit : les mesures Dex3
    (docs/validation_dex3.md §9-10) ne changent pas.
  - La campagne du robot simulé (tests CPU) tire toujours μ de 0,5 à 1,2 ; ces
    tests ne changent pas.

### 32.2 Les rayons de torsion retirés ; les mains à plat toujours désactivées par défaut

- **Les rayons de torsion.** W7, T1 et le banc de posture ne les posent plus :
  W8 a montré le 9/12 qu'ils sont inertes, même sur un contact à un seul
  point. W8 seul les pose encore, pour les mesurer. Cela ne change rien à la
  physique. `test/test_banc_torsion.py` est modifié, avec l'accord de
  l'utilisateur.
- **Les mains à plat.** `ReglagesPrise.mains_a_plat` reste désactivé par
  défaut dans l'OS tant que le contact réel du T1 n'est pas mesuré. Les bancs
  T1 et de posture l'activent pour cette mesure, comme avant.

### 32.3 Le critère B bloquant

Une prise n'est retenue pour l'essai de 4 m que si son seuil quasi statique
atteint aussi 0,26 N·m (docs/validation_dex3.md §10.4). W7 imprime le verdict
sur A et B (`banc_dex3_prise.critere_b`).

### 32.4 Le port à la vitesse calculée, et pas de port en dessous de la vitesse utile

**Décision de l'utilisateur (16 décembre 2026) : le refus.**

La règle, calculée au serrage d'après le poids (`ManipulationService.vitesse_port`) :
- la base n'est jamais plus rapide que la vitesse que le serrage tient :
  min(0,15, `vitesse_qui_tient`) ;
- sous `vitesse_port_min_m_s` (0,05 m/s), pas de port : le carton est
  reposé à sa place (repose sûre) avant tout pas ;
- la prise échoue alors avec « port non tenable à vitesse utile ». La raison
  donne le serrage obtenu et la vitesse calculée, arrondie par défaut
  puisque c'est un plafond. Pour une app du SDK, le code est TOO_HEAVY.
- Le test est `test/test_port_tenable.py`.

Ce que cela change, mesuré sur le robot simulé (mains caoutchouc, carton de
la scène T1) :
- 1 kg : 0,039 m/s calculés, refusé ;
- 0,5 kg : 0,050 à 0,052 m/s selon la prise, porté à cette vitesse
  (le 13 h 25 rejoué donne 0,04996 m/s : refusé) ;
- 0,3 kg : porté au plafond de 0,15 m/s.

Ce chiffre vient de la ligne des mains prise au pire, avec les plus grandes
erreurs de l'OS sur les essais GPU (+0,8 cm en profondeur, +3 cm en hauteur).
Sur la ligne vue, au même serrage, le 13 h 25 tiendrait 0,27 m/s. Les modèles
de basculement sont calés sur l'ancien frottement (§32.1) : le prochain T1 les
recalera.

**Tests existants : 39 sur 211 changeaient de sens.** Ils prennent le carton
de la scène T1 et attendaient qu'il soit tenu, puis porté ; avec la règle, il
est refusé. Ils ont été adaptés avec l'accord de l'utilisateur :
- `test_port_vitesse` vérifiait la vitesse de port elle-même. Son rejeu de
  13 h 25 attend maintenant le refus : 0,049 m/s calculés, carton reposé à sa
  place, la base jamais en mouvement carton tenu, TOO_HEAVY.
- Les 38 autres vérifient la chaîne de prise (calibration, géométrie, pesée,
  retour, planificateur, SDK, rejeux), pas le plancher. Ils l'ôtent pour leur
  seul processus (`test/plancher_port.py`). La vitesse calculée reste leur
  plafond de port, et ils repassent tous.
- Le plancher lui-même est vérifié par `test_port_tenable` et
  `test_port_vitesse`.
- L'exemple du SDK `examples/fetch` (lancé par `test_exemples_sdk`) prend
  maintenant un carton de 0,5 kg dans son test nominal : 0,13 m/s calculés.
  À 1 kg, il était refusé (0,048 à 0,049 m/s). Ce robot tourne en temps
  réel, et la vitesse calculée varie d'un tirage à l'autre : une suite locale
  l'avait laissé passer, la CI l'a vu.
